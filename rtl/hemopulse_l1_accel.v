// HemoPulse Layer 1 Capture Accelerator (Verilog-2001, zero vendor primitives)
//
// Bit-exact hardware realization of firmware/common/layer1_capture.c:
//   1. Shift-only moving-average filter (1, 2, 4, or 8 taps; default 4)
//   2. Idle-gated Q16.16 adaptive baseline & MAD noise estimator
//      (threshold = 6 * MAD via (x << 2) + (x << 1), zero multipliers / 0 DSP)
//   3. Hysteresis pulse isolator with configurable END_HOLD debounce
//   4. Monotonic local-extrema bimodal sub-peak tracker
//   5. 32-byte PulseEvent envelope emission (1-cycle ev_valid strobe)
//   6. Per-HALF_BUF_SAMPLES sticky channel-health diagnostics
//
// Throughput: 1 dual-channel 12-bit sample pair per clock cycle (II = 1).
// All combinational paths are multiplier-free and vendor-independent.

`timescale 1ns / 1ps

module hemopulse_l1_accel #(
    parameter integer MAF_TAPS          = 4,
    parameter integer MIN_PULSE_SAMPLES = 6,
    parameter integer MAX_PULSE_SAMPLES = 512,
    parameter integer END_DEBOUNCE      = 4,
    parameter integer THR_HI_MIN        = 12,
    parameter integer SAT_LEVEL         = 4080,
    parameter integer NOMINAL_BL        = 256,
    parameter integer HALF_BUF_SAMPLES  = 512
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        s_valid,
    input  wire [11:0] s_ch1,
    input  wire [11:0] s_ch2,
    input  wire        flush,

    output reg         ev_valid,
    output reg  [31:0] ev_ts_start,
    output reg  [31:0] ev_auc_ch1,
    output reg  [31:0] ev_auc_ch2,
    output reg  [15:0] ev_width,
    output reg  [15:0] ev_peak_ch1,
    output reg  [15:0] ev_peak_ch2,
    output reg  [15:0] ev_t_peak_ch1,
    output reg  [15:0] ev_peak1_ch1,
    output reg  [15:0] ev_valley_ch1,
    output reg  [15:0] ev_peak2_ch1,
    output reg  [15:0] ev_flags,
    output reg  [15:0] ev_bl_ch1,
    output reg  [15:0] ev_bl_ch2,

    output reg  [15:0] sticky_health_flags,
    output reg  [31:0] pulses_emitted
);

    // ------------------------------------------------------------------------
    // Derived constants & protocol bit definitions (matching protocol.h)
    // ------------------------------------------------------------------------
    localparam integer LP_MAF_SHIFT =
        (MAF_TAPS == 8) ? 3 :
        (MAF_TAPS == 4) ? 2 :
        (MAF_TAPS == 2) ? 1 : 0;
    localparam integer LP_MAF_EFF_TAPS =
        (MAF_TAPS == 8) ? 8 :
        (MAF_TAPS == 4) ? 4 :
        (MAF_TAPS == 2) ? 2 : 1;
    localparam [2:0]  LP_MAF_MASK     = LP_MAF_EFF_TAPS - 1;
    localparam [3:0]  LP_MAF_TAPS_4B  = LP_MAF_EFF_TAPS;
    localparam [11:0] LP_SAT_LEVEL    = SAT_LEVEL;
    localparam [15:0] LP_THR_HI_MIN   = THR_HI_MIN;
    localparam signed [31:0] LP_THR_HI_MIN_S = THR_HI_MIN;
    localparam [15:0] LP_MIN_WIDTH    = MIN_PULSE_SAMPLES;
    localparam [15:0] LP_MAX_WIDTH    = MAX_PULSE_SAMPLES;
    localparam [15:0] LP_END_DEBOUNCE = END_DEBOUNCE;
    localparam [15:0] LP_NOMINAL_BL   = NOMINAL_BL;
    localparam signed [31:0] LP_NOMINAL_BL_Q16 = NOMINAL_BL * 65536;
    localparam signed [31:0] LP_INIT_MAD_Q16   = 32'sd2 * 32'sd65536;
    localparam [15:0] LP_HALF_LAST    = HALF_BUF_SAMPLES - 1;

    // FSM states
    localparam [1:0] L1_STATE_IDLE     = 2'd0;
    localparam [1:0] L1_STATE_IN_PULSE = 2'd1;
    localparam [1:0] L1_STATE_END_HOLD = 2'd2;

    // Bimodal local-extrema tracker states
    localparam [1:0] PK_RISE1 = 2'd0;
    localparam [1:0] PK_FALL1 = 2'd1;
    localparam [1:0] PK_RISE2 = 2'd2;
    localparam [1:0] PK_FALL2 = 2'd3;

    // PulseEvent flag bits
    localparam [15:0] HP_EVF_SAT_CH1      = 16'h0001;
    localparam [15:0] HP_EVF_SAT_CH2      = 16'h0002;
    localparam [15:0] HP_EVF_TRUNC_END    = 16'h0008;
    localparam [15:0] HP_EVF_DRIFT_CH1    = 16'h0040;
    localparam [15:0] HP_EVF_DRIFT_CH2    = 16'h0080;
    localparam [15:0] HP_EVF_SUBPEAK_MASK = 16'h0300;

    // Sticky health flag bits (low 16 bits of protocol.h HP_FLG_*)
    localparam [15:0] HP_FLG_BASELINE_DRIFT_CH1 = 16'h0020;
    localparam [15:0] HP_FLG_BASELINE_DRIFT_CH2 = 16'h0040;
    localparam [15:0] HP_FLG_ADC_SAT_CH1        = 16'h0080;
    localparam [15:0] HP_FLG_ADC_SAT_CH2        = 16'h0100;
    localparam [15:0] HP_FLG_CH1_FAULT          = 16'h0200;
    localparam [15:0] HP_FLG_CH2_FAULT          = 16'h0400;

    // ------------------------------------------------------------------------
    // Internal state registers
    // ------------------------------------------------------------------------
    reg [11:0] maf_buf1 [0:7];
    reg [11:0] maf_buf2 [0:7];
    reg [15:0] maf_sum1;
    reg [15:0] maf_sum2;
    reg [2:0]  maf_idx;
    reg [3:0]  maf_filled;

    reg signed [31:0] bl1_q16;
    reg signed [31:0] bl2_q16;
    reg signed [31:0] mad1_q16;
    reg [31:0]        idle_samples;
    reg [31:0]        total_samples;

    reg [1:0]  state;
    reg [15:0] end_hold_cnt;
    reg [15:0] thr_hi_cur;
    reg [15:0] thr_lo_cur;

    reg [31:0] r_ev_ts_start;
    reg [31:0] r_ev_auc1;
    reg [31:0] r_ev_auc2;
    reg [15:0] r_ev_width;
    reg [15:0] r_ev_peak1_max;
    reg [15:0] r_ev_peak2_max;
    reg [15:0] r_ev_t_peak1;
    reg [15:0] r_ev_bl1_snap;
    reg [15:0] r_ev_bl2_snap;
    reg [15:0] r_ev_flags;

    reg [1:0]  pk_state;
    reg [1:0]  subpeak_cnt;
    reg [15:0] local_max;
    reg [15:0] local_min;
    reg [15:0] r_ev_first_pk;
    reg [15:0] r_ev_valley;
    reg [15:0] r_ev_second_pk;

    // Per-half-buffer health window tracking
    reg [15:0] half_cnt;
    reg [11:0] hb_min1;
    reg [11:0] hb_max1;
    reg [11:0] hb_min2;
    reg [11:0] hb_max2;
    reg [2:0]  hb_sat1;
    reg [2:0]  hb_sat2;

    // ------------------------------------------------------------------------
    // Combinational next-state datapath (zero multipliers)
    // ------------------------------------------------------------------------
    reg [15:0] nxt_maf_sum1;
    reg [15:0] nxt_maf_sum2;
    reg [2:0]  nxt_maf_idx;
    reg [3:0]  nxt_maf_filled;
    reg [11:0] y1;
    reg [11:0] y2;

    reg signed [31:0] bl1_eff_q16;
    reg signed [31:0] bl2_eff_q16;
    reg signed [31:0] bl1_int;
    reg signed [31:0] bl2_int;
    reg signed [31:0] y1_q16;
    reg signed [31:0] y2_q16;
    reg signed [31:0] d1;
    reg signed [31:0] d2;
    reg [15:0]        rel1;
    reg [15:0]        rel2;
    reg signed [31:0] ad1;
    reg signed [31:0] ad1_q16;

    reg signed [31:0] nxt_bl1_q16;
    reg signed [31:0] nxt_bl2_q16;
    reg signed [31:0] nxt_mad1_q16;
    reg signed [31:0] mad_s12;
    reg signed [31:0] mad_x6;
    reg signed [31:0] est_hi_raw;
    reg [15:0]        est_hi_clamped;
    reg [15:0]        nxt_thr_hi_cur;
    reg [15:0]        nxt_thr_lo_cur;
    reg [31:0]        nxt_idle_samples;

    reg [1:0]  nxt_state;
    reg [15:0] nxt_end_hold_cnt;

    reg [31:0] nxt_ev_ts_start;
    reg [31:0] nxt_ev_auc1;
    reg [31:0] nxt_ev_auc2;
    reg [15:0] nxt_ev_width;
    reg [15:0] nxt_ev_peak1_max;
    reg [15:0] nxt_ev_peak2_max;
    reg [15:0] nxt_ev_t_peak1;
    reg [15:0] nxt_ev_bl1_snap;
    reg [15:0] nxt_ev_bl2_snap;
    reg [15:0] nxt_ev_flags;

    reg [1:0]  nxt_pk_state;
    reg [1:0]  nxt_subpeak_cnt;
    reg [15:0] nxt_local_max;
    reg [15:0] nxt_local_min;
    reg [15:0] nxt_ev_first_pk;
    reg [15:0] nxt_ev_valley;
    reg [15:0] nxt_ev_second_pk;
    reg [15:0] pk_hyst;
    reg [16:0] rel_plus_hyst;
    reg [16:0] min_plus_hyst;

    reg        do_emit;
    reg [15:0] emit_flags_src;
    reg [15:0] emit_flags_final;
    reg        emit_valid_w;

    reg [11:0] nxt_hb_min1;
    reg [11:0] nxt_hb_max1;
    reg [11:0] nxt_hb_min2;
    reg [11:0] nxt_hb_max2;
    reg [2:0]  nxt_hb_sat1;
    reg [2:0]  nxt_hb_sat2;
    reg [15:0] set_hflags;
    reg [15:0] clr_hflags;
    reg [15:0] eff_hfaults;
    reg signed [31:0] bl1_end_int;
    reg signed [31:0] bl2_end_int;
    reg [15:0] nxt_sticky_hflags;

    always @(*) begin
        // Defaults to guarantee latch-free synthesis
        nxt_maf_sum1   = maf_sum1;
        nxt_maf_sum2   = maf_sum2;
        nxt_maf_idx    = maf_idx;
        nxt_maf_filled = maf_filled;
        y1             = s_ch1;
        y2             = s_ch2;

        // 1. Shift-only MAF (passthrough until window is filled)
        if (LP_MAF_EFF_TAPS == 1) begin
            y1 = s_ch1;
            y2 = s_ch2;
        end else begin
            nxt_maf_sum1 = maf_sum1 + {4'd0, s_ch1} - {4'd0, maf_buf1[maf_idx]};
            nxt_maf_sum2 = maf_sum2 + {4'd0, s_ch2} - {4'd0, maf_buf2[maf_idx]};
            nxt_maf_idx  = (maf_idx + 3'd1) & LP_MAF_MASK;
            if (maf_filled < LP_MAF_TAPS_4B) begin
                nxt_maf_filled = maf_filled + 4'd1;
                y1             = s_ch1;
                y2             = s_ch2;
            end else begin
                y1 = nxt_maf_sum1 >> LP_MAF_SHIFT;
                y2 = nxt_maf_sum2 >> LP_MAF_SHIFT;
            end
        end

        // 2. First-sample baseline seed & signed subtraction
        if (total_samples == 32'd0) begin
            bl1_eff_q16 = $signed({4'd0, s_ch1, 16'd0});
            bl2_eff_q16 = $signed({4'd0, s_ch2, 16'd0});
        end else begin
            bl1_eff_q16 = bl1_q16;
            bl2_eff_q16 = bl2_q16;
        end

        bl1_int = bl1_eff_q16 >>> 16;
        bl2_int = bl2_eff_q16 >>> 16;
        y1_q16  = $signed({4'd0, y1, 16'd0});
        y2_q16  = $signed({4'd0, y2, 16'd0});
        d1      = $signed({20'd0, y1}) - bl1_int;
        d2      = $signed({20'd0, y2}) - bl2_int;
        rel1    = (d1 > 32'sd0) ? d1[15:0] : 16'd0;
        rel2    = (d2 > 32'sd0) ? d2[15:0] : 16'd0;
        ad1     = (d1 < 32'sd0) ? (-d1) : d1;
        ad1_q16 = ad1 <<< 16;

        // Default next state holds current values
        nxt_bl1_q16      = bl1_eff_q16;
        nxt_bl2_q16      = bl2_eff_q16;
        nxt_mad1_q16     = mad1_q16;
        mad_s12          = 32'sd0;
        mad_x6           = 32'sd0;
        est_hi_raw       = 32'sd0;
        est_hi_clamped   = LP_THR_HI_MIN;
        nxt_thr_hi_cur   = thr_hi_cur;
        nxt_thr_lo_cur   = thr_lo_cur;
        nxt_idle_samples = idle_samples;

        nxt_state        = state;
        nxt_end_hold_cnt = end_hold_cnt;

        nxt_ev_ts_start  = r_ev_ts_start;
        nxt_ev_auc1      = r_ev_auc1;
        nxt_ev_auc2      = r_ev_auc2;
        nxt_ev_width     = r_ev_width;
        nxt_ev_peak1_max = r_ev_peak1_max;
        nxt_ev_peak2_max = r_ev_peak2_max;
        nxt_ev_t_peak1   = r_ev_t_peak1;
        nxt_ev_bl1_snap  = r_ev_bl1_snap;
        nxt_ev_bl2_snap  = r_ev_bl2_snap;
        nxt_ev_flags     = r_ev_flags;

        nxt_pk_state     = pk_state;
        nxt_subpeak_cnt  = subpeak_cnt;
        nxt_local_max    = local_max;
        nxt_local_min    = local_min;
        nxt_ev_first_pk  = r_ev_first_pk;
        nxt_ev_valley    = r_ev_valley;
        nxt_ev_second_pk = r_ev_second_pk;

        pk_hyst = thr_hi_cur << 1;
        if (pk_hyst < 16'd20) begin
            pk_hyst = 16'd20;
        end
        rel_plus_hyst = {1'b0, rel1} + {1'b0, pk_hyst};
        min_plus_hyst = {1'b0, local_min} + {1'b0, pk_hyst};

        do_emit = 1'b0;

        // 3. Hysteresis pulse isolator & envelope tracker
        if (state == L1_STATE_IDLE) begin
            if (idle_samples < 32'd128) begin
                // Fast warmup tracking (baseline >> 3, MAD >> 4)
                nxt_bl1_q16      = bl1_eff_q16 + ($signed(y1_q16 - bl1_eff_q16) >>> 3);
                nxt_bl2_q16      = bl2_eff_q16 + ($signed(y2_q16 - bl2_eff_q16) >>> 3);
                nxt_mad1_q16     = mad1_q16 + ($signed(ad1_q16 - mad1_q16) >>> 4);
                nxt_idle_samples = idle_samples + 32'd1;
            end else if (rel1 >= thr_hi_cur) begin
                // Rising edge crossed high threshold: start new pulse capture
                nxt_state        = L1_STATE_IN_PULSE;
                nxt_end_hold_cnt = 16'd0;
                nxt_ev_ts_start  = total_samples;
                nxt_ev_auc1      = {16'd0, rel1};
                nxt_ev_auc2      = {16'd0, rel2};
                nxt_ev_width     = 16'd1;
                nxt_ev_peak1_max = rel1;
                nxt_ev_peak2_max = rel2;
                nxt_ev_t_peak1   = 16'd0;
                nxt_ev_bl1_snap  = (bl1_int < 32'sd0) ? 16'd0 : bl1_int[15:0];
                nxt_ev_bl2_snap  = (bl2_int < 32'sd0) ? 16'd0 : bl2_int[15:0];
                nxt_ev_flags     = 16'd0;
                if (s_ch1 >= LP_SAT_LEVEL) begin
                    nxt_ev_flags = nxt_ev_flags | HP_EVF_SAT_CH1;
                end
                if (s_ch2 >= LP_SAT_LEVEL) begin
                    nxt_ev_flags = nxt_ev_flags | HP_EVF_SAT_CH2;
                end
                if (bl1_int < 32'sd128 || bl1_int > 32'sd512) begin
                    nxt_ev_flags = nxt_ev_flags | HP_EVF_DRIFT_CH1;
                end
                if (bl2_int < 32'sd128 || bl2_int > 32'sd512) begin
                    nxt_ev_flags = nxt_ev_flags | HP_EVF_DRIFT_CH2;
                end
                nxt_pk_state     = PK_RISE1;
                nxt_subpeak_cnt  = 2'd1;
                nxt_local_max    = rel1;
                nxt_local_min    = rel1;
                nxt_ev_first_pk  = rel1;
                nxt_ev_valley    = rel1;
                nxt_ev_second_pk = 16'd0;
            end else begin
                // Steady idle baseline & noise estimation (Ch2 gated on rel2 < thr_hi_cur)
                nxt_bl1_q16 = bl1_eff_q16 + ($signed(y1_q16 - bl1_eff_q16) >>> 8);
                if (rel2 < thr_hi_cur) begin
                    nxt_bl2_q16 = bl2_eff_q16 + ($signed(y2_q16 - bl2_eff_q16) >>> 8);
                end
                if (idle_samples[2:0] == 3'd0) begin
                    nxt_mad1_q16 = mad1_q16 + ($signed(ad1_q16 - mad1_q16) >>> 6);
                    // 6 * MAD via shift-add only (0 DSP slices)
                    mad_s12    = nxt_mad1_q16 >>> 12;
                    mad_x6     = (mad_s12 <<< 2) + (mad_s12 <<< 1);
                    est_hi_raw = mad_x6 >>> 4;
                    if (est_hi_raw < LP_THR_HI_MIN_S) begin
                        est_hi_clamped = LP_THR_HI_MIN;
                    end else if (est_hi_raw > 32'sd160) begin
                        est_hi_clamped = 16'd160;
                    end else begin
                        est_hi_clamped = est_hi_raw[15:0];
                    end
                    nxt_thr_hi_cur = est_hi_clamped;
                    nxt_thr_lo_cur = est_hi_clamped >> 1;
                end
                nxt_idle_samples = idle_samples + 32'd1;
            end
        end else begin
            // IN_PULSE or END_HOLD: accumulate envelope
            nxt_ev_auc1 = r_ev_auc1 + {16'd0, rel1};
            nxt_ev_auc2 = r_ev_auc2 + {16'd0, rel2};
            if (rel1 > r_ev_peak1_max) begin
                nxt_ev_peak1_max = rel1;
                nxt_ev_t_peak1   = r_ev_width;
            end
            if (rel2 > r_ev_peak2_max) begin
                nxt_ev_peak2_max = rel2;
            end
            if (s_ch1 >= LP_SAT_LEVEL) begin
                nxt_ev_flags = nxt_ev_flags | HP_EVF_SAT_CH1;
            end
            if (s_ch2 >= LP_SAT_LEVEL) begin
                nxt_ev_flags = nxt_ev_flags | HP_EVF_SAT_CH2;
            end
            nxt_ev_width = r_ev_width + 16'd1;

            // Monotonic local-extrema bimodal tracker
            case (pk_state)
                PK_RISE1: begin
                    if (rel1 > local_max) begin
                        nxt_local_max   = rel1;
                        nxt_ev_first_pk = rel1;
                    end else if (rel_plus_hyst <= {1'b0, local_max}) begin
                        nxt_ev_first_pk = local_max;
                        nxt_local_min   = rel1;
                        nxt_pk_state    = PK_FALL1;
                    end
                end
                PK_FALL1: begin
                    if (rel1 < local_min) begin
                        nxt_local_min = rel1;
                    end else if ({1'b0, rel1} >= min_plus_hyst) begin
                        nxt_ev_valley    = local_min;
                        nxt_local_max    = rel1;
                        nxt_ev_second_pk = rel1;
                        if (subpeak_cnt < 2'd3) begin
                            nxt_subpeak_cnt = subpeak_cnt + 2'd1;
                        end
                        nxt_pk_state = PK_RISE2;
                    end
                end
                PK_RISE2: begin
                    if (rel1 > local_max) begin
                        nxt_local_max    = rel1;
                        nxt_ev_second_pk = rel1;
                    end else if (rel_plus_hyst <= {1'b0, local_max}) begin
                        nxt_ev_second_pk = local_max;
                        nxt_local_min    = rel1;
                        nxt_pk_state     = PK_FALL2;
                    end
                end
                default: begin
                    // PK_FALL2
                    if (rel1 < local_min) begin
                        nxt_local_min = rel1;
                    end else if ({1'b0, rel1} >= min_plus_hyst) begin
                        if (subpeak_cnt < 2'd3) begin
                            nxt_subpeak_cnt = subpeak_cnt + 2'd1;
                        end
                        nxt_local_max = rel1;
                        nxt_pk_state  = PK_RISE2;
                    end
                end
            endcase

            // End-of-pulse detection & truncation cap
            if (nxt_ev_width >= LP_MAX_WIDTH) begin
                nxt_ev_flags     = nxt_ev_flags | HP_EVF_TRUNC_END;
                do_emit          = 1'b1;
                nxt_state        = L1_STATE_IDLE;
                nxt_end_hold_cnt = 16'd0;
            end else if (rel1 < thr_lo_cur) begin
                nxt_state        = L1_STATE_END_HOLD;
                nxt_end_hold_cnt = end_hold_cnt + 16'd1;
                if (nxt_end_hold_cnt >= LP_END_DEBOUNCE) begin
                    do_emit          = 1'b1;
                    nxt_state        = L1_STATE_IDLE;
                    nxt_end_hold_cnt = 16'd0;
                end
            end else begin
                nxt_state        = L1_STATE_IN_PULSE;
                nxt_end_hold_cnt = 16'd0;
            end
        end

        emit_flags_src   = nxt_ev_flags & (~HP_EVF_SUBPEAK_MASK);
        emit_flags_final = emit_flags_src | {6'd0, nxt_subpeak_cnt, 8'd0};
        emit_valid_w     = do_emit && (nxt_ev_width >= LP_MIN_WIDTH);

        // 4. Per-HALF_BUF_SAMPLES health diagnostics
        nxt_hb_min1 = (s_ch1 < hb_min1) ? s_ch1 : hb_min1;
        nxt_hb_max1 = (s_ch1 > hb_max1) ? s_ch1 : hb_max1;
        nxt_hb_min2 = (s_ch2 < hb_min2) ? s_ch2 : hb_min2;
        nxt_hb_max2 = (s_ch2 > hb_max2) ? s_ch2 : hb_max2;
        nxt_hb_sat1 = (s_ch1 >= LP_SAT_LEVEL && hb_sat1 < 3'd4) ?
                      (hb_sat1 + 3'd1) : hb_sat1;
        nxt_hb_sat2 = (s_ch2 >= LP_SAT_LEVEL && hb_sat2 < 3'd4) ?
                      (hb_sat2 + 3'd1) : hb_sat2;

        set_hflags        = 16'd0;
        clr_hflags        = 16'd0;
        eff_hfaults       = sticky_health_flags;
        bl1_end_int       = nxt_bl1_q16 >>> 16;
        bl2_end_int       = nxt_bl2_q16 >>> 16;
        nxt_sticky_hflags = sticky_health_flags;

        if (HALF_BUF_SAMPLES >= 64 && half_cnt == LP_HALF_LAST) begin
            if ((nxt_hb_max1 == nxt_hb_min1) ||
                (nxt_hb_min1 >= LP_SAT_LEVEL) ||
                (nxt_hb_max1 == 12'd0)) begin
                set_hflags = set_hflags | HP_FLG_CH1_FAULT;
                clr_hflags = clr_hflags | HP_FLG_BASELINE_DRIFT_CH1;
            end
            if ((nxt_hb_max2 == nxt_hb_min2) ||
                (nxt_hb_min2 >= LP_SAT_LEVEL) ||
                (nxt_hb_max2 == 12'd0)) begin
                set_hflags = set_hflags | HP_FLG_CH2_FAULT;
                clr_hflags = clr_hflags | HP_FLG_BASELINE_DRIFT_CH2;
            end
            eff_hfaults = sticky_health_flags | set_hflags;

            if (((eff_hfaults & HP_FLG_CH1_FAULT) == 16'd0) &&
                (bl1_end_int < 32'sd128 || bl1_end_int > 32'sd512)) begin
                set_hflags = set_hflags | HP_FLG_BASELINE_DRIFT_CH1;
            end
            if (((eff_hfaults & HP_FLG_CH2_FAULT) == 16'd0) &&
                (bl2_end_int < 32'sd128 || bl2_end_int > 32'sd512)) begin
                set_hflags = set_hflags | HP_FLG_BASELINE_DRIFT_CH2;
            end
            if ((nxt_hb_sat1 >= 3'd4) &&
                ((eff_hfaults & HP_FLG_CH1_FAULT) == 16'd0)) begin
                set_hflags = set_hflags | HP_FLG_ADC_SAT_CH1;
            end
            if ((nxt_hb_sat2 >= 3'd4) &&
                ((eff_hfaults & HP_FLG_CH2_FAULT) == 16'd0)) begin
                set_hflags = set_hflags | HP_FLG_ADC_SAT_CH2;
            end
            nxt_sticky_hflags = (sticky_health_flags | set_hflags) & (~clr_hflags);
        end
    end

    // ------------------------------------------------------------------------
    // Sequential state updates
    // ------------------------------------------------------------------------
    integer k;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (k = 0; k < 8; k = k + 1) begin
                maf_buf1[k] <= 12'd0;
                maf_buf2[k] <= 12'd0;
            end
            maf_sum1      <= 16'd0;
            maf_sum2      <= 16'd0;
            maf_idx       <= 3'd0;
            maf_filled    <= 4'd0;

            bl1_q16       <= LP_NOMINAL_BL_Q16;
            bl2_q16       <= LP_NOMINAL_BL_Q16;
            mad1_q16      <= LP_INIT_MAD_Q16;
            idle_samples  <= 32'd0;
            total_samples <= 32'd0;

            state         <= L1_STATE_IDLE;
            end_hold_cnt  <= 16'd0;
            thr_hi_cur    <= LP_THR_HI_MIN;
            thr_lo_cur    <= LP_THR_HI_MIN >> 1;

            r_ev_ts_start  <= 32'd0;
            r_ev_auc1      <= 32'd0;
            r_ev_auc2      <= 32'd0;
            r_ev_width     <= 16'd0;
            r_ev_peak1_max <= 16'd0;
            r_ev_peak2_max <= 16'd0;
            r_ev_t_peak1   <= 16'd0;
            r_ev_bl1_snap  <= LP_NOMINAL_BL;
            r_ev_bl2_snap  <= LP_NOMINAL_BL;
            r_ev_flags     <= 16'd0;

            pk_state       <= PK_RISE1;
            subpeak_cnt    <= 2'd0;
            local_max      <= 16'd0;
            local_min      <= 16'd0;
            r_ev_first_pk  <= 16'd0;
            r_ev_valley    <= 16'd0;
            r_ev_second_pk <= 16'd0;

            half_cnt <= 16'd0;
            hb_min1  <= 12'hFFF;
            hb_max1  <= 12'h000;
            hb_min2  <= 12'hFFF;
            hb_max2  <= 12'h000;
            hb_sat1  <= 3'd0;
            hb_sat2  <= 3'd0;

            ev_valid      <= 1'b0;
            ev_ts_start   <= 32'd0;
            ev_auc_ch1    <= 32'd0;
            ev_auc_ch2    <= 32'd0;
            ev_width      <= 16'd0;
            ev_peak_ch1   <= 16'd0;
            ev_peak_ch2   <= 16'd0;
            ev_t_peak_ch1 <= 16'd0;
            ev_peak1_ch1  <= 16'd0;
            ev_valley_ch1 <= 16'd0;
            ev_peak2_ch1  <= 16'd0;
            ev_flags      <= 16'd0;
            ev_bl_ch1     <= LP_NOMINAL_BL;
            ev_bl_ch2     <= LP_NOMINAL_BL;

            sticky_health_flags <= 16'd0;
            pulses_emitted      <= 32'd0;
        end else begin
            ev_valid <= 1'b0;

            if (s_valid) begin
                if (LP_MAF_EFF_TAPS != 1) begin
                    maf_buf1[maf_idx] <= s_ch1;
                    maf_buf2[maf_idx] <= s_ch2;
                    maf_sum1          <= nxt_maf_sum1;
                    maf_sum2          <= nxt_maf_sum2;
                    maf_idx           <= nxt_maf_idx;
                    maf_filled        <= nxt_maf_filled;
                end

                bl1_q16       <= nxt_bl1_q16;
                bl2_q16       <= nxt_bl2_q16;
                mad1_q16      <= nxt_mad1_q16;
                idle_samples  <= nxt_idle_samples;
                total_samples <= total_samples + 32'd1;

                state         <= nxt_state;
                end_hold_cnt  <= nxt_end_hold_cnt;
                thr_hi_cur    <= nxt_thr_hi_cur;
                thr_lo_cur    <= nxt_thr_lo_cur;

                r_ev_ts_start  <= nxt_ev_ts_start;
                r_ev_auc1      <= nxt_ev_auc1;
                r_ev_auc2      <= nxt_ev_auc2;
                r_ev_width     <= nxt_ev_width;
                r_ev_peak1_max <= nxt_ev_peak1_max;
                r_ev_peak2_max <= nxt_ev_peak2_max;
                r_ev_t_peak1   <= nxt_ev_t_peak1;
                r_ev_bl1_snap  <= nxt_ev_bl1_snap;
                r_ev_bl2_snap  <= nxt_ev_bl2_snap;
                r_ev_flags     <= nxt_ev_flags;

                pk_state       <= nxt_pk_state;
                subpeak_cnt    <= nxt_subpeak_cnt;
                local_max      <= nxt_local_max;
                local_min      <= nxt_local_min;
                r_ev_first_pk  <= nxt_ev_first_pk;
                r_ev_valley    <= nxt_ev_valley;
                r_ev_second_pk <= nxt_ev_second_pk;

                if (emit_valid_w) begin
                    ev_valid       <= 1'b1;
                    ev_ts_start    <= nxt_ev_ts_start;
                    ev_auc_ch1     <= nxt_ev_auc1;
                    ev_auc_ch2     <= nxt_ev_auc2;
                    ev_width       <= nxt_ev_width;
                    ev_peak_ch1    <= nxt_ev_peak1_max;
                    ev_peak_ch2    <= nxt_ev_peak2_max;
                    ev_t_peak_ch1  <= nxt_ev_t_peak1;
                    ev_peak1_ch1   <= nxt_ev_first_pk;
                    ev_valley_ch1  <= nxt_ev_valley;
                    ev_peak2_ch1   <= nxt_ev_second_pk;
                    ev_flags       <= emit_flags_final;
                    ev_bl_ch1      <= nxt_ev_bl1_snap;
                    ev_bl_ch2      <= nxt_ev_bl2_snap;
                    pulses_emitted <= pulses_emitted + 32'd1;
                end

                if (half_cnt == LP_HALF_LAST) begin
                    half_cnt <= 16'd0;
                    hb_min1  <= 12'hFFF;
                    hb_max1  <= 12'h000;
                    hb_min2  <= 12'hFFF;
                    hb_max2  <= 12'h000;
                    hb_sat1  <= 3'd0;
                    hb_sat2  <= 3'd0;
                    sticky_health_flags <= nxt_sticky_hflags;
                end else begin
                    half_cnt <= half_cnt + 16'd1;
                    hb_min1  <= nxt_hb_min1;
                    hb_max1  <= nxt_hb_max1;
                    hb_min2  <= nxt_hb_min2;
                    hb_max2  <= nxt_hb_max2;
                    hb_sat1  <= nxt_hb_sat1;
                    hb_sat2  <= nxt_hb_sat2;
                end
            end else if (flush && (state != L1_STATE_IDLE)) begin
                if (r_ev_width >= LP_MIN_WIDTH) begin
                    ev_valid      <= 1'b1;
                    ev_ts_start   <= r_ev_ts_start;
                    ev_auc_ch1    <= r_ev_auc1;
                    ev_auc_ch2    <= r_ev_auc2;
                    ev_width      <= r_ev_width;
                    ev_peak_ch1   <= r_ev_peak1_max;
                    ev_peak_ch2   <= r_ev_peak2_max;
                    ev_t_peak_ch1 <= r_ev_t_peak1;
                    ev_peak1_ch1  <= r_ev_first_pk;
                    ev_valley_ch1 <= r_ev_valley;
                    ev_peak2_ch1  <= r_ev_second_pk;
                    ev_flags      <= ((r_ev_flags | HP_EVF_TRUNC_END) &
                                      (~HP_EVF_SUBPEAK_MASK)) |
                                     {6'd0, subpeak_cnt, 8'd0};
                    ev_bl_ch1      <= r_ev_bl1_snap;
                    ev_bl_ch2      <= r_ev_bl2_snap;
                    pulses_emitted <= pulses_emitted + 32'd1;
                end
                state        <= L1_STATE_IDLE;
                end_hold_cnt <= 16'd0;
            end
        end
    end

endmodule
