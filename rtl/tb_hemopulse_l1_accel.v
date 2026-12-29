// Testbench for hemopulse_l1_accel
// Reads stream.hex (32-bit lines: {4'h0, ch1[11:0], 4'h0, ch2[11:0]}),
// drives 1 sample pair/clock at 100 MHz, asserts flush after the last sample,
// and emits CSV rows matching PulseEvent plus HEALTH / EMITTED summary.

`timescale 1ns / 1ps

module tb_hemopulse_l1_accel #(
    parameter integer NUM_SAMPLES = 5120
) ();

    reg         clk;
    reg         rst_n;
    reg         s_valid;
    reg  [11:0] s_ch1;
    reg  [11:0] s_ch2;
    reg         flush;

    wire        ev_valid;
    wire [31:0] ev_ts_start;
    wire [31:0] ev_auc_ch1;
    wire [31:0] ev_auc_ch2;
    wire [15:0] ev_width;
    wire [15:0] ev_peak_ch1;
    wire [15:0] ev_peak_ch2;
    wire [15:0] ev_t_peak_ch1;
    wire [15:0] ev_peak1_ch1;
    wire [15:0] ev_valley_ch1;
    wire [15:0] ev_peak2_ch1;
    wire [15:0] ev_flags;
    wire [15:0] ev_bl_ch1;
    wire [15:0] ev_bl_ch2;
    wire [15:0] sticky_health_flags;
    wire [31:0] pulses_emitted;

    reg [31:0] mem [0:NUM_SAMPLES-1];
    integer    idx;

    hemopulse_l1_accel #(
        .MAF_TAPS(4),
        .MIN_PULSE_SAMPLES(6),
        .MAX_PULSE_SAMPLES(512),
        .END_DEBOUNCE(4),
        .THR_HI_MIN(12),
        .SAT_LEVEL(4080),
        .NOMINAL_BL(256),
        .HALF_BUF_SAMPLES(512)
    ) dut (
        .clk(clk),
        .rst_n(rst_n),
        .s_valid(s_valid),
        .s_ch1(s_ch1),
        .s_ch2(s_ch2),
        .flush(flush),
        .ev_valid(ev_valid),
        .ev_ts_start(ev_ts_start),
        .ev_auc_ch1(ev_auc_ch1),
        .ev_auc_ch2(ev_auc_ch2),
        .ev_width(ev_width),
        .ev_peak_ch1(ev_peak_ch1),
        .ev_peak_ch2(ev_peak_ch2),
        .ev_t_peak_ch1(ev_t_peak_ch1),
        .ev_peak1_ch1(ev_peak1_ch1),
        .ev_valley_ch1(ev_valley_ch1),
        .ev_peak2_ch1(ev_peak2_ch1),
        .ev_flags(ev_flags),
        .ev_bl_ch1(ev_bl_ch1),
        .ev_bl_ch2(ev_bl_ch2),
        .sticky_health_flags(sticky_health_flags),
        .pulses_emitted(pulses_emitted)
    );

    // 100 MHz clock (10 ns period)
    initial begin
        clk = 1'b0;
        forever #5 clk = ~clk;
    end

    // Monitor emitted PulseEvents
    always @(posedge clk) begin
        if (rst_n && ev_valid) begin
            $display("%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d",
                     ev_ts_start, ev_auc_ch1, ev_auc_ch2, ev_width,
                     ev_peak_ch1, ev_peak_ch2, ev_t_peak_ch1,
                     ev_peak1_ch1, ev_valley_ch1, ev_peak2_ch1,
                     ev_flags, ev_bl_ch1, ev_bl_ch2);
        end
    end

    // Stimulus driver
    initial begin
        $readmemh("stream.hex", mem);
        $display(
            "ts_start,auc_ch1,auc_ch2,width,peak_ch1,peak_ch2,t_peak_ch1,",
            "peak1_ch1,valley_ch1,peak2_ch1,flags,bl1,bl2"
        );

        rst_n   = 1'b0;
        s_valid = 1'b0;
        s_ch1   = 12'd0;
        s_ch2   = 12'd0;
        flush   = 1'b0;

        repeat (4) @(negedge clk);
        rst_n = 1'b1;

        for (idx = 0; idx < NUM_SAMPLES; idx = idx + 1) begin
            @(negedge clk);
            s_valid = 1'b1;
            s_ch1   = mem[idx][27:16];
            s_ch2   = mem[idx][11:0];
        end

        @(negedge clk);
        s_valid = 1'b0;
        s_ch1   = 12'd0;
        s_ch2   = 12'd0;
        flush   = 1'b1;

        @(negedge clk);
        flush = 1'b0;

        repeat (4) @(posedge clk);
        $display("HEALTH=0x%04h EMITTED=%0d", sticky_health_flags, pulses_emitted);
        $finish;
    end

endmodule
