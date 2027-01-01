#include "protocol.h"

uint16_t hp_crc16_ccitt(const uint8_t *data, uint32_t len) {
    uint16_t crc = 0xFFFFu;
    uint32_t i;
    uint32_t b;
    for (i = 0u; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (b = 0u; b < 8u; ++b) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

uint32_t hp_fnv1a_update(uint32_t hash, const uint8_t *data, uint32_t len) {
    uint32_t i;
    for (i = 0u; i < len; ++i) {
        hash ^= (uint32_t)data[i];
        hash *= 16777619u;
    }
    return hash;
}

uint32_t hp_pack_frame(uint8_t *out_buf, uint32_t out_cap,
                       uint8_t msg_type, uint16_t seq_no,
                       const uint8_t *payload, uint16_t payload_len) {
    uint32_t total = 8u + (uint32_t)payload_len + 2u;
    uint16_t crc;
    uint32_t i;
    if (out_cap < total) {
        return 0u;
    }
    out_buf[0] = HP_FRAME_SYNC0;
    out_buf[1] = HP_FRAME_SYNC1;
    out_buf[2] = HP_PROTO_VERSION;
    out_buf[3] = msg_type;
    out_buf[4] = (uint8_t)(seq_no & 0xFFu);
    out_buf[5] = (uint8_t)((seq_no >> 8) & 0xFFu);
    out_buf[6] = (uint8_t)(payload_len & 0xFFu);
    out_buf[7] = (uint8_t)((payload_len >> 8) & 0xFFu);
    for (i = 0u; i < (uint32_t)payload_len; ++i) {
        out_buf[8u + i] = payload[i];
    }
    crc = hp_crc16_ccitt(&out_buf[2], 6u + (uint32_t)payload_len);
    out_buf[8u + payload_len] = (uint8_t)(crc & 0xFFu);
    out_buf[9u + payload_len] = (uint8_t)((crc >> 8) & 0xFFu);
    return total;
}

void hp_cmd_decoder_init(HpCmdDecoder *dec) {
    dec->state = 0u;
    dec->pos = 0u;
    dec->expected_len = 0u;
}

uint8_t hp_cmd_decoder_feed(HpCmdDecoder *dec, uint8_t byte) {
    if (dec->state == 0u) {
        if (byte == HP_FRAME_SYNC0) {
            dec->buf[0] = byte;
            dec->pos = 1u;
            dec->state = 1u;
        }
        return 0u;
    }
    if (dec->state == 1u) {
        if (byte == HP_FRAME_SYNC1) {
            dec->buf[1] = byte;
            dec->pos = 2u;
            dec->state = 2u;
        } else if (byte != HP_FRAME_SYNC0) {
            dec->state = 0u;
            dec->pos = 0u;
        }
        return 0u;
    }
    if (dec->pos >= (uint16_t)sizeof(dec->buf)) {
        hp_cmd_decoder_init(dec);
        return 0u;
    }
    dec->buf[dec->pos++] = byte;
    if (dec->pos == 8u) {
        uint16_t plen = (uint16_t)dec->buf[6] | (uint16_t)((uint16_t)dec->buf[7] << 8);
        uint32_t total = 8u + (uint32_t)plen + 2u;
        if (dec->buf[2] != HP_PROTO_VERSION || total > (uint32_t)sizeof(dec->buf)) {
            hp_cmd_decoder_init(dec);
            return 0u;
        }
        dec->expected_len = (uint16_t)total;
    } else if (dec->pos > 8u && dec->pos == dec->expected_len) {
        uint16_t plen = (uint16_t)dec->buf[6] | (uint16_t)((uint16_t)dec->buf[7] << 8);
        uint16_t got_crc = (uint16_t)dec->buf[8u + plen] |
                           (uint16_t)((uint16_t)dec->buf[9u + plen] << 8);
        uint16_t exp_crc = hp_crc16_ccitt(&dec->buf[2], 6u + (uint32_t)plen);
        uint8_t msg_type = dec->buf[3];
        hp_cmd_decoder_init(dec);
        if (got_crc == exp_crc) {
            return msg_type;
        }
    }
    return 0u;
}
