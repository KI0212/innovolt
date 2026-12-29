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
