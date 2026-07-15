//=============================================================================
//  protocol.cpp — LoRa Binary Packet Protocol Implementation
//=============================================================================
#include "protocol.h"

// CRC16-CCITT lookup table (poly 0x1021, initial 0xFFFF)
static const uint16_t _crc16_table[256] = {
  0x0000,0x1021,0x2042,0x3063,0x4084,0x50A5,0x60C6,0x70E7,
  0x8108,0x9129,0xA14A,0xB16B,0xC18C,0xD1AD,0xE1CE,0xF1EF,
  0x1231,0x0210,0x3273,0x2252,0x52B5,0x4294,0x72F7,0x62D6,
  0x9339,0x8318,0xB37B,0xA35A,0xD3BD,0xC39C,0xF3FF,0xE3DE,
  0x2462,0x3443,0x0420,0x1401,0x64E6,0x74C7,0x44A4,0x5485,
  0xA56A,0xB54B,0x8528,0x9509,0xE5EE,0xF5CF,0xC5AC,0xD58D,
  0x3653,0x2672,0x1611,0x0630,0x76D7,0x66F6,0x5695,0x46B4,
  0xB75B,0xA77A,0x9719,0x8738,0xF7DF,0xE7FE,0xD79D,0xC7BC,
  0x48C4,0x58E5,0x6886,0x78A7,0x0840,0x1861,0x2802,0x3823,
  0xC9CC,0xD9ED,0xE98E,0xF9AF,0x8948,0x9969,0xA90A,0xB92B,
  0x5AF5,0x4AD4,0x7AB7,0x6A96,0x1A71,0x0A50,0x3A33,0x2A12,
  0xDBFD,0xCBDC,0xFBBF,0xEB9E,0x9B79,0x8B58,0xBB3B,0xAB1A,
  0x6CA6,0x7C87,0x4CE4,0x5CC5,0x2C22,0x3C03,0x0C60,0x1C41,
  0xEDAE,0xFD8F,0xCDEC,0xDDCD,0xAD2A,0xBD0B,0x8D68,0x9D49,
  0x7E97,0x6EB6,0x5ED5,0x4EF4,0x3E13,0x2E32,0x1E51,0x0E70,
  0xFF9F,0xEFBE,0xDFDD,0xCFFC,0xBF1B,0xAF3A,0x9F59,0x8F78,
  0x9188,0x81A9,0xB1CA,0xA1EB,0xD10C,0xC12D,0xF14E,0xE16F,
  0x1080,0x00A1,0x30C2,0x20E3,0x5004,0x4025,0x7046,0x6067,
  0x83B9,0x9398,0xA3FB,0xB3DA,0xC33D,0xD31C,0xE37F,0xF35E,
  0x02B1,0x1290,0x22F3,0x32D2,0x4235,0x5214,0x6277,0x7256,
  0xB5EA,0xA5CB,0x95A8,0x8589,0xF56E,0xE54F,0xD52C,0xC50D,
  0x34E2,0x24C3,0x14A0,0x0481,0x7466,0x6447,0x5424,0x4405,
  0xA7DB,0xB7FA,0x8799,0x97B8,0xE75F,0xF77E,0xC71D,0xD73C,
  0x26D3,0x36F2,0x0691,0x16B0,0x6657,0x7676,0x4615,0x5634,
  0xD94C,0xC96D,0xF90E,0xE92F,0x99C8,0x89E9,0xB98A,0xA9AB,
  0x5844,0x4865,0x7806,0x6827,0x18C0,0x08E1,0x3882,0x28A3,
  0xCB7D,0xDB5C,0xEB3F,0xFB1E,0x8BF9,0x9BD8,0xABBB,0xBB9A,
  0x4A75,0x5A54,0x6A37,0x7A16,0x0AF1,0x1AD0,0x2AB3,0x3A92,
  0xFD2E,0xED0F,0xDD6C,0xCD4D,0xBDAA,0xAD8B,0x9DE8,0x8DC9,
  0x7C26,0x6C07,0x5C64,0x4C45,0x3CA2,0x2C83,0x1CE0,0x0CC1,
  0xEF1F,0xFF3E,0xCF5D,0xDF7C,0xAF9B,0xBFBA,0x8FD9,0x9FF8,
  0x6E17,0x7E36,0x4E55,0x5E74,0x2E93,0x3EB2,0x0ED1,0x1EF0
};

uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    uint8_t idx = ((crc >> 8) ^ data[i]) & 0xFF;
    crc = (crc << 8) ^ _crc16_table[idx];
  }
  return crc;
}

size_t proto_build_frame(uint8_t *frame, size_t max_len,
                         uint8_t msg_type, uint8_t seq,
                         const uint8_t *payload, size_t payload_len) {
  if (payload_len > PROTO_MAX_PAYLOAD) return 0;

  size_t total = PROTO_HEADER_LEN + payload_len + PROTO_CRC_LEN;
  if (total > max_len) return 0;

  frame[0] = PROTO_SYNC;
  frame[1] = (uint8_t)payload_len;
  frame[2] = msg_type;
  frame[3] = seq;

  if (payload && payload_len > 0) {
    memcpy(&frame[4], payload, payload_len);
  }

  // CRC over LEN+TYPE+SEQ+payload (bytes 1..4+payload_len-1)
  uint16_t crc = crc16_ccitt(&frame[1], payload_len + 3);
  frame[PROTO_HEADER_LEN + payload_len]     = (crc >> 8) & 0xFF;
  frame[PROTO_HEADER_LEN + payload_len + 1] = crc & 0xFF;

  return total;
}

size_t proto_parse_frame(const uint8_t *frame, size_t frame_len,
                         uint8_t *msg_type, uint8_t *seq,
                         uint8_t *payload, size_t max_payload) {
  // Minimum frame: SYNC+LEN+TYPE+SEQ+CRC16 = 6 bytes
  if (!frame || frame_len < 6) return 0;
  if (frame[0] != PROTO_SYNC) return 0;

  size_t payload_len = frame[1];
  size_t expected = PROTO_HEADER_LEN + payload_len + PROTO_CRC_LEN;

  if (frame_len < expected) return 0;   // Incomplete
  if (payload_len > max_payload) return 0;

  // Verify CRC
  uint16_t received_crc = (frame[PROTO_HEADER_LEN + payload_len] << 8)
                        | frame[PROTO_HEADER_LEN + payload_len + 1];
  uint16_t computed_crc = crc16_ccitt(&frame[1], payload_len + 3);
  if (received_crc != computed_crc) return 0;  // CRC mismatch

  *msg_type = frame[2];
  *seq = frame[3];

  if (payload && payload_len > 0) {
    memcpy(payload, &frame[4], payload_len);
  }

  return payload_len;
}

void telemetry_pack(const TelemetryFast &t, uint8_t *buf) {
  buf[0]  = t.flags;
  buf[1]  = (t.busV_mV >> 8) & 0xFF;
  buf[2]  = t.busV_mV & 0xFF;
  buf[3]  = (t.current_mA >> 8) & 0xFF;
  buf[4]  = t.current_mA & 0xFF;
  buf[5]  = (t.power_mW >> 8) & 0xFF;
  buf[6]  = t.power_mW & 0xFF;
  buf[7]  = (t.accelX_g1000 >> 8) & 0xFF;
  buf[8]  = t.accelX_g1000 & 0xFF;
  buf[9]  = (t.accelY_g1000 >> 8) & 0xFF;
  buf[10] = t.accelY_g1000 & 0xFF;
  buf[11] = (t.accelZ_g1000 >> 8) & 0xFF;
  buf[12] = t.accelZ_g1000 & 0xFF;
  buf[13] = (t.gyroZ_dps10 >> 8) & 0xFF;
  buf[14] = t.gyroZ_dps10 & 0xFF;
  buf[15] = (t.pressure_hPa10 >> 8) & 0xFF;
  buf[16] = t.pressure_hPa10 & 0xFF;
  buf[17] = (t.temp_C10 >> 8) & 0xFF;
  buf[18] = t.temp_C10 & 0xFF;
  buf[19] = (t.heading_deg10 >> 8) & 0xFF;
  buf[20] = t.heading_deg10 & 0xFF;
  buf[21] = t.subL_rssi;
  buf[22] = t.subR_rssi;
  buf[23] = (t.servo_pos_mm >> 8) & 0xFF;
  buf[24] = t.servo_pos_mm & 0xFF;
}

void telemetry_unpack(const uint8_t *buf, TelemetryFast &t) {
  t.flags          = buf[0];
  t.busV_mV        = ((uint16_t)buf[1] << 8) | buf[2];
  t.current_mA     = ((int16_t)((uint16_t)buf[3] << 8) | buf[4]);
  t.power_mW       = ((int16_t)((uint16_t)buf[5] << 8) | buf[6]);
  t.accelX_g1000   = ((int16_t)((uint16_t)buf[7] << 8) | buf[8]);
  t.accelY_g1000   = ((int16_t)((uint16_t)buf[9] << 8) | buf[10]);
  t.accelZ_g1000   = ((int16_t)((uint16_t)buf[11] << 8) | buf[12]);
  t.gyroZ_dps10    = ((int16_t)((uint16_t)buf[13] << 8) | buf[14]);
  t.pressure_hPa10 = ((uint16_t)buf[15] << 8) | buf[16];
  t.temp_C10       = ((int16_t)((uint16_t)buf[17] << 8) | buf[18]);
  t.heading_deg10  = ((uint16_t)buf[19] << 8) | buf[20];
  t.subL_rssi      = buf[21];
  t.subR_rssi      = buf[22];
  t.servo_pos_mm   = ((uint16_t)buf[23] << 8) | buf[24];
}
