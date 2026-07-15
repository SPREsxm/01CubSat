//=============================================================================
//  protocol.h — LoRa Binary Packet Protocol
//  主星 ↔ 地面站 二进制通信协议编解码 + CRC
//=============================================================================
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <Arduino.h>
#include <stdint.h>

// ── Frame Constants ───────────────────────────────────────────────────
#define PROTO_SYNC          0xA5
#define PROTO_HEADER_LEN    4       // SYNC + LEN + TYPE + SEQ
#define PROTO_CRC_LEN       2       // CRC16
#define PROTO_MAX_PAYLOAD   240     // Max payload (fits LoRa buffer)
#define PROTO_MAX_FRAME     (PROTO_HEADER_LEN + PROTO_MAX_PAYLOAD + PROTO_CRC_LEN)

// ── Message Types: Downlink (Satellite → Ground) ──────────────────────
#define MSG_TELEM_FAST      0x10    // 24B full telemetry @ 10s
#define MSG_TELEM_SLOW      0x11    // 12B condensed @ 60s
#define MSG_STATUS_CHANGE   0x20    // 4B status change event
#define MSG_ACK             0x30    // 2B command acknowledge
#define MSG_IMG_META        0x40    // 8B image TX metadata (after SSTV)

// ── Message Types: Uplink (Ground → Satellite) ────────────────────────
#define CMD_DEPLOY          0x01    // 2B mm — deploy slide rail
#define CMD_RETRACT         0x02    // 2B mm — retract slide rail
#define CMD_CAPTURE         0x03    // 1B flags — trigger camera capture
#define CMD_POWER_MODE      0x04    // 1B mode — set power mode
#define CMD_SET_INTERVAL    0x05    // 2B sec — set telemetry interval
#define CMD_PING            0x06    // 0B — round-trip measurement
#define CMD_RESET           0x7F    // 0B — soft reset main host

// ── Power Modes ───────────────────────────────────────────────────────
#define POWER_NORMAL        0
#define POWER_LOW           1
#define POWER_CRITICAL      2
#define POWER_WAKE          3

// ── Capture Flags (CMD_CAPTURE) ───────────────────────────────────────
#define CAP_FLAG_LEFT       0x01    // Capture left sub-star
#define CAP_FLAG_RIGHT      0x02    // Capture right sub-star
#define CAP_FLAG_STEREO     0x04    // Synchronized stereo capture
#define CAP_FLAG_SSTV_TX    0x08    // Auto SSTV TX after capture
#define CAP_FLAG_HIGHRES    0x10    // QVGA instead of QQVGA

// ── Status Flags (TELEM_FAST flags byte) ──────────────────────────────
#define STAT_LOW_BATT       0x01    // Low battery warning
#define STAT_CAM_ACTIVE     0x02    // Camera subsystem active
#define STAT_SERVO_MOVING   0x04    // Servo currently moving
#define STAT_SSTV_TX        0x08    // SSTV transmission in progress
#define STAT_WIFI_UP        0x10    // WiFi AP active
#define STAT_EMERGENCY      0x20    // Emergency power state

// ── TELEM_FAST Payload Structure (24 bytes) ───────────────────────────
#pragma pack(push, 1)
struct TelemetryFast {
  uint8_t  flags;           // Status flags
  uint16_t busV_mV;         // Bus voltage, mV
  int16_t  current_mA;      // Current, mA
  int16_t  power_mW;        // Power, mW
  int16_t  accelX_g1000;    // Accel X, g × 1000
  int16_t  accelY_g1000;    // Accel Y, g × 1000
  int16_t  accelZ_g1000;    // Accel Z, g × 1000
  int16_t  gyroZ_dps10;     // Gyro Z, dps × 10
  uint16_t pressure_hPa10;  // Pressure, hPa × 10
  int16_t  temp_C10;        // Temperature, °C × 10
  uint16_t heading_deg10;   // Magnetic heading, ° × 10
  uint8_t  subL_rssi;       // Left sub-star RSSI (absolute value)
  uint8_t  subR_rssi;       // Right sub-star RSSI (absolute value)
  uint16_t servo_pos_mm;    // Current servo position, mm
};
#pragma pack(pop)

#define TELEM_FAST_SIZE     sizeof(TelemetryFast)   // = 24

// ── TELEM_SLOW Payload (12 bytes) ─────────────────────────────────────
#pragma pack(push, 1)
struct TelemetrySlow {
  uint8_t  flags;
  uint16_t busV_mV;
  int16_t  current_mA;
  int16_t  power_mW;
  int16_t  pressure_hPa10;
  int16_t  temp_C10;
  uint8_t  sub_status;      // bit[0]=L online, bit[1]=R online
  uint8_t  reserved;
};
#pragma pack(pop)

// ── STATUS_CHANGE Payload (4 bytes) ───────────────────────────────────
#pragma pack(push, 1)
struct StatusChange {
  uint8_t  old_state;       // Previous power state
  uint8_t  new_state;       // New power state
  uint16_t reason;          // Reason code
};
#pragma pack(pop)

// ── ACK Payload (2 bytes) ─────────────────────────────────────────────
#pragma pack(push, 1)
struct AckPayload {
  uint8_t  ack_type;        // Type of command being ACK'd
  uint8_t  result;          // 0=OK, 1=ERR_INVALID, 2=ERR_BUSY, 3=ERR_FAIL
};
#pragma pack(pop)

// ── IMG_META Payload (8 bytes) ────────────────────────────────────────
#pragma pack(push, 1)
struct ImgMeta {
  uint16_t seq;             // Image sequence number
  uint8_t  sub_id;          // 1=left, 2=right
  uint8_t  mode;            // SSTV mode (0=Robot36)
  uint16_t jpeg_size;       // Original JPEG size, bytes
  uint16_t audio_samples;   // PCM samples sent
};
#pragma pack(pop)

// ── API ───────────────────────────────────────────────────────────────

// CRC16-CCITT (poly 0x1021)
uint16_t crc16_ccitt(const uint8_t *data, size_t len);

// Build a complete binary frame (SYNC+LEN+TYPE+SEQ+payload+CRC16)
// Returns total frame length, 0 on error
size_t proto_build_frame(uint8_t *frame, size_t max_len,
                         uint8_t msg_type, uint8_t seq,
                         const uint8_t *payload, size_t payload_len);

// Parse a received frame. Returns payload length, 0 if invalid/incomplete.
// *msg_type and *seq are filled on success.
// *payload must point to a buffer of at least PROTO_MAX_PAYLOAD bytes.
size_t proto_parse_frame(const uint8_t *frame, size_t frame_len,
                         uint8_t *msg_type, uint8_t *seq,
                         uint8_t *payload, size_t max_payload);

// Helper: pack TelemetryFast struct into byte array
void telemetry_pack(const TelemetryFast &t, uint8_t *buf);

// Helper: unpack byte array into TelemetryFast struct
void telemetry_unpack(const uint8_t *buf, TelemetryFast &t);

#endif  // PROTOCOL_H
