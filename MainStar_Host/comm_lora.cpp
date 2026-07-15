//=============================================================================
//  comm_lora.cpp — DX-LR03-433T30D LoRa 模块驱动实现
//=============================================================================
#include "comm_lora.h"

// UART2 for LoRa
static HardwareSerial *lora_serial = nullptr;

// ── Low-Level Helpers ──────────────────────────────────────────────────

static void lora_set_m0m1(uint8_t m0, uint8_t m1) {
  digitalWrite(LORA_M0_PIN, m0);
  digitalWrite(LORA_M1_PIN, m1);
  delay(20);  // Mode switch settling time
}

static void lora_uart_begin(unsigned long baud) {
  if (!lora_serial) {
    lora_serial = new HardwareSerial(2);
  }
  lora_serial->begin(baud, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);
}

static void lora_purge_rx() {
  while (lora_serial->available()) {
    lora_serial->read();
  }
}

// ── Public API ─────────────────────────────────────────────────────────

bool lora_init() {
  // Configure control pins
  pinMode(LORA_M0_PIN, OUTPUT);
  pinMode(LORA_M1_PIN, OUTPUT);
  pinMode(LORA_AUX_PIN, INPUT_PULLUP);

  // Default: transparent mode
  lora_set_m0m1(LOW, LOW);

  // Start UART
  lora_uart_begin(LORA_BAUD);

  DEBUG_PRINTLN(F("[LORA] DX-LR03 initializing..."));

  // Enter AT mode to configure
  if (!lora_enter_at_mode()) {
    DEBUG_PRINTLN(F("[LORA] WARNING: Cannot enter AT mode, using existing config"));
    return true;  // Continue anyway — module may already be configured
  }

  // Configure LoRa parameters
  // 433MHz, Level 0 (244bps, longest range), SF12, 125kHz, 4/6 CR, max power
  bool ok = lora_configure(433, 0, LORA_BW_125K, LORA_SF12,
                           LORA_CR_4_6, LORA_POWER_MAX, true, false);

  if (ok) {
    DEBUG_PRINTLN(F("[LORA] Configured: 433MHz, SF12, 125kHz, 244bps"));
    lora_print_settings();
  } else {
    DEBUG_PRINTLN(F("[LORA] WARNING: Configuration failed, continuing anyway"));
  }

  lora_exit_at_mode();

  // Switch to transparent mode
  lora_set_mode(LORA_MODE_TRANSPARENT);

  DEBUG_PRINTLN(F("[LORA] Ready — transparent mode"));
  return true;
}

bool lora_set_mode(uint8_t mode) {
  switch (mode) {
    case LORA_MODE_TRANSPARENT:
      lora_set_m0m1(LOW, LOW);
      break;
    case LORA_MODE_FIXED:
      lora_set_m0m1(HIGH, LOW);
      break;
    case LORA_MODE_CONFIG:
      lora_set_m0m1(LOW, HIGH);
      break;
    default:
      return false;
  }

  // Wait for mode switch to take effect
  unsigned long start = millis();
  while (!lora_is_idle() && (millis() - start < 500)) {
    delay(5);
  }
  return true;
}

size_t lora_send(const uint8_t *data, size_t len) {
  if (!data || len == 0) return 0;

  // Wait for module to be idle (not transmitting/busy)
  unsigned long start = millis();
  while (!lora_is_idle() && (millis() - start < 3000)) {
    delay(5);
  }
  if (!lora_is_idle()) {
    DEBUG_PRINTLN(F("[LORA] TX timeout — module busy"));
    return 0;
  }

  size_t written = lora_serial->write(data, len);
  lora_serial->flush();

  // Wait for TX to complete (AUX goes HIGH after TX done)
  start = millis();
  while (!lora_is_idle() && (millis() - start < 5000)) {
    delay(5);
  }

  return written;
}

int lora_available() {
  return lora_serial->available();
}

size_t lora_read(uint8_t *buf, size_t max_len) {
  size_t count = 0;
  while (count < max_len && lora_serial->available()) {
    buf[count++] = lora_serial->read();
  }
  return count;
}

int lora_read_byte(unsigned long timeout_ms) {
  unsigned long start = millis();
  while (!lora_serial->available()) {
    if (millis() - start > timeout_ms) return -1;
    delay(1);
  }
  return lora_serial->read();
}

bool lora_is_idle() {
  return digitalRead(LORA_AUX_PIN) == HIGH;
}

void lora_flush() {
  lora_purge_rx();
}

// ── AT Commands ────────────────────────────────────────────────────────

bool lora_enter_at_mode(unsigned long timeout_ms) {
  // Switch to config mode
  lora_set_mode(LORA_MODE_CONFIG);

  // Re-init UART at 9600 (AT mode default)
  lora_uart_begin(9600);
  lora_purge_rx();

  // Send +++ to enter AT mode
  // Module expects "+++" without CR/LF, then responds with "OK"
  lora_serial->print("+++");
  delay(100);

  // Read response
  String resp = lora_serial->readString();
  if (resp.indexOf("OK") >= 0 || resp.indexOf("AT") >= 0) {
    return true;
  }

  // Try again with delay
  delay(500);
  lora_serial->print("+++");
  delay(200);

  resp = lora_serial->readString();
  return (resp.indexOf("OK") >= 0 || resp.indexOf("AT") >= 0);
}

void lora_exit_at_mode() {
  // AT+EXIT or just switch mode
  lora_serial->println("AT+EXIT");
  delay(50);
  lora_purge_rx();

  // Switch back to transparent mode
  lora_set_mode(LORA_MODE_TRANSPARENT);
  // Re-init UART at configured baud
  lora_uart_begin(LORA_BAUD);
}

bool lora_at_command(const char *cmd, unsigned long timeout_ms) {
  lora_purge_rx();
  lora_serial->println(cmd);
  delay(50);

  String resp;
  unsigned long start = millis();
  while (millis() - start < timeout_ms) {
    if (lora_serial->available()) {
      resp += (char)lora_serial->read();
      if (resp.indexOf("OK") >= 0) return true;
      if (resp.indexOf("ERROR") >= 0 || resp.indexOf("ERR") >= 0) return false;
    }
    delay(1);
  }

  DEBUG_PRINTF("[LORA] AT cmd '%s' response: %s\n", cmd, resp.c_str());
  return resp.indexOf("OK") >= 0;
}

bool lora_configure(uint16_t freq_mhz, uint8_t level, uint8_t bw,
                    uint8_t sf, uint8_t cr, uint8_t power,
                    bool crc_on, bool iq_invert) {
  char cmd[64];

  // Set frequency channel
  snprintf(cmd, sizeof(cmd), "AT+CHANNEL=%u", freq_mhz);
  if (!lora_at_command(cmd)) return false;

  // Set data rate level
  snprintf(cmd, sizeof(cmd), "AT+LEVEL=%u", level);
  if (!lora_at_command(cmd)) return false;

  // Set bandwidth
  snprintf(cmd, sizeof(cmd), "AT+BW=%u", bw);
  if (!lora_at_command(cmd)) return false;

  // Set spreading factor
  snprintf(cmd, sizeof(cmd), "AT+SF=%u", sf);
  if (!lora_at_command(cmd)) return false;

  // Set coding rate
  snprintf(cmd, sizeof(cmd), "AT+CR=%u", cr);
  if (!lora_at_command(cmd)) return false;

  // Set TX power
  snprintf(cmd, sizeof(cmd), "AT+POWER=%u", power);
  if (!lora_at_command(cmd)) return false;

  // Set CRC
  snprintf(cmd, sizeof(cmd), "AT+CRC=%u", crc_on ? 1 : 0);
  if (!lora_at_command(cmd)) return false;

  // Set IQ inversion
  snprintf(cmd, sizeof(cmd), "AT+IQ=%u", iq_invert ? 1 : 0);
  if (!lora_at_command(cmd)) return false;

  // Set MAC address to broadcast (ff:ff)
  if (!lora_at_command("AT+MAC=ff,ff")) return false;

  // Set preamble to 8
  if (!lora_at_command("AT+PREAMBLE=8")) return false;

  // Set sleep mode to 2 (normal, no sleep)
  if (!lora_at_command("AT+SLEEP=2")) return false;

  return true;
}

bool lora_reset() {
  lora_at_command("AT+RESET", 2000);
  delay(500);
  lora_flush();
  return true;
}

void lora_print_settings() {
  lora_serial->println("AT+HELP");
  delay(200);
  while (lora_serial->available()) {
    DEBUG_PRINT((char)lora_serial->read());
  }
}

// ── Protocol-aware helpers ─────────────────────────────────────────────

bool lora_send_frame(const uint8_t *frame, size_t len) {
  if (!frame || len == 0) return false;

  DEBUG_PRINTF("[LORA] TX %u bytes\n", len);
  size_t sent = lora_send(frame, len);
  return (sent == len);
}

size_t lora_read_frame(uint8_t *buf, size_t max_len, unsigned long timeout_ms) {
  // Reads bytes until a gap of >100ms (end of frame) or buffer full
  // Start-of-frame sync: look for 0xA5
  size_t pos = 0;
  unsigned long last_byte_time = millis();
  bool synced = false;

  while (pos < max_len) {
    int b = lora_read_byte(100);

    if (b >= 0) {
      last_byte_time = millis();

      if (!synced) {
        // Wait for sync byte
        if (b == 0xA5) {
          synced = true;
          buf[pos++] = (uint8_t)b;
        }
      } else {
        buf[pos++] = (uint8_t)b;
        // If we have at least a complete header, check if frame is done
        if (pos >= 6) {
          size_t payload_len = buf[1];
          size_t expected = 4 + payload_len + 2;  // header + payload + crc16
          if (pos >= expected) {
            return pos;  // Complete frame
          }
        }
      }
    } else {
      // No byte within timeout
      if (synced && (millis() - last_byte_time > 200)) {
        // Gap after partial frame — discard
        synced = false;
        pos = 0;
      }
      if (millis() - last_byte_time > timeout_ms) {
        break;
      }
    }
  }

  return pos;  // Return whatever we have (may be incomplete)
}
