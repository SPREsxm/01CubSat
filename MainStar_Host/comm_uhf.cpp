//=============================================================================
//  comm_uhf.cpp — SA818S UHF 收发模块驱动实现
//=============================================================================
#include "comm_uhf.h"

static HardwareSerial *uhf_serial = nullptr;
static uint8_t uhf_state = UHF_STATE_RX;

// ── Low-Level ───────────────────────────────────────────────────────────

static void uhf_uart_begin() {
  if (!uhf_serial) {
    uhf_serial = new HardwareSerial(1);
  }
  uhf_serial->begin(UHF_BAUD, SERIAL_8N1, UHF_RX_PIN, UHF_TX_PIN);
}

static void uhf_purge() {
  while (uhf_serial->available()) {
    uhf_serial->read();
  }
}

// ── Public API ──────────────────────────────────────────────────────────

bool uhf_init() {
  // Configure PTT pin — active LOW
  // Default: RX mode (PTT = HIGH via INPUT_PULLUP, not driving)
  pinMode(UHF_PTT_PIN, INPUT_PULLUP);  // Release PTT → RX mode
  uhf_state = UHF_STATE_RX;

  // Start UART
  uhf_uart_begin();
  uhf_purge();

  DEBUG_PRINTLN(F("[UHF] SA818S initializing..."));

  // Handshake
  if (!uhf_handshake()) {
    DEBUG_PRINTLN(F("[UHF] WARNING: SA818S handshake failed, continuing..."));
    // Continue — module may respond after configuration
  }

  // Configure default parameters
  // 433.0000 MHz, 25kHz bandwidth, squelch=4, no CTCSS
  if (!uhf_set_group(UHF_DEFAULT_FREQ, UHF_DEFAULT_FREQ,
                     UHF_BANDWIDTH, UHF_SQUELCH, 0, 0)) {
    DEBUG_PRINTLN(F("[UHF] WARNING: Group set failed"));
  }

  // Disable all audio filters for flat SSTV response
  if (!uhf_set_filter(false, false, false)) {
    DEBUG_PRINTLN(F("[UHF] WARNING: Filter set failed"));
  }

  // Set volume to max for TX monitoring
  uhf_set_volume(UHF_VOLUME_MAX);

  DEBUG_PRINTLN(F("[UHF] Ready — 433.000 MHz, filters off, RX mode"));
  return true;
}

bool uhf_set_frequency(float tx_freq_mhz, float rx_freq_mhz) {
  return uhf_set_group(tx_freq_mhz, rx_freq_mhz, UHF_BANDWIDTH,
                       UHF_SQUELCH, 0, 0);
}

bool uhf_set_group(float tx_freq, float rx_freq, uint8_t bw,
                   uint8_t sql, uint8_t tx_ctcss, uint8_t rx_ctcss) {
  char cmd[64];
  // AT+DMOSETGROUP=GBW,TFV,RFV,Tx_CXCSS,SQ,Rx_CXCSS
  // GBW: 0=25kHz, 1=12.5kHz
  // Tx_CXCSS / Rx_CXCSS: 0=no CTCSS
  snprintf(cmd, sizeof(cmd),
           "AT+DMOSETGROUP=%u,%.4f,%.4f,%u,%u,%u",
           bw, tx_freq, rx_freq, tx_ctcss, sql, rx_ctcss);
  return uhf_at_command(cmd, 1000);
}

bool uhf_set_filter(bool pre_emph, bool high_pass, bool low_pass) {
  char cmd[16];
  // AT+SETFILTER=PRE,HIGH,LOW
  // 0=filter on, 1=filter off
  snprintf(cmd, sizeof(cmd), "AT+SETFILTER=%u,%u,%u",
           pre_emph ? 1 : 0,
           high_pass ? 1 : 0,
           low_pass ? 1 : 0);
  return uhf_at_command(cmd);
}

void uhf_tx_on() {
  // PTT active LOW → drive output LOW
  digitalWrite(UHF_PTT_PIN, LOW);
  pinMode(UHF_PTT_PIN, OUTPUT);
  uhf_state = UHF_STATE_TX;
  DEBUG_PRINTLN(F("[UHF] TX ON"));
}

void uhf_tx_off() {
  // Release PTT → INPUT_PULLUP (HIGH) → RX mode
  pinMode(UHF_PTT_PIN, INPUT_PULLUP);
  uhf_state = UHF_STATE_RX;
  DEBUG_PRINTLN(F("[UHF] TX OFF → RX"));
}

uint8_t uhf_get_state() {
  return uhf_state;
}

void uhf_sleep() {
  uhf_tx_off();
  uhf_state = UHF_STATE_SLEEP;
  // SA818S PD pin could be used here if wired
  DEBUG_PRINTLN(F("[UHF] Sleep mode"));
}

void uhf_wake() {
  uhf_state = UHF_STATE_RX;
  uhf_handshake();
}

bool uhf_at_command(const char *cmd, unsigned long timeout_ms) {
  uhf_purge();
  uhf_serial->print(cmd);
  uhf_serial->print("\r\n");
  delay(50);

  String resp;
  unsigned long start = millis();
  while (millis() - start < timeout_ms) {
    if (uhf_serial->available()) {
      char c = (char)uhf_serial->read();
      resp += c;
      if (resp.indexOf("+DM") >= 0 || resp.indexOf("OK") >= 0) {
        // Response received — check for success
        if (resp.indexOf("ERROR") >= 0 || resp.indexOf("ERR") >= 0) {
          DEBUG_PRINTF("[UHF] AT error: '%s' -> %s\n", cmd, resp.c_str());
          return false;
        }
        return true;
      }
    }
    delay(1);
  }

  DEBUG_PRINTF("[UHF] AT timeout: '%s' -> '%s'\n", cmd, resp.c_str());
  return (resp.length() > 0);  // Partial response is better than none
}

bool uhf_handshake() {
  // Send AT+DMOCONNECT and check for response
  return uhf_at_command("AT+DMOCONNECT", 1000);
}

bool uhf_set_volume(uint8_t vol) {
  if (vol < 1 || vol > 8) return false;
  char cmd[16];
  snprintf(cmd, sizeof(cmd), "AT+DMOSETVOLUME=%u", vol);
  return uhf_at_command(cmd);
}

bool uhf_read_version(char *version, size_t max_len) {
  uhf_purge();
  uhf_serial->println("AT+VERSION");
  delay(100);

  String resp;
  unsigned long start = millis();
  while (millis() - start < 500) {
    if (uhf_serial->available()) {
      resp += (char)uhf_serial->read();
    }
    delay(1);
  }

  if (resp.length() > 0 && version) {
    strncpy(version, resp.c_str(), max_len - 1);
    version[max_len - 1] = '\0';
    return true;
  }
  return false;
}

bool uhf_scan_frequency(float freq_mhz) {
  char cmd[16];
  snprintf(cmd, sizeof(cmd), "S+%.4f", freq_mhz);
  uhf_purge();
  uhf_serial->println(cmd);
  delay(200);

  String resp;
  while (uhf_serial->available()) {
    resp += (char)uhf_serial->read();
  }
  // S=0 → signal present, S=1 → no signal
  return (resp.indexOf("S=0") >= 0);
}

void uhf_print_settings() {
  uhf_serial->println("AT+DMOREADGROUP");
  delay(200);
  while (uhf_serial->available()) {
    DEBUG_PRINT((char)uhf_serial->read());
  }
}
