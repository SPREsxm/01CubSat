# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

1U CubeSat tethered satellite system — one main satellite (MainStar) + two companion satellites (SubStars) on a servo-driven slide rail. The system collects sensor telemetry at 10 Hz, captures OV3660 camera images, encodes them as SSTV Robot36 audio, and transmits over UHF FM radio. A LoRa link handles bi-directional command/telemetry, and WiFi provides inter-satellite communication.

**Authoritative documentation** (read these first when encountering a new subsystem):
- [SATELLITE_SYSTEM_DESIGN.md](SATELLITE_SYSTEM_DESIGN.md) — system architecture, main loop logic, power FSM, pin assignments, implemented vs. TODO checklist
- [WIRING.md](WIRING.md) — complete wiring tables, power budget (~530 mA typical, ~3.5A peak), RC filter design
- [shared/protocol_spec.md](shared/protocol_spec.md) — **authoritative** protocol spec v1.0: all frame formats, message types, field offsets, WiFi JSON protocol, UART sensor protocol, SA818S AT commands

## Build System

**All firmware is Arduino IDE-based.** There is no platformio.ini, Makefile, CMakeLists.txt, or package.json for the first-party code. Each directory under the repo root is a separate Arduino sketch that must be opened and compiled individually in Arduino IDE.

### Target Boards

| Sketch | Board | Arduino IDE Target |
|--------|-------|--------------------|
| `MainStar_Host/` | ESP32-S3-DevKitC | ESP32S3 Dev Module |
| `SubStar_Cam/` | XIAO ESP32S3 Sense | XIAO_ESP32S3 |
| `CubeSat_Sensors/` | AI-Thinker ESP32-CAM | AI Thinker ESP32-CAM |
| `ESP32CAM_SSTV_SA818_Test/` | AI-Thinker ESP32-CAM | AI Thinker ESP32-CAM |
| `XIAO_SSTV_SA818_Test/` | XIAO ESP32S3 Sense | XIAO_ESP32S3 |
| `Companion_SSTV_WiFi_Test/` | XIAO ESP32S3 Sense | XIAO_ESP32S3 |
| `MainStar_SSTV_WiFi_Test/` | ESP32-S3-DevKitC | ESP32S3 Dev Module |

### Arduino Library Dependencies

- **ArduinoJson** — MainStar_Host, SubStar_Cam (WiFi JSON commands)
- **Adafruit BMP280 Library** + **Adafruit Unified Sensor** — CubeSat_Sensors
- **Adafruit INA219** — CubeSat_Sensors
- **esp_camera** — SubStar_Cam, CameraWebServer, ESP32CAM_* test sketches
- **WiFi** (ESP32 built-in) — MainStar_Host, SubStar_Cam
- **SD_MMC** (ESP32 built-in) — SubStar_Cam
- **driver/ledc.h** (ESP-IDF) — MainStar_Host audio output

MPU6050 and QMC5883L are accessed via direct I2C register reads — no external libraries.

### Ground Station (Python)

```bash
cd GroundStation
pip install -r requirements.txt   # pyserial, numpy, Pillow
python protocol.py                # Run CRC16 + round-trip self-test
python groundstation.py           # Launch Tkinter HMI
```

Pre-built Windows executable: `GroundStation/dist/CubeSat_GroundStation.exe` (PyInstaller).

## Architecture

### Hardware Topology (4 MCUs)

```
ESP32-CAM (Sensor Board) ──UART0 115200──→ ESP32-S3 (MainStar)
                                              │
                            ┌─────────────────┼─────────────────┐
                            │ WiFi AP         │                 │
                     XIAO S3 (SubStar L)      XIAO S3 (SubStar R)
```

### Four Communication Paths

1. **LoRa 433 MHz SF12 244 bps** — MainStar ↔ Ground Station. Binary framed protocol with CRC16-CCITT (poly 0x1021). SYNC 0xA5. 24-byte TelemetryFast at 10s intervals. 7 command types.
2. **WiFi 2.4 GHz WPA2** — MainStar (AP, SSID "CubeSat-Main") ↔ SubStars (STA). Dual TCP: port 8000 (JSON commands/heartbeats, newline-delimited), port 8001 (binary PCM audio with 0xAA55 sync + CRC32).
3. **UART 115200** — ESP32-CAM sensor board → MainStar. Framed CSV: `[STX 0xAA][LEN][TYPE 0x01][SEQ 2B LE][CSV data][CRC8][ETX 0x55]`. 15 CSV fields at 10 Hz.
4. **UHF 433 MHz FM (SA818S)** — MainStar → Ground Station. SSTV Robot36 audio modulated as analog FM. 25 kHz bandwidth, 1W TX, ~36s per image.

### Three-Satellite Architecture

**MainStar_Host** (ESP32-S3, ~15 files): Central controller. LoRa protocol codec, LoRa/UHF/WiFi module drivers, LEDC PWM audio output (200 kHz carrier, 40 kHz ISR from 1.5 MB PSRAM ring buffer), servo slide-rail control (50 Hz PWM, mm↔angle conversion, ramp motion), 4-level power management FSM (header-only with static variables). Main loop at ~500 Hz: reads sensor UART → parses CSV → processes LoRa commands → manages WiFi clients → monitors audio playback → schedules telemetry.

**SubStar_Cam** (XIAO ESP32S3 Sense, ~7 files): Camera companion. WiFi STA, OV3660 capture at 320×240 RGB565, TF card JPEG backup via SD_MMC, Robot36 SSTV encoder (RGB565→BT.601 YCbCr→DDS audio synthesis, ~36s), TCP client on ports 8000/8001. Compile-time `SUBSTAR_ID` distinguishes left (0x01) from right (0x02).

**CubeSat_Sensors** (ESP32-CAM, 2 files): Sensor acquisition board. 10 Hz I2C polling of MPU6050 (0x68), BMP280 (0x76), QMC5883L (0x0D), INA219 (0x40). Outputs framed CSV over UART0 at 115200.

**GroundStation** (Python/Tkinter): Industrial dark-theme HMI (#1a1a2e background). Real-time telemetry dashboard, command panel, serial thread with ~100 Hz polling, thread-safe TelemetryStore, CSV logging with ISO timestamps. `protocol.py` mirrors the C++ protocol with a built-in self-test (`python protocol.py`).

## Key Implementation Details

### C++ Code Conventions
- **All comments are in Chinese.** Identifiers, function names, and protocol field names are in English.
- Uses `DEBUG_PRINTF` macro (defined in `config.h`) for all debug output — wraps `Serial.printf`.
- Arduino multi-file sketch model: each `.cpp`/`.h` pair compiles independently. Static variables at file scope for module-private state.
- ESP32-specific APIs: LEDC PWM, hardware timers, PSRAM via `heap_caps_malloc(MALLOC_CAP_SPIRAM)`.

### Blocking Code Patterns (Known Limitations)
- `sstv_process()` in [SubStar_Cam/sstv_encoder.cpp](SubStar_Cam/sstv_encoder.cpp) is blocking for ~36 seconds (full Robot36 encode). TODO: migrate to FreeRTOS task.
- `servo_move_to()` in [MainStar_Host/servo_ctrl.cpp](MainStar_Host/servo_ctrl.cpp) uses `delay(50)` per step (~1.5s full travel), blocking the main loop.
- SA818S `uhf_sleep()` is a stub — PD pin not connected.

### Protocol CRC Details
- LoRa: **CRC16-CCITT** (poly 0x1021, init 0xFFFF), covers LEN+TYPE+SEQ+PAYLOAD (not SYNC)
- Sensor UART: **CRC8 Dallas 1-Wire** (poly 0x31), covers LEN+TYPE+SEQ+CSV
- WiFi PCM: **CRC32** (standard poly) over PCM data

### Power Management FSM
Four levels with hysteresis and debounce (3 consecutive samples):
- NORMAL (>4.50V): full functionality, 10s telemetry
- WARNING (4.30–4.50V): limits SSTV/telemetry to 30s
- CRITICAL (4.00–4.30V): disables WiFi/camera, 120s telemetry
- EMERGENCY (<4.00V): LoRa heartbeat only, 120s

### SSTV Parameters
- Mode: Robot36, VIS Code 8
- Resolution: 320×240 QVGA
- Audio: 40 kHz sample rate, 8-bit PCM, ~1.46 MB per image
- Encoding chain: RGB565→RGB888→BT.601 YCbCr→DDS (32-bit phase accumulator, 256-entry sine table)→PCM chunks

## Validation (No Formal Test Framework)

Testing is done through dedicated validation sketches that each exercise one part of the pipeline:

| Sketch | What It Validates |
|--------|-------------------|
| `ESP32CAM_SSTV_SA818_Test/` | ESP32-CAM: camera → SSTV encode → SA818S UHF TX (serial 't' trigger, ~38s) |
| `XIAO_SSTV_SA818_Test/` | XIAO S3 Sense: OV3660 → SSTV encode → SA818S TX |
| `Companion_SSTV_WiFi_Test/` | Sub-star: camera → SSTV encode → PCM over WiFi TCP 8001 |
| `MainStar_SSTV_WiFi_Test/` | Main star: WiFi AP → receive PCM on TCP 8001 → buffer → SA818S TX |
| `ESP32CAM_Fast/` | Low-latency camera WiFi streaming experiment |

The only automated test is `GroundStation/protocol.py` — run with `python protocol.py` to validate CRC16 and round-trip frame encode/decode.

## Project Memory Files

When recording project context, write memory files to `.claude/memory/` with frontmatter (`name`, `description`, `metadata.type`). The index lives at `.claude/memory/MEMORY.md`. Memory types: `user`, `feedback`, `project`, `reference`.
