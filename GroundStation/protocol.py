"""
protocol.py — LoRa Binary Protocol Reference Implementation
绳系卫星地面站协议编解码 (Python 3.10+)

Usage:
    from protocol import build_frame, parse_frame, TelemetryFast

    # Parse incoming telemetry
    result = parse_frame(raw_bytes)
    if result:
        msg_type, seq, payload = result
        if msg_type == 0x10:
            telem = TelemetryFast.unpack(payload)
            print(f"Voltage: {telem.bus_voltage:.2f}V")

    # Build command
    frame = build_frame(0x03, seq=1, payload=bytes([0x01]))
    ser.write(frame)
"""

import struct
from dataclasses import dataclass, field

# ── Constants ────────────────────────────────────────────────────────
PROTO_SYNC = 0xA5
PROTO_HEADER_LEN = 4
PROTO_CRC_LEN = 2
PROTO_MAX_PAYLOAD = 240

# Message Types: Downlink (Satellite → Ground)
MSG_TELEM_FAST    = 0x10
MSG_TELEM_SLOW    = 0x11
MSG_STATUS_CHANGE = 0x20
MSG_ACK           = 0x30
MSG_IMG_META      = 0x40

# Message Types: Uplink (Ground → Satellite)
CMD_DEPLOY        = 0x01
CMD_RETRACT       = 0x02
CMD_CAPTURE       = 0x03
CMD_POWER_MODE    = 0x04
CMD_SET_INTERVAL  = 0x05
CMD_PING          = 0x06
CMD_RESET         = 0x7F

# Capture flags
CAP_FLAG_LEFT     = 0x01
CAP_FLAG_RIGHT    = 0x02
CAP_FLAG_STEREO   = 0x04
CAP_FLAG_SSTV_TX  = 0x08
CAP_FLAG_HIGHRES  = 0x10

# Status flags
STAT_LOW_BATT     = 0x01
STAT_CAM_ACTIVE   = 0x02
STAT_SERVO_MOVING = 0x04
STAT_SSTV_TX      = 0x08
STAT_WIFI_UP      = 0x10
STAT_EMERGENCY    = 0x20

# ── CRC16 ────────────────────────────────────────────────────────────

_CRC16_TABLE = [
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
]

def crc16_ccitt(data: bytes) -> int:
    """CRC16-CCITT (poly 0x1021, init 0xFFFF)"""
    crc = 0xFFFF
    for byte in data:
        idx = ((crc >> 8) ^ byte) & 0xFF
        crc = ((crc << 8) ^ _CRC16_TABLE[idx]) & 0xFFFF
    return crc


# ── Frame Builder / Parser ───────────────────────────────────────────

def build_frame(msg_type: int, seq: int, payload: bytes = b'') -> bytes:
    """Build a complete LoRa protocol frame (SYNC + header + payload + CRC16)"""
    assert len(payload) <= PROTO_MAX_PAYLOAD, f"Payload too long: {len(payload)}"

    header = bytes([PROTO_SYNC, len(payload), msg_type, seq])
    crc_data = header[1:] + payload  # CRC over LEN+TYPE+SEQ+payload
    crc = crc16_ccitt(crc_data)

    return header + payload + bytes([(crc >> 8) & 0xFF, crc & 0xFF])


def parse_frame(frame: bytes) -> tuple[int, int, bytes] | None:
    """
    Parse a LoRa protocol frame.
    Returns (msg_type, seq, payload) or None if invalid.
    """
    if len(frame) < 6:
        return None
    if frame[0] != PROTO_SYNC:
        return None

    payload_len = frame[1]
    expected = PROTO_HEADER_LEN + payload_len + PROTO_CRC_LEN

    if len(frame) < expected:
        return None  # Incomplete

    # Verify CRC
    received_crc = (frame[PROTO_HEADER_LEN + payload_len] << 8) | \
                   frame[PROTO_HEADER_LEN + payload_len + 1]
    crc_data = frame[1:PROTO_HEADER_LEN + payload_len]
    computed_crc = crc16_ccitt(crc_data)

    if received_crc != computed_crc:
        return None  # CRC mismatch

    msg_type = frame[2]
    seq = frame[3]
    payload = frame[4:4 + payload_len]

    return (msg_type, seq, payload)


# ── Telemetry Data Structures ────────────────────────────────────────

@dataclass
class TelemetryFast:
    """TELEM_FAST (TYPE=0x10, 25 bytes)"""
    flags: int = 0
    busV_mV: int = 0           # Bus voltage (mV)
    current_mA: int = 0        # Current (mA)
    power_mW: int = 0          # Power (mW)
    accelX_g1000: int = 0      # Accel X (g × 1000)
    accelY_g1000: int = 0      # Accel Y
    accelZ_g1000: int = 0      # Accel Z
    gyroZ_dps10: int = 0       # Gyro Z (°/s × 10)
    pressure_hPa10: int = 0    # Pressure (hPa × 10)
    temp_C10: int = 0          # Temperature (°C × 10)
    heading_deg10: int = 0     # Magnetic heading (° × 10)
    subL_rssi: int = 0         # Left sub-star RSSI (absolute)
    subR_rssi: int = 0         # Right sub-star RSSI
    servo_pos_mm: int = 0      # Servo position (mm)

    # Computed properties (floating-point)
    @property
    def bus_voltage(self) -> float:
        return self.busV_mV / 1000.0

    @property
    def current(self) -> float:
        return self.current_mA

    @property
    def power(self) -> float:
        return self.power_mW

    @property
    def accel_x(self) -> float:
        return self.accelX_g1000 / 1000.0

    @property
    def accel_y(self) -> float:
        return self.accelY_g1000 / 1000.0

    @property
    def accel_z(self) -> float:
        return self.accelZ_g1000 / 1000.0

    @property
    def gyro_z(self) -> float:
        return self.gyroZ_dps10 / 10.0

    @property
    def pressure(self) -> float:
        return self.pressure_hPa10 / 10.0

    @property
    def temperature(self) -> float:
        return self.temp_C10 / 10.0

    @property
    def heading(self) -> float:
        return self.heading_deg10 / 10.0

    @property
    def is_low_battery(self) -> bool:
        return bool(self.flags & STAT_LOW_BATT)

    @property
    def is_emergency(self) -> bool:
        return bool(self.flags & STAT_EMERGENCY)

    @property
    def is_sstv_active(self) -> bool:
        return bool(self.flags & STAT_SSTV_TX)

    @staticmethod
    def unpack(data: bytes) -> 'TelemetryFast':
        """Parse 25-byte payload into TelemetryFast"""
        if len(data) < 25:
            raise ValueError(f"TELEM_FAST payload too short: {len(data)}")
        t = TelemetryFast()
        t.flags = data[0]
        t.busV_mV = (data[1] << 8) | data[2]
        t.current_mA = struct.unpack_from('>h', data, 3)[0]
        t.power_mW = struct.unpack_from('>h', data, 5)[0]
        t.accelX_g1000 = struct.unpack_from('>h', data, 7)[0]
        t.accelY_g1000 = struct.unpack_from('>h', data, 9)[0]
        t.accelZ_g1000 = struct.unpack_from('>h', data, 11)[0]
        t.gyroZ_dps10 = struct.unpack_from('>h', data, 13)[0]
        t.pressure_hPa10 = (data[15] << 8) | data[16]
        t.temp_C10 = struct.unpack_from('>h', data, 17)[0]
        t.heading_deg10 = (data[19] << 8) | data[20]
        t.subL_rssi = data[21]
        t.subR_rssi = data[22]
        t.servo_pos_mm = (data[23] << 8) | data[24]
        return t

    def __repr__(self) -> str:
        return (f"Telemetry(seq, V={self.bus_voltage:.2f}V, "
                f"I={self.current:.0f}mA, P={self.power:.0f}mW, "
                f"acc=({self.accel_x:.3f},{self.accel_y:.3f},{self.accel_z:.3f})g, "
                f"p={self.pressure:.1f}hPa, T={self.temperature:.1f}°C, "
                f"head={self.heading:.1f}°, "
                f"sub_rssi={self.subL_rssi}/{self.subR_rssi}, "
                f"servo={self.servo_pos_mm}mm, "
                f"flags=0x{self.flags:02x})")


# ── Command Builders ─────────────────────────────────────────────────

def cmd_deploy(mm: int) -> bytes:
    """Build DEPLOY command (release sub-stars to position)"""
    return struct.pack('>H', mm)

def cmd_retract(mm: int = 0xFFFF) -> bytes:
    """Build RETRACT command (0xFFFF = full retract)"""
    return struct.pack('>H', mm)

def cmd_capture(left: bool = True, right: bool = True,
                sstv: bool = True, hires: bool = False) -> bytes:
    """Build CAPTURE command"""
    flags = 0
    if left:  flags |= CAP_FLAG_LEFT
    if right: flags |= CAP_FLAG_RIGHT
    if sstv:  flags |= CAP_FLAG_SSTV_TX
    if hires: flags |= CAP_FLAG_HIGHRES
    return bytes([flags])

def cmd_power(mode: int) -> bytes:
    """Build POWER_MODE command (0=NORMAL, 1=LOW, 2=CRITICAL)"""
    return bytes([mode & 0xFF])

def build_command(cmd_type: int, payload: bytes = b'') -> bytes:
    """Build a complete command frame ready for LoRa transmission"""
    return build_frame(cmd_type, 0, payload)


# ── Serial Interface ─────────────────────────────────────────────────

class LoRaInterface:
    """LoRa serial interface for ground station"""

    def __init__(self, port: str, baud: int = 9600):
        import serial
        self.ser = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.1
        )
        self._rx_buf = bytearray()
        self._seq = 0
        self._packets_rx = 0
        self._packets_tx = 0
        self._crc_errors = 0

    def send_command(self, cmd_type: int, payload: bytes = b'') -> None:
        """Send a command frame"""
        frame = build_frame(cmd_type, self._seq, payload)
        self._seq = (self._seq + 1) & 0xFF
        self.ser.write(frame)
        self._packets_tx += 1

    def read_frame(self) -> tuple[int, int, bytes] | None:
        """Read and parse one complete frame (non-blocking)"""
        # Read available bytes
        while self.ser.in_waiting:
            self._rx_buf.append(self.ser.read(1)[0])

        # Try to find and parse a frame
        while len(self._rx_buf) >= 6:
            if self._rx_buf[0] != PROTO_SYNC:
                self._rx_buf.pop(0)
                continue

            payload_len = self._rx_buf[1]
            expected = PROTO_HEADER_LEN + payload_len + PROTO_CRC_LEN

            if len(self._rx_buf) < expected:
                return None  # Wait for more bytes

            frame = bytes(self._rx_buf[:expected])
            self._rx_buf = self._rx_buf[expected:]

            result = parse_frame(frame)
            if result:
                self._packets_rx += 1
                return result
            else:
                self._crc_errors += 1

        return None

    @property
    def packet_loss_rate(self) -> float:
        total = self._packets_tx + self._packets_rx
        if total == 0:
            return 0.0
        return self._crc_errors / total

    def close(self):
        self.ser.close()


# ── Self-test ────────────────────────────────────────────────────────
if __name__ == '__main__':
    # Test CRC (Python ↔ C++ consistency verified)
    assert crc16_ccitt(b'\x01\x02\x03') == 0xADAD

    # Test frame build/parse
    payload = b'\x00' * 25  # Dummy TELEM_FAST
    frame = build_frame(MSG_TELEM_FAST, 0x01, payload)
    result = parse_frame(frame)
    assert result is not None
    msg_type, seq, parsed_payload = result
    assert msg_type == MSG_TELEM_FAST
    assert seq == 0x01
    assert parsed_payload == payload

    print("[PASS] All protocol tests passed")
