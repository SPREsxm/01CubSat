# 地面站 API 参考手册

> 对应协议版本: `shared/protocol_spec.md` v1.0  
> 本手册面向地面站软件开发者，描述如何对接主星的 LoRa 和 WiFi 接口。

---

## 1. LoRa 物理层接口

### 1.1 串口连接

```python
import serial
ser = serial.Serial(
    port='COM3',        # Windows
    # port='/dev/ttyUSB0',  # Linux
    baudrate=9600,
    bytesize=serial.EIGHTBITS,
    parity=serial.PARITY_NONE,
    stopbits=serial.STOPBITS_ONE,
    timeout=0.1          # 非阻塞读取
)
```

### 1.2 模块状态检查

- 模块 AUX 引脚: 高 = 空闲可发送, 低 = 忙/正在收发
- 若未接 AUX, 发送前等待 500ms 确保上次 TX 完成

---

## 2. 帧编解码 API

### 2.1 帧结构常量

```python
SYNC_BYTE  = 0xA5
HEADER_LEN = 4              # SYNC + LEN + TYPE + SEQ
CRC_LEN    = 2              # CRC16
MAX_PAYLOAD = 240           # 最大负载字节数
MAX_FRAME  = HEADER_LEN + MAX_PAYLOAD + CRC_LEN
```

### 2.2 构建帧 (发送)

```python
def build_frame(msg_type: int, payload: bytes, seq: int) -> bytes:
    """
    构建 LoRa 二进制帧
    
    Args:
        msg_type: 消息类型 (0x01-0x7F)
        payload:  负载数据 (0-240 字节)
        seq:      滚动序号 (0-255)
    
    Returns:
        完整帧 bytes, 包含 SYNC/LEN/TYPE/SEQ/PAYLOAD/CRC16
    
    Raises:
        ValueError: payload 超过 240 字节
    """
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"Payload too long: {len(payload)} > {MAX_PAYLOAD}")
    
    frame = bytearray()
    frame.append(SYNC_BYTE)
    frame.append(len(payload))
    frame.append(msg_type)
    frame.append(seq & 0xFF)
    frame.extend(payload)
    
    # CRC16 over bytes 1..(len(frame)-1)
    crc = crc16_ccitt(frame[1:])
    frame.append((crc >> 8) & 0xFF)
    frame.append(crc & 0xFF)
    
    return bytes(frame)


def send_command(ser, msg_type: int, payload: bytes, seq: int) -> bool:
    """发送命令并等待 ACK"""
    frame = build_frame(msg_type, payload, seq)
    ser.write(frame)
    ser.flush()
    
    # 等待 ACK (超时 5 秒)
    return wait_for_ack(ser, msg_type, timeout=5.0)
```

### 2.3 解析帧 (接收)

```python
class FrameParser:
    """LoRa 帧流解析器"""
    
    def __init__(self):
        self.buffer = bytearray()
        self.sync_pos = -1
    
    def feed(self, data: bytes) -> list[dict]:
        """
        喂入原始字节，返回解析完成的帧列表
        
        每帧: {
            'type': int,      # 消息类型
            'seq':  int,      # 序号
            'payload': bytes, # 负载数据
            'crc_ok': bool    # CRC 验证结果
        }
        """
        self.buffer.extend(data)
        frames = []
        
        while len(self.buffer) >= 6:  # 最小帧: SYNC+LEN+TYPE+SEQ+CRC16
            # 搜索 SYNC
            sync_idx = self.buffer.find(SYNC_BYTE)
            if sync_idx < 0:
                break
            
            if sync_idx > 0:
                del self.buffer[:sync_idx]  # 丢弃同步前的字节
            
            if len(self.buffer) < 6:
                break
            
            payload_len = self.buffer[1]
            frame_len = HEADER_LEN + payload_len + CRC_LEN
            
            if len(self.buffer) < frame_len:
                break  # 帧不完整, 等待更多字节
            
            # 提取完整帧
            frame_data = bytes(self.buffer[:frame_len])
            del self.buffer[:frame_len]
            
            # 验证 CRC
            crc_ok = False
            msg_type = frame_data[2]
            seq = frame_data[3]
            payload = frame_data[4:4+payload_len]
            
            crc_received = (frame_data[4+payload_len] << 8) | frame_data[4+payload_len+1]
            crc_calc = crc16_ccitt(frame_data[1:4+payload_len])
            crc_ok = (crc_received == crc_calc)
            
            frames.append({
                'type': msg_type,
                'seq': seq,
                'payload': payload,
                'crc_ok': crc_ok
            })
        
        return frames
```

---

## 3. 遥测解析 API

### 3.1 TELEM_FAST (TYPE=0x10)

```python
import struct

def parse_telem_fast(payload: bytes) -> dict:
    """解析 TELEM_FAST (24 字节) → 字典"""
    if len(payload) < 24:
        raise ValueError(f"TELEM_FAST payload too short: {len(payload)}")
    
    # 大端解包
    flags, busV, curr, pwr = struct.unpack_from('>BHhh', payload, 0)
    ax, ay, az = struct.unpack_from('>hhh', payload, 7)
    gz, press, temp = struct.unpack_from('>hHh', payload, 13)
    heading, subL, subR, servo = struct.unpack_from('>HBBH', payload, 19)
    
    return {
        'flags': {
            'low_batt':   bool(flags & 0x01),
            'cam_active': bool(flags & 0x02),
            'servo_moving': bool(flags & 0x04),
            'sstv_tx':    bool(flags & 0x08),
            'wifi_up':    bool(flags & 0x10),
            'emergency':  bool(flags & 0x20),
        },
        'bus_voltage_v':  busV / 1000.0,
        'current_ma':     curr,
        'power_mw':       pwr,
        'accel_x_g':      ax / 1000.0,
        'accel_y_g':      ay / 1000.0,
        'accel_z_g':      az / 1000.0,
        'gyro_z_dps':     gz / 10.0,
        'pressure_hPa':   press / 10.0,
        'temperature_c':  temp / 10.0,
        'heading_deg':    heading / 10.0,
        'substar_left_rssi':  subL,
        'substar_right_rssi': subR,
        'servo_position_mm':  servo,
    }
```

### 3.2 TELEM_SLOW (TYPE=0x11)

```python
def parse_telem_slow(payload: bytes) -> dict:
    """解析 TELEM_SLOW (12 字节)"""
    flags, busV, curr, pwr = struct.unpack_from('>BHhh', payload, 0)
    press, temp = struct.unpack_from('>Hh', payload, 7)
    sub_status, = struct.unpack_from('>B', payload, 11)
    
    return {
        'flags': flags,
        'bus_voltage_v': busV / 1000.0,
        'current_ma': curr,
        'power_mw': pwr,
        'pressure_hPa': press / 10.0,
        'temperature_c': temp / 10.0,
        'sub_left_online':  bool(sub_status & 0x01),
        'sub_right_online': bool(sub_status & 0x02),
    }
```

### 3.3 STATUS_CHANGE (TYPE=0x20)

```python
STATE_NAMES = {0: 'NORMAL', 1: 'WARNING', 2: 'CRITICAL', 3: 'EMERGENCY'}

def parse_status_change(payload: bytes) -> dict:
    old, new = payload[0], payload[1]
    reason = (payload[2] << 8) | payload[3]
    return {
        'old_state': STATE_NAMES.get(old, 'UNKNOWN'),
        'new_state': STATE_NAMES.get(new, 'UNKNOWN'),
        'reason': reason,
        'message': f"Power: {STATE_NAMES.get(old)} → {STATE_NAMES.get(new)} (reason={reason})"
    }
```

### 3.4 ACK (TYPE=0x30)

```python
CMD_NAMES = {
    0x01: 'DEPLOY', 0x02: 'RETRACT', 0x03: 'CAPTURE',
    0x04: 'POWER', 0x06: 'PING', 0x7F: 'RESET'
}
RESULT_NAMES = {0: 'OK', 1: 'INVALID', 2: 'BUSY', 3: 'FAIL'}

def parse_ack(payload: bytes) -> dict:
    return {
        'command': CMD_NAMES.get(payload[0], f'0x{payload[0]:02X}'),
        'result': RESULT_NAMES.get(payload[1], f'0x{payload[1]:02X}'),
    }
```

---

## 4. 命令构建 API

```python
# ── 释放伴星 ──────────────────────────────────────────────────────
def cmd_deploy(position_mm: int) -> bytes:
    """CMD_DEPLOY (0x01): 释放到指定位置"""
    return build_frame(0x01, struct.pack('>H', position_mm), seq())

# ── 回收伴星 ──────────────────────────────────────────────────────
def cmd_retract(position_mm: int = 0xFFFF) -> bytes:
    """CMD_RETRACT (0x02): 回收 (0xFFFF=全收)"""
    return build_frame(0x02, struct.pack('>H', position_mm), seq())

# ── 拍照 ──────────────────────────────────────────────────────────
def cmd_capture(left=True, right=False, stereo=False, sstv_tx=True, high_res=True) -> bytes:
    """CMD_CAPTURE (0x03)"""
    flags = 0
    if left:     flags |= 0x01
    if right:    flags |= 0x02
    if stereo:   flags |= 0x04
    if sstv_tx:  flags |= 0x08
    if high_res: flags |= 0x10
    return build_frame(0x03, bytes([flags]), seq())

# ── 电源模式 ──────────────────────────────────────────────────────
def cmd_power_mode(mode: int) -> bytes:
    """CMD_POWER (0x04): 0=NORMAL, 1=LOW, 2=CRITICAL, 3=WAKE"""
    return build_frame(0x04, bytes([mode & 0xFF]), seq())

# ── 心跳 ──────────────────────────────────────────────────────────
def cmd_ping() -> bytes:
    """CMD_PING (0x06): 返回 ACK"""
    return build_frame(0x06, b'', seq())

# ── 复位 ──────────────────────────────────────────────────────────
def cmd_reset() -> bytes:
    """CMD_RESET (0x7F): 软复位主星"""
    return build_frame(0x7F, b'', seq())
```

---

## 5. 数据存储

### 5.1 CSV 日志格式

```csv
timestamp,type,seq,flags,busV,current,power,accelX,accelY,accelZ,gyroZ,pressure,temp,heading,subL_rssi,subR_rssi,servo_mm
2026-07-15T14:30:00.100,TELEM_FAST,1,0x00,5.02,125,628,0.00,-0.02,1.01,0.12,1013.25,31.5,142.0,42,40,120
```

### 5.2 SSTV 图像命名

```
images/
├── 2026-07-15_143000_LEFT_00001.png    # 日期_时间_眼位_序号
├── 2026-07-15_143005_LEFT_00002.png
├── 2026-07-15_143036_RIGHT_00001.png
└── 2026-07-15_143042_RIGHT_00002.png
```

---

## 6. 错误处理

```python
class CommError(Exception): pass
class CRCError(CommError):  pass
class TimeoutError(CommError): pass
class FrameError(CommError): pass

def safe_send_command(ser, msg_type, payload) -> bool:
    """带重试的命令发送"""
    for attempt in range(3):
        try:
            frame = build_frame(msg_type, payload, seq())
            ser.write(frame)
            ser.flush()
            
            if wait_for_ack(ser, msg_type, timeout=5.0):
                return True
            
        except TimeoutError:
            print(f"  Retry {attempt+1}/3: ACK timeout")
        except CRCError:
            print(f"  Retry {attempt+1}/3: CRC mismatch")
    
    raise CommError(f"Command 0x{msg_type:02X} failed after 3 retries")
```

---

## 7. CREDITS

- 协议定义: `shared/protocol_spec.md`
- 参考实现: `MainStar_Host/protocol.cpp` (C++)
- 地面站示例: `GroundStation/protocol.py` (待实现)
