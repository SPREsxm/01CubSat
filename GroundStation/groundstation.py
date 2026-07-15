#!/usr/bin/env python3
"""
=============================================================================
groundstation.py — 1U CubeSat 绳系卫星 地面站主程序

工控软件风格 (Industrial HMI Style):
  - 暗色主题 (Dark background, amber/green text)
  - 等宽字体 (Consolas/Courier New)
  - 直角矩形面板, 无圆角
  - 单色状态指示灯, 无渐变/阴影
  - 三颗卫星电压独立显示

依赖: pyserial (pip install pyserial)
协议: protocol.py (同目录)
=============================================================================
"""

import sys
import os
import time
import csv
import struct
import threading
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
from datetime import datetime
from pathlib import Path

# Add script directory to path for local imports
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from protocol import (
    PROTO_SYNC, build_frame, parse_frame, TelemetryFast,
    MSG_TELEM_FAST, MSG_TELEM_SLOW, MSG_STATUS_CHANGE, MSG_ACK, MSG_IMG_META,
    CMD_DEPLOY, CMD_RETRACT, CMD_CAPTURE, CMD_POWER_MODE, CMD_PING, CMD_RESET,
    CAP_FLAG_LEFT, CAP_FLAG_RIGHT, CAP_FLAG_SSTV_TX, CAP_FLAG_HIGHRES,
    LoRaInterface
)


# ═════════════════════════════════════════════════════════════════════════
# Color Scheme — Industrial Dark Theme
# ═════════════════════════════════════════════════════════════════════════
CLR = {
    'bg':          '#1a1a2e',   # 主背景
    'panel':       '#16213e',   # 面板背景
    'border':      '#2a2a4a',   # 边框
    'text':        '#e0e0e0',   # 正文
    'text_dim':    '#808080',   # 暗文字
    'accent':      '#00e676',   # 强调色 (亮绿)
    'accent_dim':  '#00c853',   # 暗绿
    'normal':      '#00c853',   # 正常状态
    'warning':     '#ffab00',   # 警告状态
    'alarm':       '#ff1744',   # 告警状态
    'value':       '#ffffff',   # 数值高亮
    'heading':     '#4fc3f7',   # 标题蓝
    'grid':        '#1a237e',   # 网格/分隔线
    'btn_bg':      '#252540',   # 按钮背景
    'btn_fg':      '#e0e0e0',   # 按钮文字
    'btn_active':  '#00c853',   # 按钮激活
    'log_bg':      '#0d1117',   # 日志背景
    'status_bg':   '#0d1b2a',   # 状态栏背景
}


# ═════════════════════════════════════════════════════════════════════════
# Thread-safe Data Store
# ═════════════════════════════════════════════════════════════════════════
class TelemetryStore:
    """Thread-safe telemetry data shared between serial thread and GUI"""
    def __init__(self):
        self._lock = threading.Lock()
        self.latest_telem = TelemetryFast()
        self.subl_voltage = 0.0    # Left sub-star battery voltage
        self.subr_voltage = 0.0    # Right sub-star battery voltage
        self.subl_online = False
        self.subr_online = False
        self.subl_rssi = 0
        self.subr_rssi = 0
        self.status_msg = ""
        self.last_update = ""
        self.packets_rx = 0
        self.packets_tx = 0
        self.crc_errors = 0
        self.power_state = "NORMAL"
        self.connected = False
        self.log_lines = []  # (timestamp, message)

    def update_telem(self, telem: TelemetryFast):
        with self._lock:
            self.latest_telem = telem
            self.subl_online = telem.subL_rssi > 0
            self.subr_online = telem.subR_rssi > 0
            self.subl_rssi = telem.subL_rssi
            self.subr_rssi = telem.subR_rssi
            self.last_update = datetime.now().strftime("%H:%M:%S")
            self.packets_rx += 1

    def update_sub_voltage(self, sub_id: int, voltage: float):
        with self._lock:
            if sub_id == 1:
                self.subl_voltage = voltage
            elif sub_id == 2:
                self.subr_voltage = voltage

    def add_log(self, msg: str):
        with self._lock:
            ts = datetime.now().strftime("%H:%M:%S")
            self.log_lines.append((ts, msg))
            if len(self.log_lines) > 500:
                self.log_lines = self.log_lines[-500:]

    def get_snapshot(self) -> dict:
        with self._lock:
            return {
                'telem':       self.latest_telem,
                'subl_voltage': self.subl_voltage,
                'subr_voltage': self.subr_voltage,
                'subl_online':  self.subl_online,
                'subr_online':  self.subr_online,
                'subl_rssi':    self.subl_rssi,
                'subr_rssi':    self.subr_rssi,
                'status_msg':   self.status_msg,
                'last_update':  self.last_update,
                'packets_rx':   self.packets_rx,
                'packets_tx':   self.packets_tx,
                'crc_errors':   self.crc_errors,
                'power_state':  self.power_state,
                'connected':    self.connected,
            }


# ═════════════════════════════════════════════════════════════════════════
# Serial Reader Thread
# ═════════════════════════════════════════════════════════════════════════
class SerialThread(threading.Thread):
    """Background thread for LoRa serial communication"""
    def __init__(self, store: TelemetryStore):
        super().__init__(daemon=True)
        self.store = store
        self.lora: LoRaInterface | None = None
        self._running = False
        self._port = ""

    def connect(self, port: str) -> bool:
        try:
            self.lora = LoRaInterface(port)
            self._port = port
            self.store.connected = True
            self.store.add_log(f"LoRa connected: {port}")
            return True
        except Exception as e:
            self.store.add_log(f"ERROR: Cannot open {port} — {e}")
            return False

    def disconnect(self):
        self._running = False
        if self.lora:
            self.lora.close()
            self.lora = None
        self.store.connected = False
        self.store.add_log("LoRa disconnected")

    def send_command(self, cmd_type: int, payload: bytes = b''):
        if self.lora:
            self.lora.send_command(cmd_type, payload)
            self.store.packets_tx += 1

    def run(self):
        self._running = True
        while self._running:
            if not self.lora:
                time.sleep(0.5)
                continue

            try:
                result = self.lora.read_frame()
                if result:
                    msg_type, seq, payload = result
                    self._handle_frame(msg_type, seq, payload)
            except Exception as e:
                self.store.add_log(f"Serial error: {e}")
                time.sleep(0.5)

            time.sleep(0.01)  # ~100Hz poll

    def _handle_frame(self, msg_type: int, seq: int, payload: bytes):
        if msg_type == MSG_TELEM_FAST and len(payload) >= 24:
            telem = TelemetryFast.unpack(payload)
            self.store.update_telem(telem)
            self.store.add_log(
                f"TELEM_FAST #{seq}: V={telem.bus_voltage:.2f}V "
                f"I={telem.current:.0f}mA T={telem.temperature:.1f}°C "
                f"accZ={telem.accel_z:.2f}g"
            )

        elif msg_type == MSG_TELEM_SLOW and len(payload) >= 12:
            telem = TelemetryFast()
            telem.flags = payload[0]
            telem.busV_mV = (payload[1] << 8) | payload[2]
            telem.temp_C10 = struct.unpack_from('>h', payload, 9)[0]
            self.store.update_telem(telem)

        elif msg_type == MSG_STATUS_CHANGE:
            old, new = payload[0], payload[1]
            names = {0: 'NORMAL', 1: 'WARNING', 2: 'CRITICAL', 3: 'EMERGENCY'}
            old_n = names.get(old, str(old))
            new_n = names.get(new, str(new))
            self.store.power_state = new_n
            self.store.add_log(f"STATUS: {old_n} → {new_n}")

        elif msg_type == MSG_ACK:
            ack_type = payload[0]
            result = payload[1]
            rname = {0: 'OK', 1: 'INVALID', 2: 'BUSY', 3: 'FAIL'}.get(result, f'{result}')
            self.store.add_log(f"ACK: cmd=0x{ack_type:02X} result={rname}")

        elif msg_type == MSG_IMG_META:
            if len(payload) >= 8:
                img_seq = (payload[0] << 8) | payload[1]
                sub_id = payload[2]
                side = 'L' if sub_id == 1 else 'R'
                self.store.add_log(f"IMG: seq={img_seq} side={side}")

    def stop(self):
        self._running = False


# ═════════════════════════════════════════════════════════════════════════
# Industrial HMI Widgets
# ═════════════════════════════════════════════════════════════════════════

class GaugeFrame(tk.Frame):
    """单值显示面板 (工控风格: 标签+大号数值+单位)"""
    def __init__(self, parent, label: str, unit: str = "",
                 width: int = 14, decimals: int = 2,
                 fg: str = CLR['accent']):
        super().__init__(parent, bg=CLR['panel'], relief=tk.FLAT,
                         highlightbackground=CLR['border'], highlightthickness=1)
        self.decimals = decimals

        # Label
        tk.Label(self, text=label, font=('Consolas', 9), fg=CLR['text_dim'],
                 bg=CLR['panel'], anchor='w').pack(fill=tk.X, padx=6, pady=(4, 0))

        # Value
        self.value_var = tk.StringVar(value='--')
        tk.Label(self, textvariable=self.value_var,
                 font=('Consolas', 22, 'bold'), fg=fg, bg=CLR['panel'],
                 anchor='e', width=width).pack(fill=tk.X, padx=6)

        # Unit
        if unit:
            tk.Label(self, text=unit, font=('Consolas', 8), fg=CLR['text_dim'],
                     bg=CLR['panel'], anchor='e').pack(fill=tk.X, padx=6, pady=(0, 4))

        self.pack_propagate(False)

    def set(self, value: float):
        fmt = f"{{:.{self.decimals}f}}"
        self.value_var.set(fmt.format(value))


class StatusIndicator(tk.Frame):
    """状态指示灯 (8px 纯色圆点 + 文字)"""
    def __init__(self, parent, label: str):
        super().__init__(parent, bg=CLR['panel'])
        self.canvas = tk.Canvas(self, width=12, height=12,
                                bg=CLR['panel'], highlightthickness=0)
        self.dot = self.canvas.create_oval(2, 2, 10, 10,
                                           fill=CLR['text_dim'], outline='')
        self.canvas.pack(side=tk.LEFT, padx=(4, 2))

        tk.Label(self, text=label, font=('Consolas', 9),
                 fg=CLR['text_dim'], bg=CLR['panel']).pack(side=tk.LEFT)
        self.pack(side=tk.LEFT, padx=8)

    def set(self, on: bool, color: str = CLR['normal']):
        self.canvas.itemconfig(self.dot, fill=color if on else CLR['text_dim'])


class LogWindow(tk.Frame):
    """日志窗口 (终端风格, 等宽字体, 自动滚动)"""
    def __init__(self, parent, max_lines: int = 12):
        super().__init__(parent, bg=CLR['log_bg'])
        self.max_lines = max_lines

        self.text = tk.Text(self, height=max_lines, bg=CLR['log_bg'],
                            fg=CLR['text'], font=('Consolas', 9),
                            wrap=tk.WORD, state=tk.DISABLED,
                            relief=tk.FLAT, padx=4, pady=2,
                            selectbackground=CLR['border'])
        self.text.pack(fill=tk.BOTH, expand=True)

    def append(self, msg: str):
        self.text.configure(state=tk.NORMAL)
        self.text.insert(tk.END, msg + '\n')
        # Keep last max_lines
        lines = int(self.text.index('end-1c').split('.')[0])
        if lines > self.max_lines:
            self.text.delete('1.0', f'{lines - self.max_lines}.0')
        self.text.see(tk.END)
        self.text.configure(state=tk.DISABLED)


class CommandButton(tk.Button):
    """工控命令按钮 (直角, 深色底, 1px 边框)"""
    def __init__(self, parent, text: str, command=None, width: int = 8):
        super().__init__(parent, text=text, command=command, width=width,
                         font=('Consolas', 9, 'bold'),
                         bg=CLR['btn_bg'], fg=CLR['btn_fg'],
                         activebackground=CLR['btn_active'],
                         activeforeground='#000000',
                         relief=tk.FLAT, bd=0, padx=4, pady=3,
                         highlightbackground=CLR['border'], highlightthickness=1)
        self.bind('<Enter>', lambda e: self.configure(bg=CLR['border']))
        self.bind('<Leave>', lambda e: self.configure(bg=CLR['btn_bg']))


# ═════════════════════════════════════════════════════════════════════════
# Main Application
# ═════════════════════════════════════════════════════════════════════════
class GroundStation:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("1U CubeSat 地面站 — 绳系卫星 v0.1")
        self.root.configure(bg=CLR['bg'])
        self.root.geometry("1100x750")
        self.root.minsize(900, 600)

        # Data store
        self.store = TelemetryStore()

        # Serial thread
        self.serial = SerialThread(self.store)
        self.serial.start()

        # CSV log file
        self.csv_file = None
        self.csv_writer = None

        # Build UI
        self._build_ui()

        # Start GUI refresh
        self._refresh_interval = 200  # 5Hz
        self._refresh_gui()

        # Clean shutdown
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    # ── UI Construction ──────────────────────────────────────────────

    def _build_ui(self):
        # ── Title Bar ────────────────────────────────────────────────
        title_frame = tk.Frame(self.root, bg=CLR['status_bg'], height=28)
        title_frame.pack(fill=tk.X)
        title_frame.pack_propagate(False)

        tk.Label(title_frame, text=" 1U CubeSat    绳系卫星地面站    v0.1",
                 font=('Consolas', 10, 'bold'), fg=CLR['heading'],
                 bg=CLR['status_bg']).pack(side=tk.LEFT, padx=4)

        self.conn_label = tk.Label(title_frame,
                                    text="● 未连接",
                                    font=('Consolas', 9), fg=CLR['text_dim'],
                                    bg=CLR['status_bg'])
        self.conn_label.pack(side=tk.RIGHT, padx=8)

        # ── Top Panel Row ────────────────────────────────────────────
        top = tk.Frame(self.root, bg=CLR['bg'])
        top.pack(fill=tk.X, padx=4, pady=(2, 0))

        # -- Column: Main Star Power --
        col_main = tk.Frame(top, bg=CLR['panel'],
                             highlightbackground=CLR['border'], highlightthickness=1)
        col_main.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=2)
        tk.Label(col_main, text="主星电源", font=('Consolas', 10, 'bold'),
                 fg=CLR['accent'], bg=CLR['panel']).pack(padx=8, pady=(4, 0), anchor='w')

        self.g_main_v = GaugeFrame(col_main, "总线电压", "V", fg=CLR['value'])
        self.g_main_v.pack(side=tk.LEFT, padx=4, pady=4)
        self.g_main_i = GaugeFrame(col_main, "电流", "mA", fg=CLR['accent'])
        self.g_main_i.pack(side=tk.LEFT, padx=4, pady=4)
        self.g_main_p = GaugeFrame(col_main, "功率", "mW", fg=CLR['heading'])
        self.g_main_p.pack(side=tk.LEFT, padx=4, pady=4)

        # -- Column: Sub-Star Status --
        col_sub = tk.Frame(top, bg=CLR['panel'],
                            highlightbackground=CLR['border'], highlightthickness=1)
        col_sub.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=2)
        tk.Label(col_sub, text="伴星状态", font=('Consolas', 10, 'bold'),
                 fg=CLR['heading'], bg=CLR['panel']).pack(padx=8, pady=(4, 0), anchor='w')

        # Left sub-star
        sub_l_frame = tk.Frame(col_sub, bg=CLR['panel'])
        sub_l_frame.pack(fill=tk.X, padx=4, pady=2)
        self.ind_l = StatusIndicator(sub_l_frame, "伴星 L (左)")
        self.g_sub_l = GaugeFrame(sub_l_frame, "电压", "V", width=8, fg=CLR['accent'])
        self.g_sub_l.pack(side=tk.LEFT, padx=4, pady=4)
        self.g_sub_l_rssi = GaugeFrame(sub_l_frame, "RSSI", "dB", width=8, fg=CLR['text_dim'], decimals=0)
        self.g_sub_l_rssi.pack(side=tk.LEFT, padx=4, pady=4)

        # Right sub-star
        sub_r_frame = tk.Frame(col_sub, bg=CLR['panel'])
        sub_r_frame.pack(fill=tk.X, padx=4, pady=2)
        self.ind_r = StatusIndicator(sub_r_frame, "伴星 R (右)")
        self.g_sub_r = GaugeFrame(sub_r_frame, "电压", "V", width=8, fg=CLR['accent'])
        self.g_sub_r.pack(side=tk.LEFT, padx=4, pady=4)
        self.g_sub_r_rssi = GaugeFrame(sub_r_frame, "RSSI", "dB", width=8, fg=CLR['text_dim'], decimals=0)
        self.g_sub_r_rssi.pack(side=tk.LEFT, padx=4, pady=4)

        # ── Middle Panel Row ────────────────────────────────────────
        mid = tk.Frame(self.root, bg=CLR['bg'])
        mid.pack(fill=tk.X, padx=4, pady=2)

        # -- Column: Attitude --
        col_att = tk.Frame(mid, bg=CLR['panel'],
                           highlightbackground=CLR['border'], highlightthickness=1)
        col_att.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=2)
        tk.Label(col_att, text="姿态数据", font=('Consolas', 10, 'bold'),
                 fg=CLR['accent'], bg=CLR['panel']).pack(padx=8, pady=(4, 0), anchor='w')

        accel_frame = tk.Frame(col_att, bg=CLR['panel'])
        accel_frame.pack(fill=tk.X)
        self.g_ax = GaugeFrame(accel_frame, "Accel X", "g", width=9, fg=CLR['value'])
        self.g_ax.pack(side=tk.LEFT, padx=3, pady=3)
        self.g_ay = GaugeFrame(accel_frame, "Accel Y", "g", width=9, fg=CLR['value'])
        self.g_ay.pack(side=tk.LEFT, padx=3, pady=3)
        self.g_az = GaugeFrame(accel_frame, "Accel Z", "g", width=9, fg=CLR['accent'])
        self.g_az.pack(side=tk.LEFT, padx=3, pady=3)

        gyro_frame = tk.Frame(col_att, bg=CLR['panel'])
        gyro_frame.pack(fill=tk.X)
        self.g_gz = GaugeFrame(gyro_frame, "Gyro Z", "°/s", width=9, fg=CLR['heading'])
        self.g_gz.pack(side=tk.LEFT, padx=3, pady=3)

        # -- Column: Environment --
        col_env = tk.Frame(mid, bg=CLR['panel'],
                           highlightbackground=CLR['border'], highlightthickness=1)
        col_env.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=2)
        tk.Label(col_env, text="环境/舵机", font=('Consolas', 10, 'bold'),
                 fg=CLR['heading'], bg=CLR['panel']).pack(padx=8, pady=(4, 0), anchor='w')

        env_frame = tk.Frame(col_env, bg=CLR['panel'])
        env_frame.pack(fill=tk.X)
        self.g_press = GaugeFrame(env_frame, "气压", "hPa", width=9, fg=CLR['accent'], decimals=1)
        self.g_press.pack(side=tk.LEFT, padx=3, pady=3)
        self.g_temp = GaugeFrame(env_frame, "温度", "°C", width=9, fg=CLR['value'], decimals=1)
        self.g_temp.pack(side=tk.LEFT, padx=3, pady=3)
        self.g_head = GaugeFrame(env_frame, "航向", "°", width=9, fg=CLR['heading'], decimals=1)
        self.g_head.pack(side=tk.LEFT, padx=3, pady=3)

        servo_frame = tk.Frame(col_env, bg=CLR['panel'])
        servo_frame.pack(fill=tk.X)
        self.g_servo = GaugeFrame(servo_frame, "舵机位置", "mm", width=9, fg=CLR['warning'], decimals=0)
        self.g_servo.pack(side=tk.LEFT, padx=3, pady=3)
        self.power_label = tk.Label(servo_frame, text="状态: NORMAL",
                                     font=('Consolas', 9, 'bold'),
                                     fg=CLR['normal'], bg=CLR['panel'])
        self.power_label.pack(side=tk.LEFT, padx=8)

        # ── Command Panel ────────────────────────────────────────────
        cmd_frame = tk.Frame(self.root, bg=CLR['panel'],
                             highlightbackground=CLR['border'], highlightthickness=1)
        cmd_frame.pack(fill=tk.X, padx=6, pady=4)

        tk.Label(cmd_frame, text="命令", font=('Consolas', 10, 'bold'),
                 fg=CLR['heading'], bg=CLR['panel']).pack(side=tk.LEFT, padx=8)

        # Connection
        self.cmd_port_var = tk.StringVar(value='COM3')
        tk.Label(cmd_frame, text="端口:", font=('Consolas', 9),
                 fg=CLR['text_dim'], bg=CLR['panel']).pack(side=tk.LEFT, padx=(8, 2))
        tk.Entry(cmd_frame, textvariable=self.cmd_port_var, width=8,
                 font=('Consolas', 9), bg=CLR['btn_bg'], fg=CLR['value'],
                 insertbackground=CLR['accent'],
                 relief=tk.FLAT).pack(side=tk.LEFT, padx=2)

        CommandButton(cmd_frame, "连接", self._cmd_connect, 6).pack(side=tk.LEFT, padx=2)
        CommandButton(cmd_frame, "断开", self._cmd_disconnect, 6).pack(side=tk.LEFT, padx=2)

        tk.Frame(cmd_frame, width=2, bg=CLR['border']).pack(side=tk.LEFT, padx=6, fill=tk.Y)

        # Deploy / Retract
        self.cmd_mm_var = tk.StringVar(value='150')
        CommandButton(cmd_frame, "释放", self._cmd_deploy, 6).pack(side=tk.LEFT, padx=2)
        tk.Entry(cmd_frame, textvariable=self.cmd_mm_var, width=5,
                 font=('Consolas', 9), bg=CLR['btn_bg'], fg=CLR['value'],
                 relief=tk.FLAT).pack(side=tk.LEFT, padx=2)
        tk.Label(cmd_frame, text="mm", font=('Consolas', 8),
                 fg=CLR['text_dim'], bg=CLR['panel']).pack(side=tk.LEFT)

        CommandButton(cmd_frame, "回收", self._cmd_retract, 6).pack(side=tk.LEFT, padx=(8, 2))

        tk.Frame(cmd_frame, width=2, bg=CLR['border']).pack(side=tk.LEFT, padx=6, fill=tk.Y)

        # Capture
        self.cam_left_var = tk.BooleanVar(value=True)
        self.cam_right_var = tk.BooleanVar(value=True)
        self.cam_sstv_var = tk.BooleanVar(value=True)
        tk.Checkbutton(cmd_frame, text="L", variable=self.cam_left_var,
                       font=('Consolas', 8), bg=CLR['panel'], fg=CLR['text'],
                       selectcolor=CLR['btn_bg'], activebackground=CLR['panel'],
                       activeforeground=CLR['accent']).pack(side=tk.LEFT, padx=2)
        tk.Checkbutton(cmd_frame, text="R", variable=self.cam_right_var,
                       font=('Consolas', 8), bg=CLR['panel'], fg=CLR['text'],
                       selectcolor=CLR['btn_bg'], activebackground=CLR['panel'],
                       activeforeground=CLR['accent']).pack(side=tk.LEFT, padx=2)
        tk.Checkbutton(cmd_frame, text="SSTV", variable=self.cam_sstv_var,
                       font=('Consolas', 8), bg=CLR['panel'], fg=CLR['accent'],
                       selectcolor=CLR['btn_bg'], activebackground=CLR['panel'],
                       activeforeground=CLR['accent']).pack(side=tk.LEFT, padx=2)
        CommandButton(cmd_frame, "拍照", self._cmd_capture, 6).pack(side=tk.LEFT, padx=2)

        tk.Frame(cmd_frame, width=2, bg=CLR['border']).pack(side=tk.LEFT, padx=6, fill=tk.Y)

        CommandButton(cmd_frame, "PING", self._cmd_ping, 5).pack(side=tk.LEFT, padx=2)
        CommandButton(cmd_frame, "RESET", self._cmd_reset, 6).pack(side=tk.LEFT, padx=2)
        CommandButton(cmd_frame, "存CSV", self._cmd_csv, 6).pack(side=tk.LEFT, padx=(8, 2))

        # ── Log Window ───────────────────────────────────────────────
        log_frame = tk.Frame(self.root, bg=CLR['log_bg'],
                             highlightbackground=CLR['border'], highlightthickness=1)
        log_frame.pack(fill=tk.BOTH, expand=True, padx=6, pady=(2, 0))
        tk.Label(log_frame, text="事件日志", font=('Consolas', 9, 'bold'),
                 fg=CLR['accent'], bg=CLR['log_bg']).pack(padx=6, pady=(2, 0), anchor='w')
        self.log = LogWindow(log_frame)
        self.log.pack(fill=tk.BOTH, expand=True, padx=4, pady=2)

        # ── Status Bar ───────────────────────────────────────────────
        status_frame = tk.Frame(self.root, bg=CLR['status_bg'], height=22)
        status_frame.pack(fill=tk.X, side=tk.BOTTOM)
        status_frame.pack_propagate(False)

        self.status_var = tk.StringVar(value="就绪")
        tk.Label(status_frame, textvariable=self.status_var,
                 font=('Consolas', 8), fg=CLR['text_dim'],
                 bg=CLR['status_bg']).pack(side=tk.LEFT, padx=6)

        self.stats_var = tk.StringVar(value="收包:0  发:0  CRC错:0")
        tk.Label(status_frame, textvariable=self.stats_var,
                 font=('Consolas', 8), fg=CLR['text_dim'],
                 bg=CLR['status_bg']).pack(side=tk.RIGHT, padx=6)

        # Show startup log
        self.log.append("=== 1U CubeSat 地面站启动 ===")
        self.log.append("就绪 — 请连接 COM 端口")

    # ── Commands ─────────────────────────────────────────────────────

    def _cmd_connect(self):
        port = self.cmd_port_var.get().strip()
        if self.store.connected:
            messagebox.showinfo("已连接", f"已经连接到 {port}")
            return
        if self.serial.connect(port):
            self.log.append(f"连接成功: {port}")
        else:
            self.log.append(f"连接失败: {port}")

    def _cmd_disconnect(self):
        self.serial.disconnect()
        self.log.append("已断开连接")

    def _cmd_deploy(self):
        try:
            mm = int(self.cmd_mm_var.get())
            self.serial.send_command(CMD_DEPLOY, struct.pack('>H', mm))
            self.log.append(f"命令: 释放 → {mm}mm")
        except ValueError:
            self.log.append("错误: 位置必须是数字")

    def _cmd_retract(self):
        try:
            val = self.cmd_mm_var.get().strip()
            mm = 0xFFFF if val.upper() == 'FULL' else int(val)
            self.serial.send_command(CMD_RETRACT, struct.pack('>H', mm))
            self.log.append(f"命令: 回收 → {val}mm")
        except ValueError:
            self.log.append("错误: 位置必须是数字或 FULL")

    def _cmd_capture(self):
        flags = 0
        if self.cam_left_var.get():  flags |= CAP_FLAG_LEFT
        if self.cam_right_var.get(): flags |= CAP_FLAG_RIGHT
        if self.cam_sstv_var.get():  flags |= CAP_FLAG_SSTV_TX
        self.serial.send_command(CMD_CAPTURE, bytes([flags]))
        side = []
        if flags & CAP_FLAG_LEFT:  side.append('L')
        if flags & CAP_FLAG_RIGHT: side.append('R')
        sstv = '+SSTV' if flags & CAP_FLAG_SSTV_TX else ''
        self.log.append(f"命令: 拍照 {'+'.join(side)} {sstv}")

    def _cmd_ping(self):
        self.serial.send_command(CMD_PING)
        self.log.append("命令: PING")

    def _cmd_reset(self):
        if messagebox.askyesno("确认", "确定要远程复位主星吗?"):
            self.serial.send_command(CMD_RESET)
            self.log.append("命令: RESET (主星将在1秒后重启)")

    def _cmd_csv(self):
        if self.csv_file:
            self.csv_file.close()
            self.csv_file = None
            self.csv_writer = None
            self.log.append("CSV 日志已停止")
            return

        path = filedialog.asksaveasfilename(
            defaultextension='.csv',
            filetypes=[('CSV 文件', '*.csv')],
            initialfile=f"telemetry_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        )
        if path:
            self.csv_file = open(path, 'w', newline='', encoding='utf-8')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                'timestamp', 'busV_V', 'current_mA', 'power_mW',
                'accelX_g', 'accelY_g', 'accelZ_g',
                'gyroZ_dps', 'pressure_hPa', 'temp_C', 'heading_deg',
                'subL_rssi', 'subR_rssi', 'servo_mm', 'flags', 'power_state'
            ])
            self.log.append(f"CSV 日志: {os.path.basename(path)}")

    # ── GUI Refresh ──────────────────────────────────────────────────

    def _refresh_gui(self):
        snap = self.store.get_snapshot()
        t = snap['telem']

        # Main power
        self.g_main_v.set(t.bus_voltage)
        self.g_main_i.set(t.current)
        self.g_main_p.set(t.power)

        # Attitude
        self.g_ax.set(t.accel_x)
        self.g_ay.set(t.accel_y)
        self.g_az.set(t.accel_z)
        self.g_gz.set(t.gyro_z)

        # Environment
        self.g_press.set(t.pressure)
        self.g_temp.set(t.temperature)
        self.g_head.set(t.heading)
        self.g_servo.set(t.servo_pos_mm)

        # Sub-stars
        self.ind_l.set(snap['subl_online'], CLR['normal'] if snap['subl_online'] else CLR['text_dim'])
        self.ind_r.set(snap['subr_online'], CLR['normal'] if snap['subr_online'] else CLR['text_dim'])
        self.g_sub_l.set(snap['subl_voltage'] if snap['subl_voltage'] > 0 else 0)
        self.g_sub_r.set(snap['subr_voltage'] if snap['subr_voltage'] > 0 else 0)
        self.g_sub_l_rssi.set(snap['subl_rssi'])
        self.g_sub_r_rssi.set(snap['subr_rssi'])

        # Power state
        pstate = snap['power_state']
        state_colors = {
            'NORMAL': CLR['normal'], 'WARNING': CLR['warning'],
            'CRITICAL': CLR['alarm'], 'EMERGENCY': CLR['alarm']
        }
        self.power_label.configure(
            text=f"状态: {pstate}",
            fg=state_colors.get(pstate, CLR['text_dim'])
        )

        # Connection
        if snap['connected']:
            self.conn_label.configure(text="● 已连接", fg=CLR['normal'])
        else:
            self.conn_label.configure(text="● 未连接", fg=CLR['text_dim'])

        # Status bar
        self.stats_var.set(
            f"收包:{snap['packets_rx']}  发:{snap['packets_tx']}  "
            f"CRC错:{snap['crc_errors']}  更新:{snap['last_update']}"
        )

        # CSV logging
        if self.csv_writer and snap['last_update']:
            self.csv_writer.writerow([
                datetime.now().isoformat(),
                f"{t.bus_voltage:.2f}", f"{t.current:.0f}", f"{t.power:.0f}",
                f"{t.accel_x:.4f}", f"{t.accel_y:.4f}", f"{t.accel_z:.4f}",
                f"{t.gyro_z:.1f}", f"{t.pressure:.1f}", f"{t.temperature:.1f}",
                f"{t.heading:.1f}",
                snap['subl_rssi'], snap['subr_rssi'],
                t.servo_pos_mm, f"0x{t.flags:02x}", pstate
            ])

        # Feed recent log lines to log widget (rate-limited)
        if snap['last_update']:
            recent = self.store.log_lines[-3:]  # Last 3 lines
            for ts, msg in recent:
                if not hasattr(self, '_last_log_ts') or ts != self._last_log_ts:
                    pass  # Log already appended by serial thread
            self.store.log_lines = self.store.log_lines[-50:]  # Trim

        self.root.after(self._refresh_interval, self._refresh_gui)

    def _on_close(self):
        self.serial.stop()
        if self.csv_file:
            self.csv_file.close()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


# ═════════════════════════════════════════════════════════════════════════
# Main
# ═════════════════════════════════════════════════════════════════════════
if __name__ == '__main__':
    app = GroundStation()
    app.run()
