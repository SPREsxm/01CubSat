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
import math
import time
import csv
import struct
import threading
import tkinter as tk
from tkinter import ttk, messagebox, filedialog, simpledialog
from datetime import datetime
from pathlib import Path

# ── Windows DPI 感知 (解决字体模糊) ────────────────────────────────
if sys.platform == 'win32':
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(2)  # PerMonitorAware v2
    except Exception:
        pass

# Add script directory to path for local imports
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from protocol import (
    PROTO_SYNC, build_frame, parse_frame, TelemetryFast,
    MSG_TELEM_FAST, MSG_TELEM_SLOW, MSG_STATUS_CHANGE, MSG_ACK, MSG_IMG_META,
    CMD_DEPLOY, CMD_RETRACT, CMD_CAPTURE, CMD_POWER_MODE, CMD_PING, CMD_RESET,
    CAP_FLAG_LEFT, CAP_FLAG_RIGHT, CAP_FLAG_SSTV_TX, CAP_FLAG_HIGHRES,
    STAT_LOW_BATT, STAT_CAM_ACTIVE, STAT_SERVO_MOVING, STAT_SSTV_TX,
    STAT_WIFI_UP, STAT_EMERGENCY,
    LoRaInterface
)

from cubesat_view_3d import CubeSatView3D
from sstv_decoder import SSTVDecoder
from audio_capture import AudioCapture
from stereo_ranging import StereoWindow


# ═════════════════════════════════════════════════════════════════════════
# Color Scheme — Industrial Dark Theme
# ═════════════════════════════════════════════════════════════════════════
CLR = {
    'bg':          '#101316',   # 主背景
    'panel':       '#181d22',   # 面板背景
    'panel_alt':   '#20262d',   # 次级面板
    'border':      '#333b44',   # 边框
    'text':        '#e6edf3',   # 正文
    'text_dim':    '#8a949e',   # 暗文字
    'accent':      '#42f5b3',   # 强调绿
    'accent_dim':  '#18a979',   # 暗绿
    'normal':      '#30d158',   # 正常状态
    'warning':     '#ffb020',   # 警告状态
    'alarm':       '#ff4d5e',   # 告警状态
    'value':       '#ffffff',   # 数值高亮
    'heading':     '#79b8ff',   # 标题蓝
    'violet':      '#c792ea',   # 辅助色
    'grid':        '#2f3740',   # 网格/分隔线
    'btn_bg':      '#242b33',   # 按钮背景
    'btn_fg':      '#e6edf3',   # 按钮文字
    'btn_active':  '#42f5b3',   # 按钮激活
    'log_bg':      '#0b0f14',   # 日志背景
    'status_bg':   '#151a20',   # 状态栏背景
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
                'log_lines':    list(self.log_lines),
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

    def connect(self, port: str, baud: int = 115200) -> bool:
        try:
            self.lora = LoRaInterface(port, baud)
            self._port = port
            self._running = True     # 唤醒线程 (断开后被设为 False)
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
        while True:  # 永不退出 — 断开后休眠, 重连后恢复
            if not self._running or not self.lora:
                time.sleep(0.2)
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
        if msg_type == MSG_TELEM_FAST and len(payload) >= 25:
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
        tk.Label(self, text=label, font=('Consolas', 10), fg=CLR['text_dim'],
                 bg=CLR['panel'], anchor='w').pack(fill=tk.X, padx=8, pady=(6, 0))

        # Value
        self.value_var = tk.StringVar(value='--')
        tk.Label(self, textvariable=self.value_var,
                 font=('Consolas', 26, 'bold'), fg=fg, bg=CLR['panel'],
                 anchor='e', width=width).pack(fill=tk.X, padx=8)

        # Unit
        if unit:
            tk.Label(self, text=unit, font=('Consolas', 9), fg=CLR['text_dim'],
                     bg=CLR['panel'], anchor='e').pack(fill=tk.X, padx=8, pady=(0, 6))

        self.pack_propagate(False)

    def set(self, value: float):
        fmt = f"{{:.{self.decimals}f}}"
        self.value_var.set(fmt.format(value))


class Panel(tk.Frame):
    """Framed section used by the ground station console."""
    def __init__(self, parent, title: str, subtitle: str = ""):
        super().__init__(parent, bg=CLR['panel'], relief=tk.FLAT,
                         highlightbackground=CLR['border'], highlightthickness=1)

        header = tk.Frame(self, bg=CLR['panel'])
        header.pack(fill=tk.X, padx=10, pady=(8, 2))

        tk.Label(header, text=title, font=('Consolas', 10, 'bold'),
                 fg=CLR['heading'], bg=CLR['panel']).pack(side=tk.LEFT)
        if subtitle:
            tk.Label(header, text=subtitle, font=('Consolas', 8),
                     fg=CLR['text_dim'], bg=CLR['panel']).pack(side=tk.RIGHT)


class MetricTrend(tk.Frame):
    """Metric tile with a compact live trend line."""
    def __init__(self, parent, label: str, unit: str = "", decimals: int = 1,
                 color: str = CLR['accent'], width: int = 160, height: int = 76,
                 history_len: int = 48):
        super().__init__(parent, width=width, height=height, bg=CLR['panel_alt'],
                         highlightbackground=CLR['border'], highlightthickness=1)
        self.decimals = decimals
        self.unit = unit
        self.color = color
        self.history_len = history_len
        self.history = []
        self.pack_propagate(False)

        top = tk.Frame(self, bg=CLR['panel_alt'])
        top.pack(fill=tk.X, padx=8, pady=(6, 0))
        tk.Label(top, text=label, font=('Consolas', 8),
                 fg=CLR['text_dim'], bg=CLR['panel_alt']).pack(side=tk.LEFT)
        self.value_var = tk.StringVar(value='--')
        tk.Label(top, textvariable=self.value_var, font=('Consolas', 11, 'bold'),
                 fg=CLR['value'], bg=CLR['panel_alt']).pack(side=tk.RIGHT)

        self.canvas = tk.Canvas(self, height=30, bg=CLR['panel_alt'],
                                highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=8, pady=(2, 6))

    def set(self, value: float):
        fmt = f"{{:.{self.decimals}f}}"
        self.value_var.set(f"{fmt.format(value)}{self.unit}")
        self.history.append(float(value))
        if len(self.history) > self.history_len:
            self.history = self.history[-self.history_len:]
        self._draw()

    def _draw(self):
        self.canvas.delete('all')
        w = max(self.canvas.winfo_width(), 120)
        h = max(self.canvas.winfo_height(), 30)
        self.canvas.create_line(0, h - 1, w, h - 1, fill=CLR['grid'])
        if len(self.history) < 2:
            return

        lo = min(self.history)
        hi = max(self.history)
        span = hi - lo if hi != lo else 1.0
        step = w / max(len(self.history) - 1, 1)
        pts = []
        for i, value in enumerate(self.history):
            x = i * step
            y = h - 3 - ((value - lo) / span) * (h - 8)
            pts.extend([x, y])
        self.canvas.create_line(*pts, fill=self.color, width=2, smooth=True)


class FlagIndicator(tk.Frame):
    """Compact telemetry flag indicator."""
    def __init__(self, parent, label: str):
        super().__init__(parent, bg=CLR['panel'])
        self.canvas = tk.Canvas(self, width=14, height=14,
                                bg=CLR['panel'], highlightthickness=0)
        self.dot = self.canvas.create_oval(3, 3, 11, 11,
                                           fill=CLR['text_dim'], outline='')
        self.canvas.pack(side=tk.LEFT, padx=(0, 5))
        self.label = tk.Label(self, text=label, font=('Consolas', 9),
                              fg=CLR['text_dim'], bg=CLR['panel'])
        self.label.pack(side=tk.LEFT)

    def set(self, active: bool, color: str = CLR['normal']):
        self.canvas.itemconfig(self.dot, fill=color if active else CLR['grid'])
        self.label.configure(fg=CLR['text'] if active else CLR['text_dim'])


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
# Audio Device Selection Dialog
# ═════════════════════════════════════════════════════════════════════════
class AudioDeviceDialog(tk.Toplevel):
    """音频输入设备选择对话框"""
    def __init__(self, parent):
        super().__init__(parent)
        self.title("选择音频输入设备")
        self.configure(bg=CLR['bg'])
        self.geometry("520x380")
        self.resizable(False, False)
        self.transient(parent)
        self.grab_set()

        self.result = None  # 设备索引 或 None(默认)

        tk.Label(self, text="选择音频输入设备", font=('Consolas', 11, 'bold'),
                 fg=CLR['heading'], bg=CLR['bg']).pack(pady=(12, 4))

        tk.Label(self, text="SDRSharp 输出 → VB-Cable → 地面站接收 SSTV 音频",
                 font=('Consolas', 9), fg=CLR['text_dim'], bg=CLR['bg']).pack()

        # 设备列表
        list_frame = tk.Frame(self, bg=CLR['panel'],
                              highlightbackground=CLR['border'], highlightthickness=1)
        list_frame.pack(fill=tk.BOTH, expand=True, padx=12, pady=8)

        self._listbox = tk.Listbox(list_frame, bg=CLR['log_bg'], fg=CLR['text'],
                                    font=('Consolas', 10), selectbackground=CLR['border'],
                                    selectforeground=CLR['value'], relief=tk.FLAT,
                                    highlightthickness=0, height=8)
        self._listbox.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=2, pady=2)

        sb = tk.Scrollbar(list_frame, bg=CLR['panel'], troughcolor=CLR['bg'])
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self._listbox.configure(yscrollcommand=sb.set)
        sb.configure(command=self._listbox.yview)

        # 填充设备
        self._devices = AudioCapture.list_devices()
        self._listbox.insert(tk.END, "  [默认]  系统默认输入设备 (麦克风/立体声混音)")
        vb_idx = None
        for i, d in enumerate(self._devices):
            label = f"  [{d.index}]  {d.name}  ({d.channels}ch, {d.sample_rate:.0f}Hz)"
            self._listbox.insert(tk.END, label)
            if 'cable' in d.name.lower() or 'vb-audio' in d.name.lower():
                self._listbox.itemconfigure(i + 1, fg=CLR['accent'])
                if vb_idx is None:
                    vb_idx = i + 1

        # 自动选中 VB-Cable
        if vb_idx is not None:
            self._listbox.selection_set(vb_idx)
            self._listbox.see(vb_idx)
        else:
            self._listbox.selection_set(0)

        self._listbox.bind('<Double-Button-1>', lambda e: self._confirm())

        # 按钮
        btn_frame = tk.Frame(self, bg=CLR['bg'])
        btn_frame.pack(pady=(0, 12))

        CommandButton(btn_frame, "确认", self._confirm, 8).pack(side=tk.LEFT, padx=4)
        CommandButton(btn_frame, "取消", self._cancel, 8).pack(side=tk.LEFT, padx=4)

        self.protocol("WM_DELETE_WINDOW", self._cancel)
        self.wait_window()

    def _confirm(self):
        sel = self._listbox.curselection()
        if sel and sel[0] == 0:
            self.result = None  # 默认设备
        elif sel and sel[0] > 0:
            idx = sel[0] - 1
            if idx < len(self._devices):
                self.result = self._devices[idx].index
        else:
            self.result = None
        self.destroy()

    def _cancel(self):
        self.result = None
        self.destroy()


# ═════════════════════════════════════════════════════════════════════════
# Main Application
# ═════════════════════════════════════════════════════════════════════════
class GroundStation:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("1U CubeSat 地面站 — 绳系卫星 v0.2")
        self.root.configure(bg=CLR['bg'])
        self.root.geometry("1360x900")
        self.root.minsize(1120, 760)

        # 全局默认字体 (Consolas 在 Windows 上清晰, 10pt 可读性好)
        self.root.option_add('*Font', ('Consolas', 10))
        self._style_ttk()

        # Data store
        self.store = TelemetryStore()

        # Serial thread
        self.serial = SerialThread(self.store)
        self.serial.start()

        # CSV log file
        self.csv_file = None
        self.csv_writer = None
        self._last_store_log_count = 0

        # Stereo capture state
        self.stereo_capturing = False
        self.stereo_images = []       # [right_img, left_img]
        self.stereo_audio = None      # AudioCapture instance
        self.stereo_sstv = None       # SSTVDecoder instance
        self.stereo_timer = None      # after() timer ID for process loop

        # Build UI
        self._build_ui()

        # Start GUI refresh
        self._refresh_interval = 200  # 5Hz
        self._refresh_gui()

        # Clean shutdown
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    # ── UI Construction ──────────────────────────────────────────────

    def _style_ttk(self):
        style = ttk.Style(self.root)
        try:
            style.theme_use('clam')
        except tk.TclError:
            pass
        style.configure('TCombobox',
                        fieldbackground=CLR['btn_bg'],
                        background=CLR['btn_bg'],
                        foreground=CLR['value'],
                        arrowcolor=CLR['accent'],
                        bordercolor=CLR['border'],
                        lightcolor=CLR['border'],
                        darkcolor=CLR['border'])
        style.map('TCombobox',
                  fieldbackground=[('readonly', CLR['btn_bg'])],
                  foreground=[('readonly', CLR['value'])])

    def _build_ui(self):
        # ── Mission Bar ──────────────────────────────────────────────
        title_frame = tk.Frame(self.root, bg=CLR['status_bg'], height=42)
        title_frame.pack(fill=tk.X)
        title_frame.pack_propagate(False)

        tk.Label(title_frame, text="1U CubeSat Ground Station",
                 font=('Consolas', 14, 'bold'), fg=CLR['value'],
                 bg=CLR['status_bg']).pack(side=tk.LEFT, padx=(14, 8))
        tk.Label(title_frame, text="绳系卫星遥测 / SSTV / 双目测距控制台",
                 font=('Consolas', 9), fg=CLR['text_dim'],
                 bg=CLR['status_bg']).pack(side=tk.LEFT)

        self.clock_var = tk.StringVar(value=datetime.now().strftime("%H:%M:%S"))
        tk.Label(title_frame, textvariable=self.clock_var,
                 font=('Consolas', 10), fg=CLR['text_dim'],
                 bg=CLR['status_bg']).pack(side=tk.RIGHT, padx=(10, 14))
        self.conn_label = tk.Label(title_frame, text="● 未连接",
                                   font=('Consolas', 10, 'bold'),
                                   fg=CLR['text_dim'], bg=CLR['status_bg'])
        self.conn_label.pack(side=tk.RIGHT, padx=12)

        # ── Command Deck ─────────────────────────────────────────────
        cmd = tk.Frame(self.root, bg=CLR['panel'],
                       highlightbackground=CLR['border'], highlightthickness=1)
        cmd.pack(fill=tk.X, padx=8, pady=(8, 6))

        row_a = tk.Frame(cmd, bg=CLR['panel'])
        row_a.pack(fill=tk.X, padx=10, pady=(8, 4))
        row_b = tk.Frame(cmd, bg=CLR['panel'])
        row_b.pack(fill=tk.X, padx=10, pady=(0, 8))

        tk.Label(row_a, text="LINK", font=('Consolas', 9, 'bold'),
                 fg=CLR['heading'], bg=CLR['panel']).pack(side=tk.LEFT, padx=(0, 10))
        tk.Label(row_a, text="串口", font=('Consolas', 9),
                 fg=CLR['text_dim'], bg=CLR['panel']).pack(side=tk.LEFT, padx=(0, 4))
        self.cmd_port_var = tk.StringVar(value='')
        self.cbo_port = ttk.Combobox(row_a, textvariable=self.cmd_port_var,
                                      width=14, font=('Consolas', 9))
        self.cbo_port.pack(side=tk.LEFT, padx=2)
        self._refresh_ports()
        self.cbo_port.bind('<Button-1>', lambda e: self._refresh_ports())

        CommandButton(row_a, "连接", self._cmd_connect, 6).pack(side=tk.LEFT, padx=3)
        CommandButton(row_a, "断开", self._cmd_disconnect, 6).pack(side=tk.LEFT, padx=3)
        CommandButton(row_a, "刷新", self._refresh_ports, 6).pack(side=tk.LEFT, padx=3)

        tk.Label(row_a, text="MISSION", font=('Consolas', 9, 'bold'),
                 fg=CLR['violet'], bg=CLR['panel']).pack(side=tk.LEFT, padx=(20, 10))
        CommandButton(row_a, "PING", self._cmd_ping, 6).pack(side=tk.LEFT, padx=3)
        CommandButton(row_a, "RESET", self._cmd_reset, 7).pack(side=tk.LEFT, padx=3)
        CommandButton(row_a, "存CSV", self._cmd_csv, 7).pack(side=tk.LEFT, padx=3)

        tk.Label(row_b, text="TETHER", font=('Consolas', 9, 'bold'),
                 fg=CLR['warning'], bg=CLR['panel']).pack(side=tk.LEFT, padx=(0, 10))
        self.cmd_mm_var = tk.StringVar(value='150')
        CommandButton(row_b, "释放", self._cmd_deploy, 7).pack(side=tk.LEFT, padx=3)
        tk.Entry(row_b, textvariable=self.cmd_mm_var, width=7,
                 font=('Consolas', 9), bg=CLR['btn_bg'], fg=CLR['value'],
                 insertbackground=CLR['value'], relief=tk.FLAT).pack(side=tk.LEFT, padx=3, ipady=3)
        tk.Label(row_b, text="mm", font=('Consolas', 8),
                 fg=CLR['text_dim'], bg=CLR['panel']).pack(side=tk.LEFT, padx=(0, 10))
        CommandButton(row_b, "回收", self._cmd_retract, 7).pack(side=tk.LEFT, padx=3)

        tk.Label(row_b, text="CAMERA", font=('Consolas', 9, 'bold'),
                 fg=CLR['heading'], bg=CLR['panel']).pack(side=tk.LEFT, padx=(22, 10))
        self.cam_left_var = tk.BooleanVar(value=True)
        self.cam_right_var = tk.BooleanVar(value=True)
        self.cam_sstv_var = tk.BooleanVar(value=True)
        for text, var, fg in (
            ("L", self.cam_left_var, CLR['text']),
            ("R", self.cam_right_var, CLR['text']),
            ("SSTV", self.cam_sstv_var, CLR['accent']),
        ):
            tk.Checkbutton(row_b, text=text, variable=var,
                           font=('Consolas', 8), bg=CLR['panel'], fg=fg,
                           selectcolor=CLR['btn_bg'], activebackground=CLR['panel'],
                           activeforeground=CLR['accent']).pack(side=tk.LEFT, padx=2)
        CommandButton(row_b, "拍照", self._cmd_capture, 7).pack(side=tk.LEFT, padx=3)
        CommandButton(row_b, "立体拍照", self._cmd_stereo_capture, 10).pack(side=tk.LEFT, padx=3)

        # ── Main Console ─────────────────────────────────────────────
        main = tk.Frame(self.root, bg=CLR['bg'])
        main.pack(fill=tk.BOTH, expand=True, padx=8)
        main.grid_columnconfigure(0, weight=2, uniform='main')
        main.grid_columnconfigure(1, weight=3, uniform='main')
        main.grid_columnconfigure(2, weight=2, uniform='main')
        main.grid_rowconfigure(0, weight=1)

        power = Panel(main, "主星电源", "BUS / LOAD")
        power.grid(row=0, column=0, sticky='nsew', padx=(0, 4), pady=(0, 6))
        power_metrics = tk.Frame(power, bg=CLR['panel'])
        power_metrics.pack(fill=tk.X, padx=8, pady=(4, 8))
        self.g_main_v = GaugeFrame(power_metrics, "总线电压", "V", width=9, fg=CLR['value'])
        self.g_main_v.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=3)
        self.g_main_i = GaugeFrame(power_metrics, "电流", "mA", width=9, fg=CLR['accent'])
        self.g_main_i.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=3)
        self.g_main_p = GaugeFrame(power_metrics, "功率", "mW", width=9, fg=CLR['heading'])
        self.g_main_p.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=3)

        trend_grid = tk.Frame(power, bg=CLR['panel'])
        trend_grid.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))
        trend_grid.grid_columnconfigure(0, weight=1)
        trend_grid.grid_columnconfigure(1, weight=1)
        self.tr_bus_v = MetricTrend(trend_grid, "VOLT", "V", 2, CLR['accent'])
        self.tr_bus_v.grid(row=0, column=0, sticky='ew', padx=3, pady=3)
        self.tr_current = MetricTrend(trend_grid, "CURRENT", "mA", 0, CLR['heading'])
        self.tr_current.grid(row=0, column=1, sticky='ew', padx=3, pady=3)
        self.tr_temp = MetricTrend(trend_grid, "TEMP", "°C", 1, CLR['warning'])
        self.tr_temp.grid(row=1, column=0, sticky='ew', padx=3, pady=3)
        self.tr_servo = MetricTrend(trend_grid, "SERVO", "mm", 0, CLR['violet'])
        self.tr_servo.grid(row=1, column=1, sticky='ew', padx=3, pady=3)

        sub = Panel(power, "伴星链路", "L / R")
        sub.pack(fill=tk.X, padx=8, pady=(0, 8))
        sub_body = tk.Frame(sub, bg=CLR['panel'])
        sub_body.pack(fill=tk.X, padx=8, pady=(4, 8))
        left_sub = tk.Frame(sub_body, bg=CLR['panel'])
        left_sub.pack(fill=tk.X, pady=2)
        self.ind_l = StatusIndicator(left_sub, "伴星 L")
        self.g_sub_l = GaugeFrame(left_sub, "电压", "V", width=7, fg=CLR['accent'])
        self.g_sub_l.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=3)
        self.g_sub_l_rssi = GaugeFrame(left_sub, "RSSI", "dB", width=7, fg=CLR['text_dim'], decimals=0)
        self.g_sub_l_rssi.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=3)

        right_sub = tk.Frame(sub_body, bg=CLR['panel'])
        right_sub.pack(fill=tk.X, pady=2)
        self.ind_r = StatusIndicator(right_sub, "伴星 R")
        self.g_sub_r = GaugeFrame(right_sub, "电压", "V", width=7, fg=CLR['accent'])
        self.g_sub_r.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=3)
        self.g_sub_r_rssi = GaugeFrame(right_sub, "RSSI", "dB", width=7, fg=CLR['text_dim'], decimals=0)
        self.g_sub_r_rssi.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=3)

        attitude = Panel(main, "姿态解算", "ROLL / PITCH / YAW")
        attitude.grid(row=0, column=1, sticky='nsew', padx=4, pady=(0, 6))
        att_tools = tk.Frame(attitude, bg=CLR['panel'])
        att_tools.pack(fill=tk.X, padx=10, pady=(2, 4))
        tk.Label(att_tools, text="3D 线框姿态视图",
                 font=('Consolas', 9), fg=CLR['text_dim'],
                 bg=CLR['panel']).pack(side=tk.LEFT)
        CommandButton(att_tools, "复位", lambda: self.view_3d.reset_attitude(), 6).pack(side=tk.RIGHT)
        self.view_3d = CubeSatView3D(attitude, width=500, height=360)
        self.view_3d.pack(padx=10, pady=(0, 10), fill=tk.BOTH, expand=True)

        env = Panel(main, "环境与状态", "PAYLOAD HEALTH")
        env.grid(row=0, column=2, sticky='nsew', padx=(4, 0), pady=(0, 6))
        env_metrics = tk.Frame(env, bg=CLR['panel'])
        env_metrics.pack(fill=tk.X, padx=8, pady=(4, 8))
        self.g_press = GaugeFrame(env_metrics, "气压", "hPa", width=8, fg=CLR['accent'], decimals=1)
        self.g_press.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=3)
        self.g_temp = GaugeFrame(env_metrics, "温度", "°C", width=8, fg=CLR['value'], decimals=1)
        self.g_temp.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=3)
        self.g_head = GaugeFrame(env_metrics, "航向", "°", width=8, fg=CLR['heading'], decimals=1)
        self.g_head.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=3)

        servo_row = tk.Frame(env, bg=CLR['panel'])
        servo_row.pack(fill=tk.X, padx=8, pady=(0, 8))
        self.g_servo = GaugeFrame(servo_row, "舵机位置", "mm", width=8, fg=CLR['warning'], decimals=0)
        self.g_servo.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=3)
        self.power_label = tk.Label(servo_row, text="状态: NORMAL",
                                    font=('Consolas', 10, 'bold'),
                                    fg=CLR['normal'], bg=CLR['panel'])
        self.power_label.pack(side=tk.LEFT, padx=8)

        flags = Panel(env, "状态旗标", "FLAGS")
        flags.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 8))
        flags_body = tk.Frame(flags, bg=CLR['panel'])
        flags_body.pack(fill=tk.BOTH, expand=True, padx=10, pady=(4, 8))
        self.flag_widgets = {
            'low_batt': FlagIndicator(flags_body, "低电压"),
            'cam': FlagIndicator(flags_body, "相机工作"),
            'servo': FlagIndicator(flags_body, "舵机运动"),
            'sstv': FlagIndicator(flags_body, "SSTV 发射"),
            'wifi': FlagIndicator(flags_body, "WiFi 在线"),
            'emergency': FlagIndicator(flags_body, "应急模式"),
        }
        for i, widget in enumerate(self.flag_widgets.values()):
            widget.grid(row=i // 2, column=i % 2, sticky='w', padx=6, pady=5)

        # ── Media and Event Log ──────────────────────────────────────
        bottom = tk.Frame(self.root, bg=CLR['bg'])
        bottom.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 6))
        bottom.grid_columnconfigure(0, weight=3)
        bottom.grid_columnconfigure(1, weight=2)
        bottom.grid_rowconfigure(0, weight=1)

        sstv = Panel(bottom, "SSTV 图像预览", "RIGHT / LEFT")
        sstv.grid(row=0, column=0, sticky='nsew', padx=(0, 4))
        previews = tk.Frame(sstv, bg=CLR['panel'])
        previews.pack(fill=tk.BOTH, expand=True, padx=8, pady=(4, 8))
        previews.grid_columnconfigure(0, weight=1)
        previews.grid_columnconfigure(1, weight=1)

        prev_r = tk.Frame(previews, bg=CLR['panel'])
        prev_r.grid(row=0, column=0, sticky='nsew', padx=4)
        tk.Label(prev_r, text="R 右图", font=('Consolas', 9, 'bold'),
                 fg=CLR['heading'], bg=CLR['panel']).pack(anchor='w')
        self.cv_sstv_l = tk.Canvas(prev_r, width=320, height=240,
                                   bg=CLR['log_bg'], highlightthickness=1,
                                   highlightbackground=CLR['border'])
        self.cv_sstv_l.pack(fill=tk.BOTH, expand=True, pady=(4, 0))

        prev_l = tk.Frame(previews, bg=CLR['panel'])
        prev_l.grid(row=0, column=1, sticky='nsew', padx=4)
        tk.Label(prev_l, text="L 左图", font=('Consolas', 9, 'bold'),
                 fg=CLR['accent'], bg=CLR['panel']).pack(anchor='w')
        self.cv_sstv_r = tk.Canvas(prev_l, width=320, height=240,
                                   bg=CLR['log_bg'], highlightthickness=1,
                                   highlightbackground=CLR['border'])
        self.cv_sstv_r.pack(fill=tk.BOTH, expand=True, pady=(4, 0))
        self._sstv_tk_l = None
        self._sstv_tk_r = None
        self._clear_sstv_preview()

        log_panel = Panel(bottom, "事件日志", "SERIAL / COMMAND")
        log_panel.grid(row=0, column=1, sticky='nsew', padx=(4, 0))
        self.log = LogWindow(log_panel, max_lines=16)
        self.log.pack(fill=tk.BOTH, expand=True, padx=8, pady=(4, 8))

        # ── Status Bar ───────────────────────────────────────────────
        status_frame = tk.Frame(self.root, bg=CLR['status_bg'], height=24)
        status_frame.pack(fill=tk.X, side=tk.BOTTOM)
        status_frame.pack_propagate(False)

        self.status_var = tk.StringVar(value="就绪")
        tk.Label(status_frame, textvariable=self.status_var,
                 font=('Consolas', 8), fg=CLR['text_dim'],
                 bg=CLR['status_bg']).pack(side=tk.LEFT, padx=8)

        self.stats_var = tk.StringVar(value="收包:0  发包:0  CRC错:0")
        tk.Label(status_frame, textvariable=self.stats_var,
                 font=('Consolas', 8), fg=CLR['text_dim'],
                 bg=CLR['status_bg']).pack(side=tk.RIGHT, padx=8)

        self.log.append("=== 1U CubeSat 地面站启动 ===")
        self.log.append("就绪 — 请连接 COM 端口")

    # ── Commands ─────────────────────────────────────────────────────

    def _cmd_connect(self):
        port = self.cmd_port_var.get().strip()
        if not port:
            messagebox.showwarning("未选择", "请先选择一个串口")
            return
        if self.store.connected:
            messagebox.showinfo("已连接", f"已经连接到 {port}")
            return
        if self.serial.connect(port):
            self.view_3d.reset_attitude()  # 姿态复位
            self.log.append(f"连接成功: {port}")
        else:
            self.log.append(f"连接失败: {port}")

    def _refresh_ports(self, event=None):
        """自动检测可用串口并更新下拉列表"""
        ports = []

        # 方法1: pyserial 自动检测
        try:
            import serial.tools.list_ports
            detected = list(serial.tools.list_ports.comports())
            ports = [p.device for p in detected]
        except ImportError:
            pass  # pyserial 未安装, 用兜底列表
        except Exception:
            pass

        # 方法2: 兜底 — Windows 常见串口 (COM1-COM16)
        if not ports and sys.platform == 'win32':
            ports = [f'COM{i}' for i in range(1, 17)]

        # 方法3: Linux 常见串口
        if not ports and sys.platform != 'win32':
            ports = ['/dev/ttyUSB0', '/dev/ttyUSB1', '/dev/ttyACM0', '/dev/ttyACM1',
                     '/dev/ttyS0', '/dev/ttyS1']

        if not ports:
            ports = ['(手动输入)']

        self.cbo_port['values'] = ports

        # 自动选择第一个真实串口
        current = self.cmd_port_var.get()
        if current not in ports:
            real = [p for p in ports if 'COM' in p.upper() or 'tty' in p.lower()]
            if real:
                self.cmd_port_var.set(real[0])
            elif ports and ports[0] != '(手动输入)':
                self.cmd_port_var.set(ports[0])
            else:
                self.cmd_port_var.set('COM3')  # 最常见默认值

    def _cmd_disconnect(self):
        self.serial.disconnect()
        self.view_3d.reset_attitude()  # 姿态复位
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

    # ── Stereo Capture ────────────────────────────────────────────────

    def _cmd_stereo_capture(self):
        """立体拍照: 发送 L+R+SSTV 命令, 启动音频采集和解码"""
        if self.stereo_capturing:
            self.log.append("立体拍照: 已在采集中, 请等待完成")
            return

        # 发送立体拍照命令
        flags = CAP_FLAG_LEFT | CAP_FLAG_RIGHT | CAP_FLAG_SSTV_TX
        self.serial.send_command(CMD_CAPTURE, bytes([flags]))
        self.log.append("命令: 立体拍照 L+R+SSTV (预计 ~75s)")

        # 音频设备选择对话框
        try:
            self.stereo_sstv = SSTVDecoder(sample_rate=48000)
            self.stereo_images = []

            # 弹出设备选择对话框
            dlg = AudioDeviceDialog(self.root)
            dev_id = dlg.result  # None=默认, int=设备索引
            if dev_id is not None:
                devices = AudioCapture.list_devices()
                dev_label = f"[{dev_id}]"
                for d in devices:
                    if d.index == dev_id:
                        dev_label = f"[{d.index}] {d.name}"
                        break
            else:
                dev_label = "默认设备"

            self.stereo_audio = AudioCapture(sample_rate=48000, device=dev_id)
            self.stereo_audio.start()
            self.stereo_capturing = True

            self.status_var.set(f"采集中... 音频: {dev_label}")
            self.log.append(f"立体拍照: 音频采集已启动 ({dev_label}), 等待 SSTV 前导音...")

            # 启动处理循环 (100ms 间隔)
            self._stereo_process_loop()

        except ImportError as e:
            self.log.append(f"立体拍照 错误: {e}")
            messagebox.showerror("缺少依赖",
                                 "需要 sounddevice 库。请执行:\n"
                                 "pip install sounddevice")
        except Exception as e:
            self.log.append(f"立体拍照 错误: {e}")
            messagebox.showerror("音频错误", f"无法启动音频采集:\n{e}")

    def _stereo_process_loop(self):
        """立体采集处理循环 (每 100ms 执行一次)"""
        if not self.stereo_capturing:
            return

        try:
            # 从音频缓冲区取样本
            samples = self.stereo_audio.get_samples()
            if samples is not None and len(samples) > 0:
                # 喂入 SSTV 解码器
                img = self.stereo_sstv.feed_samples(samples)
                if img is not None:
                    self.stereo_images.append(img)
                    n = len(self.stereo_images)
                    side = "R(右)" if n == 1 else "L(左)"
                    self.log.append(f"SSTV 解码: {n}/2 完成 — {side} ({img.size})")
                    self.status_var.set(f"SSTV 解码 {n}/2 完成 — {side}")

                    # 实时预览
                    self._show_sstv_preview(img, n)

                    if n >= 2:
                        self._finish_stereo()
                        return

                    # 重置解码器, 准备下一张
                    self.stereo_sstv.reset()

        except Exception as e:
            self.log.append(f"立体采集错误: {e}")
            self._cancel_stereo()
            return

        # 超时保护: 120 秒未完成则取消
        # (通过计数迭代实现: 120s / 0.1s = 1200 次)
        if not hasattr(self, '_stereo_ticks'):
            self._stereo_ticks = 0
        self._stereo_ticks += 1
        if self._stereo_ticks > 1200:
            self.log.append("立体拍照: 超时 (120s), 取消采集")
            self._cancel_stereo()
            return

        # 继续循环
        self.stereo_timer = self.root.after(100, self._stereo_process_loop)

    def _finish_stereo(self):
        """立体采集完成: 停止音频, 弹出测距窗口"""
        self.stereo_capturing = False
        self._stereo_ticks = 0

        # 停止音频
        if self.stereo_audio:
            self.stereo_audio.stop()
            self.stereo_audio = None

        # 取消定时器
        if self.stereo_timer:
            self.root.after_cancel(self.stereo_timer)
            self.stereo_timer = None

        right_img, left_img = self.stereo_images[0], self.stereo_images[1]

        self.log.append(f"立体拍照: 完成 — 已解码 {len(self.stereo_images)} 张 SSTV 图像")
        self.status_var.set("立体拍照完成 — 测距窗口已打开")

        # 弹出测距窗口
        try:
            win = StereoWindow(self.root, left_img, right_img,
                               focal_length=500, baseline=360,
                               calib_path='__default__',
                               title="双目测距 — Stereo Ranging")
            self.log.append("双目测距窗口已打开 — 点击左右图选点后计算距离")
        except Exception as e:
            self.log.append(f"测距窗口错误: {e}")
            messagebox.showerror("窗口错误", f"无法打开测距窗口:\n{e}")

    def _cancel_stereo(self):
        """取消立体采集"""
        self.stereo_capturing = False
        self._stereo_ticks = 0

        if self.stereo_audio:
            self.stereo_audio.stop()
            self.stereo_audio = None

        if self.stereo_timer:
            self.root.after_cancel(self.stereo_timer)
            self.stereo_timer = None

        self.stereo_sstv = None
        self.stereo_images = []
        self._clear_sstv_preview()
        self.status_var.set("立体拍照已取消")
        self.log.append("立体拍照: 已取消")

    def _show_sstv_preview(self, img, num: int):
        """在预览面板显示解码完成的 SSTV 图像"""
        from PIL import Image, ImageTk
        cv = self.cv_sstv_l if num == 1 else self.cv_sstv_r  # 第1张=右图, 第2张=左图
        cv.delete('all')
        # 缩放适配 Canvas (320x240)
        tk_img = ImageTk.PhotoImage(img.resize((320, 240), Image.NEAREST))
        cv.create_image(0, 0, anchor=tk.NW, image=tk_img)
        # 保持引用
        if num == 1:
            self._sstv_tk_l = tk_img
        else:
            self._sstv_tk_r = tk_img
        label = "R (右图)" if num == 1 else "L (左图)"
        cv.create_text(315, 230, text=label, fill='#00e676',
                       font=('Consolas', 9, 'bold'), anchor='se')

    def _clear_sstv_preview(self):
        """清除 SSTV 预览"""
        for cv in (self.cv_sstv_l, self.cv_sstv_r):
            cv.delete('all')
            cv.create_text(160, 120, text="等待 SSTV 信号...",
                          fill=CLR['text_dim'], font=('Consolas', 10))
        self._sstv_tk_l = None
        self._sstv_tk_r = None

    # ── GUI Refresh ──────────────────────────────────────────────────

    def _refresh_gui(self):
        snap = self.store.get_snapshot()
        t = snap['telem']
        self.clock_var.set(datetime.now().strftime("%H:%M:%S"))

        # Main power
        self.g_main_v.set(t.bus_voltage)
        self.g_main_i.set(t.current)
        self.g_main_p.set(t.power)
        self.tr_bus_v.set(t.bus_voltage)
        self.tr_current.set(t.current)

        # 3D Attitude View — compute Euler angles from sensor data
        ax, ay, az = t.accel_x, t.accel_y, t.accel_z
        denom = math.sqrt(ay * ay + az * az)
        roll = math.degrees(math.atan2(ay, az)) if abs(az) > 0.01 else 0.0
        pitch = math.degrees(math.atan2(-ax, denom)) if denom > 0.01 else 0.0
        yaw = t.heading
        gyro = t.gyro_z
        self.view_3d.set_attitude(roll, pitch, yaw, gyro, (ax, ay, az))

        # Environment
        self.g_press.set(t.pressure)
        self.g_temp.set(t.temperature)
        self.g_head.set(t.heading)
        self.g_servo.set(t.servo_pos_mm)
        self.tr_temp.set(t.temperature)
        self.tr_servo.set(t.servo_pos_mm)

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
        # Connection
        if snap['connected']:
            self.conn_label.configure(text="● 已连接", fg=CLR['normal'])
        else:
            self.conn_label.configure(text="● 未连接", fg=CLR['text_dim'])

        # Telemetry flags
        flag_states = {
            'low_batt': (t.is_low_battery, CLR['warning']),
            'cam': (bool(t.flags & STAT_CAM_ACTIVE), CLR['heading']),
            'servo': (bool(t.flags & STAT_SERVO_MOVING), CLR['accent']),
            'sstv': (t.is_sstv_active, CLR['violet']),
            'wifi': (bool(t.flags & STAT_WIFI_UP), CLR['normal']),
            'emergency': (t.is_emergency, CLR['alarm']),
        }
        for key, (active, color) in flag_states.items():
            self.flag_widgets[key].set(active, color)

        self.power_label.configure(
            text=f"状态: {pstate}",
            fg=state_colors.get(pstate, CLR['text_dim'])
        )

        # Status bar
        self.stats_var.set(
            f"收包:{snap['packets_rx']}  发包:{snap['packets_tx']}  "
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

        # Feed serial-thread log lines into the visible log window.
        log_lines = snap.get('log_lines', [])
        if len(log_lines) < self._last_store_log_count:
            self._last_store_log_count = 0
        for ts, msg in log_lines[self._last_store_log_count:]:
            self.log.append(f"[{ts}] {msg}")
        self._last_store_log_count = len(log_lines)

        self.root.after(self._refresh_interval, self._refresh_gui)

    def _on_close(self):
        # Cancel stereo capture if active
        if self.stereo_capturing:
            self._cancel_stereo()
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
