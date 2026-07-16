"""
audio_capture.py — 虚拟声卡音频采集模块

从 SDRSharp 输出 (VB-Cable 虚拟声卡) 采集 FM 解调音频,
供 SSTV 解码器使用。

依赖: sounddevice (pip install sounddevice)
       numpy

工作原理:
  - sounddevice.InputStream 在回调线程中将音频块写入 thread-safe deque
  - 主线程通过 get_samples() 非阻塞取出累积的样本
  - 自动枚举设备, 支持指定设备名/ID

VB-Cable 设备名参考:
  - "CABLE Output (VB-Audio Virtual Cable)"     — Windows
  - "VB-Audio Virtual Cable"                      — 通用
  - "CABLE-A Output" / "CABLE-B Output"          — 多线
"""

import numpy as np
import collections
import threading
from dataclasses import dataclass, field


@dataclass
class AudioDevice:
    """音频设备信息"""
    index: int
    name: str
    channels: int
    sample_rate: float
    is_input: bool = True


class AudioCapture:
    """从虚拟声卡采集音频 (非阻塞, 线程安全)"""

    def __init__(self, sample_rate: int = 48000, device: int | str | None = None,
                 blocksize: int = 0, latency: str = 'low'):
        """初始化音频采集

        Args:
            sample_rate: 采样率 (Hz), SDRSharp 默认 48000
            device: 设备索引 (int)、设备名 (str) 或 None (系统默认)
            blocksize: 音频块大小 (0 = 自动)
            latency: 'low' 或 'high', 影响延迟和稳定性
        """
        self.sample_rate = sample_rate
        self.device = device
        self.blocksize = blocksize
        self.latency = latency

        self._stream = None
        self._running = False
        self._lock = threading.Lock()
        self._deque = collections.deque()
        self._overflow_count = 0

    # ═════════════════════════════════════════════════════════════════════
    # 公开 API
    # ═════════════════════════════════════════════════════════════════════

    def start(self) -> bool:
        """开始音频采集, 返回 True 表示成功"""
        if self._running:
            return True

        try:
            import sounddevice as sd
        except ImportError:
            raise ImportError(
                "sounddevice 未安装。请执行: pip install sounddevice\n"
                "Windows 用户可能还需要: pip install sounddevice --only-binary=:all:"
            )

        # 解析设备
        dev_id = None
        if self.device is not None:
            if isinstance(self.device, str):
                dev_id = self._find_device_by_name(self.device)
                if dev_id is None:
                    # 模糊匹配
                    dev_id = self._fuzzy_find_device(self.device)
                if dev_id is None:
                    raise ValueError(
                        f"未找到音频设备: '{self.device}'\n"
                        f"可用设备:\n{self._format_device_list()}"
                    )
            else:
                dev_id = self.device

        try:
            self._stream = sd.InputStream(
                device=dev_id,
                channels=1,
                samplerate=self.sample_rate,
                blocksize=self.blocksize if self.blocksize > 0 else 0,
                latency=self.latency,
                dtype='float32',
                callback=self._audio_callback,
            )
            self._running = True
            self._stream.start()
            return True

        except sd.PortAudioError as e:
            raise RuntimeError(
                f"无法打开音频设备 (id={dev_id}): {e}\n"
                f"请确认 VB-Cable 已安装且未被其他程序占用。\n"
                f"可用设备:\n{self._format_device_list()}"
            )

    def stop(self):
        """停止音频采集"""
        self._running = False
        if self._stream is not None:
            try:
                self._stream.stop()
                self._stream.close()
            except Exception:
                pass
            self._stream = None

        # 清空缓冲区
        with self._lock:
            self._deque.clear()

    def get_samples(self) -> np.ndarray | None:
        """非阻塞获取累积的音频样本

        Returns:
            float32 numpy array (mono) 或 None (无新数据)
        """
        with self._lock:
            if not self._deque:
                return None
            # 拼接所有块并清空
            chunks = list(self._deque)
            self._deque.clear()

        if not chunks:
            return None

        return np.concatenate(chunks)

    def get_all_samples(self) -> np.ndarray:
        """阻塞获取所有已缓冲样本 (保证返回非空数组)"""
        with self._lock:
            if not self._deque:
                return np.array([], dtype=np.float32)
            chunks = list(self._deque)
            self._deque.clear()

        if not chunks:
            return np.array([], dtype=np.float32)

        return np.concatenate(chunks)

    @property
    def is_running(self) -> bool:
        return self._running

    @property
    def overflow_count(self) -> int:
        """音频溢出次数 (诊断用)"""
        with self._lock:
            return self._overflow_count

    # ═════════════════════════════════════════════════════════════════════
    # 静态工具方法
    # ═════════════════════════════════════════════════════════════════════

    @staticmethod
    def list_devices() -> list[AudioDevice]:
        """列出所有可用的音频输入设备"""
        try:
            import sounddevice as sd
        except ImportError:
            return []

        devices = []
        try:
            dev_list = sd.query_devices()
        except Exception:
            return []

        for i, dev in enumerate(dev_list):
            if dev.get('max_input_channels', 0) > 0:
                devices.append(AudioDevice(
                    index=i,
                    name=dev.get('name', 'Unknown'),
                    channels=dev.get('max_input_channels', 0),
                    sample_rate=dev.get('default_samplerate', 0),
                ))
        return devices

    @staticmethod
    def find_vb_cable() -> int | None:
        """自动查找 VB-Cable 设备索引, 未找到返回 None"""
        devices = AudioCapture.list_devices()
        for dev in devices:
            name_lower = dev.name.lower()
            if 'cable' in name_lower or 'vb-audio' in name_lower:
                return dev.index
        return None

    # ═════════════════════════════════════════════════════════════════════
    # 内部方法
    # ═════════════════════════════════════════════════════════════════════

    def _audio_callback(self, indata: np.ndarray, frames: int,
                        time_info, status):
        """sounddevice 回调 (在音频线程中执行)"""
        if status:
            with self._lock:
                self._overflow_count += 1

        with self._lock:
            # 复制数据到缓冲区 (避免 indata 被回收)
            self._deque.append(indata.copy().flatten())

    def _find_device_by_name(self, name: str) -> int | None:
        """精确匹配设备名"""
        devices = self.list_devices()
        for dev in devices:
            if dev.name == name:
                return dev.index
        return None

    def _fuzzy_find_device(self, substring: str) -> int | None:
        """模糊匹配设备名 (大小写不敏感)"""
        devices = self.list_devices()
        sub_lower = substring.lower()
        for dev in devices:
            if sub_lower in dev.name.lower():
                return dev.index
        return None

    def _format_device_list(self) -> str:
        """格式化设备列表供错误提示"""
        lines = []
        for dev in self.list_devices():
            lines.append(f"  [{dev.index}] {dev.name} "
                        f"({dev.channels}ch, {dev.sample_rate:.0f}Hz)")
        return '\n'.join(lines) if lines else "  (无可用设备)"

    def __del__(self):
        self.stop()


# ═════════════════════════════════════════════════════════════════════════
# 独立测试: 列出设备
# ═════════════════════════════════════════════════════════════════════════
if __name__ == '__main__':
    print("=== 音频设备列表 ===")
    devices = AudioCapture.list_devices()

    if not devices:
        print("  (未找到音频输入设备 — sounddevice 可能未安装)")
        print("  pip install sounddevice")
    else:
        for d in devices:
            print(f"  [{d.index}] {d.name}")
            print(f"       {d.channels} 声道, {d.sample_rate:.0f} Hz")

        vb = AudioCapture.find_vb_cable()
        if vb is not None:
            print(f"\n自动检测 VB-Cable: 设备 [{vb}]")
        else:
            print("\n未检测到 VB-Cable 设备")
            print("请确认 VB-Audio Virtual Cable 已安装")
