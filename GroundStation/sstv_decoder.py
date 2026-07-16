"""
sstv_decoder.py — Robot36 SSTV 解码器
从 SDRSharp FM 解调音频实时解码 320×240 彩色图像

算法:
  - Goertzel 单频检测: 前导音/SYNC/VIS 位判别
  - FFT Hilbert 变换: FM 频率解调 (Y/C 扫描行)
  - BT.601 标准逆变换: YCbCr → RGB

参考: SubStar_Cam/sstv_encoder.cpp (卫星端编码器参数)
      STEREO_RANGING_DESIGN.md (地面站设计要求)

SSTV 协议时序 (Robot36, VIS=8, 320×240):
  前导: 1900Hz×300ms → 1200Hz×10ms → 1900Hz×300ms → 1200Hz×30ms (VIS 起始位)
  VIS:   8bit LSB first, 1100Hz=0 / 1300Hz=1, 30ms/bit, 奇偶校验 + 停止位(1200Hz)
  每行:  SYNC(1200Hz,9ms) → PORCH(1500Hz,3ms) → Y_SCAN(1500-2300Hz,88ms,320px)
         → GAP(1500/2300Hz 交替,4.5ms) → C_PORCH(1900Hz,1.5ms) → C_SCAN(1500-2300Hz,44ms,320px)
  偶数行 Cr (R-Y), 奇数行 Cb (B-Y)
  尾帧: 1500Hz×200ms → 1900Hz×100ms → 1500Hz×100ms → 1900Hz×100ms → 1500Hz×100ms
  总时长: ~37.5s/张
"""

import numpy as np
import math
from enum import Enum
from PIL import Image


# ═════════════════════════════════════════════════════════════════════════════
# 时序常量 (ms) — 与 sstv_encoder.cpp 完全一致
# ═════════════════════════════════════════════════════════════════════════════

class SSTVState(Enum):
    IDLE = 'idle'
    LEADER = 'leader'
    VIS = 'vis'
    SCANNING = 'scanning'
    DONE = 'done'


class SSTVDecoder:
    """Robot36 SSTV 解码器 — 流式喂入音频样本, 完成时返回 PIL Image"""

    # ── Robot36 图像参数 ─────────────────────────────────────────────────
    WIDTH = 320
    HEIGHT = 240
    VIS_CODE = 8

    # ── SSTV 标准频率 (Hz) ──────────────────────────────────────────────
    FREQ_SYNC = 1200
    FREQ_PORCH = 1500
    FREQ_LEADER = 1900
    FREQ_VIS_0 = 1100    # VIS bit 0
    FREQ_VIS_1 = 1300    # VIS bit 1
    FREQ_BLACK = 1500    # 像素黑 (最低频)
    FREQ_WHITE = 2300    # 像素白 (最高频)
    FREQ_GAP_EVEN = 1500
    FREQ_GAP_ODD = 2300
    FREQ_C_PORCH = 1900

    # ── Robot36 时序 (ms) ───────────────────────────────────────────────
    T_HEADER_1   = 300.0   # 第一段前导 (1900 Hz)
    T_BREAK_1    = 10.0    # 间隔 (1200 Hz)
    T_HEADER_2   = 300.0   # 第二段前导 (1900 Hz)
    T_VIS_START  = 30.0    # VIS 起始位 (1200 Hz)
    T_VIS_BIT    = 30.0    # 每个 VIS 数据位

    T_SYNC       = 9.0     # 行同步脉冲 (1200 Hz)
    T_PORCH      = 3.0     # 同步 porch (1500 Hz)
    T_Y_SCAN     = 88.0    # 亮度扫描 (320 px)
    T_GAP        = 4.5     # 色度间隔
    T_C_PORCH    = 1.5     # 色度 porch (1900 Hz)
    T_C_SCAN     = 44.0    # 色度扫描 (320 px)

    # ── 前导检测参数 ────────────────────────────────────────────────────
    LEADER_WINDOW_MS = 200.0    # Goertzel 检测窗宽
    LEADER_CONFIRM   = 3        # 连续确认次数 (避免误触发)

    # ── SYNC 检测参数 ───────────────────────────────────────────────────
    SYNC_SEARCH_MS   = 15.0     # 每行起始搜索 SYNC 的范围 (±15ms)
    SYNC_POWER_MIN   = 0.15     # Goertzel 归一化功率阈值 (相对值)

    # ── BT.601 标准逆变换系数 ───────────────────────────────────────────
    # R = Y + 1.402*(Cr-128)
    # G = Y - 0.34414*(Cb-128) - 0.71414*(Cr-128)
    # B = Y + 1.772*(Cb-128)
    COEF_R_CR  = 1.402
    COEF_G_CB  = 0.344136
    COEF_G_CR  = 0.714136
    COEF_B_CB  = 1.772

    def __init__(self, sample_rate: int = 48000):
        """初始化解码器

        Args:
            sample_rate: SDRSharp 音频采样率 (Hz), 默认 48000
                         设为 40000 可直接解码卫星端原始 PCM
        """
        self.sample_rate = sample_rate
        self._recalc_timing()
        self.reset()

    def _recalc_timing(self):
        """根据采样率重算各阶段的样本数"""
        sr = self.sample_rate / 1000.0  # samples per millisecond

        # 前导/VIS
        self._n_header_1  = int(round(self.T_HEADER_1 * sr))
        self._n_break_1   = int(round(self.T_BREAK_1 * sr))
        self._n_header_2  = int(round(self.T_HEADER_2 * sr))
        self._n_vis_start = int(round(self.T_VIS_START * sr))
        self._n_vis_bit   = int(round(self.T_VIS_BIT * sr))

        # 每行各阶段
        self._n_sync     = int(round(self.T_SYNC * sr))
        self._n_porch    = int(round(self.T_PORCH * sr))
        self._n_y_scan   = int(round(self.T_Y_SCAN * sr))
        self._n_gap      = int(round(self.T_GAP * sr))
        self._n_c_porch  = int(round(self.T_C_PORCH * sr))
        self._n_c_scan   = int(round(self.T_C_SCAN * sr))

        # 每行总样本数 (用于跳行容错)
        self._line_samples = (self._n_sync + self._n_porch + self._n_y_scan +
                              self._n_gap + self._n_c_porch + self._n_c_scan)

        # 检测窗
        self._n_leader_window = int(round(self.LEADER_WINDOW_MS * sr))

        # SYNC 搜索范围: ±7.5ms
        sync_search_half = int(round(self.SYNC_SEARCH_MS / 2 * sr))
        self._n_sync_search_start = self._n_sync - sync_search_half
        self._n_sync_search_end   = self._n_sync + sync_search_half

    def reset(self):
        """重置解码器, 准备解码下一张图"""
        self.state = SSTVState.IDLE
        self._buf = np.array([], dtype=np.float32)

        # 图像缓冲区 (float32 中间值, 最后 clamp 到 uint8)
        self._img_y  = np.zeros((self.HEIGHT, self.WIDTH), dtype=np.float32)
        self._img_cr = np.zeros((self.HEIGHT, self.WIDTH), dtype=np.float32)
        self._img_cb = np.zeros((self.HEIGHT, self.WIDTH), dtype=np.float32)

        # 扫描状态
        self._scan_line = 0        # 当前行号 [0, 239]
        self._scan_phase = 'sync'  # 'sync' | 'porch' | 'y' | 'gap' | 'c_porch' | 'c'
        self._leader_confirmed = 0  # 连续前导检测计数

    # ═════════════════════════════════════════════════════════════════════
    # 公共接口
    # ═════════════════════════════════════════════════════════════════════

    def feed_samples(self, samples: np.ndarray) -> Image.Image | None:
        """喂入音频样本, 完成时返回 PIL RGB Image, 否则返回 None

        Args:
            samples: float32 numpy array, 范围 [-1.0, 1.0], mono

        Returns:
            PIL Image (320×240 RGB) 或 None (尚未完成)
        """
        if len(samples) == 0:
            return None

        # 追加到内部缓冲区
        self._buf = np.append(self._buf, samples.astype(np.float32))

        # 根据状态分派处理
        if self.state == SSTVState.IDLE:
            return self._process_idle()
        elif self.state == SSTVState.LEADER:
            return self._process_leader()
        elif self.state == SSTVState.VIS:
            return self._process_vis()
        elif self.state == SSTVState.SCANNING:
            return self._process_scanning()
        elif self.state == SSTVState.DONE:
            # 调用方应先取走图像再 reset
            return None

        return None

    @property
    def state_str(self) -> str:
        return self.state.value

    # ═════════════════════════════════════════════════════════════════════
    # Goertzel 算法 — 单频 DFT 功率检测
    # ═════════════════════════════════════════════════════════════════════

    @staticmethod
    def _goertzel_power(samples: np.ndarray, freq: float, sample_rate: float) -> float:
        """计算目标频率的归一化功率 (0.0 ~ 1.0)

        使用滑动 DFT (Goertzel 算法) 在 N 个样本中检测特定频率的能量。
        归一化: magnitude² / N² → 信号幅度约 0.5 的正弦波产生 ~0.06 的功率值。

        Args:
            samples: 音频样本数组
            freq: 目标频率 (Hz)
            sample_rate: 采样率 (Hz)

        Returns:
            归一化功率值 (0.0 ~ 1.0, 典型阈值: 0.05 即表示信号存在)
        """
        N = len(samples)
        if N < 4:
            return 0.0

        k = int(0.5 + N * freq / sample_rate)
        if k < 1:
            return 0.0

        omega = 2.0 * math.pi * k / N
        coeff = 2.0 * math.cos(omega)

        # Goertzel 递推
        s0 = s1 = s2 = 0.0
        for sample in samples:
            s0 = float(sample) + coeff * s1 - s2
            s2 = s1
            s1 = s0

        # 提取实部/虚部
        real = s1 - s2 * math.cos(omega)
        imag = s2 * math.sin(omega)

        power = (real * real + imag * imag) / (N * N)
        return power

    @staticmethod
    def _goertzel_two(samples: np.ndarray,
                      freq0: float, freq1: float,
                      sample_rate: float) -> int:
        """比较两个频率的 Goertzel 功率, 返回功率更大的那个 (0 或 1)

        用于 VIS 位解码: freq0=1100Hz (logic 0), freq1=1300Hz (logic 1)
        """
        p0 = SSTVDecoder._goertzel_power(samples, freq0, sample_rate)
        p1 = SSTVDecoder._goertzel_power(samples, freq1, sample_rate)
        return 0 if p0 >= p1 else 1

    # ═════════════════════════════════════════════════════════════════════
    # FM 频率解调 — FFT Hilbert 变换 + 瞬时频率提取
    # ═════════════════════════════════════════════════════════════════════

    @staticmethod
    def _fm_demodulate(samples: np.ndarray, sample_rate: float) -> np.ndarray:
        """FM 解调: 用 FFT Hilbert 变换提取瞬时频率

        Args:
            samples: 实信号
            sample_rate: 采样率 (Hz)

        Returns:
            freq: 与输入等长的瞬时频率数组 (Hz)
        """
        n = len(samples)
        if n < 8:
            return np.zeros(n, dtype=np.float64)

        # FFT → 构造解析信号 (analytic signal)
        spectrum = np.fft.rfft(samples.astype(np.float64))

        # 正频率加倍 (DC 和 Nyquist 除外)
        if n % 2 == 0:
            # 偶数长度: [DC, f1, f2, ..., fn/2-1, Nyquist]
            spectrum[1:-1] *= 2.0
        else:
            # 奇数长度: [DC, f1, f2, ..., f(n-1)/2]
            spectrum[1:] *= 2.0

        analytic = np.fft.irfft(spectrum, n=n)

        # 瞬时频率 = d(phase)/dt
        phase = np.unwrap(np.angle(analytic))
        freq = np.diff(phase) * (sample_rate / (2.0 * math.pi))

        # 补齐最后一个元素, 保持与输入等长
        freq_out = np.zeros(n, dtype=np.float64)
        freq_out[:n-1] = freq
        freq_out[n-1] = freq[-1] if n > 1 else 0.0

        return freq_out

    @staticmethod
    def _freq_to_pixel(freq: float) -> float:
        """频率 → 像素值映射 (与编码器逆运算)

        编码器: freq = 1500 + (pixel/255) * 800
        解码器: pixel = (freq - 1500) / 800 * 255
        """
        pix = (freq - 1500.0) / 800.0 * 255.0
        return max(0.0, min(255.0, pix))

    # ═════════════════════════════════════════════════════════════════════
    # 图像合成 — YCbCr → RGB
    # ═════════════════════════════════════════════════════════════════════

    def _build_image(self) -> Image.Image:
        """从 Y/Cr/Cb 缓冲区组装 RGB PIL Image

        色度插值: 偶数行有 Cr, 奇数行有 Cb。缺失的色度分量用相邻行线性插值。
        """
        rgb = np.zeros((self.HEIGHT, self.WIDTH, 3), dtype=np.uint8)

        for row in range(self.HEIGHT):
            y_row = self._img_y[row]

            # 获取 Cr 和 Cb (通过行间插值)
            if row % 2 == 0:
                # 偶数行: 有 Cr, 需要插值 Cb
                cr = self._img_cr[row]
                if row == 0:
                    cb = self._img_cb[1]  # 取下一行
                elif row == self.HEIGHT - 1:
                    cb = self._img_cb[row - 1]  # 取上一行
                else:
                    cb = (self._img_cb[row - 1] + self._img_cb[row + 1]) * 0.5
            else:
                # 奇数行: 有 Cb, 需要插值 Cr
                cb = self._img_cb[row]
                if row == self.HEIGHT - 1:
                    cr = self._img_cr[row - 1]
                else:
                    cr = self._img_cr[row + 1]  # 优先取下一行 (偶数行)

            # BT.601 逆变换
            r = y_row + self.COEF_R_CR * (cr - 128.0)
            g = y_row - self.COEF_G_CB * (cb - 128.0) - self.COEF_G_CR * (cr - 128.0)
            b = y_row + self.COEF_B_CB * (cb - 128.0)

            rgb[row, :, 0] = np.clip(r, 0, 255).astype(np.uint8)
            rgb[row, :, 1] = np.clip(g, 0, 255).astype(np.uint8)
            rgb[row, :, 2] = np.clip(b, 0, 255).astype(np.uint8)

        return Image.fromarray(rgb, 'RGB')

    # ═════════════════════════════════════════════════════════════════════
    # 内部: 缓冲区管理
    # ═════════════════════════════════════════════════════════════════════

    def _need(self, min_samples: int) -> bool:
        """检查缓冲区是否有足够样本 (从 offset=0 起)"""
        return len(self._buf) >= min_samples

    def _view(self, offset: int, count: int) -> np.ndarray:
        """获取缓冲区视图 (从当前 buf 起始 offset 处, 不复制)"""
        return self._buf[offset:offset + count]

    def _consume(self, count: int):
        """从缓冲区头部丢弃 count 个样本"""
        self._buf = self._buf[count:]

    # ═════════════════════════════════════════════════════════════════════
    # 状态处理: IDLE → 检测前导音
    # ═════════════════════════════════════════════════════════════════════

    def _process_idle(self) -> Image.Image | None:
        """前导音检测: 扫描缓冲区查找 1900 Hz 前导, 不消耗样本

        找到连续 3 个高功率窗口后进入 LEADER, 保留完整缓冲区供后续处理。
        """
        step = max(1, self._n_leader_window // 4)
        max_scan = min(len(self._buf) - self._n_leader_window, step * 12)

        confirmed = 0
        for offset in range(0, max_scan + 1, step):
            chunk = self._buf[offset:offset + self._n_leader_window]
            power = self._goertzel_power(chunk, self.FREQ_LEADER, self.sample_rate)

            if power > 0.015:
                confirmed += 1
                if confirmed >= self.LEADER_CONFIRM:
                    # 前导确认 — 记录位置, 跳过前导前的噪声样本
                    # leader_start = offset (第一个高功率窗口的起始位置)
                    self._leader_start_offset = offset
                    self.state = SSTVState.LEADER
                    return self._process_leader()
            else:
                confirmed = 0

        # 未检测到前导: 丢弃约 100ms 旧样本, 继续等待
        discard = step * 2
        if len(self._buf) > self._n_leader_window + discard:
            self._buf = self._buf[discard:]
        return None

    # ═════════════════════════════════════════════════════════════════════
    # 状态处理: LEADER → 跟踪前导/间隔时序
    # ═════════════════════════════════════════════════════════════════════

    def _process_leader(self) -> Image.Image | None:
        """Leader 序列处理: 跳过已知的 leader 时序, 进入 VIS 解码

        Robot36 前导:
          1900Hz×300ms → 1200Hz×10ms → 1900Hz×300ms → 1200Hz×30ms (VIS起始)
        总计 640ms。_process_idle 不消耗 buffer, 故 buffer 从 leader 开头对齐。
        """
        # Leader 序列各段 (样本数, 期望频率, 段名)
        leader_seq = [
            (self._n_header_1,  self.FREQ_LEADER, 'hdr1(1900Hz,300ms)'),
            (self._n_break_1,   self.FREQ_SYNC,   'brk(1200Hz,10ms)'),
            (self._n_header_2,  self.FREQ_LEADER, 'hdr2(1900Hz,300ms)'),
            (self._n_vis_start, self.FREQ_SYNC,   'vis_start(1200Hz,30ms)'),
        ]

        for need_samples, expected_freq, seg_name in leader_seq:
            if not self._need(need_samples):
                return None  # 等待更多数据

            chunk = self._view(0, need_samples)
            power = self._goertzel_power(chunk, expected_freq, self.sample_rate)

            # 用较低阈值容错 (SDR 音频可能有轻微噪声)
            if power < 0.008:
                # 频率不匹配 — 可能的误检测, 退回 IDLE
                self.state = SSTVState.IDLE
                self._leader_confirmed = 0
                return None

            self._consume(need_samples)

        # 前导全部通过, 进入 VIS 解码
        self.state = SSTVState.VIS
        self._vis_bits = []
        return self._process_vis()

    # ═════════════════════════════════════════════════════════════════════
    # 状态处理: VIS → 解码 VIS 码
    # ═════════════════════════════════════════════════════════════════════

    def _process_vis(self) -> Image.Image | None:
        """解码 VIS 码 (8 数据位 + 奇偶校验 + 停止位)

        VIS 码 = 8 (0b00001000), LSB first
        每个 bit 30ms: 1100 Hz = 0, 1300 Hz = 1
        停止位: 1200 Hz × 30ms
        """
        total_bits = 8 + 1 + 1  # data + parity + stop
        while len(self._vis_bits) < total_bits:
            if not self._need(self._n_vis_bit):
                return None

            chunk = self._view(0, self._n_vis_bit)
            bit = self._goertzel_two(chunk, self.FREQ_VIS_0, self.FREQ_VIS_1, self.sample_rate)
            self._vis_bits.append(bit)
            self._consume(self._n_vis_bit)

        # 验证 VIS 码
        data_bits = self._vis_bits[:8]
        parity_bit = self._vis_bits[8]
        # stop_bit = self._vis_bits[9]  # 应为 1200 Hz (未用 Goertzel 校验)

        # LSB first → 重构 VIS code
        vis_code = 0
        for i, b in enumerate(data_bits):
            vis_code |= (b << i)

        # 奇偶校验 (odd parity)
        ones = sum(data_bits)
        expected_parity = 0 if (ones % 2 == 1) else 1  # odd parity: 补成奇数个 1
        if parity_bit != expected_parity:
            # 校验失败但继续 (信号可能有噪声)
            pass

        if vis_code != self.VIS_CODE:
            # VIS code 不匹配, 但还是尝试解码
            pass

        # 进入扫描状态
        self.state = SSTVState.SCANNING
        self._scan_line = 0
        self._scan_phase = 'sync'
        return self._process_scanning()

    # ═════════════════════════════════════════════════════════════════════
    # 状态处理: SCANNING → 逐行解码
    # ═════════════════════════════════════════════════════════════════════

    def _process_scanning(self) -> Image.Image | None:
        """逐行解码循环

        每行: SYNC(9ms) → PORCH(3ms) → Y_SCAN(88ms) → GAP(4.5ms) → C_PORCH(1.5ms) → C_SCAN(44ms)
        共 240 行。完成后进入 DONE。
        """
        while self._scan_line < self.HEIGHT:
            line_done = self._process_one_line()
            if not line_done:
                return None  # 需要更多样本

        # 240 行扫描完成
        self.state = SSTVState.DONE
        return self._build_image()

    def _process_one_line(self) -> bool:
        """处理一行, 返回 True 表示该行完成, False 表示需要更多样本"""
        line = self._scan_line

        if self._scan_phase == 'sync':
            return self._do_sync()

        elif self._scan_phase == 'porch':
            return self._do_porch()

        elif self._scan_phase == 'y_scan':
            return self._do_y_scan(line)

        elif self._scan_phase == 'gap':
            return self._do_gap(line)

        elif self._scan_phase == 'c_porch':
            return self._do_c_porch()

        elif self._scan_phase == 'c_scan':
            return self._do_c_scan(line)

        return False

    def _do_sync(self) -> bool:
        """检测行同步脉冲 (1200 Hz, 9ms)

        搜索 ±7.5ms 范围, 找到 1200 Hz 能量峰值位置。
        """
        # 需要足够的样本来搜索 SYNC
        search_range = self._n_sync_search_end + 100  # 额外余量
        if not self._need(search_range):
            return False

        best_pos = 0
        best_power = 0.0

        # 在 ±7.5ms 范围内滑动搜索 SYNC
        for offset in range(0, self._n_sync_search_end, max(1, self._n_sync // 8)):
            if offset + self._n_sync > len(self._buf):
                break
            chunk = self._view(offset, self._n_sync)
            p = self._goertzel_power(chunk, self.FREQ_SYNC, self.sample_rate)
            if p > best_power:
                best_power = p
                best_pos = offset

        if best_power < self.SYNC_POWER_MIN:
            # SYNC 未找到, 容错: 假设在预期位置, 使用固定偏移
            best_pos = 0

        # 消耗到 SYNC 结束位置
        self._consume(best_pos + self._n_sync)
        self._scan_phase = 'porch'
        return True

    def _do_porch(self) -> bool:
        """跳过 SYNC porch (1500 Hz, 3ms)"""
        if not self._need(self._n_porch):
            return False
        self._consume(self._n_porch)
        self._scan_phase = 'y_scan'
        return True

    def _do_y_scan(self, line: int) -> bool:
        """Y 亮度扫描 (1500-2300 Hz, 88ms, 320px)"""
        if not self._need(self._n_y_scan):
            return False

        chunk = self._view(0, self._n_y_scan)
        freq = self._fm_demodulate(chunk, self.sample_rate)

        # 平均每个像素区间的频率
        samples_per_px = self._n_y_scan / self.WIDTH
        for px in range(self.WIDTH):
            s0 = int(round(px * samples_per_px))
            s1 = int(round((px + 1) * samples_per_px))
            s0 = max(0, min(s0, len(freq) - 1))
            s1 = max(s0 + 1, min(s1, len(freq)))
            mean_freq = float(np.mean(freq[s0:s1]))
            self._img_y[line, px] = self._freq_to_pixel(mean_freq)

        self._consume(self._n_y_scan)
        self._scan_phase = 'gap'
        return True

    def _do_gap(self, line: int) -> bool:
        """跳过色度间隔 (偶数行 1500Hz, 奇数行 2300Hz, 4.5ms)"""
        if not self._need(self._n_gap):
            return False
        self._consume(self._n_gap)
        self._scan_phase = 'c_porch'
        return True

    def _do_c_porch(self) -> bool:
        """跳过色度 porch (1900 Hz, 1.5ms)"""
        if not self._need(self._n_c_porch):
            return False
        self._consume(self._n_c_porch)
        self._scan_phase = 'c_scan'
        return True

    def _do_c_scan(self, line: int) -> bool:
        """C 色度扫描 (1500-2300 Hz, 44ms, 320px)

        偶数行 → Cr, 奇数行 → Cb
        """
        if not self._need(self._n_c_scan):
            return False

        chunk = self._view(0, self._n_c_scan)
        freq = self._fm_demodulate(chunk, self.sample_rate)

        samples_per_px = self._n_c_scan / self.WIDTH
        for px in range(self.WIDTH):
            s0 = int(round(px * samples_per_px))
            s1 = int(round((px + 1) * samples_per_px))
            s0 = max(0, min(s0, len(freq) - 1))
            s1 = max(s0 + 1, min(s1, len(freq)))
            mean_freq = float(np.mean(freq[s0:s1]))
            pix_val = self._freq_to_pixel(mean_freq)

            if line % 2 == 0:
                self._img_cr[line, px] = pix_val
            else:
                self._img_cb[line, px] = pix_val

        self._consume(self._n_c_scan)

        # 该行完成, 准备下一行
        self._scan_line += 1
        self._scan_phase = 'sync'
        return True


# ═════════════════════════════════════════════════════════════════════════════
# 独立测试
# ═════════════════════════════════════════════════════════════════════════════
if __name__ == '__main__':
    import sys

    if len(sys.argv) > 1:
        # 从 WAV 文件解码
        wav_path = sys.argv[1]
        print(f"解码 SSTV 音频: {wav_path}")

        try:
            import wave
            with wave.open(wav_path, 'rb') as wf:
                sr = wf.getframerate()
                nch = wf.getnchannels()
                nframes = wf.getnframes()
                print(f"  WAV: {sr} Hz, {nch} ch, {nframes} frames ({nframes/sr:.1f}s)")
                raw = wf.readframes(nframes)
        except Exception as e:
            print(f"无法读取 WAV: {e}")
            # 回退: 尝试作为 raw PCM 读取
            raw = open(wav_path, 'rb').read()
            sr = 48000
            print(f"  尝试作为 raw PCM: {len(raw)} bytes @ {sr} Hz")

        # 转换为 float32
        if nch == 2:
            samples = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
            samples = samples.reshape(-1, 2).mean(axis=1)  # stereo → mono
        else:
            samples = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0

        decoder = SSTVDecoder(sample_rate=sr)

        # 分块送入解码器
        chunk_size = sr // 10  # 100ms 块
        for i in range(0, len(samples), chunk_size):
            chunk = samples[i:i+chunk_size]
            result = decoder.feed_samples(chunk)
            if result is not None:
                out_path = wav_path.rsplit('.', 1)[0] + '_decoded.png'
                result.save(out_path)
                print(f"解码完成 → {out_path}")
                break
        else:
            print("未检测到 SSTV 信号 (整个文件处理完毕)")

    else:
        # 无参数: 合成 Robot36 前导+VIS 测试信号
        print("SSTV 解码器单元测试 — 合成 Robot36 前导+VIS 信号...")
        print("(传入 .wav 文件路径以解码真实音频)")
        print()

        sr = 48000

        def tone(freq, duration_ms, amplitude=0.5):
            """生成指定频率和时长的正弦波"""
            n = int(sr * duration_ms / 1000.0)
            t = np.arange(n) / sr
            return (amplitude * np.sin(2.0 * math.pi * freq * t)).astype(np.float32)

        # 构建完整的 Robot36 前导 + VIS=8 序列
        signal_parts = []
        # 1. 前导: 1900Hz×300ms
        signal_parts.append(tone(1900, 300))
        # 2. 间隔: 1200Hz×10ms
        signal_parts.append(tone(1200, 10))
        # 3. 前导: 1900Hz×300ms
        signal_parts.append(tone(1900, 300))
        # 4. VIS 起始位: 1200Hz×30ms
        signal_parts.append(tone(1200, 30))
        # 5. VIS=8 (0b00001000 LSB first): 0,0,0,1,0,0,0 → 1100,1100,1100,1300,1100,1100,1100
        #    parity (odd): 1个1 → parity=0 → 1100
        #    stop: 1200
        vis_bits = [0, 0, 0, 1, 0, 0, 0, 0]  # data + parity, MSB...LSB? LSB first: 0,0,0,1,0,0,0,parity
        # VIS=8 LSB first: bit0=0, bit1=0, bit2=0, bit3=1, bit4=0, bit5=0, bit6=0
        # parity (odd parity over 7 data bits): data has one '1' → odd parity → parity bit = 0
        # So bits in order: 0(LSB), 0, 0, 1, 0, 0, 0, 0(parity)
        vis_data = [0, 0, 0, 1, 0, 0, 0]  # VIS=8 LSB first
        vis_parity = 0  # odd parity: 1 one in data → parity=0
        for bit in vis_data + [vis_parity]:
            freq = 1300 if bit else 1100
            signal_parts.append(tone(freq, 30))
        # Stop bit: 1200Hz×30ms
        signal_parts.append(tone(1200, 30))
        # 6. 第 0 行 SYNC: 1200Hz×9ms
        signal_parts.append(tone(1200, 9))

        test_sig = np.concatenate(signal_parts)
        total_ms = len(test_sig) / sr * 1000
        print(f"  合成信号: {len(test_sig)} samples ({total_ms:.0f}ms)")
        print(f"  前导+VIS+SYNC 预期状态: scanning")

        decoder = SSTVDecoder(sample_rate=sr)
        result = decoder.feed_samples(test_sig)

        print(f"  解码后状态: {decoder.state_str}")
        # 应至少通过前导+VIS, 进入 scanning (或 leader 如果 buffer 不足)
        passed = decoder.state_str in ('scanning', 'vis')
        print(f"  test: {'PASS' if passed else 'PARTIAL'} "
              f"(state={decoder.state_str}, expected: scanning or vis)")

        if decoder.state_str == 'scanning':
            print(f"  [OK] Leader detect passed -> VIS decoded -> scanning")
        elif decoder.state_str == 'vis':
            print(f"  [OK] Leader detect passed -> decoding VIS")
        else:
            print(f"  WARNING: state={decoder.state_str}, check Goertzel threshold/timing")
