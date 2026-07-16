# 地面站 SSTV 解码 + 双目测距 — 设计要求文档

> **交付给**: 实现 Agent  
> **集成目标**: 现有 `GroundStation/groundstation.py` (Tkinter 遥测面板)  
> **日期**: 2026-07-16

---

## 1. 系统上下文

```
SDRSharp (PC音频)                Python 地面站
┌──────────────┐   音频线/虚拟     ┌─────────────────────────────┐
│ 433MHz FM    │   音频线/虚拟     │                             │
│ RTL-SDR      │───音频流────→     │  Robot36 解码器 (新模块)     │
│ SDRSharp     │   (48kHz mono)   │     ↓                       │
└──────────────┘                  │  左图 320×240  + 右图 320×240│
                                  │     ↓                       │
                                  │  GUI 手动选点 (新模块)       │
                                  │     ↓                       │
主星 LoRa 遥测 ───────────────→    │  测距计算 + 日志输出         │
                                  │     ↓                       │
                                  │  现有 Tkinter 遥测面板       │
                                  └─────────────────────────────┘
```

**工作流程**:
1. 地面站通过 LoRa 发送 `CMD_CAPTURE(STEREO)` → 卫星执行立体拍照 (~72s)
2. SDRSharp 接收 UHF 433MHz FM 音频 → 通过虚拟音频线 (VB-Cable) 传给 Python
3. Python 实时监听音频 → 检测 SSTV 前导音 (1900Hz leader tone) → Robot36 解码
4. 先后收到 2 张图片 (先右后左)
5. GUI 显示左图和右图 → 用户分别在两张图上点选同一目标
6. 计算视差 → 输出距离 (mm)

---

## 2. Robot36 SSTV 解码器

### 2.1 输入

| 参数 | 值 |
|------|-----|
| 音频源 | SDRSharp 输出, 通过 VB-Cable 虚拟声卡 |
| 采样率 | 48000 Hz (SDRSharp 默认) 或 44100 Hz |
| 位深 | 16-bit PCM |
| 声道 | Mono |
| 触发 | 自动检测 1900Hz 前导音 |

### 2.2 Robot36 格式

| 参数 | 值 |
|------|-----|
| VIS Code | 8 |
| 分辨率 | 320×240 |
| 前导音 | 1900Hz (300ms) → 1200Hz (10ms) → 1900Hz (300ms) → 1200Hz (30ms VIS 起始位) |
| VIS | 8 bit LSB first, 1100Hz=0, 1300Hz=1, 30ms/bit + 奇偶校验 + 1200Hz 停止位 |
| 每行时序 | SYNC(1200Hz,9ms) → PORCH(1500Hz,3ms) → Y_SCAN(1500-2300Hz,88ms) → GAP(1500/2300Hz交替,4.5ms) → C_PORCH(1900Hz,1.5ms) → C_SCAN(1500-2300Hz,44ms) |
| 扫描方向 | Top → Bottom, Left → Right |
| 颜色 | Y (luminance), C (chrominance, 偶数行 Cr, 奇数行 Cb) |
| 总时长 | ~36.4 秒/张 |

### 2.3 解码算法

```
1. 滑动窗口 FFT 检测 1900Hz 持续 200ms+ → 确认 leader tone 开始
2. 跟踪主星 SSTV 定时 (9ms SYNC / 88ms Y_SCAN / 44ms C_SCAN / ...)
3. 用 Goertzel 算法或 FFT 从 1200-2300Hz 范围提取瞬时频率
4. 频率 → 像素亮度: pixel = (freq - 1500) / 800 * 255
5. Y 通道像素直接填充亮度
6. C 通道: 偶数行 Cr, 奇数行 Cb → 用 BT.601 逆变换合成 RGB
   R = Y + 1.402*(Cr-128)
   G = Y - 0.344*(Cb-128) - 0.714*(Cr-128)
   B = Y + 1.772*(Cb-128)
7. 输出 PIL/Pillow Image (320×240 RGB)
```

### 2.4 解码器 API

```python
class SSTVDecoder:
    def __init__(self, sample_rate=48000):
        """初始化解码器"""
        
    def feed_samples(self, samples: numpy.ndarray) -> Optional[Image.Image]:
        """
        喂入音频样本 (float32, -1.0 ~ 1.0)
        连续调用直到返回非 None (一张图解码完成)
        返回: PIL Image (320×240 RGB) 或 None
        """
        
    def reset(self):
        """重置解码器, 准备解码下一张图"""
        
    @property
    def state(self) -> str:
        """当前状态: 'idle' | 'leader' | 'vis' | 'scanning' | 'done'"""
```

### 2.5 双图采集流程

```python
# 音频回调循环
decoder = SSTVDecoder(sample_rate=48000)
images = []  # [right_img, left_img]

while len(images) < 2:
    samples = audio_stream.read(CHUNK_SIZE)  # 从虚拟声卡读
    img = decoder.feed_samples(samples)
    if img is not None:
        images.append(img)
        print(f"Decoded image {len(images)}/2: {img.size}")
        decoder.reset()

# 现在 images[0]=右图, images[1]=左图
right_img, left_img = images[0], images[1]
```

### 2.6 依赖

- `numpy` — FFT/信号处理
- `pyaudio` 或 `sounddevice` — 从 VB-Cable 虚拟声卡实时采集音频
- `Pillow` (PIL) — 图像生成和显示

---

## 3. 双目测距 GUI

### 3.1 手动选点流程

```
┌─────────────────────────────────────────────────────────┐
│                     Stereo Ranging                       │
├──────────────────────┬──────────────────────────────────┤
│                      │                                  │
│    左图 320×240      │      右图 320×240                │
│    ┌──────────┐      │      ┌──────────┐               │
│    │   ·click │      │      │   ·click │               │
│    │          │      │      │          │               │
│    └──────────┘      │      └──────────┘               │
│                      │                                  │
│ 点坐标: (156, 120)   │  点坐标: (142, 118)             │
│                      │                                  │
├──────────────────────┴──────────────────────────────────┤
│  视差: 14 px  │  基线: 360 mm  │  焦距: XXX px         │
│  距离: XXX mm  │  [计算] [保存] [重置]                   │
├─────────────────────────────────────────────────────────┤
│  历史: #1  R(142,118) L(156,120)  disparity=14  Z=5.2m │
│        #2  R(200,50)  L(215,48)   disparity=15  Z=4.8m │
└─────────────────────────────────────────────────────────┘
```

### 3.2 交互逻辑

1. 解码完成 2 张图片 → 自动打开 GUI
2. 左图窗口和右图窗口并排显示
3. 用户在**左图**上点击目标点 → 绿十字标记 + 像素坐标显示
4. 用户在**右图**上点击**同一个物理目标** → 绿十字标记 + 像素坐标显示
5. 点击 `[计算]` → 根据视差计算距离 → 结果显示在下方
6. 支持多次选点 → 历史记录追加到列表
7. `[保存]` → 导出图片+点坐标+距离到文件
8. `[重置]` → 清除所有标记, 重新选

### 3.3 测距公式

```
Z = f × B / d

其中:
  Z  = 目标距离 (mm)
  f  = 相机焦距 (像素) — 需标定
  B  = 基线长度 = 360 mm
  d  = 视差 = x_left - x_right (像素, 假设已校正)

像素 → 毫米:
  像素尺寸 = sensor_pixel_width / focal_length_mm × Z
  已知 Z 后可反推实际尺寸

视差精度:
  ±1 像素误差 → ΔZ ≈ Z² / (f × B) × Δd
  例: f=500px, B=360mm, Z=5000mm → ΔZ ≈ 5000²/(500×360)×1 ≈ 139mm
```

### 3.4 GUI 实现选项

- 方案 A: Tkinter Canvas (兼容现有 groundstation.py)
- 方案 B: matplotlib (更好的图像显示但更重)

**推荐方案 A** — 和现有地面站 Tkinter 统一风格 (#1a1a2e 暗色主题)。

### 3.5 坐标格式要求

- 像素坐标: `(x, y)`, x 从左到右 0-319, y 从上到下 0-239
- 视差换算时考虑 y 坐标差异 (说明图像是否已行对齐)
- 如果左图和右图的 y 坐标差异 > 3px, 提示用户图像可能未校正

---

## 4. 相机标定

### 4.1 需要标定的参数

| 参数 | 符号 | 获取方式 |
|------|------|---------|
| 焦距 (像素) | f | 棋盘格标定 |
| 主点 (cx, cy) | | 棋盘格标定 |
| 畸变系数 (k1,k2,p1,p2) | | 棋盘格标定 |
| 右相机相对左相机的旋转 | R | 立体标定 |
| 右相机相对左相机的平移 | T | 立体标定 (应接近 [360mm, 0, 0]) |

### 4.2 标定流程 (离线, 发射前完成)

1. 打印 9×6 棋盘格 (25mm 方格)
2. 左右两个 OV3660 同时拍 20+ 张不同角度的棋盘格照片
3. 用 OpenCV `cv2.calibrateCamera()` 分别标定左右相机内参
4. 用 `cv2.stereoCalibrate()` 标定外参 (R, T)
5. 用 `cv2.stereoRectify()` 计算校正映射
6. 将标定参数保存为 `stereo_calib.json` (或 .npz)
7. 地面站代码加载标定参数, 测距前先 `cv2.remap()` 校正图像

### 4.3 简化方案 (精度要求不高时)

如果精度要求 ±10cm 以内:
- 不使用完整标定
- 假设: 焦距 f=500px (OV3660 QVGA 典型值)
- 假设: 两个相机已经行对齐 (y 坐标相同)
- 直接用 `Z = f × 360mm / |xL - xR|`
- 后续通过已知距离的物体反算精确 f 值

---

## 5. 与现有地面站的集成

### 5.1 现有架构

```
groundstation.py (主程序, Tkinter)
  ├── TelemetryStore  (线程安全遥测缓存)
  ├── SerialThread    (LoRa 串口线程, ~100Hz)
  ├── 遥测面板        (电压/姿态/环境/子星状态)
  ├── 命令面板        (deploy/retract/capture/ping/reset)
  └── CSV 日志        (ISO 时间戳)
```

### 5.2 新增模块

```
groundstation.py
  + import sstv_decoder      # Robot36 解码
  + import stereo_ranging     # 双目测距 GUI
  + import audio_capture      # 从虚拟声卡采集音频

命令面板:
  + [立体拍照] 按钮 → LoRa 发送 CMD_CAPTURE(STEREO)
  + 自动启动音频采集 → 解码 2 张图 → 弹出测距窗口

遥测面板:
  + 显示最新测距结果
```

### 5.3 文件清单

```
GroundStation/
├── groundstation.py          # [修改] 集成 SSTV 解码 + 测距入口
├── sstv_decoder.py           # [新建] Robot36 SSTV 解码器
├── stereo_ranging.py         # [新建] 双目测距 GUI
├── audio_capture.py          # [新建] 虚拟声卡音频采集
├── stereo_calib.json         # [新建] 相机标定参数
├── protocol.py               # 不变
├── requirements.txt          # [修改] 加 pyaudio/sounddevice
└── STEREO_RANGING_DESIGN.md  # 本文档
```

### 5.4 新增依赖

```
numpy>=1.24
Pillow>=10.0
sounddevice>=0.4       # 音频采集 (or pyaudio)
opencv-python>=4.8     # 可选, 用于图像校正
```

---

## 6. 测试验证

### 6.1 SSTV 解码验证

- 用已知的 Robot36 .wav 文件测试解码器
- 对比 QSSTV/MMSSTV 解码结果
- 验证 SNR 容限 (模拟弱信号)

### 6.2 测距精度验证

- 在 1m / 2m / 5m / 10m 放置标靶
- 立体拍照 → 手动选点 → 计算距离
- 对比激光测距仪读数
- 记录误差 ±mm

### 6.3 端到端测试

- 地面站 LoRa → CMD_CAPTURE(STEREO) → 卫星执行
- SDRSharp 接收 → Python 解码 → 两张图 → 选点 → 测距
- 全程计时 → 确认 < 120s 完成一次立体拍照+测距

---

## 7. 未决事项 (Agent 自行决定)

1. **音频采集方式**: `pyaudio` vs `sounddevice` — 后者更现代但前者兼容性更好
2. **SSTV 同步检测**: Goertzel 算法 vs FFT — Goertzel 更快, FFT 更准
3. **测距 GUI**: 集成到主窗口 vs 独立弹出窗口
4. **标定数据**: 如果还没有, 先硬编码 f=500px 作为占位值
5. **YCrCb → RGB**: 做 BT.601 完整逆变换还是近似

---

*文档版本: 1.0 | 2026-07-16 | 给 Agent 使用*
