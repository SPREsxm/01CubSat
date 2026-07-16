# 地面站算法清单

> 列出地面站所有模块使用的算法、公式、引用出处。
> 日期: 2026-07-16

---

## 1. SSTV 解码器 — `sstv_decoder.py`

### 1.1 Goertzel 单频 DFT 检测

**用途**: 检测特定频率是否存在 (前导音 1900Hz, 行同步 1200Hz, VIS 位 1100/1300Hz)

**算法**:
```
k = round(N * f_target / f_sample)
ω = 2πk / N
coeff = 2·cos(ω)

s[n] = x[n] + coeff·s[n-1] - s[n-2]    (递推 N 次)

real = s[N-1] - s[N-2]·cos(ω)
imag = s[N-2]·sin(ω)
power = (real² + imag²) / N²
```

**为什么不用 FFT**: Goertzel 只需计算单个频率 bin, O(N) 时间, 适合窄带实时检测。FFT 会计算所有频率造成浪费。

**参考**: Gerald Goertzel, "An Algorithm for the Evaluation of Finite Trigonometric Series", *The American Mathematical Monthly*, 1958.

---

### 1.2 FFT Hilbert 变换 + 瞬时频率提取 (FM 解调)

**用途**: Y 扫描 (88ms×320px) 和 C 扫描 (44ms×320px) 期间, 从 FM 调制音频提取瞬时频率 → 映射为像素亮度

**算法**:
```
1. FFT:  spectrum = FFT(samples)
2. 构造解析信号: 正频率 ×2, 负频率清零
   spectrum[1:N/2] *= 2    (DC 和 Nyquist 不变)
3. analytic = IFFT(spectrum)    → 复数解析信号
4. phase = unwrap(angle(analytic))
5. freq[n] = Δphase[n] / Δt = (phase[n] - phase[n-1]) * f_sample / (2π)
6. pixel = (freq - 1500Hz) / 800Hz * 255    (编码器逆运算)
```

**为什么不用零交叉**: 每像素仅 6.6~13.2 个采样点 (48kHz 下), 零交叉法在这个尺度噪声太大。Hilbert 变换提供逐采样的瞬时频率, 可对每个像素区间取平均。

**参考**: A.V. Oppenheim, R.W. Schafer, *Discrete-Time Signal Processing*, 3rd ed., Chapter 12.

---

### 1.3 BT.601 标准 YCbCr → RGB 逆变换

**用途**: 将解码后的 Y (亮度)、Cr/Cb (色度) 三个通道合成为 RGB 彩色图像

**公式**:
```
偶行携带 Cr (R-Y), 奇行携带 Cb (B-Y)
缺失色度分量用相邻行线性插值补全

R = Y + 1.402   × (Cr - 128)
G = Y - 0.34414 × (Cb - 128) - 0.71414 × (Cr - 128)
B = Y + 1.772   × (Cb - 128)
```

**编码器正向变换** (在 sstv_encoder.cpp 中, 8-bit 定点):
```
Y  = ( 77×R + 150×G +  29×B) >> 8
Cb = ((-43×R -  85×G + 128×B) >> 8) + 128
Cr = ((128×R - 107×G -  21×B) >> 8) + 128
```

**参考**: ITU-R BT.601-7, "Studio encoding parameters of digital television for standard 4:3 and wide-screen 16:9 aspect ratios", 2011.

---

### 1.4 Robot36 行间色度插值

**用途**: Robot36 每行只传输一种色度分量 (Cr 或 Cb), 缺失分量需从相邻行估计

**算法**:
```
偶数行 (有 Cr, 缺 Cb):
  line=0:        Cb = Cb[1]
  line=2..238:   Cb = (Cb[line-1] + Cb[line+1]) / 2
  line=238:      Cb = Cb[237]

奇数行 (有 Cb, 缺 Cr):
  line=1..239:   Cr = Cr[line+1]    (优先取下一行, 因下一行必有 Cr)
  line=239:      Cr = Cr[238]
```

**参考**: Robot36 协议规范, MMSSSTV/QSSTV 源码。

---

## 2. 双目视觉 — `stereo_calib.py` + `stereo_matcher.py`

### 2.1 ORB 特征检测与描述子

**用途**: 在左右图中自动检测可匹配的局部特征点

**算法**: Oriented FAST + Rotated BRIEF
1. **oFAST 角点检测** (Features from Accelerated Segment Test):
   - 像素 p 周围半径 3 的圆上 16 个点
   - 连续 N 个点比 p 亮或暗 → p 是角点
   - 用图像金字塔 (8 层, scaleFactor=1.2) 实现尺度不变
   - 用灰度质心法 (intensity centroid) 计算方向:
     - 矩: m₁₀ = Σx·I(x,y), m₀₁ = Σy·I(x,y)
     - 质心: C = (m₁₀/m₀₀, m₀₁/m₀₀)
     - 方向: θ = atan2(m₀₁, m₁₀)

2. **rBRIEF 描述子** (Rotation-aware Binary Robust Independent Elementary Features):
   - 在角点周围 31×31 patch 内采样 256 对随机点
   - 比较每对点的灰度值 → 256-bit 二进制向量
   - 用 θ 旋转采样模式实现旋转不变

**参数**: nfeatures=500, scaleFactor=1.2, nlevels=8, patchSize=31

**参考**: Ethan Rublee et al., "ORB: An efficient alternative to SIFT or SURF", *ICCV 2011*.

---

### 2.2 BFMatcher + Lowe's Ratio Test

**用途**: 在左右图的描述子之间寻找最佳匹配, 过滤不可靠匹配

**算法**:
```
1. 暴力匹配 (Brute Force):
   对左图每个描述子, 计算与右图所有描述子的 Hamming 距离
   距离 = popcount(desc_L XOR desc_R)

2. knnMatch(k=2):
   返回每个查询点的最佳两个匹配 (最近邻 + 次近邻)

3. Lowe's ratio test:
   保留: best_match.distance / second_match.distance < 0.75
   丢弃: 比值 ≥ 0.75 (意味着匹配不够独特, 可能是噪声)
```

**为什么用 Hamming 距离**: ORB 输出二进制描述子, Hamming 距离 = XOR + popcount, 比 L2 距离快 10-100 倍。

**参考**: David G. Lowe, "Distinctive Image Features from Scale-Invariant Keypoints", *IJCV 2004*.

---

### 2.3 极线约束过滤

**用途**: 利用校正后图像的行对齐特性, 排除几何上不可能的匹配对

**前提**: 立体校正后, 对应点满足 yL ≈ yR (极线水平对齐)

**过滤条件**: `|yL - yR| > 2.0 px` → 丢弃

---

### 2.4 SGBM 半全局块匹配 (稠密视差)

**用途**: 逐像素计算左右图之间的视差, 生成稠密视差图

**算法** (Semi-Global Block Matching):
```
1. 块匹配代价 (Block Matching):
   Census 变换 + Hamming 距离 作为像素级匹配代价
   blockSize=9 → 9×9 窗口内聚合

2. 半全局优化 (Semi-Global):
   沿 5~8 个方向 (水平/垂直/对角) 的一维动态规划:
   L_r(p, d) = C(p, d) + min[ L_r(p-r, d),
                              L_r(p-r, d-1) + P1,
                              L_r(p-r, d+1) + P1,
                              min_i L_r(p-r, i) + P2 ]
              - min_k L_r(p-r, k)

   P1 = 8×3×blockSize² = 惩罚小视差变化 (平滑表面)
   P2 = 32×3×blockSize² = 惩罚大视差跳变 (深度边界)

3. 后处理:
   - 左右一致性检查 (disp12MaxDiff=1)
   - 唯一性比率过滤 (uniquenessRatio=10)
   - 散斑过滤 (speckleWindow=100, speckleRange=32)
```

**参数**: numDisparities=64, blockSize=9, P1=1944, P2=7776

**参考**: Heiko Hirschmüller, "Stereo Processing by Semiglobal Matching and Mutual Information", *IEEE PAMI 2008*.

---

### 2.5 WLS 边缘保持视差滤波

**用途**: 平滑视差图同时保持物体边缘锐利 (去除 SGBM 的阶梯效应)

**算法** (Weighted Least Squares):
```
目标: 最小化 E(D) = Σ_p [ (D_p - D̂_p)² + λ Σ_q w_{p,q} (D_p - D_q)² ]

D̂ = SGBM 原始视差
D  = 优化后视差

权重 w_{p,q}: 基于左图灰度相似性
  w_{p,q} = exp(-|I_p - I_q| / σ)

λ = 8000:  平滑强度 (越大越平滑)
σ = 1.5:   边缘敏感度 (越小越保护边缘)
```

**参考**: D. Min et al., "Fast Global Image Smoothing Based on Weighted Least Squares", *IEEE TIP 2014*.

---

### 2.6 Zhang 棋盘格相机标定

**用途**: 计算两个 OV3660 相机的内参、畸变、外参

**算法** (张正友标定法):
```
1. 棋盘格角点检测:
   cv2.findChessboardCorners() → 亚像素精化 cv2.cornerSubPix()

2. 单目标定 (每相机独立):
   cv2.calibrateCamera()
   最小化重投影误差:
   Σ_i Σ_j || p_ij - project(K, dist, R_i, T_i, P_j) ||²

   模型: 针孔相机 + 径向畸变(k1,k2,k3) + 切向畸变(p1,p2)
   x_corr = x(1 + k1·r² + k2·r⁴ + k3·r⁶) + 2p1·xy + p2(r² + 2x²)
   y_corr = y(1 + k1·r² + k2·r⁴ + k3·r⁶) + p1(r² + 2y²) + 2p2·xy

3. 双目标定:
   cv2.stereoCalibrate()
   同时优化两个相机的内参 + 外参 (R, T)

4. 立体校正 (Bouguet 算法):
   cv2.stereoRectify()
   将左右图像平面旋转到同一平面, 使极线水平对齐
   输出: R1, R2, P1, P2, Q
```

**参考**: Zhengyou Zhang, "A Flexible New Technique for Camera Calibration", *IEEE PAMI 2000*.

---

### 2.7 视差 → 深度映射

**用途**: 将像素视差转换为物理距离

**公式**:
```
Z = f × B / d

Z  = 深度 (mm)
f  = 校正后的焦距 (px), 从 P1 矩阵提取: f = P1[0,0]
B  = 基线长度 (mm), 从 T 矩阵提取: B = |T[0]|
d  = 视差 (px), xL - xR

精度分析 (±1px 误差):
ΔZ ≈ Z² / (f × B) × Δd

例: f=500px, B=360mm, Z=5000mm
  ΔZ ≈ 5000² / (500×360) × 1 ≈ 139mm (±14cm @5m)
```

**Q 矩阵映射** (齐次坐标):
```
[X, Y, Z, W]^T = Q × [x, y, d, 1]^T

      | 1  0  0  -cx    |
Q  =  | 0  1  0  -cy    |
      | 0  0  0   fx    |
      | 0  0 -1/Tx  0   |

实际坐标: (X/W, Y/W, Z/W)
```

**参考**: OpenCV Documentation, "Camera Calibration and 3D Reconstruction".

---

## 3. 3D 姿态可视化 — `cubesat_view_3d.py`

### 3.1 加速度计 → Roll/Pitch 欧拉角

**用途**: 从三轴加速度计数据计算卫星的横滚角和俯仰角

**公式**:
```
roll  = atan2(accel_y, accel_z)           (绕 X 轴)
pitch = atan2(-accel_x, √(accel_y² + accel_z²))  (绕 Y 轴)

保护条件:
  |accel_z| < 0.01 时 roll = 0
  denom < 0.01 时 pitch = 0
```

**原理**: 静止或准静止时, 加速度计测量重力矢量方向。重力在机体坐标系中的投影给出姿态角。

**参考**: Mark Pedley, "Tilt Sensing Using a Three-Axis Accelerometer", *Freescale Semiconductor AN3461*, 2013.

---

### 3.2 ZYX Tait-Bryan 旋转

**用途**: 将机体坐标系中的 3D 模型顶点旋转到世界坐标系

**旋转顺序**: 先绕 Z (yaw) → 再绕 Y (pitch) → 最后绕 X (roll)

```
R = Rz(γ) × Ry(β) × Rx(α)

Rx(α) = | 1    0      0    |
         | 0  cos α  sin α |
         | 0 -sin α  cos α |

Ry(β) = | cos β  0  -sin β |
         |   0    1    0    |
         | sin β  0   cos β |

Rz(γ) = | cos γ  sin γ  0  |
         |-sin γ  cos γ  0  |
         |   0      0    1  |
```

**旋转公式** (内联实现, 避免矩阵分配):
```
// X 轴旋转
y' = y·cos(roll) - z·sin(roll)
z' = y·sin(roll) + z·cos(roll)

// Y 轴旋转
x' = x·cos(pitch) + z'·sin(pitch)
z''= -x·sin(pitch) + z'·cos(pitch)

// Z 轴旋转
x'' = x'·cos(yaw) - y'·sin(yaw)
y'' = x'·sin(yaw) + y'·cos(yaw)
```

**参考**: James Diebel, "Representing Attitude: Euler Angles, Unit Quaternions, and Rotation Vectors", *Stanford University*, 2006.

---

### 3.3 正交投影

**用途**: 3D → 2D 屏幕坐标, 无透视畸变 (工程视图风格)

**公式**:
```
sx =  W/2 + scale × wx    (wx = 旋转后的 x)
sy =  H/2 - scale × wy    (屏幕 y 向上 = 世界 y 取反)
```

**为什么不用透视投影**: 正交投影是工程/工业 HMI 的标准做法——无透视畸变, 尺寸比例直观。

---

### 3.4 深度感渲染 (Depth Dimming)

**用途**: 用亮度差模拟深度差, 在单色线框图中提供 3D 感知

**算法**:
```
depth = 旋转+投影后的 zworld (越近值越大, 由相机角度定义)
alpha = map(depth, depth_min, depth_max, 0.25, 1.0)
color = blend(edge_color, panel_bg, alpha)
```

**效果**: 近处边线 = 亮绿, 远处边线 = 渐暗融入背景

---

## 4. LoRa 通信 — `protocol.py`

### 4.1 CRC16-CCITT 校验

**用途**: LoRa 无线链路数据完整性校验

**算法**:
```
CRC-16/CCITT-FALSE
多项式: 0x1021 = x¹⁶ + x¹² + x⁵ + 1
初始值: 0xFFFF
输入不反转, 输出不反转

查表法 (256 项预计算表):
for each byte:
  idx = ((crc >> 8) ^ byte) & 0xFF
  crc = ((crc << 8) ^ TABLE[idx]) & 0xFFFF
```

**参考**: ITU-T X.25, ISO/IEC 13239.

---

### 4.2 传感器 UART CRC8 (Dallas 1-Wire)

**用途**: 传感器板 → 主星 UART 数据完整性校验

**算法**:
```
CRC-8/DALLAS (1-Wire)
多项式: 0x31 = x⁸ + x⁵ + x⁴ + 1
初始值: 0x00
```

**参考**: Maxim Integrated, "Understanding and Using Cyclic Redundancy Checks with Dallas Semiconductor iButton Products", *AN27*.

---

## 5. 依赖库提供的算法 (不由我们实现)

| 算法 | 库 | 模块 | 用途 |
|------|-----|------|------|
| FFT (rfft/irfft) | numpy | sstv_decoder | FM 解调解析信号 |
| 反正切 atan2 | numpy/math | cubesat_view_3d, sstv_decoder | 姿态解算, 信号相位 |
| PIL Image resize/convert | Pillow | stereo_ranging, stereo_matcher | 图像缩放, 色彩转换 |
| cv2.ORB_create | opencv | stereo_matcher | oFAST + rBRIEF |
| cv2.StereoSGBM_create | opencv | stereo_matcher | SGM 稠密视差 |
| cv2.initUndistortRectifyMap | opencv | stereo_calib | 校正映射计算 |
| cv2.calibrateCamera | opencv | stereo_calib | 单目标定 |
| cv2.stereoCalibrate | opencv | stereo_calib | 双目标定 |
| cv2.applyColorMap | opencv | stereo_matcher | JET 伪彩色 |
---

*文档版本: 1.0 | 2026-07-16*
