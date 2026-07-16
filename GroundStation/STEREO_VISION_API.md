# 双目视觉 API 规格说明书

> **目标**: 补全双目测距的算法部分 — 相机标定、自动特征匹配、稠密视差图。  
> **集成对象**: 现有 `groundstation.py` / `stereo_ranging.py`  
> **编写日期**: 2026-07-16  
> **当前状态**: SSTV 解码 + 手动选点已完成; 本文档定义待实现的算法模块

---

## 1. 系统上下文

```
SSTV 解码器 (已完成)          双目视觉模块 (本文档)           地面站 GUI (已完成)
┌──────────────────┐      ┌─────────────────────────┐      ┌──────────────────────┐
│ sstv_decoder.py  │      │ stereo_calib.py  [新建] │      │ stereo_ranging.py    │
│                  │      │ stereo_matcher.py[新建] │      │   StereoWindow       │
│ 输出:            │      │                         │      │   (已有手动选点)      │
│  PIL Image L     │──→   │ 1. 加载标定参数          │──→   │                      │
│  PIL Image R     │      │ 2. 立体校正             │      │ 新增自动模式:        │
│  (320×240 RGB)   │      │ 3. 自动特征匹配         │      │  导入校正后的图像    │
│                  │      │ 4. 稠密视差图           │      │  叠加匹配点/深度     │
└──────────────────┘      └─────────────────────────┘      └──────────────────────┘
```

---

## 2. 新建模块

### 2.1 `GroundStation/stereo_calib.py` — 相机标定

负责加载/保存标定参数，并提供立体校正功能。

#### 2.1.1 数据格式 — `stereo_calib.json`

```json
{
  "version": "1.0",
  "image_size": [320, 240],
  "description": "OV3660 QVGA stereo pair, baseline ~360mm",
  "left": {
    "camera_matrix": [[fx, 0, cx], [0, fy, cy], [0, 0, 1]],
    "dist_coeffs": [[k1, k2, p1, p2, k3]],
    "rms_error": 0.23
  },
  "right": {
    "camera_matrix": [[fx, 0, cx], [0, fy, cy], [0, 0, 1]],
    "dist_coeffs": [[k1, k2, p1, p2, k3]],
    "rms_error": 0.21
  },
  "stereo": {
    "R": [[r11, r12, r13], [r21, r22, r23], [r31, r32, r33]],
    "T": [[tx_mm], [ty_mm], [tz_mm]],
    "E": [[e11, e12, e13], [e21, e22, e23], [e31, e32, e33]],
    "F": [[f11, f12, f13], [f21, f22, f23], [f31, f32, f33]],
    "rms_error": 0.35
  },
  "rectification": {
    "R1": [[r11, r12, r13], [r21, r22, r23], [r31, r32, r33]],
    "R2": [[r11, r12, r13], [r21, r22, r23], [r31, r32, r33]],
    "P1": [[fx, 0, cx, 0], [0, fy, cy, 0], [0, 0, 1, 0]],
    "P2": [[fx, 0, cx, tx*fx], [0, fy, cy, 0], [0, 0, 1, 0]],
    "Q": [[1, 0, 0, -cx], [0, 1, 0, -cy], [0, 0, 0, fx], [0, 0, -1/tx, (cx-cx')/tx]]
  },
  "calibration_date": "2026-07-20",
  "chessboard": {
    "pattern_size": [9, 6],
    "square_size_mm": 25.0,
    "num_images": 25
  }
}
```

**字段说明**:
- `camera_matrix`: 3×3 内参矩阵 (fx, fy 像素焦距; cx, cy 主点)
- `dist_coeffs`: 1×5 畸变系数 [k1, k2, p1, p2, k3]
- `R`: 3×3 右相机相对左相机的旋转矩阵
- `T`: 3×1 平移向量 (mm), tx 应接近 -360
- `R1/R2`: 3×3 左右相机校正旋转矩阵
- `P1/P2`: 3×4 左右相机校正投影矩阵
- `Q`: 4×4 视差→深度映射矩阵

#### 2.1.2 API

```python
class StereoCalibration:
    """双目相机标定参数管理"""

    def __init__(self, calib_path: str | None = None):
        """
        Args:
            calib_path: stereo_calib.json 的路径。
                        为 None 时使用简化的硬编码参数 (f=500px, 无畸变)。
        """

    # ── 属性 (从 JSON 加载后设置) ──────────────────────────────────
    image_width: int          # 图像宽度 (320)
    image_height: int         # 图像高度 (240)
    left_K: np.ndarray        # 左相机内参 3×3
    left_dist: np.ndarray     # 左相机畸变 1×5
    right_K: np.ndarray       # 右相机内参 3×3
    right_dist: np.ndarray    # 右相机畸变 1×5
    R: np.ndarray             # 立体旋转 3×3
    T: np.ndarray             # 立体平移 3×1 (mm)
    R1: np.ndarray            # 左校正旋转 3×3
    R2: np.ndarray            # 右校正旋转 3×3
    P1: np.ndarray            # 左校正投影 3×4
    P2: np.ndarray            # 右校正投影 3×4
    Q: np.ndarray             # 深度映射 4×4
    baseline_mm: float        # 基线长度 (从 T 的 x 分量取绝对值)

    # ── 方法 ──────────────────────────────────────────────────────

    def load(self, calib_path: str) -> bool:
        """从 stereo_calib.json 加载标定参数。
        返回 True 表示加载成功, False 表示文件不存在/格式错误。
        加载失败时保持之前的参数不变。
        """

    def save(self, calib_path: str):
        """保存当前参数到 stereo_calib.json"""

    def rectify(self, left_img: Image.Image,
                right_img: Image.Image) -> tuple[Image.Image, Image.Image]:
        """
        对左右图进行立体校正 (去畸变 + 极线对齐)。

        校正后的图像:
        - 尺寸与输入相同 (320×240)
        - 对应点具有相同的 y 坐标 (行对齐, |yL - yR| < 1px)
        - 可以直接按行搜索视差

        Args:
            left_img:  PIL Image 320×240 RGB (来自 SSTV 解码器)
            right_img: PIL Image 320×240 RGB

        Returns:
            (rectified_left, rectified_right): 校正后的 PIL Image 对

        Implementation:
            1. 若无标定参数 → 直接返回原图 (透传)
            2. 若有标定参数:
               a. PIL Image → numpy BGR (for OpenCV)
               b. cv2.initUndistortRectifyMap(left_K, left_dist, R1, P1, ...)
               c. cv2.initUndistortRectifyMap(right_K, right_dist, R2, P2, ...)
               d. cv2.remap() 两次
               e. numpy BGR → PIL Image
        """

    @staticmethod
    def calibrate_from_images(
        left_images: list[str | np.ndarray],
        right_images: list[str | np.ndarray],
        chessboard_size: tuple[int, int] = (9, 6),
        square_size_mm: float = 25.0,
        output_path: str = 'stereo_calib.json'
    ) -> 'StereoCalibration':
        """
        从棋盘格图像对批量标定。

        标定流程:
        1. 对每对图像, cv2.findChessboardCorners() 检测角点
        2. cv2.cornerSubPix() 亚像素精化
        3. cv2.calibrateCamera() 分别标定左右内参
        4. cv2.stereoCalibrate() 立体标定 (R, T, E, F)
        5. cv2.stereoRectify() 计算校正矩阵 (R1,R2,P1,P2,Q)
        6. 保存到 output_path

        Args:
            left_images:  左相机棋盘格图像列表 (文件路径或 numpy BGR 数组)
            right_images: 右相机棋盘格图像列表 (与左图一一对应)
            chessboard_size: 棋盘格内角点数 (列数, 行数)
            square_size_mm:  棋盘格方格边长 (mm)
            output_path:     输出 JSON 路径

        Returns:
            StereoCalibration 实例 (已包含所有标定参数)

        Raises:
            RuntimeError: 标定失败 (角点检测不足、图像对不匹配等)
        """
```

#### 2.1.3 简化模式 (无标定参数时)

当 `calib_path=None` 时, 使用硬编码的简化参数:

```python
# 硬编码 OV3660 QVGA 典型值
left_K = right_K = np.array([
    [500.0, 0.0, 160.0],   # fx=500, cx=W/2
    [0.0, 500.0, 120.0],   # fy=500, cy=H/2
    [0.0, 0.0, 1.0]
])
left_dist = right_dist = np.zeros(5)  # 无畸变
R = np.eye(3)                           # 无旋转
T = np.array([[-360.0], [0.0], [0.0]]) # 基线 360mm
R1 = R2 = np.eye(3)
P1 = P2 = left_K  # (简化: 截取 3×3 部分)
Q = np.eye(4)     # (简化: 从 f,B,cx,cy 构造)
baseline_mm = 360.0
```

在此模式下 `rectify()` 透传原图。

---

### 2.2 `GroundStation/stereo_matcher.py` — 立体匹配

负责自动特征匹配 + 稠密视差计算 + 深度图生成。

#### 2.2.1 数据结构

```python
@dataclass
class MatchPoint:
    """一对匹配点"""
    xl: int          # 左图像素 x (校正后)
    yl: int          # 左图像素 y (校正后)
    xr: int          # 右图像素 x (校正后)
    yr: int          # 右图像素 y (校正后)
    disparity: float # 视差 = xl - xr (px)
    distance_mm: float # 深度 Z = f * B / d
    confidence: float  # 匹配置信度 [0.0, 1.0]

@dataclass
class StereoResult:
    """双目匹配完整结果"""
    rectified_left: Image.Image    # 校正后的左图 (320×240)
    rectified_right: Image.Image   # 校正后的右图 (320×240)
    keypoints_left: list           # 左图特征点 (cv2.KeyPoint 列表)
    keypoints_right: list          # 右图特征点
    matches: list[MatchPoint]      # 成功匹配的点对 (已过滤)
    disparity_map: np.ndarray      # 稠密视差图 320×240 float32 (NaN=无效)
    depth_map: np.ndarray          # 稠密深度图 320×240 float32 (mm, NaN=无效)
    focal_length_px: float         # 实际使用的焦距 (从标定参数获取)
    baseline_mm: float             # 基线长度
```

#### 2.2.2 API

```python
class StereoMatcher:
    """双目立体匹配器 — 特征匹配 + 稠密视差"""

    def __init__(self, calibration: StereoCalibration):
        """
        Args:
            calibration: StereoCalibration 实例 (含标定参数或简化参数)
        """

    # ── 属性 ──────────────────────────────────────────────────────

    calib: StereoCalibration    # 标定参数引用

    # ── 方法 ──────────────────────────────────────────────────────

    def match_features(
        self,
        left_img: Image.Image,
        right_img: Image.Image,
        max_points: int = 500,
        ratio_threshold: float = 0.75
    ) -> list[MatchPoint]:
        """
        在左右图中自动检测并匹配特征点, 返回匹配点列表。

        算法流程:
        1. 立体校正: self.calib.rectify(left_img, right_img)
        2. ORB 特征检测: cv2.ORB_create(nfeatures=max_points)
           - 检测 + 计算 descriptors (left 和 right 分别)
        3. 暴力匹配: cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)
           - knnMatch(k=2) 获取每个点的最佳两个匹配
        4. Lowe's ratio test: 保留 best.distance < ratio_threshold * second.distance
        5. 极线约束过滤:
           校正后对应点应在同一行: 丢弃 |yL - yR| > 2.0 的匹配对
        6. 视差过滤:
           丢弃 disparity <= 0 或 disparity > width/2 的点
        7. 距离计算: Z = calib.fx * calib.baseline_mm / disparity
        8. 置信度估算: confidence = 1.0 - (distance_ratio / ratio_threshold)
           clamp 到 [0, 1]
        9. 按置信度降序排列, 返回前 max_points 个

        Args:
            left_img:      左图像 (PIL Image, 未校正)
            right_img:     右图像 (PIL Image, 未校正)
            max_points:    最大返回匹配点数
            ratio_threshold: Lowe's ratio test 阈值 (越小越严格)

        Returns:
            MatchPoint 列表 (按 confidence 降序)
            匹配点不足时返回空列表 (不是抛异常)
        """

    def compute_disparity_map(
        self,
        left_img: Image.Image,
        right_img: Image.Image
    ) -> StereoResult:
        """
        计算稠密视差图和深度图。

        算法流程:
        1. 立体校正: self.calib.rectify(left_img, right_img)
        2. 转灰度: cv2.cvtColor(COLOR_RGB2GRAY)
        3. 直方图均衡化 (可选, 提升低对比度场景):
           cv2.equalizeHist()
        4. SGBM 块匹配:
           stereo = cv2.StereoSGBM_create(
               minDisparity=0,
               numDisparities=64,          # 最大视差搜索范围
               blockSize=9,                # 匹配块大小 (奇数)
               P1=8 * 3 * 9**2,           # 平滑惩罚1
               P2=32 * 3 * 9**2,          # 平滑惩罚2
               disp12MaxDiff=1,            # 左右一致性检查阈值
               uniquenessRatio=10,         # 唯一性比率
               speckleWindowSize=100,      # 散斑过滤窗口
               speckleRange=32,            # 散斑过滤范围
           )
           disparity = stereo.compute(grayL, grayR).astype(np.float32) / 16.0
           - 除以16是因为 SGBM 输出为 16× 实际视差 (4-bit 亚像素)
        5. WLS 滤波 (加权最小二乘, 可选, 提升边缘质量):
           wls_filter = cv2.ximgproc.createDisparityWLSFilter(stereo)
           wls_filter.setLambda(8000)
           wls_filter.setSigmaColor(1.5)
           filtered_disp = wls_filter.filter(disparity, grayL, ...)
        6. 深度计算:
           depth = calib.fx * calib.baseline_mm / disparity
           视差 ≤ 0 的像素设为 NaN
        7. 特征匹配: self.match_features(left_img, right_img)
        8. 组装 StereoResult 并返回

        Args:
            left_img:  左图像 (PIL Image, 未校正)
            right_img: 右图像 (PIL Image, 未校正)

        Returns:
            StereoResult (含校正图、匹配点、视差图、深度图)

        Notes:
            - numDisparities 必须是 16 的倍数
            - 对于 320×240 QVGA, 建议 numDisparities=64 或 80
            - WLS 滤波需要 opencv-contrib-python
              (如果不可用, 跳过滤波, 保留原始 SGBM 输出)
        """

    @staticmethod
    def disparity_to_distance(
        disparity: np.ndarray,
        focal_length_px: float,
        baseline_mm: float
    ) -> np.ndarray:
        """
        视差图 → 深度图 (逐像素)。

        Args:
            disparity:       视差图 (float32, px), 无效值用 NaN 或 0
            focal_length_px: 校正后的焦距 (从 P1/P2 矩阵获取)
            baseline_mm:     基线长度 (mm)

        Returns:
            深度图 float32 (mm), 无效区域为 NaN
        """

    @staticmethod
    def get_depth_at_point(
        depth_map: np.ndarray,
        x: int, y: int,
        window_size: int = 5
    ) -> float:
        """
        获取指定像素邻域的中值深度 (用于抗噪)。

        Args:
            depth_map:   深度图 float32 (mm)
            x, y:        像素坐标
            window_size: 邻域窗口大小 (奇数)

        Returns:
            中值深度 (mm), 窗口内全部 NaN 时返回 NaN
        """
```

#### 2.2.3 算法参考

| 步骤 | OpenCV 函数 | 关键参数 |
|------|-----------|---------|
| 特征检测 | `cv2.ORB_create(nfeatures=..., scaleFactor=1.2, nlevels=8)` | nfeatures=500 |
| 描述子匹配 | `cv2.BFMatcher(normType=cv2.NORM_HAMMING)` + `knnMatch(k=2)` | k=2 |
| 比率测试 | Lowe's ratio: `m.distance < 0.75 * n.distance` | 0.75 |
| 立体校正 | `cv2.initUndistortRectifyMap()` + `cv2.remap()` | INTER_LINEAR |
| 稠密视差 | `cv2.StereoSGBM_create()` | 参数见上述代码注释 |
| WLS 滤波 | `cv2.ximgproc.createDisparityWLSFilter()` | lambda=8000, sigma=1.5 |

---

## 3. 与现有代码的集成

### 3.1 `stereo_ranging.py` 需要修改的部分

在现有的 `StereoWindow` 类中新增**自动匹配模式**:

```python
# ── 在 StereoWindow 中新增 ──

class StereoWindow(tk.Toplevel):
    def __init__(self, parent, left_img, right_img,
                 focal_length=500, baseline=360,
                 calib_path: str | None = None,    # [NEW]
                 title="双目测距 — Stereo Ranging"):

        # ... 现有初始化代码 ...

        # [NEW] 初始化标定和匹配器
        self.calib = StereoCalibration(calib_path)
        self.matcher = StereoMatcher(self.calib)

        # [NEW] 自动匹配结果缓存
        self._auto_result: StereoResult | None = None

    # [NEW] 自动匹配按钮回调
    def _do_auto_match(self):
        """
        执行自动立体匹配:
        1. self.matcher.compute_disparity_map(left, right)
        2. 将匹配点渲染到左右图 (绿点 = 高置信度, 黄点 = 低)
        3. 将稠密深度图渲染为伪彩色叠加层
        4. 更新历史记录
        """

    # [NEW] 伪彩色深度图渲染
    @staticmethod
    def _depth_to_colormap(depth_map: np.ndarray,
                           min_depth_mm: float = 500,
                           max_depth_mm: float = 20000) -> Image.Image:
        """
        将深度图转为伪彩色图像:
        1. 裁剪到 [min_depth, max_depth]
        2. 归一化到 [0, 255]
        3. cv2.applyColorMap() → COLORMAP_JET 或 COLORMAP_TURBO
        4. numpy BGR → PIL Image
        NaN 区域显示为半透明黑色
        """
```

### 3.2 `groundstation.py` 需要修改的部分

在 `_finish_stereo` 中传入标定参数路径:

```python
def _finish_stereo(self):
    # ... 现有代码 ...
    calib_path = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        'stereo_calib.json'
    )
    # 如果 stereo_calib.json 不存在, StereoCalibration 自动使用简化参数
    win = StereoWindow(self.root, left_img, right_img,
                       focal_length=500, baseline=360,
                       calib_path=calib_path if os.path.exists(calib_path) else None,
                       title="双目测距 — Stereo Ranging")
```

### 3.3 目录结构 (完成后)

```
GroundStation/
├── groundstation.py          # 地面站主程序 (已完成)
├── protocol.py               # LoRa 协议 (已完成)
├── sstv_decoder.py           # Robot36 SSTV 解码 (已完成)
├── audio_capture.py          # 音频采集 (已完成)
├── stereo_ranging.py         # 测距 GUI (已完成, 需补自动模式)
├── stereo_calib.py           # [NEW] 相机标定
├── stereo_matcher.py         # [NEW] 立体匹配
├── stereo_calib.json         # [NEW] 标定参数 (发射前标定后生成)
├── stereo_vision_api.md      # 本文档
├── cubesat_view_3d.py        # 3D 姿态视图 (已完成)
├── requirements.txt          # Python 依赖
└── CubeSat_GroundStation.spec # PyInstaller 配置
```

---

## 4. 依赖

### 4.1 requirements.txt 新增

```
opencv-python>=4.8          # 核心: 标定/校正/匹配/视差
opencv-contrib-python>=4.8  # 可选: WLS 视差滤波 (ximgproc)
```

如果 `opencv-contrib-python` 不可用 (某些平台的 wheel 不包含 contrib), WLS 滤波应静默跳过, 使用原始 SGBM 输出。

### 4.2 导入规范

```python
# 在 stereo_calib.py 和 stereo_matcher.py 中
try:
    import cv2
except ImportError:
    raise ImportError(
        "opencv-python 未安装。请执行:\n"
        "pip install opencv-python opencv-contrib-python"
    )
```

---

## 5. 测试验证

### 5.1 标定测试 (`python stereo_calib.py`)

独立运行 `stereo_calib.py` 时:
1. 检查 OpenCV 可用性
2. 若无 JSON 参数文件 → 打印简化参数并提示"请提供棋盘格图像进行标定"
3. 若有 JSON → 加载并打印所有矩阵, 验证矩阵维度正确
4. 传入一对测试图像 → 运行 `rectify()` → 保存校正结果到 PNG

### 5.2 匹配测试 (`python stereo_matcher.py`)

独立运行时:
1. 加载内置测试图像对 (或要求命令行参数)
2. 用简化标定参数初始化 StereoCalibration
3. 执行 `match_features()` → 打印 Top-10 匹配点
4. 执行 `compute_disparity_map()` → 保存视差图/深度图为 PNG
5. 验证:
   - `match_features()` 返回 ≥10 个匹配点 (对正常场景)
   - `disparity_map` 无全 NaN
   - `depth_map` 数值范围合理 (0.5m ~ 50m)

### 5.3 集成测试

1. `python stereo_ranging.py` → 打开手动选点窗口 (现有功能不受影响)
2. 新增 `[自动匹配]` 按钮 → 执行匹配 → 叠加结果显示
3. `python groundstation.py` → 立体拍照 → 解码完成 → 测距窗口弹出 → 自动模式可用

---

## 6. 实现优先级

| 优先级 | 模块 | 工作量 | 说明 |
|--------|------|--------|------|
| **P0** | `stereo_calib.py` — 简化模式 | 2h | 硬编码参数 + `rectify()` 透传 |
| **P0** | `stereo_matcher.py` — `match_features()` | 4h | ORB + BFMatcher + Lowe's test |
| **P1** | `stereo_calib.py` — JSON 加载 | 1h | 完整标定参数加载 + rectify |
| **P1** | `stereo_ranging.py` — 集成自动模式 | 3h | 按钮 + 匹配点渲染 + 历史更新 |
| **P2** | `stereo_matcher.py` — `compute_disparity_map()` | 4h | SGBM + WLS + 伪彩色渲染 |
| **P2** | `stereo_calib.py` — `calibrate_from_images()` | 3h | 棋盘格批量标定 |
| **P3** | WLS 滤波 | 1h | 视差图边缘优化 |
| **P3** | 亚像素视差精化 | 2h | 抛物线插值提升精度 |

---

## 7. 接口契约 (给集成者)

### 7.1 输入不变

两个模块的入口始终是:
- **左图**: `PIL.Image.Image`, `size=(320, 240)`, `mode='RGB'`
- **右图**: `PIL.Image.Image`, `size=(320, 240)`, `mode='RGB'`

来源: `sstv_decoder.SSTVDecoder.feed_samples()` 的返回值。

### 7.2 输出不变

最终输出给 GUI 的数据:
- `list[MatchPoint]` — 用于更新历史记录表
- `PIL.Image.Image` — 校正后图像 / 伪彩色深度图 (可选, 用于叠加显示)

### 7.3 降级策略

```
如果 opencv-python 未安装:
  → stereo_calib.py 只提供简化模式 (f=500, 无畸变)
  → stereo_matcher.py 不可用
  → stereo_ranging.py 只保留手动选点模式 (已实现)

如果 stereo_calib.json 不存在:
  → StereoCalibration 自动使用简化参数
  → rectify() 透传原图 (不校正)
  → 匹配/深度计算仍可执行 (精度略低)

如果 opencv-contrib-python 未安装:
  → WLS 滤波静默跳过
  → 使用原始 SGBM 视差图
```

### 7.4 错误处理

- 所有 OpenCV 调用包装在 try/except 中
- cv2 错误 → 捕获 `cv2.error` → 记录日志 → 返回空结果 (不是崩溃)
- 图像尺寸不匹配 → 在函数入口检查 → 抛出 `ValueError` 并附带清晰消息
- 文件不存在 → `StereoCalibration.load()` 返回 `False`, 不抛异常

---

*文档版本: 1.0 | 2026-07-16 | 给协作开发者使用*
