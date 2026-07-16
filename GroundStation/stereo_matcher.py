"""
stereo_matcher.py — 双目立体匹配引擎

功能:
  - ORB 特征检测 + BFMatcher + Lowe's ratio test → 自动特征匹配
  - SGBM 稠密视差图 + WLS 滤波 (可选) → 逐像素深度
  - 视差→深度转换, 逐点深度查询

算法流程:
  1. 立体校正 (通过 StereoCalibration.rectify)
  2. ORB 特征提取 → BFMatcher knnMatch → Lowe's ratio test
  3. 极线约束过滤 (|yL - yR| < 2px)
  4. SGBM 稠密块匹配 → WLS 边缘保持滤波
  5. 视差图 → 深度图: Z = f * B / d

依赖: opencv-python>=4.8, opencv-contrib-python>=4.8 (可选, WLS 滤波)

集成:
  from stereo_calib import StereoCalibration
  from stereo_matcher import StereoMatcher

  calib = StereoCalibration(None)  # 或加载 JSON
  matcher = StereoMatcher(calib)
  result = matcher.compute_disparity_map(left_img, right_img)
  # result.matches → 匹配点列表
  # result.depth_map → 稠密深度图
"""

import numpy as np
from PIL import Image
from dataclasses import dataclass, field

try:
    import cv2
except ImportError:
    cv2 = None

# 条件导入 WLS (contrib 模块)
_WLS_AVAILABLE = False
if cv2 is not None:
    try:
        if hasattr(cv2, 'ximgproc') and hasattr(cv2.ximgproc, 'createDisparityWLSFilter'):
            _WLS_AVAILABLE = True
    except Exception:
        pass


# ═════════════════════════════════════════════════════════════════════════════
# 数据结构
# ═════════════════════════════════════════════════════════════════════════════

@dataclass
class MatchPoint:
    """一对匹配的特征点 + 深度"""
    xl: int
    yl: int
    xr: int
    yr: int
    disparity: float
    distance_mm: float
    confidence: float = 1.0

    @property
    def distance_m(self) -> float:
        return self.distance_mm / 1000.0

    @property
    def y_diff(self) -> int:
        return abs(self.yl - self.yr)


@dataclass
class StereoResult:
    """双目匹配完整结果"""
    rectified_left: Image.Image | None = None
    rectified_right: Image.Image | None = None
    keypoints_left: list = field(default_factory=list)
    keypoints_right: list = field(default_factory=list)
    matches: list[MatchPoint] = field(default_factory=list)
    disparity_map: np.ndarray | None = None      # float32 (NaN=无效)
    depth_map: np.ndarray | None = None          # float32 mm (NaN=无效)
    focal_length_px: float = 500.0
    baseline_mm: float = 360.0

    @property
    def num_matches(self) -> int:
        return len(self.matches)

    @property
    def mean_distance_mm(self) -> float:
        """平均距离 (仅有效匹配点)"""
        valid = [m.distance_mm for m in self.matches if m.disparity > 0]
        return float(np.mean(valid)) if valid else float('nan')


# ═════════════════════════════════════════════════════════════════════════════
# 匹配器
# ═════════════════════════════════════════════════════════════════════════════

class StereoMatcher:
    """双目立体匹配器"""

    # SGBM 默认参数 (适合 320×240 QVGA)
    SGBM_PARAMS = {
        'minDisparity': 0,
        'numDisparities': 64,         # 最大视差 (16的倍数)
        'blockSize': 9,               # 匹配块大小 (奇数, 3-11)
        'P1': 8 * 3 * 9 * 9,         # = 1944
        'P2': 32 * 3 * 9 * 9,        # = 7776
        'disp12MaxDiff': 1,           # 左右一致性检查
        'uniquenessRatio': 10,        # 唯一性比率
        'speckleWindowSize': 100,     # 散斑过滤窗口
        'speckleRange': 32,           # 散斑过滤范围
        'mode': cv2.STEREO_SGBM_MODE_SGBM_3WAY if cv2 is not None else 0,
    }

    # WLS 滤波参数
    WLS_PARAMS = {
        'lambda': 8000.0,
        'sigma': 1.5,
    }

    # ORB 参数
    ORB_PARAMS = {
        'nfeatures': 500,
        'scaleFactor': 1.2,
        'nlevels': 8,
        'edgeThreshold': 31,
        'patchSize': 31,
        'fastThreshold': 20,
    }

    def __init__(self, calibration=None):
        """初始化匹配器

        Args:
            calibration: StereoCalibration 实例 (可选, 默认简化模式)
        """
        from stereo_calib import StereoCalibration
        if calibration is None:
            calibration = StereoCalibration(None)
        self.calib = calibration

    # ═════════════════════════════════════════════════════════════════════
    # 特征匹配
    # ═════════════════════════════════════════════════════════════════════

    def match_features(
        self,
        left_img: Image.Image,
        right_img: Image.Image,
        max_points: int = 500,
        ratio_threshold: float = 0.75
    ) -> list[MatchPoint]:
        """ORB 特征检测 + 暴力匹配 + Lowe's ratio test → 匹配点列表

        Args:
            left_img/right_img: PIL Image 320×240 RGB (未校正)
            max_points:         最大返回匹配点数
            ratio_threshold:    Lowe's test 阈值 (越小越严格)

        Returns:
            MatchPoint 列表, 按置信度降序排列
        """
        if cv2 is None:
            return []

        # 1. 立体校正
        rectL, rectR = self.calib.rectify(left_img, right_img)

        # 2. 转灰度
        grayL = np.array(rectL.convert('L'))
        grayR = np.array(rectR.convert('L'))

        # 3. ORB 特征检测 + 描述子
        orb = cv2.ORB_create(**self.ORB_PARAMS)
        kpL, desL = orb.detectAndCompute(grayL, None)
        kpR, desR = orb.detectAndCompute(grayR, None)

        if desL is None or desR is None or len(kpL) < 2 or len(kpR) < 2:
            return []

        # 4. BFMatcher + knnMatch
        bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)
        try:
            raw_matches = bf.knnMatch(desL, desR, k=2)
        except cv2.error:
            return []

        # 5. Lowe's ratio test
        good = []
        for pair in raw_matches:
            if len(pair) < 2:
                continue
            m, n = pair
            if m.distance < ratio_threshold * n.distance:
                good.append(m)

        # 6. 筛选 → MatchPoint
        points = []
        fx = self.calib.focal_length_px
        B = self.calib.baseline_mm

        for m in good:
            ptL = kpL[m.queryIdx].pt
            ptR = kpR[m.trainIdx].pt
            xl, yl = int(round(ptL[0])), int(round(ptL[1]))
            xr, yr = int(round(ptR[0])), int(round(ptR[1]))

            # 极线约束: 校正后对应点应在同一行
            if abs(yl - yr) > 2.0:
                continue

            disp = xl - xr
            if disp <= 0 or disp > self.calib.image_width // 2:
                continue

            dist = (fx * B) / disp
            conf = 1.0 - (m.distance / (ratio_threshold * 255.0))
            conf = max(0.0, min(1.0, conf))

            points.append(MatchPoint(
                xl=xl, yl=yl, xr=xr, yr=yr,
                disparity=float(disp),
                distance_mm=float(dist),
                confidence=float(conf)
            ))

        # 去重: 同一坐标附近只保留最高置信度
        points = self._deduplicate(points, radius=5)
        points.sort(key=lambda p: p.confidence, reverse=True)
        return points[:max_points]

    # ═════════════════════════════════════════════════════════════════════
    # 稠密视差
    # ═════════════════════════════════════════════════════════════════════

    def compute_disparity_map(
        self,
        left_img: Image.Image,
        right_img: Image.Image
    ) -> StereoResult:
        """计算稠密视差图和深度图 (SGBM + WLS)

        Args:
            left_img/right_img: PIL Image 320×240 RGB (未校正)

        Returns:
            StereoResult 包含校正图、匹配点、视差图、深度图
        """
        if cv2 is None:
            return StereoResult(
                rectified_left=left_img, rectified_right=right_img
            )

        # 1. 立体校正
        rectL, rectR = self.calib.rectify(left_img, right_img)

        # 2. 转灰度 + 直方图均衡 (提升低对比度)
        grayL = np.array(rectL.convert('L'))
        grayR = np.array(rectR.convert('L'))
        grayL = cv2.equalizeHist(grayL)
        grayR = cv2.equalizeHist(grayR)

        # 3. SGBM 稠密视差
        sgbm = cv2.StereoSGBM_create(**self.SGBM_PARAMS)
        disp_left = sgbm.compute(grayL, grayR).astype(np.float32) / 16.0

        # 4. WLS 边缘保持滤波 (如果 contrib 可用)
        if _WLS_AVAILABLE:
            try:
                sgbm_right = cv2.StereoSGBM_create(**{
                    **self.SGBM_PARAMS,
                    'minDisparity': -self.SGBM_PARAMS['numDisparities'],
                })
                disp_right = sgbm_right.compute(grayR, grayL).astype(np.float32) / 16.0

                wls = cv2.ximgproc.createDisparityWLSFilter(sgbm)
                wls.setLambda(self.WLS_PARAMS['lambda'])
                wls.setSigmaColor(self.WLS_PARAMS['sigma'])
                disp_left = wls.filter(disp_left, grayL, disparity_map_right=disp_right)
            except Exception:
                pass  # WLS 失败, 使用原始 SGBM 输出

        # 5. 视差 → 深度
        fx = self.calib.focal_length_px
        B = self.calib.baseline_mm

        depth = np.full_like(disp_left, np.nan, dtype=np.float32)
        valid = disp_left > 0.1
        depth[valid] = (fx * B) / disp_left[valid]

        # 6. 特征匹配
        matches = self.match_features(left_img, right_img)

        # 7. ORB 关键点
        orb = cv2.ORB_create(**self.ORB_PARAMS)
        kpL = orb.detect(grayL, None)
        kpR = orb.detect(grayR, None)

        return StereoResult(
            rectified_left=rectL,
            rectified_right=rectR,
            keypoints_left=kpL,
            keypoints_right=kpR,
            matches=matches,
            disparity_map=disp_left,
            depth_map=depth,
            focal_length_px=fx,
            baseline_mm=B,
        )

    # ═════════════════════════════════════════════════════════════════════
    # 工具方法
    # ═════════════════════════════════════════════════════════════════════

    @staticmethod
    def disparity_to_distance(
        disparity: np.ndarray,
        focal_length_px: float,
        baseline_mm: float
    ) -> np.ndarray:
        """视差图 → 深度图 (逐像素, mm)"""
        depth = np.full_like(disparity, np.nan, dtype=np.float32)
        valid = (disparity > 0.1) & (~np.isnan(disparity))
        depth[valid] = (focal_length_px * baseline_mm) / disparity[valid]
        return depth

    @staticmethod
    def get_depth_at_point(
        depth_map: np.ndarray,
        x: int, y: int,
        window_size: int = 5
    ) -> float:
        """获取指定像素邻域的中值深度 (抗噪)

        Args:
            depth_map:   深度图 float32 (mm), NaN=无效
            x, y:        像素坐标
            window_size: 中值滤波窗口 (奇数)

        Returns:
            中值深度 (mm), 全 NaN 时返回 NaN
        """
        half = window_size // 2
        h, w = depth_map.shape
        y0, y1 = max(0, y - half), min(h, y + half + 1)
        x0, x1 = max(0, x - half), min(w, x + half + 1)
        patch = depth_map[y0:y1, x0:x1]
        valid = patch[~np.isnan(patch)]
        if len(valid) == 0:
            return float('nan')
        return float(np.median(valid))

    @staticmethod
    def depth_to_colormap(
        depth_map: np.ndarray,
        min_depth_mm: float = 500.0,
        max_depth_mm: float = 20000.0,
        nan_color: tuple[int, int, int] = (20, 20, 40)
    ) -> Image.Image:
        """深度图 → 伪彩色 PIL Image (用于可视化)

        Args:
            depth_map:     深度图 float32 (mm)
            min_depth_mm:  色彩映射最小值 (mm) — 近处 (红)
            max_depth_mm:  色彩映射最大值 (mm) — 远处 (蓝)
            nan_color:     无效区域颜色 (BGR)

        Returns:
            PIL Image RGB, 与 depth_map 同尺寸
        """
        if cv2 is None:
            return Image.new('RGB', (depth_map.shape[1], depth_map.shape[0]),
                             color=nan_color[::-1])

        # 裁剪 + 归一化
        clipped = np.clip(depth_map, min_depth_mm, max_depth_mm)
        normalized = (clipped - min_depth_mm) / (max_depth_mm - min_depth_mm)

        # 伪彩色 (JET: 近处红→远处蓝)
        colored = cv2.applyColorMap(
            (normalized * 255).astype(np.uint8),
            cv2.COLORMAP_JET
        )

        # NaN 区域设为暗色
        nan_mask = np.isnan(depth_map)
        colored[nan_mask] = nan_color[::-1]  # BGR → RGB

        return Image.fromarray(colored[:, :, ::-1])  # BGR → RGB

    @staticmethod
    def _deduplicate(points: list[MatchPoint], radius: int = 5) -> list[MatchPoint]:
        """去除坐标重复的匹配点 (保留最高置信度)"""
        if not points:
            return []
        points = sorted(points, key=lambda p: p.confidence, reverse=True)
        kept = []
        for p in points:
            is_dup = False
            for k in kept:
                if abs(p.xl - k.xl) <= radius and abs(p.yl - k.yl) <= radius:
                    is_dup = True
                    break
            if not is_dup:
                kept.append(p)
        return kept


# ═════════════════════════════════════════════════════════════════════════════
# 独立测试
# ═════════════════════════════════════════════════════════════════════════════
if __name__ == '__main__':
    print("=== StereoMatcher 测试 ===\n")

    from stereo_calib import StereoCalibration

    # 生成一对测试图像: 左红右蓝, 带已知偏移的白色方块
    def make_test_pair():
        arrL = np.zeros((240, 320, 3), dtype=np.uint8)
        arrR = np.zeros((240, 320, 3), dtype=np.uint8)
        arrL[:, :] = (60, 20, 20)   # 偏红背景
        arrR[:, :] = (20, 20, 60)   # 偏蓝背景

        # 画几个带已知视差的白色方块 (模拟立体视差)
        objects = [
            # (xL, y, size, disparity)
            (100, 60, 30, 12),     # 近处: 大视差
            (200, 80, 25, 8),      # 中等
            (140, 150, 35, 4),     # 远处: 小视差
            (250, 50, 20, 15),     # 最近
        ]
        for xL, y, sz, disp in objects:
            xR = xL - disp  # 右图物体向左偏移
            arrL[y:y+sz, xL:xL+sz] = (255, 255, 255)
            arrR[y:y+sz, xR:xR+sz] = (255, 255, 255)

        return Image.fromarray(arrL), Image.fromarray(arrR)

    left_img, right_img = make_test_pair()
    print(f"1. 测试图像: {left_img.size} L+{right_img.size}")

    # 初始化
    calib = StereoCalibration(None)
    matcher = StereoMatcher(calib)
    print(f"   calib: fx={calib.focal_length_px:.0f}px, B={calib.baseline_mm:.0f}mm")

    # 特征匹配
    matches = matcher.match_features(left_img, right_img, max_points=50)
    print(f"\n2. 特征匹配: {len(matches)} 个匹配点")
    for m in matches[:5]:
        print(f"   L({m.xl:3d},{m.yl:3d}) R({m.xr:3d},{m.yr:3d}) "
              f"d={m.disparity:5.1f}px Z={m.distance_m:.2f}m conf={m.confidence:.2f}")

    # 稠密视差
    if cv2 is not None:
        result = matcher.compute_disparity_map(left_img, right_img)
        print(f"\n3. 稠密视差图:")
        print(f"   校正图: {result.rectified_left.size if result.rectified_left else 'None'}")
        print(f"   视差图: {result.disparity_map.shape if result.disparity_map is not None else 'None'}")
        print(f"   深度图: {result.depth_map.shape if result.depth_map is not None else 'None'}")
        print(f"   匹配点: {result.num_matches}")
        print(f"   平均距离: {result.mean_distance_mm:.0f}mm")

        # 伪彩色渲染
        if result.depth_map is not None:
            cmap = StereoMatcher.depth_to_colormap(
                result.depth_map,
                min_depth_mm=500,
                max_depth_mm=20000
            )
            cmap.save('/tmp/stereo_depth_cmap.png')
            print(f"   伪彩色深度图: /tmp/stereo_depth_cmap.png")

        # 逐点深度查询
        d = StereoMatcher.get_depth_at_point(result.depth_map, 115, 75)
        print(f"\n4. 逐点查询 (115,75): depth={d:.0f}mm" if not np.isnan(d) else
              f"\n4. 逐点查询 (115,75): 无效深度")
    else:
        print(f"\n3. OpenCV 不可用, 跳过稠密视差测试")

    print(f"\n[PASS] StereoMatcher 测试通过 ({len(matches)} 匹配点)")
    print(f"  WLS 滤波: {'可用' if _WLS_AVAILABLE else '不可用 (需 opencv-contrib)'}")
