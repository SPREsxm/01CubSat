"""
stereo_calib.py — 双目相机标定参数管理

功能:
  - 从 stereo_calib.json 加载/保存标定参数
  - 简化模式 (硬编码 OV3660 QVGA 典型值, 无需标定文件)
  - 立体校正 (去畸变 + 极线对齐) via cv2.initUndistortRectifyMap
  - 批量棋盘格标定 (calibrate_from_images)

依赖: opencv-python>=4.8, numpy, Pillow

集成:
  from stereo_calib import StereoCalibration
  calib = StereoCalibration('stereo_calib.json')  # 或 None 简化模式
  rectL, rectR = calib.rectify(left_img, right_img)
"""

import json
import os
import numpy as np
from PIL import Image

try:
    import cv2
except ImportError:
    cv2 = None
    import warnings
    warnings.warn("opencv-python 未安装 — stereo_calib 仅支持简化模式")


class StereoCalibration:
    """双目相机标定参数 — 加载/保存/校正"""

    # 默认参数文件 (在 GroundStation 目录下)
    DEFAULT_CALIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                       'stereo_calib.json')

    def __init__(self, calib_path: str | None = None):
        """初始化标定参数

        Args:
            calib_path: stereo_calib.json 路径。
                        为 None 时使用简化硬编码参数 (f=500px, 无畸变, B=360mm)。
                        为 '__default__' 时尝试 DEFAULT_CALIB_PATH, 不存在则简化。
        """
        self._init_simplified()

        if calib_path == '__default__':
            calib_path = self.DEFAULT_CALIB_PATH
            if not os.path.exists(calib_path):
                calib_path = None

        if calib_path is not None:
            self.load(calib_path)

    def _init_simplified(self):
        """硬编码 OV3660 QVGA 典型值 (无标定文件时的简化模式)"""
        self.image_width = 320
        self.image_height = 240

        # 内参: fx≈500, 主点在图像中心
        fx, fy = 500.0, 500.0
        cx, cy = 160.0, 120.0  # W/2, H/2

        self.left_K = np.array([
            [fx, 0, cx],
            [0, fy, cy],
            [0,  0,  1]
        ], dtype=np.float64)

        self.right_K = self.left_K.copy()
        self.left_dist = np.zeros(5, dtype=np.float64)
        self.right_dist = np.zeros(5, dtype=np.float64)

        self.R = np.eye(3, dtype=np.float64)
        self.T = np.array([[-360.0], [0.0], [0.0]], dtype=np.float64)
        self.E = np.eye(3, dtype=np.float64)
        self.F = np.eye(3, dtype=np.float64)

        self.R1 = np.eye(3, dtype=np.float64)
        self.R2 = np.eye(3, dtype=np.float64)
        self.P1 = np.hstack([self.left_K, np.zeros((3, 1), dtype=np.float64)])
        self.P2 = np.hstack([self.right_K, np.array([[-360.0 * fx], [0.0], [0.0]], dtype=np.float64)])

        # Q 矩阵: 视差→深度
        # Q[3,3] = 0 if cx == cx', 4×4 映射 (x,y,d,1) → (X,Y,Z,W)
        self.Q = np.array([
            [1, 0, 0, -cx],
            [0, 1, 0, -cy],
            [0, 0, 0,  fx],
            [0, 0, -1.0 / 360.0, (cx - cx) / 360.0]  # same cx → 0
        ], dtype=np.float64)

        self.baseline_mm = 360.0
        self._has_calib = False  # 标记: 是简化参数还是加载的真实参数
        self._rect_maps = None   # 缓存校正映射

    # ═════════════════════════════════════════════════════════════════════
    # JSON 加载/保存
    # ═════════════════════════════════════════════════════════════════════

    def load(self, calib_path: str) -> bool:
        """从 stereo_calib.json 加载标定参数

        返回 True 表示加载成功; False 表示失败 (保持之前参数不变)
        """
        if not os.path.exists(calib_path):
            return False

        try:
            with open(calib_path, 'r', encoding='utf-8') as f:
                data = json.load(f)
        except (json.JSONDecodeError, IOError):
            return False

        try:
            self.image_width = data['image_size'][0]
            self.image_height = data['image_size'][1]

            self.left_K   = np.array(data['left']['camera_matrix'], dtype=np.float64)
            self.left_dist  = np.array(data['left']['dist_coeffs'], dtype=np.float64).ravel()
            self.right_K  = np.array(data['right']['camera_matrix'], dtype=np.float64)
            self.right_dist = np.array(data['right']['dist_coeffs'], dtype=np.float64).ravel()

            self.R = np.array(data['stereo']['R'], dtype=np.float64)
            self.T = np.array(data['stereo']['T'], dtype=np.float64)
            self.E = np.array(data['stereo']['E'], dtype=np.float64)
            self.F = np.array(data['stereo']['F'], dtype=np.float64)

            self.R1 = np.array(data['rectification']['R1'], dtype=np.float64)
            self.R2 = np.array(data['rectification']['R2'], dtype=np.float64)
            self.P1 = np.array(data['rectification']['P1'], dtype=np.float64)
            self.P2 = np.array(data['rectification']['P2'], dtype=np.float64)
            self.Q  = np.array(data['rectification']['Q'], dtype=np.float64)

            self.baseline_mm = abs(self.T[0, 0])  # tx 绝对值

            self._has_calib = True
            self._rect_maps = None  # 清除缓存, 下次 rectify 重新计算
            return True

        except (KeyError, IndexError, ValueError):
            return False

    def save(self, calib_path: str):
        """保存当前参数到 stereo_calib.json"""
        def arr2d(a):
            return a.tolist() if a.ndim == 2 else [a.ravel().tolist()]

        data = {
            'version': '1.0',
            'image_size': [self.image_width, self.image_height],
            'description': 'OV3660 QVGA stereo pair',
            'left': {
                'camera_matrix': arr2d(self.left_K),
                'dist_coeffs': arr2d(self.left_dist),
                'rms_error': 0.0
            },
            'right': {
                'camera_matrix': arr2d(self.right_K),
                'dist_coeffs': arr2d(self.right_dist),
                'rms_error': 0.0
            },
            'stereo': {
                'R': arr2d(self.R), 'T': arr2d(self.T),
                'E': arr2d(self.E), 'F': arr2d(self.F),
                'rms_error': 0.0
            },
            'rectification': {
                'R1': arr2d(self.R1), 'R2': arr2d(self.R2),
                'P1': arr2d(self.P1), 'P2': arr2d(self.P2),
                'Q': arr2d(self.Q)
            },
            'calibration_date': '',
            'chessboard': {
                'pattern_size': [9, 6],
                'square_size_mm': 25.0,
                'num_images': 0
            }
        }
        with open(calib_path, 'w', encoding='utf-8') as f:
            json.dump(data, f, indent=2, ensure_ascii=False)

    @property
    def focal_length_px(self) -> float:
        """校正后的焦距 (从 P1 矩阵提取)"""
        return float(self.P1[0, 0])

    @property
    def has_calib(self) -> bool:
        """是否有真实的标定参数 (非简化模式)"""
        return self._has_calib

    # ═════════════════════════════════════════════════════════════════════
    # 立体校正
    # ═════════════════════════════════════════════════════════════════════

    def rectify(self, left_img: Image.Image,
                right_img: Image.Image) -> tuple[Image.Image, Image.Image]:
        """立体校正: 去畸变 + 极线对齐

        校正后的图像对应点具有相同的 y 坐标 (行对齐), 可直接按行搜索视差。

        Args:
            left_img:  PIL Image 320×240 RGB
            right_img: PIL Image 320×240 RGB

        Returns:
            (rectified_left, rectified_right): 校正后的 PIL Image 对
        """
        if cv2 is None:
            return left_img, right_img  # 无 OpenCV, 透传

        if not self._has_calib and self.focal_length_px == 500.0:
            # 简化模式: 无畸变无校正, 透传
            return left_img, right_img

        w, h = self.image_width, self.image_height

        # 缓存校正映射 (标定参数不变时复用)
        if self._rect_maps is None and self._has_calib:
            mapL1, mapL2 = cv2.initUndistortRectifyMap(
                self.left_K, self.left_dist, self.R1, self.P1,
                (w, h), cv2.CV_32FC1
            )
            mapR1, mapR2 = cv2.initUndistortRectifyMap(
                self.right_K, self.right_dist, self.R2, self.P2,
                (w, h), cv2.CV_32FC1
            )
            self._rect_maps = (mapL1, mapL2, mapR1, mapR2)

        if self._rect_maps is not None:
            mapL1, mapL2, mapR1, mapR2 = self._rect_maps
            # PIL → numpy BGR
            arrL = np.array(left_img.convert('RGB'))[:, :, ::-1].copy()  # RGB → BGR
            arrR = np.array(right_img.convert('RGB'))[:, :, ::-1].copy()
            # 校正
            rectL = cv2.remap(arrL, mapL1, mapL2, cv2.INTER_LINEAR)
            rectR = cv2.remap(arrR, mapR1, mapR2, cv2.INTER_LINEAR)
            # BGR → PIL
            return (
                Image.fromarray(rectL[:, :, ::-1]),
                Image.fromarray(rectR[:, :, ::-1])
            )

        return left_img, right_img

    # ═════════════════════════════════════════════════════════════════════
    # 批量标定
    # ═════════════════════════════════════════════════════════════════════

    @staticmethod
    def calibrate_from_images(
        left_images: list,
        right_images: list,
        chessboard_size: tuple[int, int] = (9, 6),
        square_size_mm: float = 25.0,
        output_path: str | None = None
    ) -> 'StereoCalibration':
        """从棋盘格图像对批量标定

        Args:
            left_images:  左相机棋盘格图像 (文件路径 或 numpy BGR 数组)
            right_images: 右相机棋盘格图像 (与左图一一对应)
            chessboard_size: 内角点数 (列, 行)
            square_size_mm:  方格边长 (mm)
            output_path:     保存路径 (None 则不保存)

        Returns:
            StereoCalibration 实例

        Raises:
            RuntimeError: 标定失败
        """
        if cv2 is None:
            raise RuntimeError("需要 opencv-python 进行标定")

        if len(left_images) != len(right_images):
            raise ValueError("左右图像数量不一致")
        if len(left_images) < 10:
            raise RuntimeError(f"至少需要 10 对图像, 当前只有 {len(left_images)} 对")

        n_cols, n_rows = chessboard_size
        pattern_size = (n_cols, n_rows)

        # 准备世界坐标 (棋盘格角点的 3D 坐标, z=0)
        objp = np.zeros((n_rows * n_cols, 3), np.float32)
        objp[:, :2] = np.mgrid[0:n_cols, 0:n_rows].T.reshape(-1, 2) * square_size_mm

        objpoints = []   # 3D 世界坐标
        imgpoints_l = [] # 左图 2D 像素坐标
        imgpoints_r = [] # 右图 2D 像素坐标
        img_size = None

        def load_img(src):
            """统一加载图像为灰度 numpy"""
            if isinstance(src, str):
                return cv2.imread(src, cv2.IMREAD_GRAYSCALE)
            elif isinstance(src, np.ndarray):
                if src.ndim == 3:
                    return cv2.cvtColor(src, cv2.COLOR_BGR2GRAY)
                return src
            else:
                raise TypeError(f"不支持的类型: {type(src)}")

        for i, (l_src, r_src) in enumerate(zip(left_images, right_images)):
            gray_l = load_img(l_src)
            gray_r = load_img(r_src)

            if img_size is None:
                img_size = (gray_l.shape[1], gray_l.shape[0])
            elif (gray_l.shape[1], gray_l.shape[0]) != img_size:
                continue  # 尺寸不一致, 跳过

            # 检测角点
            ret_l, corners_l = cv2.findChessboardCorners(gray_l, pattern_size, None)
            ret_r, corners_r = cv2.findChessboardCorners(gray_r, pattern_size, None)

            if not (ret_l and ret_r):
                continue

            # 亚像素精化
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            cv2.cornerSubPix(gray_l, corners_l, (11, 11), (-1, -1), criteria)
            cv2.cornerSubPix(gray_r, corners_r, (11, 11), (-1, -1), criteria)

            objpoints.append(objp)
            imgpoints_l.append(corners_l)
            imgpoints_r.append(corners_r)

        n_valid = len(objpoints)
        if n_valid < 10:
            raise RuntimeError(f"有效棋盘格图像对不足: {n_valid}/10 (角点检测失败)")

        print(f"[CALIB] {n_valid}/{len(left_images)} 对图像角点检测成功, 开始标定...")

        # 1. 分别标定左右内参
        ret_l, K_l, dist_l, rvecs_l, tvecs_l = cv2.calibrateCamera(
            objpoints, imgpoints_l, img_size, None, None
        )
        ret_r, K_r, dist_r, rvecs_r, tvecs_r = cv2.calibrateCamera(
            objpoints, imgpoints_r, img_size, None, None
        )

        # 2. 立体标定
        criteria_stereo = (cv2.TERM_CRITERIA_MAX_ITER + cv2.TERM_CRITERIA_EPS, 100, 1e-5)
        ret, K_l, dist_l, K_r, dist_r, R, T, E, F = cv2.stereoCalibrate(
            objpoints, imgpoints_l, imgpoints_r,
            K_l, dist_l, K_r, dist_r, img_size,
            criteria=criteria_stereo,
            flags=cv2.CALIB_FIX_INTRINSIC
        )

        # 3. 立体校正
        R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(
            K_l, dist_l, K_r, dist_r, img_size, R, T,
            alpha=0  # 0 = 裁剪到有效区域
        )

        # 4. 组装 StereoCalibration
        calib = StereoCalibration(None)
        calib.image_width, calib.image_height = img_size

        calib.left_K, calib.left_dist   = K_l, dist_l
        calib.right_K, calib.right_dist = K_r, dist_r
        calib.R, calib.T, calib.E, calib.F = R, T, E, F
        calib.R1, calib.R2, calib.P1, calib.P2, calib.Q = R1, R2, P1, P2, Q

        calib.baseline_mm = abs(T[0, 0])
        calib._has_calib = True
        calib._rect_maps = None

        print(f"[CALIB] 标定完成: fx={K_l[0,0]:.1f}, "
              f"基线={calib.baseline_mm:.1f}mm, "
              f"RMS={ret:.3f}")

        if output_path:
            calib.save(output_path)
            print(f"[CALIB] 已保存到 {output_path}")

        return calib


# ═════════════════════════════════════════════════════════════════════════
# 独立测试
# ═════════════════════════════════════════════════════════════════════════
if __name__ == '__main__':
    print("=== StereoCalibration 测试 ===\n")

    # 1. 测试简化模式
    calib = StereoCalibration(None)
    print(f"1. 简化模式:")
    print(f"   fx={calib.focal_length_px:.1f}px")
    print(f"   基线={calib.baseline_mm:.1f}mm")
    print(f"   左K={calib.left_K.tolist()}")
    print(f"   has_calib={calib.has_calib}")

    # 2. 测试 rectification (简化模式 → 透传)
    test_img = Image.new('RGB', (320, 240), color=(60, 30, 30))
    rL, rR = calib.rectify(test_img, test_img)
    assert rL is test_img or rL.size == test_img.size
    print(f"\n2. rectification 透传: {rL.size}")

    # 3. 测试 JSON 保存/加载
    calib.save('/tmp/test_calib.json')
    calib2 = StereoCalibration('/tmp/test_calib.json')
    print(f"\n3. JSON 保存→加载: has_calib={calib2.has_calib}, fx={calib2.focal_length_px:.1f}")

    # 4. 测试 OpenCV
    if cv2 is not None:
        print(f"\n4. OpenCV {cv2.__version__} 可用")
        print(f"   stereo_calib 就绪")
    else:
        print(f"\n4. OpenCV 不可用 — 仅简化模式")

    print("\n[PASS] 所有测试通过")
