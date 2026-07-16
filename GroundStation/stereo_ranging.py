"""
stereo_ranging.py — 双目测距 GUI

Tkinter Toplevel 窗口, 工控暗色主题, 手动选点 + 自动立体匹配。
与 groundstation.py 集成 — 立体拍照后自动弹出本窗口。

测距公式:
  Z = f * B / d
    Z = 距离 (mm)
    f = 焦距 (px), 默认 500 (OV3660 QVGA 典型值)
    B = 基线 (mm), 默认 360 (双星间距离)
    d = 视差 = xL - xR (px)

操作模式:
  - 手动: 左右图分别点击选点 → 点击 [计算距离] → 结果显示
  - 自动: 点击 [自动匹配] → ORB特征匹配 + SGBM稠密视差
"""

import os
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
from datetime import datetime
import numpy as np
from PIL import Image, ImageTk

from stereo_calib import StereoCalibration
from stereo_matcher import StereoMatcher, StereoResult


# ═════════════════════════════════════════════════════════════════════════════
# 配色 — 与 groundstation.py 的 CLR 一致
# ═════════════════════════════════════════════════════════════════════════════
CLR = {
    'bg':          '#1a1a2e',
    'panel':       '#16213e',
    'border':      '#2a2a4a',
    'text':        '#e0e0e0',
    'text_dim':    '#808080',
    'accent':      '#00e676',
    'accent_dim':  '#00c853',
    'normal':      '#00c853',
    'warning':     '#ffab00',
    'alarm':       '#ff1744',
    'value':       '#ffffff',
    'heading':     '#4fc3f7',
    'grid':        '#1a237e',
    'btn_bg':      '#252540',
    'btn_fg':      '#e0e0e0',
    'btn_active':  '#00c853',
    'log_bg':      '#0d1117',
    'status_bg':   '#0d1b2a',
}


# ═════════════════════════════════════════════════════════════════════════════
# 测量历史条目
# ═════════════════════════════════════════════════════════════════════════════
class Measurement:
    """单次测量记录"""
    __slots__ = ('index', 'xl', 'yl', 'xr', 'yr',
                 'disparity', 'distance_mm', 'timestamp')

    def __init__(self, index: int, xl: int, yl: int, xr: int, yr: int,
                 disparity: int, distance_mm: float):
        self.index = index
        self.xl, self.yl = xl, yl
        self.xr, self.yr = xr, yr
        self.disparity = disparity
        self.distance_mm = distance_mm
        self.timestamp = datetime.now().strftime('%H:%M:%S')

    @property
    def distance_m(self) -> float:
        return self.distance_mm / 1000.0

    @property
    def y_diff(self) -> int:
        return abs(self.yl - self.yr)

    def __str__(self) -> str:
        yw = f' dy={self.y_diff}' if self.y_diff > 3 else ''
        return (f"#{self.index}  L({self.xl:3d},{self.yl:3d}) R({self.xr:3d},{self.yr:3d})  "
                f"d={self.disparity:3d}px  Z={self.distance_m:.2f}m{yw}")


# ═════════════════════════════════════════════════════════════════════════════
# 双目测距窗口
# ═════════════════════════════════════════════════════════════════════════════
class StereoWindow(tk.Toplevel):
    """双目测距窗口 — 并排显示左右图, 点击选点计算距离"""

    # 显示尺寸 (1.5x 原始 320x240, 便于看清和点击)
    IMG_W = 480
    IMG_H = 360
    CROSSHAIR_SIZE = 12
    FONT = ('Consolas', 10)
    FONT_BOLD = ('Consolas', 10, 'bold')
    FONT_BIG = ('Consolas', 18, 'bold')

    def __init__(self, parent, left_img: Image.Image, right_img: Image.Image,
                 focal_length: int = 500, baseline: int = 360,
                 calib_path: str | None = '__default__',
                 title: str = "双目测距 — Stereo Ranging"):
        super().__init__(parent)
        self.title(title)
        self.configure(bg=CLR['bg'])
        self.geometry("1140x760")
        self.minsize(840, 520)
        self.resizable(True, True)

        # 缩放: 显示坐标 → 原始像素坐标 (SSTV 图像 = 320x240)
        self._sx = left_img.width / self.IMG_W
        self._sy = left_img.height / self.IMG_H

        self.focal_length = focal_length
        self.baseline = baseline

        # 标定与匹配器
        self.calib = StereoCalibration(calib_path)
        self.matcher = StereoMatcher(self.calib)
        self._auto_result: StereoResult | None = None

        # 源图像 (320x240, 用于算法)
        self._src_left = left_img
        self._src_right = right_img

        # 显示图像 (IMG_W x IMG_H)
        self._disp_left = left_img.resize((self.IMG_W, self.IMG_H), Image.NEAREST)
        self._disp_right = right_img.resize((self.IMG_W, self.IMG_H), Image.NEAREST)
        self._tk_left = ImageTk.PhotoImage(self._disp_left)
        self._tk_right = ImageTk.PhotoImage(self._disp_right)

        # 选点 (原始图像坐标 0-319, 0-239)
        self._ptL: tuple | None = None
        self._ptR: tuple | None = None

        self._history: list[Measurement] = []
        self._measure_count = 0

        self._build_ui()
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.transient(parent)
        self.grab_set()

    # ═════════════════════════════════════════════════════════════════════
    # UI
    # ═════════════════════════════════════════════════════════════════════

    def _build_ui(self):
        # ── 标题栏 ──
        tf = tk.Frame(self, bg=CLR['status_bg'], height=30)
        tf.pack(fill=tk.X)
        tf.pack_propagate(False)
        tk.Label(tf, text=" 双目测距 — Stereo Ranging",
                 font=self.FONT_BOLD, fg=CLR['heading'], bg=CLR['status_bg']
                 ).pack(side=tk.LEFT, padx=4)
        self._status_var = tk.StringVar(value="左图点击选目标 → 右图点击同一目标 → [计算距离]")
        tk.Label(tf, textvariable=self._status_var, font=self.FONT,
                 fg=CLR['text_dim'], bg=CLR['status_bg']
                 ).pack(side=tk.RIGHT, padx=8)

        # ── 图像区 ──
        img_frame = tk.Frame(self, bg=CLR['bg'])
        img_frame.pack(fill=tk.BOTH, expand=True, padx=4, pady=4)

        # 左图
        colL = tk.Frame(img_frame, bg=CLR['panel'],
                        highlightbackground=CLR['border'], highlightthickness=1)
        colL.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=2)

        tk.Label(colL, text="左图 (L) — 先点击目标",
                 font=self.FONT_BOLD, fg=CLR['accent'], bg=CLR['panel']
                 ).pack(padx=6, pady=(6, 0), anchor='w')

        self._cvL = tk.Canvas(colL, width=self.IMG_W, height=self.IMG_H,
                               bg=CLR['log_bg'], highlightthickness=1,
                               highlightbackground=CLR['border'])
        self._cvL.pack(padx=8, pady=6, fill=tk.BOTH, expand=True)
        self._cvL.create_image(0, 0, anchor=tk.NW, image=self._tk_left)
        self._cvL.bind('<Button-1>', self._on_click_left)

        self._coordL_var = tk.StringVar(value="L: — (原始坐标)")
        tk.Label(colL, textvariable=self._coordL_var, font=self.FONT,
                 fg=CLR['text'], bg=CLR['panel']
                 ).pack(padx=6, pady=(0, 6), anchor='w')

        # 右图
        colR = tk.Frame(img_frame, bg=CLR['panel'],
                        highlightbackground=CLR['border'], highlightthickness=1)
        colR.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=2)

        tk.Label(colR, text="右图 (R) — 再点击同一点",
                 font=self.FONT_BOLD, fg=CLR['heading'], bg=CLR['panel']
                 ).pack(padx=6, pady=(6, 0), anchor='w')

        self._cvR = tk.Canvas(colR, width=self.IMG_W, height=self.IMG_H,
                               bg=CLR['log_bg'], highlightthickness=1,
                               highlightbackground=CLR['border'])
        self._cvR.pack(padx=8, pady=6, fill=tk.BOTH, expand=True)
        self._cvR.create_image(0, 0, anchor=tk.NW, image=self._tk_right)
        self._cvR.bind('<Button-1>', self._on_click_right)

        self._coordR_var = tk.StringVar(value="R: — (原始坐标)")
        tk.Label(colR, textvariable=self._coordR_var, font=self.FONT,
                 fg=CLR['text'], bg=CLR['panel']
                 ).pack(padx=6, pady=(0, 6), anchor='w')

        # ── 参数 + 结果 ──
        calc = tk.Frame(self, bg=CLR['panel'],
                        highlightbackground=CLR['border'], highlightthickness=1)
        calc.pack(fill=tk.X, padx=6, pady=4)

        row1 = tk.Frame(calc, bg=CLR['panel'])
        row1.pack(fill=tk.X, padx=10, pady=(6, 2))

        tk.Label(row1, text="焦距:", font=self.FONT, fg=CLR['text_dim'],
                 bg=CLR['panel']).pack(side=tk.LEFT)
        self._focal_var = tk.StringVar(value=str(self.focal_length))
        tk.Entry(row1, textvariable=self._focal_var, width=6, font=self.FONT,
                 bg=CLR['btn_bg'], fg=CLR['value'], insertbackground=CLR['accent'],
                 relief=tk.FLAT, justify='center').pack(side=tk.LEFT, padx=2)
        tk.Label(row1, text="px", font=self.FONT, fg=CLR['text_dim'],
                 bg=CLR['panel']).pack(side=tk.LEFT, padx=(0, 16))

        tk.Label(row1, text="基线:", font=self.FONT, fg=CLR['text_dim'],
                 bg=CLR['panel']).pack(side=tk.LEFT)
        self._bl_var = tk.StringVar(value=str(self.baseline))
        tk.Entry(row1, textvariable=self._bl_var, width=5, font=self.FONT,
                 bg=CLR['btn_bg'], fg=CLR['value'], insertbackground=CLR['accent'],
                 relief=tk.FLAT, justify='center').pack(side=tk.LEFT, padx=2)
        tk.Label(row1, text="mm", font=self.FONT, fg=CLR['text_dim'],
                 bg=CLR['panel']).pack(side=tk.LEFT, padx=(0, 16))

        tk.Label(row1, text="视差:", font=self.FONT, fg=CLR['text_dim'],
                 bg=CLR['panel']).pack(side=tk.LEFT)
        self._disp_var = tk.StringVar(value="— px")
        tk.Label(row1, textvariable=self._disp_var, font=('Consolas', 14, 'bold'),
                 fg=CLR['accent'], bg=CLR['panel']).pack(side=tk.LEFT, padx=2)

        tk.Label(row1, text="  距离:", font=self.FONT, fg=CLR['text_dim'],
                 bg=CLR['panel']).pack(side=tk.LEFT)
        self._dist_var = tk.StringVar(value="—")
        tk.Label(row1, textvariable=self._dist_var, font=self.FONT_BIG,
                 fg=CLR['value'], bg=CLR['panel']).pack(side=tk.LEFT, padx=6)

        # 按钮
        row2 = tk.Frame(calc, bg=CLR['panel'])
        row2.pack(fill=tk.X, padx=10, pady=(4, 6))

        def _btn(text, cmd, color=CLR['btn_fg']):
            return tk.Button(row2, text=text, command=cmd,
                             font=self.FONT_BOLD, bg=CLR['btn_bg'], fg=color,
                             activebackground=CLR['btn_active'],
                             activeforeground='#000',
                             relief=tk.FLAT, bd=0, padx=10, pady=4,
                             highlightbackground=CLR['border'], highlightthickness=1)

        _btn("计算距离", self._do_calculate, CLR['accent']).pack(side=tk.LEFT, padx=2)
        _btn("自动匹配", self._do_auto_match, CLR['heading']).pack(side=tk.LEFT, padx=2)
        _btn("重新选点", self._do_reset_points).pack(side=tk.LEFT, padx=2)
        _btn("保存结果", self._do_save).pack(side=tk.LEFT, padx=2)
        _btn("清除全部", self._do_reset_all, CLR['alarm']).pack(side=tk.RIGHT, padx=2)

        # ── 历史 ──
        hist = tk.Frame(self, bg=CLR['panel'],
                        highlightbackground=CLR['border'], highlightthickness=1)
        hist.pack(fill=tk.BOTH, expand=True, padx=6, pady=(0, 4))

        tk.Label(hist, text="测量历史", font=self.FONT_BOLD,
                 fg=CLR['accent'], bg=CLR['panel']).pack(padx=10, pady=(6, 0), anchor='w')

        lf = tk.Frame(hist, bg=CLR['log_bg'])
        lf.pack(fill=tk.BOTH, expand=True, padx=8, pady=6)

        self._hbox = tk.Listbox(lf, bg=CLR['log_bg'], fg=CLR['text'],
                                 font=self.FONT, selectbackground=CLR['border'],
                                 selectforeground=CLR['value'],
                                 relief=tk.FLAT, highlightthickness=0, height=5)
        self._hbox.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        sb = tk.Scrollbar(lf, bg=CLR['panel'], troughcolor=CLR['bg'])
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self._hbox.configure(yscrollcommand=sb.set)
        sb.configure(command=self._hbox.yview)

    # ═════════════════════════════════════════════════════════════════════
    # 交互 — 手动选点
    # ═════════════════════════════════════════════════════════════════════

    def _on_click_left(self, event):
        """左图点击 → 转为原始坐标 → 标记绿十字"""
        ox = int(round(event.x * self._sx))
        oy = int(round(event.y * self._sy))
        ox = max(0, min(ox, 319))
        oy = max(0, min(oy, 239))
        self._ptL = (ox, oy)
        # 在显示坐标画十字
        dx = int(round(ox / self._sx))
        dy = int(round(oy / self._sy))
        self._draw_cross(self._cvL, dx, dy, '#00e676')
        self._coordL_var.set(f"L: ({ox}, {oy})  显示({dx}, {dy})")
        self._status_var.set("已选左点 — 请在右图点击同一目标点, 然后 [计算距离]")

    def _on_click_right(self, event):
        """右图点击 → 转为原始坐标 → 标记橙十字"""
        ox = int(round(event.x * self._sx))
        oy = int(round(event.y * self._sy))
        ox = max(0, min(ox, 319))
        oy = max(0, min(oy, 239))
        self._ptR = (ox, oy)
        dx = int(round(ox / self._sx))
        dy = int(round(oy / self._sy))
        self._draw_cross(self._cvR, dx, dy, '#ffab00')
        self._coordR_var.set(f"R: ({ox}, {oy})  显示({dx}, {dy})")
        self._status_var.set("已选右点 — 点击 [计算距离] 或继续选点")

    def _draw_cross(self, cv: tk.Canvas, x: int, y: int, color: str):
        """在显示坐标 (x,y) 画十字"""
        cv.delete('crosshair')
        s = self.CROSSHAIR_SIZE
        cv.create_line(x, y - s, x, y + s, fill=color, width=2, tags='crosshair')
        cv.create_line(x - s, y, x + s, y, fill=color, width=2, tags='crosshair')
        cv.create_oval(x - 3, y - 3, x + 3, y + 3,
                       outline=color, width=1, tags='crosshair')

    # ═════════════════════════════════════════════════════════════════════
    # 手动计算
    # ═════════════════════════════════════════════════════════════════════

    def _do_calculate(self):
        if self._ptL is None:
            self._status_var.set("请先在左图上点击目标点")
            return
        if self._ptR is None:
            self._status_var.set("请先在右图上点击目标点")
            return

        try:
            f = float(self._focal_var.get())
            B = float(self._bl_var.get())
        except ValueError:
            messagebox.showwarning("参数错误", "焦距和基线必须是数字")
            return

        xl, yl = self._ptL
        xr, yr = self._ptR
        disp = abs(xl - xr)
        y_diff = abs(yl - yr)

        if disp == 0:
            self._disp_var.set("0 px")
            self._dist_var.set("inf")
            self._status_var.set("视差为零 — 两点重合或同一像素, 无法计算距离")
            return

        dist = (f * B) / disp  # mm

        self._disp_var.set(f"{disp} px")
        self._dist_var.set(self._fmt_dist(dist))

        warn = ""
        if disp < 3:
            warn = " | 警告: 视差太小, 精度极低"
        if y_diff > 3:
            warn += f" | dy={y_diff}px (图像可能未校正)"

        self._status_var.set(
            f"计算完成: d={disp}px  Z={self._fmt_dist(dist)}  "
            f"(f={f:.0f}px B={B:.0f}mm){warn}"
        )

        # 记录历史
        self._measure_count += 1
        m = Measurement(self._measure_count, xl, yl, xr, yr, disp, dist)
        self._history.append(m)
        self._hbox.insert(tk.END, str(m))
        self._hbox.see(tk.END)

    # ═════════════════════════════════════════════════════════════════════
    # 自动匹配
    # ═════════════════════════════════════════════════════════════════════

    def _do_auto_match(self):
        """ORB + SGBM 自动立体匹配"""
        self._status_var.set("自动匹配中...")
        self.update_idletasks()

        try:
            result = self.matcher.compute_disparity_map(self._src_left, self._src_right)
            self._auto_result = result

            if result.num_matches > 0:
                self._focal_var.set(f"{result.focal_length_px:.0f}")
                self._bl_var.set(f"{result.baseline_mm:.0f}")

                self._draw_match_overlay(result)

                for m in result.matches[:20]:
                    self._measure_count += 1
                    meas = Measurement(self._measure_count,
                                       m.xl, m.yl, m.xr, m.yr,
                                       int(round(m.disparity)), m.distance_mm)
                    self._history.append(meas)
                    self._hbox.insert(tk.END, str(meas))
                self._hbox.see(tk.END)

                disps = [m.disparity for m in result.matches]
                dists = [m.distance_mm for m in result.matches]
                self._disp_var.set(f"{np.median(disps):.1f} px (中值)")
                self._dist_var.set(self._fmt_dist(np.median(dists)))

                self._status_var.set(
                    f"自动匹配: {result.num_matches}点  中值距离 {self._fmt_dist(np.median(dists))}  "
                    f"fx={result.focal_length_px:.0f}px B={result.baseline_mm:.0f}mm"
                )
            else:
                self._status_var.set("自动匹配失败: 特征点不足 — 请用手动选点")
        except Exception as e:
            self._status_var.set(f"匹配错误: {e}")

    def _draw_match_overlay(self, result: StereoResult):
        self._cvL.delete('auto_match')
        self._cvR.delete('auto_match')
        if not result.matches:
            return

        for m in result.matches[:120]:
            color = '#00e676' if m.confidence > 0.7 else '#ffab00' if m.confidence > 0.4 else '#388e3c'
            dxL = int(m.xl / self._sx)
            dyL = int(m.yl / self._sy)
            dxR = int(m.xr / self._sx)
            dyR = int(m.yr / self._sy)
            r = 3
            self._cvL.create_oval(dxL - r, dyL - r, dxL + r, dyL + r,
                                   fill=color, outline='', tags='auto_match')
            self._cvR.create_oval(dxR - r, dyR - r, dxR + r, dyR + r,
                                   fill=color, outline='', tags='auto_match')
            if m.confidence > 0.7:
                s = 5
                self._cvL.create_line(dxL - s, dyL, dxL + s, dyL, fill=color, tags='auto_match')
                self._cvL.create_line(dxL, dyL - s, dxL, dyL + s, fill=color, tags='auto_match')
                self._cvR.create_line(dxR - s, dyR, dxR + s, dyR, fill=color, tags='auto_match')
                self._cvR.create_line(dxR, dyR - s, dxR, dyR + s, fill=color, tags='auto_match')

    # ═════════════════════════════════════════════════════════════════════
    # 重置 / 保存
    # ═════════════════════════════════════════════════════════════════════

    def _do_reset_points(self):
        self._ptL = None
        self._ptR = None
        self._auto_result = None
        self._cvL.delete('crosshair', 'auto_match')
        self._cvR.delete('crosshair', 'auto_match')
        self._coordL_var.set("L: —")
        self._coordR_var.set("R: —")
        self._disp_var.set("— px")
        self._dist_var.set("—")
        self._status_var.set("左图点击选目标 → 右图点击同一目标 → [计算距离]")

    def _do_reset_all(self):
        self._do_reset_points()
        self._history.clear()
        self._measure_count = 0
        self._hbox.delete(0, tk.END)

    def _do_save(self):
        if not self._history:
            messagebox.showinfo("无数据", "没有测量记录")
            return
        path = filedialog.asksaveasfilename(
            defaultextension='.txt',
            filetypes=[('文本', '*.txt'), ('CSV', '*.csv')],
            initialfile=f"stereo_{datetime.now().strftime('%Y%m%d_%H%M%S')}.txt"
        )
        if not path:
            return
        with open(path, 'w', encoding='utf-8') as f:
            f.write(f"# 双目测距  f={self._focal_var.get()}px  B={self._bl_var.get()}mm\n")
            f.write(f"# {'─'*55}\n")
            f.write(f"# No  L(x,y)      R(x,y)      视差  距离(m)   dy\n")
            for m in self._history:
                f.write(f"  {m.index:2d}  ({m.xl:3d},{m.yl:3d})   "
                        f"({m.xr:3d},{m.yr:3d})   {m.disparity:4d}   "
                        f"{m.distance_m:8.2f}   {m.y_diff:3d}\n")
        self._status_var.set(f"已保存: {os.path.basename(path)}")

    def _on_close(self):
        self.grab_release()
        self.destroy()

    @staticmethod
    def _fmt_dist(mm: float) -> str:
        if mm >= 1_000_000:
            return f"{mm / 1_000_000:.2f} km"
        elif mm >= 1000:
            return f"{mm / 1000:.2f} m"
        elif mm >= 10:
            return f"{mm:.0f} mm"
        else:
            return f"{mm:.1f} mm"


# ═════════════════════════════════════════════════════════════════════════════
# 独立测试
# ═════════════════════════════════════════════════════════════════════════════
if __name__ == '__main__':
    root = tk.Tk()
    root.withdraw()

    # 生成测试图: 左红右蓝 + 已知偏移的白色方块
    arrL = np.zeros((240, 320, 3), dtype=np.uint8)
    arrR = np.zeros((240, 320, 3), dtype=np.uint8)
    arrL[:, :] = (60, 20, 20)
    arrR[:, :] = (20, 20, 60)
    for xL, y, sz, disp in [(100, 60, 30, 12), (200, 80, 25, 8), (140, 150, 35, 4)]:
        arrL[y:y+sz, xL:xL+sz] = (255, 255, 255)
        arrR[y:y+sz, xL-disp:xL-disp+sz] = (255, 255, 255)
    arrL[119, :] = (128, 128, 128)
    arrL[:, 159] = (128, 128, 128)
    arrR[119, :] = (128, 128, 128)
    arrR[:, 159] = (128, 128, 128)

    win = StereoWindow(root, Image.fromarray(arrL), Image.fromarray(arrR))
    print("测距 GUI 已打开 — 点击图像选点 → [计算距离] → 查看结果")
    print("试试点击左白色方块中心, 再点击右图同一方块中心, 然后点 [计算距离]")
    root.mainloop()
