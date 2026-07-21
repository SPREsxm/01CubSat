#!/usr/bin/env python3
"""
=============================================================================
cubesat_view_3d.py — 1U CubeSat 实时 3D 姿态可视化

纯 Tkinter Canvas + 数学库实现:
  - 正交投影线框 3D 渲染
  - ZYX Tait-Bryan 旋转 (Roll/Pitch/Yaw)
  - 深度亮度衰减 (depth dimming)
  - 工业 HMI 暗色风格

无外部依赖 — 仅需 Python stdlib (tkinter + math)

Usage:
    # 独立测试
    python cubesat_view_3d.py

    # 集成到地面站
    from cubesat_view_3d import CubeSatView3D
    view = CubeSatView3D(parent_frame, width=340, height=260)
    view.set_attitude(roll_deg=12.3, pitch_deg=-5.7, yaw_deg=245.1, gyro_z_dps=1.2)
=============================================================================
"""

import math
import tkinter as tk
from typing import Tuple, List

# ═════════════════════════════════════════════════════════════════════════
# Color Scheme — matching groundstation.py industrial dark theme
# ═════════════════════════════════════════════════════════════════════════
CLR = {
    'bg':          '#101316',
    'panel':       '#181d22',
    'border':      '#333b44',
    'text':        '#e6edf3',
    'text_dim':    '#8a949e',
    'accent':      '#42f5b3',   # 主体亮绿 — body edges
    'accent_dim':  '#18a979',   # 暗绿 — solar panels
    'normal':      '#30d158',
    'warning':     '#ffb020',   # 琥珀 — tether points
    'alarm':       '#ff4d5e',
    'value':       '#ffffff',
    'heading':     '#79b8ff',   # 蓝 — Z axis / heading
    'grid':        '#2f3740',   # 中性分隔线 — reference rings
    'label_fg':    '#a0a0a0',   # 标签文字
}


# ═════════════════════════════════════════════════════════════════════════
# 1U CubeSat Wireframe Model Data
# ═════════════════════════════════════════════════════════════════════════
# Model space (right-handed, mm):
#   +X = starboard (右),  +Y = forward (前),  +Z = zenith (上)
#   Origin = geometric center of 100×100×100mm cube

# -- Body cube vertices (indices 0-7) --
BODY_VERTS: Tuple[Tuple[float, float, float], ...] = (
    (-50, -50, -50),  # 0
    (+50, -50, -50),  # 1
    (+50, +50, -50),  # 2
    (-50, +50, -50),  # 3
    (-50, -50, +50),  # 4
    (+50, -50, +50),  # 5
    (+50, +50, +50),  # 6
    (-50, +50, +50),  # 7
)

# -- Body edges (12 pairs of vertex indices) --
BODY_EDGES: Tuple[Tuple[int, int], ...] = (
    (0, 1), (1, 2), (2, 3), (3, 0),  # -Z face (bottom)
    (4, 5), (5, 6), (6, 7), (7, 4),  # +Z face (top)
    (0, 4), (1, 5), (2, 6), (3, 7),  # vertical struts
)

# -- Solar panel vertices (indices 0-7, separate list) --
# -Y panel: y=-55mm, 140×140mm
# +Y panel: y=+55mm, 140×140mm
PANEL_VERTS: Tuple[Tuple[float, float, float], ...] = (
    (-70, -55, -70),  # 0: -Y panel
    (+70, -55, -70),  # 1
    (+70, -55, +70),  # 2
    (-70, -55, +70),  # 3
    (-70, +55, -70),  # 4: +Y panel
    (+70, +55, -70),  # 5
    (+70, +55, +70),  # 6
    (-70, +55, +70),  # 7
)

# -- Panel edges (per panel) --
PANEL_EDGES: Tuple[Tuple[int, int], ...] = (
    (0, 1), (1, 2), (2, 3), (3, 0),  # -Y panel outline
    (4, 5), (5, 6), (6, 7), (7, 4),  # +Y panel outline
)

# -- Panel struts: connect body face centers to panel face centers --
PANEL_STRUTS: Tuple[Tuple[int, float, float, float, float, float, float], ...] = (
    # (body_vert_idx, px, py, pz) — drawn between body vertex and panel center
    (0, -60, -55, -60),   # body[0] to -Y panel near-corner
    (1, +60, -55, -60),   # body[1] to -Y panel near-corner
    (4, -60, -55, +60),   # body[4] to -Y panel near-corner
    (5, +60, -55, +60),   # body[5] to -Y panel near-corner
    (2, +60, +55, -60),   # body[2] to +Y panel near-corner
    (3, -60, +55, -60),   # body[3] to +Y panel near-corner
    (6, +60, +55, +60),   # body[6] to +Y panel near-corner
    (7, -60, +55, +60),   # body[7] to +Y panel near-corner
)

# -- Tether attachment points on -Y panel (x, y, z in mm) --
TETHER_POINTS: Tuple[Tuple[float, float, float], ...] = (
    (-30, -55, 0),   # Left sub-star tether
    (+30, -55, 0),   # Right sub-star tether
)

# -- Coordinate axis definitions: (dx, dy, dz, color, label) --
AXIS_DEFS: Tuple[Tuple[float, float, float, str, str], ...] = (
    (80, 0, 0, '#ffab00', 'X'),   # +X: amber, starboard
    (0, 80, 0, '#00e676', 'Y'),   # +Y: green, forward
    (0, 0, 80, '#4fc3f7', 'Z'),   # +Z: blue, zenith
)

# Arrowhead geometry
ARROW_LEN = 8.0       # mm
ARROW_ANGLE = math.radians(20)  # half-angle of arrowhead chevron


# ═════════════════════════════════════════════════════════════════════════
# CubeSatView3D — Tkinter Canvas subclass
# ═════════════════════════════════════════════════════════════════════════

class CubeSatView3D(tk.Canvas):
    """Real-time 3D wireframe attitude visualization for a 1U CubeSat.

    Renders on a tk.Canvas using orthographic projection.
    No GPU, no numpy — pure Python + tkinter + math.
    """

    def __init__(self, parent, width: int = 340, height: int = 260, **kwargs):
        super().__init__(parent, width=width, height=height,
                         bg=CLR['panel'], highlightthickness=0,
                         relief=tk.FLAT, **kwargs)

        self.w = width
        self.h = height

        # ── View parameters ──────────────────────────────────────────
        self._recalc_view()

        # ── Attitude state (radians) ──────────────────────────────────
        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = 0.0
        self._gyro_z = 0.0    # display only (°/s)
        self._accel = (0.0, 0.0, 0.0)  # raw accel for readout

        # ── Show reference rings ─────────────────────────────────────
        self._show_rings = True

        # ── Resize handler ───────────────────────────────────────────
        self.bind('<Configure>', self._on_resize)

        # ── Initial draw ─────────────────────────────────────────────
        self.update_display()

    # ── Public API ──────────────────────────────────────────────────────

    def set_attitude(self, roll_deg: float, pitch_deg: float,
                     yaw_deg: float, gyro_z_dps: float = 0.0,
                     accel: tuple = (0.0, 0.0, 0.0)):
        """Update attitude angles from telemetry.

        Args:
            roll_deg:  Roll angle in DEGREES (from accelerometer)
            pitch_deg: Pitch angle in DEGREES (from accelerometer)
            yaw_deg:   Yaw/heading in DEGREES (from magnetometer)
            gyro_z_dps: Gyro Z angular rate in °/s (display only)
            accel:     Raw (ax, ay, az) in g for readout
        """
        self._roll = math.radians(roll_deg)
        self._pitch = math.radians(pitch_deg)
        self._yaw = math.radians(yaw_deg)
        self._gyro_z = gyro_z_dps
        self._accel = accel
        self.update_display()

    def reset_attitude(self):
        """重置姿态到初始位置 (roll=0, pitch=0, yaw=0)"""
        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = 0.0
        self._gyro_z = 0.0
        self._accel = (0.0, 0.0, 0.0)
        self.update_display()

    # ── Internal: View Setup ────────────────────────────────────────────

    def _recalc_view(self):
        """Recompute view parameters (called on init and resize)."""
        self._scale = min(self.w, self.h) / 220.0  # px per mm
        self._cx = self.w / 2.0
        self._cy = max(self.h * 0.42, 60)  # bias up to leave room for text

        # Fixed camera: tilt down 28° around X, then rotate 18° around Z
        # This isometric-like view reveals three faces of the cube.
        vx_rad = math.radians(-28)
        vz_rad = math.radians(-18)
        self._vx_cos = math.cos(vx_rad)
        self._vx_sin = math.sin(vx_rad)
        self._vz_cos = math.cos(vz_rad)
        self._vz_sin = math.sin(vz_rad)

    def _on_resize(self, event):
        """Handle canvas resize."""
        if event.width > 10 and event.height > 10:
            self.w = event.width
            self.h = event.height
            self._recalc_view()
            self.update_display()

    # ── Internal: 3D Math ───────────────────────────────────────────────

    def _rotate(self, x: float, y: float, z: float,
                roll: float, pitch: float, yaw: float
                ) -> Tuple[float, float, float]:
        """Apply ZYX Tait-Bryan rotation: R = Rz(yaw) * Ry(pitch) * Rx(roll).

        Returns world-space coordinates (wx, wy, wz).
        """
        # Rx(roll) — rotation about X
        cr, sr = math.cos(roll), math.sin(roll)
        y1 = y * cr - z * sr
        z1 = y * sr + z * cr

        # Ry(pitch) — rotation about Y
        cp, sp = math.cos(pitch), math.sin(pitch)
        x2 = x * cp + z1 * sp
        z2 = -x * sp + z1 * cp

        # Rz(yaw) — rotation about Z
        cy, sy = math.cos(yaw), math.sin(yaw)
        x3 = x2 * cy - y1 * sy
        y3 = x2 * sy + y1 * cy

        return (x3, y3, z2)

    def _project(self, wx: float, wy: float, wz: float
                 ) -> Tuple[float, float, float]:
        """World space → screen space via orthographic projection.

        Returns (screen_x, screen_y, view_depth).
        view_depth is used for depth dimming (positive = closer to camera).
        """
        # Apply fixed view rotation: Rx(-vx_angle) then Rz(-vz_angle)
        vy = wy * self._vx_cos - wz * self._vx_sin
        vz = wy * self._vx_sin + wz * self._vx_cos
        vx = wx * self._vz_cos - vy * self._vz_sin
        vy = wx * self._vz_sin + vy * self._vz_cos

        # Orthographic: drop z, scale and translate
        sx = self._cx + vx * self._scale
        sy = self._cy - vy * self._scale  # screen Y flips

        return (sx, sy, vz)

    def _depth_alpha(self, depth: float) -> float:
        """Map view depth to opacity factor [0.25, 1.0].

        depth is in mm after view rotation.  The model spans roughly
        -120..+120mm in view space after rotation.  Closer = higher alpha.
        """
        z_min, z_max = -120.0, 120.0
        t = (depth - z_min) / (z_max - z_min)  # 0..1
        t = max(0.0, min(1.0, t))
        return 0.25 + 0.75 * t

    @staticmethod
    def _dim_color(hex_color: str, alpha: float) -> str:
        """Blend a hex color toward the panel background by alpha factor."""
        r = int(hex_color[1:3], 16)
        g = int(hex_color[3:5], 16)
        b = int(hex_color[5:7], 16)
        # Blend toward panel bg (#16213e = 22, 33, 62)
        r = int(r * alpha + 22 * (1 - alpha))
        g = int(g * alpha + 33 * (1 - alpha))
        b = int(b * alpha + 62 * (1 - alpha))
        return f'#{r:02x}{g:02x}{b:02x}'

    # ── Internal: Drawing ───────────────────────────────────────────────

    def _proj_vert(self, v: Tuple[float, float, float]
                   ) -> Tuple[float, float, float, float]:
        """Rotate and project a model-space vertex.

        Returns (sx, sy, depth, alpha).
        """
        wx, wy, wz = self._rotate(v[0], v[1], v[2],
                                  self._roll, self._pitch, self._yaw)
        sx, sy, depth = self._project(wx, wy, wz)
        alpha = self._depth_alpha(depth)
        return (sx, sy, depth, alpha)

    def _draw_edge(self, v1: Tuple[float, float, float],
                   v2: Tuple[float, float, float],
                   base_color: str):
        """Draw a single edge with depth-based dimming."""
        sx1, sy1, d1, a1 = self._proj_vert(v1)
        sx2, sy2, d2, a2 = self._proj_vert(v2)
        avg_alpha = (a1 + a2) / 2.0
        color = self._dim_color(base_color, avg_alpha)
        self.create_line(sx1, sy1, sx2, sy2, fill=color, width=1,
                         capstyle=tk.ROUND)

    def _draw_body(self):
        """Draw the 1U CubeSat body wireframe."""
        for i, j in BODY_EDGES:
            self._draw_edge(BODY_VERTS[i], BODY_VERTS[j], CLR['accent'])

    def _draw_panels(self):
        """Draw solar panel outlines and struts."""
        # Panel outlines
        for i, j in PANEL_EDGES:
            self._draw_edge(PANEL_VERTS[i], PANEL_VERTS[j], CLR['accent_dim'])

        # Struts — thin lines connecting body to panel centers
        for body_idx, px, py, pz in PANEL_STRUTS:
            self._draw_edge(BODY_VERTS[body_idx], (px, py, pz), CLR['accent_dim'])

    def _draw_tethers(self):
        """Draw tether attachment points on -Y panel."""
        for tx, ty, tz in TETHER_POINTS:
            wx, wy, wz = self._rotate(tx, ty, tz,
                                      self._roll, self._pitch, self._yaw)
            sx, sy, _ = self._project(wx, wy, wz)

            # Small filled circle (always bright — draw on top)
            r = 3
            self.create_oval(sx - r, sy - r, sx + r, sy + r,
                             fill=CLR['warning'], outline='',
                             tags='tether')

    def _draw_axes(self):
        """Draw body-frame coordinate axes from origin."""
        origin = (0.0, 0.0, 0.0)
        for dx, dy, dz, color, label in AXIS_DEFS:
            # Main axis line
            tip = (dx, dy, dz)
            self._draw_edge(origin, tip, color)

            # Arrowhead
            _, _, _, a_tip = self._proj_vert(tip)
            tip_alpha = a_tip
            arrow_color = self._dim_color(color, tip_alpha)

            # Compute arrowhead chevron
            # Normalize axis direction, then compute perpendiculars
            length = math.sqrt(dx*dx + dy*dy + dz*dz)
            ux, uy, uz = dx/length, dy/length, dz/length

            # Find two perpendicular vectors
            if abs(ux) < 0.9:
                p1x, p1y, p1z = 0.0, uz, -uy  # cross with (1,0,0)
            else:
                p1x, p1y, p1z = -uz, 0.0, ux  # cross with (0,1,0)
            plen = math.sqrt(p1x*p1x + p1y*p1y + p1z*p1z)
            p1x /= plen; p1y /= plen; p1z /= plen

            # Second perpendicular: cross(axis, p1)
            p2x = uy * p1z - uz * p1y
            p2y = uz * p1x - ux * p1z
            p2z = ux * p1y - uy * p1x

            # Arrowhead chevron: 4 lines fanning out from tip
            ar = ARROW_LEN
            ca = math.cos(ARROW_ANGLE)
            sa = math.sin(ARROW_ANGLE)
            chev_dirs = [
                (-ux * ca + p1x * sa, -uy * ca + p1y * sa, -uz * ca + p1z * sa),
                (-ux * ca - p1x * sa, -uy * ca - p1y * sa, -uz * ca - p1z * sa),
                (-ux * ca + p2x * sa, -uy * ca + p2y * sa, -uz * ca + p2z * sa),
                (-ux * ca - p2x * sa, -uy * ca - p2y * sa, -uz * ca - p2z * sa),
            ]

            for cdx, cdy, cdz in chev_dirs:
                chev_end = (dx + cdx * ar, dy + cdy * ar, dz + cdz * ar)
                self._draw_edge(tip, chev_end, color)

            # Axis label at slightly beyond tip
            label_off = 12.0
            lx, ly, lz = dx + ux * label_off, dy + uy * label_off, dz + uz * label_off
            wlx, wly, wlz = self._rotate(lx, ly, lz,
                                         self._roll, self._pitch, self._yaw)
            lsx, lsy, _ = self._project(wlx, wly, wlz)
            self.create_text(lsx, lsy, text=label,
                             font=('Consolas', 9, 'bold'),
                             fill=color, anchor='center')

    def _draw_reference_rings(self):
        """Draw three thin reference ellipses at origin in XY/XZ/YZ planes.

        These stay fixed in model space and rotate with the model,
        providing spatial context for the neutral orientation.
        """
        segments = 16
        radius = 65.0  # mm

        for ring_points in self._build_rings(radius, segments):
            prev = None
            for pt in ring_points:
                wx, wy, wz = self._rotate(pt[0], pt[1], pt[2],
                                          self._roll, self._pitch, self._yaw)
                sx, sy, depth = self._project(wx, wy, wz)
                alpha = self._depth_alpha(depth)
                if prev is not None:
                    dim_c = self._dim_color(CLR['grid'], alpha * 0.5)
                    self.create_line(prev[0], prev[1], sx, sy,
                                     fill=dim_c, width=1)
                prev = (sx, sy)

    def _build_rings(self, radius: float, segments: int
                     ) -> Tuple[List, List, List]:
        """Build three orthogonal reference rings in model space."""
        ring_xy = []
        ring_xz = []
        ring_yz = []
        for i in range(segments + 1):
            a = 2.0 * math.pi * i / segments
            c = radius * math.cos(a)
            s = radius * math.sin(a)
            ring_xy.append((c, s, 0.0))    # XY plane (Z=0)
            ring_xz.append((c, 0.0, s))    # XZ plane (Y=0)
            ring_yz.append((0.0, c, s))    # YZ plane (X=0)
        return (ring_xy, ring_xz, ring_yz)

    def _draw_readout(self):
        """Draw attitude angle readout text overlay."""
        roll_d = math.degrees(self._roll)
        pitch_d = math.degrees(self._pitch)
        yaw_d = math.degrees(self._yaw)

        # Keep angles in display-friendly ranges
        yaw_d = yaw_d % 360.0

        def sign(v):
            return '+' if v >= 0 else ''

        lines = [
            f"ROLL   {sign(roll_d)}{roll_d:6.1f}°",
            f"PITCH  {sign(pitch_d)}{pitch_d:6.1f}°",
            f"YAW     {yaw_d:6.1f}°",
            f"GYRO Z {sign(self._gyro_z)}{self._gyro_z:6.1f}°/s",
            f"ACC  X:{self._accel[0]:+.3f} Y:{self._accel[1]:+.3f} Z:{self._accel[2]:+.3f} g",
        ]

        x = 8
        y = self.h - 14 * len(lines) - 4
        for i, line in enumerate(lines):
            self.create_text(x, y + i * 14, text=line,
                             font=('Consolas', 8), fill=CLR['accent'],
                             anchor='w')

    # ── Main Render ─────────────────────────────────────────────────────

    def update_display(self):
        """Clear canvas and redraw everything."""
        self.delete('all')

        # 1. Reference rings (dimmest, behind everything)
        if self._show_rings:
            self._draw_reference_rings()

        # 2. Coordinate axes
        self._draw_axes()

        # 3. Solar panels
        self._draw_panels()

        # 4. Body cube
        self._draw_body()

        # 5. Tether points
        self._draw_tethers()

        # 6. Text readout
        self._draw_readout()


# ═════════════════════════════════════════════════════════════════════════
# Standalone Test Harness
# ═════════════════════════════════════════════════════════════════════════
if __name__ == '__main__':
    import time

    root = tk.Tk()
    root.title("CubeSatView3D — Standalone Test")
    root.configure(bg=CLR['bg'])
    root.geometry("500x400")

    # Title
    tk.Label(root, text=" CubeSatView3D  独立测试",
             font=('Consolas', 10, 'bold'), fg=CLR['heading'],
             bg=CLR['status_bg'] if hasattr(root, 'status_bg') else CLR['bg']
             ).pack(fill=tk.X, pady=(4, 0))

    # 3D View
    view = CubeSatView3D(root, width=420, height=320)
    view.pack(padx=8, pady=8, fill=tk.BOTH, expand=True)

    # Animation state
    start_time = time.time()

    def animate():
        elapsed = time.time() - start_time
        t = elapsed * 0.6  # 0.6 Hz base rate

        # Smooth oscillation through all three axes
        roll_d  = 30.0 * math.sin(t * 1.3)       # ±30° roll
        pitch_d = 20.0 * math.sin(t * 0.9 + 1.0) # ±20° pitch
        yaw_d   = 180.0 + 90.0 * math.sin(t * 0.5)  # 90-270° yaw sweep
        gyro    = 15.0 * math.cos(t * 1.3)       # gyro Z derivative

        # Simulated accel values consistent with roll/pitch
        ax = math.sin(math.radians(pitch_d)) * 0.5
        ay = math.sin(math.radians(roll_d)) * 0.3
        az = math.cos(math.radians(roll_d)) * math.cos(math.radians(pitch_d)) * 0.95

        view.set_attitude(roll_d, pitch_d, yaw_d, gyro, (ax, ay, az))
        root.after(50, animate)  # ~20 Hz animation

    animate()
    root.mainloop()
