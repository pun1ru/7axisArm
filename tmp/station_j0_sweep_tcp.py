import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch


sys.path.insert(0, r"E:\rm\7axisArm\Host")
from armhost.kinematics import default_dh, forward_frames


OUT_DIR = Path(r"E:\rm\7axisArm\output\images")
PNG_PATH = OUT_DIR / "station_j0_rotation_tcp.png"
SVG_PATH = OUT_DIR / "station_j0_rotation_tcp.svg"

font_path = Path(r"C:\Windows\Fonts\msyh.ttc")
if font_path.exists():
    font_manager.fontManager.addfont(str(font_path))
    plt.rcParams["font.family"] = "Microsoft YaHei"
else:
    plt.rcParams["font.family"] = "DejaVu Sans"
plt.rcParams["axes.unicode_minus"] = False

table = default_dh(3)
q0 = np.linspace(0.0, 360.0, 3601)
points = []
for angle in q0:
    frames = forward_frames(table, (angle, 90.0, -90.0))
    points.append((frames[-1] @ table.tool_transform)[:3, 3])
points = np.asarray(points)
points_mm = points * 1000.0

x_min, x_max = float(points_mm[:, 0].min()), float(points_mm[:, 0].max())
y_min, y_max = float(points_mm[:, 1].min()), float(points_mm[:, 1].max())
z_min, z_max = float(points_mm[:, 2].min()), float(points_mm[:, 2].max())
radius = (x_max - x_min) / 2.0

fig = plt.figure(figsize=(13.0, 7.4), dpi=220, facecolor="#f7f8fa")
gs = fig.add_gridspec(1, 2, width_ratios=(1.45, 1.0), wspace=0.08)
ax3 = fig.add_subplot(gs[0, 0], projection="3d")
panel = fig.add_subplot(gs[0, 1])
panel.axis("off")

fig.suptitle(
    "Station J0 整圈旋转 - TCP 轨迹",
    fontsize=21,
    fontweight="bold",
    color="#17202a",
    y=0.965,
)

ax3.plot(
    points_mm[:, 0],
    points_mm[:, 1],
    points_mm[:, 2],
    color="#1565c0",
    linewidth=3.2,
    label="J0: 0° -> 360°",
)

samples = [0.0, 90.0, 180.0, 270.0]
for angle in samples:
    frames = forward_frames(table, (angle, 90.0, -90.0))
    point = (frames[-1] @ table.tool_transform)[:3, 3] * 1000.0
    ax3.scatter(*point, s=60, color="#ef6c00", edgecolor="white", linewidth=1.0)
    ax3.text(
        point[0] + 12,
        point[1] + 4,
        point[2] + 12,
        f"{angle:.0f}°",
        fontsize=9.5,
        color="#bf360c",
    )

# Base frame.
base_axes = np.eye(3) * 80.0
colors = ("#e53935", "#43a047", "#1e88e5")
for axis_index, color in enumerate(colors):
    ax3.quiver(
        0,
        0,
        0,
        *base_axes[:, axis_index],
        color=color,
        linewidth=2.0,
        arrow_length_ratio=0.2,
    )
ax3.scatter(0, 0, 0, s=45, color="#263238", edgecolor="white", zorder=20)

limit = max(abs(x_min), abs(x_max), abs(z_min), abs(z_max)) * 1.16
ax3.set_xlim(-limit, limit)
ax3.set_ylim(y_min - 80, y_max + 80)
ax3.set_zlim(-limit, limit)
ax3.set_box_aspect((1.0, 0.22, 1.0))
ax3.view_init(elev=22, azim=-52)
ax3.set_xlabel("X (mm)", labelpad=8)
ax3.set_yticks([])
ax3.set_zlabel("Z (mm)", labelpad=8)
ax3.grid(True, alpha=0.22)
ax3.set_facecolor("white")
ax3.legend(loc="upper left", frameon=False)

panel.set_xlim(0, 1)
panel.set_ylim(0, 1)
card = FancyBboxPatch(
    (0.02, 0.05),
    0.95,
    0.88,
    boxstyle="round,pad=0.012,rounding_size=0.022",
    facecolor="white",
    edgecolor="#cfd8dc",
    linewidth=1.2,
)
panel.add_patch(card)

panel.text(0.07, 0.86, "固定条件", fontsize=13, fontweight="bold", color="#17202a")
panel.text(0.07, 0.81, "θJ1 = +90°", fontsize=11, color="#37474f")
panel.text(0.07, 0.77, "θJ2 = -90°", fontsize=11, color="#37474f")
panel.text(0.07, 0.73, "θJ0 = 0° -> 360°", fontsize=11, color="#37474f")

panel.text(0.07, 0.64, "TCP 坐标范围", fontsize=13, fontweight="bold", color="#17202a")
panel.text(0.07, 0.59, f"X: {x_min:+.3f}  ~  {x_max:+.3f} mm", fontsize=11, color="#37474f")
panel.text(0.07, 0.55, f"Y: {y_min:+.3f}  ~  {y_max:+.3f} mm", fontsize=11, color="#37474f")
panel.text(0.07, 0.51, f"Z: {z_min:+.3f}  ~  {z_max:+.3f} mm", fontsize=11, color="#37474f")

panel.text(0.07, 0.42, "轨迹几何", fontsize=13, fontweight="bold", color="#17202a")
panel.text(0.07, 0.37, "平面：X-Z 平面", fontsize=11, color="#37474f")
panel.text(0.07, 0.33, "圆心：(X,Y,Z) = (0, +140.5, 0) mm", fontsize=11, color="#37474f")
panel.text(0.07, 0.29, f"半径：{radius:.3f} mm", fontsize=11, color="#37474f")

panel.text(0.07, 0.215, "关键点", fontsize=13, fontweight="bold", color="#17202a")
key_y = 0.180
for angle in samples:
    frames = forward_frames(table, (angle, 90.0, -90.0))
    point = (frames[-1] @ table.tool_transform)[:3, 3] * 1000.0
    panel.text(
        0.08,
        key_y,
        f"J0={angle:3.0f}°   ({point[0]:+.2f}, {point[1]:+.2f}, {point[2]:+.2f}) mm",
        fontsize=9.8,
        color="#455a64",
    )
    key_y -= 0.030

OUT_DIR.mkdir(parents=True, exist_ok=True)
fig.savefig(PNG_PATH, dpi=220, bbox_inches="tight", facecolor=fig.get_facecolor())
fig.savefig(SVG_PATH, bbox_inches="tight", facecolor=fig.get_facecolor())
plt.close(fig)

print(PNG_PATH)
print(SVG_PATH)
