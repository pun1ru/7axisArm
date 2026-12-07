import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch


OUT_DIR = Path(r"E:\rm\7axisArm\output\images")
PNG_PATH = OUT_DIR / "station_3axis_dh_frames.png"
SVG_PATH = OUT_DIR / "station_3axis_dh_frames.svg"

font_path = Path(r"C:\Windows\Fonts\msyh.ttc")
if font_path.exists():
    font_manager.fontManager.addfont(str(font_path))
    plt.rcParams["font.family"] = "Microsoft YaHei"
else:
    plt.rcParams["font.family"] = "DejaVu Sans"

plt.rcParams["axes.unicode_minus"] = False

DH = np.array(
    [
        [-90.0, 0.0, 0.1405, 0.0],
        [90.0, 0.0, 0.0815, 0.0],
        [-90.0, 0.0, -0.0670, 0.0],
    ],
    dtype=float,
)

Q_DEG = np.array([0.0, 90.0, -90.0], dtype=float)
ENCODER_ZERO = (31000, 29532, 61532)
JOINT_SIGN = ("-", "-", "+")

TOOL = np.array(
    [
        [0.0, 0.0, 1.0, 0.04581],
        [0.0, 1.0, 0.0, 0.0],
        [-1.0, 0.0, 0.0, -0.29593],
        [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=float,
)


def dh_transform(row, q_deg=0.0):
    alpha_deg, a_m, d_m, theta_offset_deg = row
    theta = math.radians(q_deg + theta_offset_deg)
    alpha = math.radians(alpha_deg)
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array(
        [
            [ct, -st, 0.0, a_m],
            [st * ca, ct * ca, -sa, -sa * d_m],
            [st * sa, ct * sa, ca, ca * d_m],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )


frames = [np.eye(4)]
for dh_row, joint_angle_deg in zip(DH, Q_DEG):
    frames.append(frames[-1] @ dh_transform(dh_row, joint_angle_deg))

tcp_frame = frames[-1] @ TOOL

AXIS_COLORS = ("#e53935", "#43a047", "#1e88e5")
AXIS_LEN = 0.065

fig = plt.figure(figsize=(14, 9.0), dpi=220, facecolor="#f7f8fa")
gs = fig.add_gridspec(1, 2, width_ratios=(1.55, 1.0), wspace=0.06)
ax = fig.add_subplot(gs[0, 0], projection="3d")
panel = fig.add_subplot(gs[0, 1])
panel.axis("off")

fig.suptitle(
    "Station 三轴机械臂 - 改进 DH 坐标系",
    fontsize=22,
    fontweight="bold",
    color="#17202a",
    y=0.965,
)


def draw_frame(transform, label, label_color="#263238", axis_len=AXIS_LEN):
    origin = transform[:3, 3]
    axes = transform[:3, :3]
    for axis_index, axis_color in enumerate(AXIS_COLORS):
        vector = axes[:, axis_index] * axis_len
        ax.quiver(
            *origin,
            *vector,
            color=axis_color,
            linewidth=2.1,
            arrow_length_ratio=0.22,
            normalize=False,
        )
    ax.scatter(
        *origin,
        s=85,
        color=label_color,
        edgecolor="white",
        linewidth=1.3,
        depthshade=False,
        zorder=20,
    )
    offset = np.array([0.008, 0.008, 0.014])
    ax.text(
        *(origin + offset),
        label,
        fontsize=12.5,
        fontweight="bold",
        color=label_color,
        zorder=30,
    )


# Link skeleton and ground plate.
origins = [frame[:3, 3] for frame in frames] + [tcp_frame[:3, 3]]
chain = np.vstack(origins)
ax.plot(chain[:, 0], chain[:, 1], chain[:, 2], color="#607d8b", linewidth=5.0, zorder=2)
ax.plot(
    [chain[-1, 0], chain[-1, 0] + 0.05 * tcp_frame[0, 2]],
    [chain[-1, 1], chain[-1, 1] + 0.05 * tcp_frame[1, 2]],
    [chain[-1, 2], chain[-1, 2] + 0.05 * tcp_frame[2, 2]],
    color="#2e7d32",
    linewidth=4.0,
    linestyle="--",
    zorder=2,
)

theta = np.linspace(0.0, 2.0 * math.pi, 80)
plate_radius = 0.083
ax.plot(
    plate_radius * np.cos(theta),
    plate_radius * np.sin(theta),
    np.zeros_like(theta),
    color="#90a4ae",
    linewidth=2.0,
    linestyle=":",
)

# Five requested coordinate systems.
draw_frame(frames[0], "B / O0", "#37474f")
draw_frame(frames[1], "J0 / O1", "#455a64")
draw_frame(frames[2], "J1 / O2", "#455a64")
draw_frame(frames[3], "J2 / O3", "#455a64")
draw_frame(tcp_frame, "TCP", "#1b5e20", axis_len=0.060)

# Axis legend near the origin.
legend_origin = np.array([-0.075, 0.045, 0.145])
for axis_index, (name, color) in enumerate(zip(("X", "Y", "Z"), AXIS_COLORS)):
    vec = np.eye(3)[:, axis_index] * 0.035
    ax.quiver(
        *legend_origin,
        *vec,
        color=color,
        linewidth=2.4,
        arrow_length_ratio=0.25,
        normalize=False,
    )
    ax.text(
        *(legend_origin + vec * 1.18),
        name,
        color=color,
        fontsize=12,
        fontweight="bold",
    )
ax.text(
    legend_origin[0] - 0.006,
    legend_origin[1] - 0.018,
    legend_origin[2] - 0.008,
    "坐标轴",
    fontsize=11,
    color="#455a64",
)

ax.set_xlabel("X (m)", labelpad=8)
ax.set_ylabel("Y (m)", labelpad=8)
ax.set_zlabel("Z (m)", labelpad=8)
ax.set_xlim(-0.06, 0.42)
ax.set_ylim(-0.07, 0.19)
ax.set_zlim(-0.08, 0.18)
ax.set_box_aspect((0.48, 0.26, 0.26))
ax.view_init(elev=24, azim=-58)
ax.grid(True, alpha=0.22)
ax.set_facecolor("#ffffff")
for axis_3d in (ax.xaxis, ax.yaxis, ax.zaxis):
    axis_3d.pane.set_facecolor("#ffffff")
    axis_3d.pane.set_edgecolor("#cfd8dc")

panel.set_xlim(0, 1)
panel.set_ylim(0, 1)

card = FancyBboxPatch(
    (0.015, 0.03),
    0.97,
    0.94,
    boxstyle="round,pad=0.012,rounding_size=0.025",
    facecolor="white",
    edgecolor="#cfd8dc",
    linewidth=1.2,
)
panel.add_patch(card)

panel.text(
    0.06,
    0.92,
    "DH 参数检查",
    fontsize=16,
    fontweight="bold",
    color="#17202a",
)
panel.text(
    0.06,
    0.885,
    "标定姿态 θ = [0°, +90°, -90°]；单位：deg / m",
    fontsize=10.5,
    color="#546e7a",
)

headers = ("Frame", "α", "a", "d", "θoff")
rows = [
    ("J0 -> O1", "-90°", "0", "+0.1405", "0"),
    ("J1 -> O2", "+90°", "0", "+0.0815", "0"),
    ("J2 -> O3", "-90°", "0", "-0.0670", "0"),
]

col_x = (0.08, 0.43, 0.57, 0.70, 0.88)
y0 = 0.82
row_h = 0.060
muted = "#607d8b"

for x, title in zip(col_x, headers):
    panel.text(x, y0, title, fontsize=10.5, fontweight="bold", color="#263238")
panel.plot([0.07, 0.92], [y0 - 0.012, y0 - 0.012], color="#90a4ae", linewidth=1.1)

for row_index, row in enumerate(rows):
    y = y0 - 0.045 - row_index * row_h
    panel.text(col_x[0], y, row[0], fontsize=10.5, fontweight="bold", color="#263238")
    for x, value in zip(col_x[1:], row[1:]):
        panel.text(x, y, value, fontsize=10.5, color="#37474f")

panel.text(
    0.06,
    0.595,
    "TCP 固定变换（第三关节 J3 / 代码 O3）",
    fontsize=14,
    fontweight="bold",
    color="#17202a",
)
panel.text(
    0.06,
    0.558,
    "p = (+45.81, 0, -295.93) mm",
    fontsize=10.8,
    color="#37474f",
)
panel.text(
    0.06,
    0.526,
    "xTCP = -z3,  yTCP = +y3,  zTCP = +x3",
    fontsize=10.8,
    color="#37474f",
)

panel.text(
    0.06,
    0.472,
    "标定姿态下原点（基座系，mm）",
    fontsize=13,
    fontweight="bold",
    color="#17202a",
)
origin_rows = [
    ("O0 / B", frames[0][:3, 3]),
    ("O1 / J0", frames[1][:3, 3]),
    ("O2 / J1", frames[2][:3, 3]),
    ("O3 / J2", frames[3][:3, 3]),
    ("TCP", tcp_frame[:3, 3]),
]
for index, (name, xyz) in enumerate(origin_rows):
    y = 0.432 - index * 0.037
    panel.text(
        0.088,
        y,
        name,
        fontsize=10.5,
        fontweight="bold",
        color="#263238",
    )
    panel.text(
        0.275,
        y,
        f"({xyz[0] * 1000:+7.2f}, {xyz[1] * 1000:+8.2f}, {xyz[2] * 1000:+7.2f})",
        fontsize=10.5,
        color="#37474f",
    )

panel.plot([0.07, 0.92], [0.120, 0.120], color="#cfd8dc", linewidth=1.0)
for axis_index, (name, color) in enumerate(zip(("X", "Y", "Z"), AXIS_COLORS)):
    x = 0.09 + axis_index * 0.14
    panel.annotate(
        "",
        xy=(x + 0.055, 0.092),
        xytext=(x, 0.092),
        arrowprops=dict(arrowstyle="-|>", color=color, linewidth=2.0),
    )
    panel.text(x + 0.063, 0.084, name, fontsize=10.0, color=color, fontweight="bold")

panel.text(
    0.56,
    0.092,
    "B 为 DH 基座；O1/O2/O3 = J0/J1/J2",
    fontsize=9.5,
    color="#455a64",
)
panel.text(
    0.56,
    0.066,
    "绿色虚线：TCP 姿态 Z 轴方向",
    fontsize=9.5,
    color="#2e7d32",
)

panel.text(
    0.06,
    0.245,
    "编码器零点、标定偏置与方向",
    fontsize=11.5,
    fontweight="bold",
    color="#17202a",
)
zero_headers = ((0.075, "ID"), (0.235, "零点"), (0.515, "θ"), (0.735, "方向"))
for x, text in zero_headers:
    panel.text(x, 0.216, text, fontsize=9.0, fontweight="bold", color="#263238")
for index in range(3):
    y = 0.190 - index * 0.026
    panel.text(
        0.075,
        y,
        f"J{index}",
        fontsize=9.4,
        fontweight="bold",
        color="#263238",
    )
    panel.text(
        0.235,
        y,
        f"{ENCODER_ZERO[index]}",
        fontsize=9.2,
        color="#455a64",
    )
    panel.text(0.515, y, f"{Q_DEG[index]:+.0f}°", fontsize=9.2, color="#455a64")
    panel.text(0.735, y, JOINT_SIGN[index], fontsize=9.6, color="#455a64")

OUT_DIR.mkdir(parents=True, exist_ok=True)
fig.savefig(PNG_PATH, dpi=220, bbox_inches="tight", facecolor=fig.get_facecolor())
fig.savefig(SVG_PATH, bbox_inches="tight", facecolor=fig.get_facecolor())
plt.close(fig)

print(PNG_PATH)
print(SVG_PATH)
