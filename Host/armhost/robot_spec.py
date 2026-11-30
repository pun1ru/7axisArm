"""机型（六轴 / 七轴）定义：关节数以及与关节数绑定的默认参数，集中在这一个文件。

协议、模拟设备、仿真和界面都从这里取值，不再各自写死 7。真机的关节数以 DEVICE_INFO 上报为准，
这里的默认值只用于没有设备可问的场合（模拟设备、仿真、界面启动时的初始布局）。

六轴构型尚未确定：SPEC6 的 DH、零点、方向、限位只是七轴前 6 行的占位，仅用于让六轴的界面和
模拟设备能跑起来，不代表任何真实机械臂；六轴实机待测，确定后改这里即可。

和固件的对应关系：关节数上限 / 下限对应 LibSE/Algorithm/Kinematics/kin_config.h 的
KIN_MAX_JOINTS / KIN_MIN_JOINTS，改了要两边一起改。
"""

from __future__ import annotations

from dataclasses import dataclass

MAX_JOINTS = 7          # 对应固件 KIN_MAX_JOINTS：协议里按关节数组的定长槽位数
MIN_JOINTS = 6          # 对应固件 KIN_MIN_JOINTS
DEFAULT_JOINTS = 7

_DH7 = (
    (0.0, 0.0, 0.0626, 0.0), (90.0, 0.0, 0.0, 0.0), (90.0, 0.0, -0.148, 0.0),
    (90.0, 0.0, 0.0, 0.0), (90.0, 0.0, 0.1, 0.0), (90.0, 0.0, 0.0, 0.0), (90.0, 0.0, 0.0, 0.0),
)
_ZERO7 = (4108, 19268, 6740, 21635, 26560, 32676, 65112)
_DIR7 = (1, 1, -1, 1, 1, 1, -1)
_LIMIT_MIN7 = (-90.0, -20.0, -175.0, -110.0, -175.0, -120.0, -175.0)
_LIMIT_MAX7 = (90.0, 175.0, 175.0, 110.0, 175.0, 70.0, 175.0)


@dataclass(frozen=True)
class ArmSpec:
    joints: int
    name: str
    dh: tuple[tuple[float, float, float, float], ...]    # 每行 alpha_deg, a_m, d_m, theta_offset_deg
    zero: tuple[int, ...]
    direction: tuple[int, ...]
    limit_min_deg: tuple[float, ...]
    limit_max_deg: tuple[float, ...]
    analytic_ik: bool           # 有解析逆解（目前只有七轴 S-R-S）；False 时界面只给数值逆解
    placeholder: bool = False   # True：参数是占位，不对应真实机械臂

    @property
    def joint_names(self) -> tuple[str, ...]:
        return tuple(f"J{i}" for i in range(self.joints))

    @property
    def title(self) -> str:
        return f"{self.joints} 轴" + ("（占位参数，待测）" if self.placeholder else "")


def _make(n: int, analytic_ik: bool, placeholder: bool) -> ArmSpec:
    return ArmSpec(n, f"arm{n}", _DH7[:n], _ZERO7[:n], _DIR7[:n], _LIMIT_MIN7[:n], _LIMIT_MAX7[:n],
                   analytic_ik, placeholder)


SPEC7 = _make(7, analytic_ik=True, placeholder=False)
SPEC6 = _make(6, analytic_ik=False, placeholder=True)
SPECS: dict[int, ArmSpec] = {6: SPEC6, 7: SPEC7}


def valid_joint_count(n: int) -> bool:
    return isinstance(n, int) and MIN_JOINTS <= n <= MAX_JOINTS


def spec_for(joints: int) -> ArmSpec:
    """取机型；关节数不在 MIN_JOINTS..MAX_JOINTS 或还没有机型定义时抛 ValueError。"""
    try:
        return SPECS[int(joints)]
    except (KeyError, TypeError, ValueError):
        raise ValueError(f"不支持的关节数 {joints!r}，应为 {MIN_JOINTS}..{MAX_JOINTS}") from None


def pad_weights(weights, joints: int, fill: float = 1.0) -> tuple[float, ...]:
    """把 joints 个关节权重补到协议的 MAX_JOINTS 个槽位；多出来的槽位设备端忽略。

    传入个数不等于 joints 时抛 ValueError，避免把别的机型的权重悄悄截断或错位。
    """
    w = tuple(float(v) for v in weights)
    if len(w) != joints:
        raise ValueError(f"关节权重应有 {joints} 个，实际 {len(w)} 个")
    return w + (fill,) * (MAX_JOINTS - joints)
