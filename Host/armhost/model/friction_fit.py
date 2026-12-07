"""摩擦拟合：用匀速（ARM_SPD_TEST）记录的 CSV 拟合单关节 tau = Fc*sgn(v) + Fv*v (+ b)。

两种模式：
  配对   正转行与反转行里，挑「除被测关节外其余关节角」接近的一对。重力项在这对里近似相同，
         tau_p = g + f(v_p), tau_n = g + f(v_n) -> (tau_p - tau_n)/2 = Fc + Fv*(v_p - v_n)/2，
         重力被消掉，不需要零偏项。
  不配对 直接对该关节所有匀速行回归 tau = Fc*sgn(v) + Fv*v + b，b 吸收（近似常数的）重力。
         适合重力影响小、摩擦影响大的关节。
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from . import gravity_fit as gf

MAX_PAIR_ROWS = 4000


@dataclass
class FrictionOptions:
    joint: int = 0
    torque_col: str = "torque"        # "torque" 实测 | "cmd" 指令
    paired: bool = True
    min_speed_dps: float = 2.0        # 低于该 |速度| 的行视为没在匀速，丢弃
    pair_tol_deg: float = 5.0         # 配对时其余关节角的最大欧氏距离
    arm_states: list[int] | None = None

    def __post_init__(self) -> None:
        if self.torque_col not in ("torque", "cmd"):
            raise ValueError("torque_col 只能是 torque / cmd")
        if not self.min_speed_dps > 0:
            raise ValueError("最小速度必须 > 0")
        if not self.pair_tol_deg > 0:
            raise ValueError("配对容差必须 > 0")


@dataclass
class FrictionResult:
    joint: int
    paired: bool
    fc: float                 # 库仑摩擦 N·m
    fv: float                 # 粘性摩擦 N·m/(deg/s)
    bias: float | None        # 不配对时的常数项（含重力）
    n_rows: int
    n_pos: int
    n_neg: int
    n_pairs: int
    mean_pair_dist_deg: float | None
    rmse: float

    def to_dict(self) -> dict:
        return asdict(self)


def _load(paths, opts: FrictionOptions):
    q, v, t = [], [], []
    for p in paths:
        ds = gf.load_dataset(p, opts.torque_col)
        if ds.vel_dps is None:
            raise ValueError(f"{ds.name}: 没有速度列")
        if opts.joint >= ds.q_deg.shape[1]:
            raise ValueError(f"{ds.name}: 只有 {ds.q_deg.shape[1]} 个关节，选了 J{opts.joint}")
        keep = np.ones(len(ds.q_deg), dtype=bool)
        if opts.arm_states:
            keep &= np.isin(ds.arm_state, opts.arm_states)
        keep &= np.abs(ds.vel_dps[:, opts.joint]) >= opts.min_speed_dps
        q.append(ds.q_deg[keep])
        v.append(ds.vel_dps[keep, opts.joint])
        t.append(ds.tau[keep, opts.joint])
    if not q:
        raise ValueError("没有选择任何 CSV")
    ncol = {a.shape[1] for a in q}
    if len(ncol) != 1:
        raise ValueError("各 CSV 的关节数不一致")
    return np.vstack(q), np.concatenate(v), np.concatenate(t)


def _subsample(idx: np.ndarray, limit: int) -> np.ndarray:
    if len(idx) <= limit:
        return idx
    return idx[np.linspace(0, len(idx) - 1, limit).astype(int)]


def _pair(q_other_p: np.ndarray, q_other_n: np.ndarray, tol: float):
    """每个正转行找最近的反转行，返回 (ip, in, dist)，只留 dist <= tol 的。"""
    ip, inn, dist = [], [], []
    for s in range(0, len(q_other_p), 500):
        blk = q_other_p[s:s + 500]
        if q_other_n.shape[1] == 0:
            d = np.zeros((len(blk), len(q_other_n)))
        else:
            d = np.linalg.norm(blk[:, None, :] - q_other_n[None, :, :], axis=2)
        j = np.argmin(d, axis=1)
        m = d[np.arange(len(blk)), j]
        ok = m <= tol
        ip.extend((np.nonzero(ok)[0] + s).tolist())
        inn.extend(j[ok].tolist())
        dist.extend(m[ok].tolist())
    return np.array(ip, int), np.array(inn, int), np.array(dist, float)


def fit(paths, opts: FrictionOptions) -> FrictionResult:
    q, v, t = _load(paths, opts)
    pos = np.nonzero(v > 0)[0]
    neg = np.nonzero(v < 0)[0]
    if opts.paired:
        if len(pos) == 0 or len(neg) == 0:
            raise ValueError(f"配对需要正反转数据：正转 {len(pos)} 行，反转 {len(neg)} 行")
        pos = _subsample(pos, MAX_PAIR_ROWS)
        neg = _subsample(neg, MAX_PAIR_ROWS)
        other = [k for k in range(q.shape[1]) if k != opts.joint]
        ip, inn, dist = _pair(q[pos][:, other], q[neg][:, other], opts.pair_tol_deg)
        if len(ip) < 3:
            raise ValueError(f"配对成功 {len(ip)} 对（容差 {opts.pair_tol_deg:g}°），请放宽容差或补采构型接近的正反转数据")
        ap, an = pos[ip], neg[inn]
        y = (t[ap] - t[an]) / 2.0
        x = np.column_stack([np.ones(len(ap)), (v[ap] - v[an]) / 2.0])
        sol = np.linalg.lstsq(x, y, rcond=None)[0]
        res = y - x @ sol
        return FrictionResult(opts.joint, True, float(sol[0]), float(sol[1]), None, len(v), len(pos),
                              len(neg), len(ip), float(dist.mean()), float(np.sqrt(np.mean(res ** 2))))
    if len(v) < 4:
        raise ValueError(f"有效匀速行只有 {len(v)} 行")
    if len(pos) == 0 or len(neg) == 0:
        raise ValueError("不配对拟合也需要正反两个方向的数据，否则库仑项和零偏分不开")
    x = np.column_stack([np.sign(v), v, np.ones(len(v))])
    sol = np.linalg.lstsq(x, t, rcond=None)[0]
    res = t - x @ sol
    return FrictionResult(opts.joint, False, float(sol[0]), float(sol[1]), float(sol[2]), len(v), len(pos),
                          len(neg), 0, None, float(np.sqrt(np.mean(res ** 2))))


def format_report(r: FrictionResult) -> str:
    lines = [f"关节 J{r.joint}  模式：{'配对（消重力）' if r.paired else '不配对（直接拟合）'}",
             f"有效匀速行 {r.n_rows}（正转 {r.n_pos} / 反转 {r.n_neg}）"]
    if r.paired:
        lines.append(f"配对 {r.n_pairs} 对，平均构型距离 {r.mean_pair_dist_deg:.2f}°")
    lines += [f"库仑摩擦 Fc = {r.fc:.5f} N·m",
              f"粘性摩擦 Fv = {r.fv:.3e} N·m/(deg/s)"]
    if r.bias is not None:
        lines.append(f"常数项 b = {r.bias:.5f} N·m（含重力等）")
    lines.append(f"残差 RMSE = {r.rmse:.5f} N·m")
    return "\n".join(lines)
