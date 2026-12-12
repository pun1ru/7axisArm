"""可切换的数据后端：串口真机 / BLE 真机 / 模拟设备 / CSV 回放。都不依赖 Qt。

UI 只认 RobotBackend：
  add_sample_listener(cb)  cb(RobotSample)，在后端线程里调用，必须轻量
  add_event_listener(cb)   cb(kind: str, payload)，在后端线程里调用
  status() -> dict         线程安全快照，UI 定时拉取
"""

from __future__ import annotations

import logging
import threading
import time
from concurrent.futures import Future
from pathlib import Path
from typing import Any, Callable

from ..comm import (ArmLink, BleConfig, BleTransport, FaultConfig, SerialConfig,
                    SerialTransport, SimDevice, make_mock_transport)
from ..comm.stats import McuClock
from ..protocol import MsgType
from ..protocol.msg_report import JointState
from .recorder import load_csv
from .state import RobotSample

log = logging.getLogger("armhost.backend")

SampleListener = Callable[[RobotSample], None]
EventListener = Callable[[str, Any], None]


class RobotBackend:
    name = "base"
    is_hardware = False
    can_estop = False

    def __init__(self) -> None:
        self._samples: list[SampleListener] = []
        self._events: list[EventListener] = []

    def add_sample_listener(self, cb: SampleListener) -> None:
        self._samples.append(cb)

    def add_event_listener(self, cb: EventListener) -> None:
        self._events.append(cb)

    def _emit_sample(self, s: RobotSample) -> None:
        for cb in list(self._samples):
            try:
                cb(s)
            except Exception:
                log.exception("sample listener failed")

    def _emit_event(self, kind: str, payload: Any = None) -> None:
        for cb in list(self._events):
            try:
                cb(kind, payload)
            except Exception:
                log.exception("event listener failed")

    def start(self) -> None: ...
    def stop(self) -> None: ...

    def status(self) -> dict:
        return {"backend": self.name}

    def estop(self, latch: bool = True):
        raise NotImplementedError


class SerialBackend(RobotBackend):
    name = "serial"
    is_hardware = True
    can_estop = True

    def __init__(self, transport: Any, label: str | None = None,
                 *, link_options: dict[str, Any] | None = None) -> None:
        super().__init__()
        self.link = ArmLink(transport, **(link_options or {}))
        self.label = label or getattr(getattr(transport, "config", None), "port", self.name)
        self._clock = McuClock()
        self._posture = None
        self._exchange = None
        self.link.subscribe(MsgType.JOINT_STATE, self._on_state)
        self.link.subscribe(MsgType.ARM_POSTURE, self._on_posture)
        self.link.subscribe(MsgType.EXCHANGE_STATE, self._on_exchange)
        self.link.subscribe(MsgType.SYSTEM_STATUS, lambda r: self._emit_event("system", r.msg))
        self.link.subscribe(MsgType.EVENT, lambda r: self._emit_event("event", r.msg))
        self.link.add_link_listener(self._on_link)
        transport.add_state_listener(lambda st, why: self._emit_event("transport", (st.value, why)))

    @classmethod
    def open_port(cls, port: str, baudrate: int = 921600) -> "SerialBackend":
        return cls(SerialTransport(SerialConfig(port=port, baudrate=baudrate)))

    def _on_state(self, r) -> None:
        m: JointState = r.msg
        self._emit_sample(RobotSample(self._clock.unwrap(m.mcu_time_us), r.host_time_ns, r.frame.seq,
                                      m.arm_state, m.status_flags, m.host_cmd_age_ms, tuple(m.joints),
                                      self._posture, self._exchange))

    def _on_posture(self, r) -> None:
        self._posture = r.msg

    def _on_exchange(self, r) -> None:
        self._exchange = r.msg

    def _on_link(self, alive: bool) -> None:
        if not alive:
            self._clock.reset()
            self._posture = None
            self._exchange = None
        self._emit_event("link", alive)
        if alive:   # 每次链路恢复都重新握手，取关节数与版本
            fut = self.link.request_device_info()
            fut.add_done_callback(lambda f: f.exception() is None and self._emit_event("device_info", f.result()))

    def start(self) -> None:
        self.link.start()

    def stop(self) -> None:
        self.link.stop()

    def estop(self, latch: bool = True):
        return self.link.estop(latch)

    def set_station_mode(self, mode) -> Future:
        return self.link.set_station_mode(mode)

    def set_host_target(self, joint: int, target_deg: float, closed_loop: bool = False) -> Future:
        return self.link.set_host_target(joint, target_deg, closed_loop)

    def stop_host_loops(self) -> Future:
        return self.link.stop_host_loops()

    def set_ik_target(self, branch: int, x: float, y: float, z: float, roll: float,
                      pitch: float, yaw: float, psi_deg: float, auto_psi: bool = False,
                      cost_weights: tuple[float, ...] | None = None, method: int = 0) -> Future:
        return self.link.set_ik_target(branch, x, y, z, roll, pitch, yaw, psi_deg,
                                       auto_psi, cost_weights, method)

    def stop_ik(self) -> Future:
        return self.link.stop_ik()

    def exchange_command(self, action, difficulty: int = 1, q_target_deg: float = 0.0,
                         x_mm: float = -200.0, y_mm: float = 200.0, z_mm: float = 800.0,
                         theta_deg: float = 0.0, phi_deg: float = 90.0,
                         alpha_deg: float = 0.0, seed: int = 0,
                         use_pose: bool = False) -> Future:
        return self.link.exchange_command(action, difficulty, q_target_deg, x_mm, y_mm, z_mm,
                                          theta_deg, phi_deg, alpha_deg, seed, use_pose)

    def _read_param_series(self, requests: list[tuple[int, int]]) -> Future:
        """Read parameters sequentially to avoid overflowing the MCU reply queue."""
        out: Future = Future()
        values = [0] * len(requests)

        def step(pos: int) -> None:
            if pos >= len(requests):
                if not out.done():
                    out.set_result(values)
                return
            pid, index = requests[pos]
            try:
                future = self.link.read_param(pid, index)
            except Exception as e:
                if not out.done():
                    out.set_exception(e)
                return

            def done(f):
                try:
                    values[pos] = f.result().value
                except Exception as e:
                    if not out.done():
                        out.set_exception(e)
                    return
                step(pos + 1)

            future.add_done_callback(done)

        step(0)
        return out

    def read_limits(self) -> Future:
        """Read [min_deg, max_deg] arrays for all joints from the firmware."""
        n = self.link.device_info.joint_count if self.link.device_info else 7
        requests = [(0x0102, i) for i in range(n)]
        requests += [(0x0103, i) for i in range(n)]
        series = self._read_param_series(requests)
        out: Future = Future()

        def done(f):
            try:
                values = f.result()
                out.set_result((values[:n], values[n:]))
            except Exception as e:
                out.set_exception(e)

        series.add_done_callback(done)
        return out

    def read_dh(self) -> Future:
        """PARAM_READ 0x0400 × (关节数×4)，组装成 DHTable。返回 Future，不阻塞调用方。"""
        from ..kinematics import FIRMWARE_TCP_RPY_DEG, FIRMWARE_TCP_XYZ_M, DHRow, DHTable
        n = self.link.device_info.joint_count if self.link.device_info else 7
        series = self._read_param_series([(0x0400, k) for k in range(n * 4)])
        out: Future = Future()

        def done(f):
            try:
                v = f.result()
                out.set_result(DHTable(
                    [DHRow(*v[4 * i:4 * i + 4]) for i in range(n)], f"设备 {self.label}",
                    tool_xyz_m=FIRMWARE_TCP_XYZ_M, tool_rpy_deg=FIRMWARE_TCP_RPY_DEG))
            except Exception as e:     # 任意一个参数失败就整体失败
                out.set_exception(e)
        series.add_done_callback(done)
        return out

    def status(self) -> dict:
        d = self.link.snapshot_stats()
        d["backend"] = self.name
        d["port"] = self.label
        d["device_info"] = self.link.device_info
        d["system"] = self.link.mirror.snapshot().system
        return d


class BleBackend(SerialBackend):
    """三轴 station 的 BLE 后端；协议层与串口完全相同。"""
    name = "ble"

    @classmethod
    def open_station(cls, device_name: str = "station") -> "BleBackend":
        # 设备侧安全心跳仍保持 100 ms；只放宽上位机接收与命令应答判定，容忍 BLE 调度抖动。
        return cls(BleTransport(BleConfig(device_name=device_name)),
                   label=f"BLE {device_name}",
                   link_options={"heartbeat_period_s": 0.1,
                                 "link_timeout_s": 1.5,
                                 "ack_timeout_s": 0.8})


class MockBackend(SerialBackend):
    """模拟设备：走完整的协议栈（编码 -> 虚拟串口 -> 解析），不是直接造 RobotSample。"""
    name = "mock"
    is_hardware = False

    def __init__(self, rate_hz: int = 200, faults: FaultConfig | None = None,
                 joint_count: int = 7) -> None:
        self.device = SimDevice(joint_count=joint_count, state_rate_hz=rate_hz, faults=faults)
        tr, _, self.factory = make_mock_transport(self.device)
        super().__init__(tr, label=f"模拟设备 {rate_hz} Hz")

    def start(self) -> None:
        self.device.start()
        super().start()

    def stop(self) -> None:
        super().stop()
        self.device.stop()


class ReplayBackend(RobotBackend):
    """按 MCU 时间戳节奏回放 CSV。回放出来的 host_time_ns 是回放时刻，原始接收时刻不重放。"""
    name = "replay"

    def __init__(self, path: str | Path, speed: float = 1.0, loop: bool = False) -> None:
        super().__init__()
        self.path = Path(path)
        self.samples = load_csv(self.path)
        if not self.samples:
            raise ValueError("CSV 里没有数据")
        self.speed = speed
        self.loop = loop
        self.index = 0
        self._paused = threading.Event()
        self._stop = threading.Event()
        self._seek: int | None = None
        self._thread: threading.Thread | None = None

    @property
    def duration_s(self) -> float:
        return (self.samples[-1].mcu_time_us - self.samples[0].mcu_time_us) * 1e-6

    def set_paused(self, paused: bool) -> None:
        (self._paused.set if paused else self._paused.clear)()

    def seek(self, fraction: float) -> None:
        self._seek = int(max(0.0, min(1.0, fraction)) * (len(self.samples) - 1))

    def start(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="replay", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(1.0)

    def _run(self) -> None:
        epoch = 0
        while not self._stop.is_set():
            wall0 = time.monotonic()
            t0 = self.samples[self.index].mcu_time_us
            while self.index < len(self.samples) and not self._stop.is_set():
                if self._seek is not None:
                    self.index, self._seek = self._seek, None
                    self._emit_event("replay_seek", self.index)   # UI 收到后清空缓存
                    break
                if self._paused.is_set():
                    time.sleep(0.05)
                    break
                s = self.samples[self.index]
                due = wall0 + (s.mcu_time_us - t0) * 1e-6 / max(self.speed, 1e-3)
                d = due - time.monotonic()
                if d > 0.002:
                    self._stop.wait(min(d, 0.05))
                    continue
                self._emit_sample(RobotSample(s.mcu_time_us + epoch, time.monotonic_ns(), s.seq, s.arm_state,
                                              s.status_flags, s.host_cmd_age_ms, s.joints))
                self.index += 1
            if self.index >= len(self.samples):
                if not self.loop:
                    self._emit_event("replay_finished", self.path)
                    return
                epoch += self.samples[-1].mcu_time_us - self.samples[0].mcu_time_us + 1000
                self.index = 0

    def status(self) -> dict:
        return {"backend": self.name, "port": self.path.name, "state": "replay",
                "link_alive": True, "progress": self.index / max(1, len(self.samples) - 1),
                "duration_s": self.duration_s, "speed": self.speed}
