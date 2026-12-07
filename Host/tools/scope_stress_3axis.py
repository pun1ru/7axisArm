"""Offscreen 3-axis scope stress test for native redraw stability."""

from __future__ import annotations

import os
import sys
import logging
import math
import time
import gc
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

HOST_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HOST_DIR))

from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication

from armhost import config
from armhost.app import LOG_DIR, install_excepthook, setup_logging
from armhost.controller import MonitorController
from armhost.crashlog import begin_session
from armhost.model import RobotSample
from armhost.model.backend import MockBackend
from armhost.protocol.msg_report import JointRecord
from armhost.ui.main_window import MonitorWindow


def main() -> int:
    if os.environ.get("ARMHOST_STRESS_NO_GC", "0") == "1":
        gc.disable()
    setup_logging("INFO")
    install_excepthook()
    begin_session(LOG_DIR, logging.getLogger("armhost"))
    app = QApplication([])
    cfg = config.load()
    controller = MonitorController(buffer_capacity=30000, joint_count=3)
    window = MonitorWindow(controller, joint_count=3, config=cfg)
    window.resize(1500, 900)
    window.show()
    if os.environ.get("ARMHOST_STRESS_NO_DATA", "0") == "1":
        pass
    elif os.environ.get("ARMHOST_STRESS_BUFFER_ONLY", "0") == "1":
        started = time.monotonic()
        seq = 0

        def append_samples() -> None:
            nonlocal seq
            now = time.monotonic() - started
            for k in range(4):
                t = now + k * 0.00125
                joints = tuple(
                    JointRecord(
                        angle_deg=30.0 * math.sin(t + j),
                        target_deg=25.0 * math.sin(t + j),
                        velocity_dps=30.0 * math.cos(t + j),
                        torque_nm=0.2 * math.sin(t * 2 + j),
                        torque_cmd_nm=0.1 * math.cos(t * 2 + j),
                    )
                    for j in range(3)
                )
                controller.buffer.append(
                    RobotSample(int(t * 1_000_000), time.monotonic_ns(), seq, 1, 3, 0, joints)
                )
                seq += 1

        buffer_timer = QTimer(window, interval=20, timeout=append_samples)
        buffer_timer.start()
    else:
        window._switch(MockBackend(rate_hz=200, joint_count=3))
    if os.environ.get("ARMHOST_STRESS_STOP_MAIN_TIMERS", "0") == "1":
        window._t_fast.stop()
        window._t_slow.stop()
    if os.environ.get("ARMHOST_STRESS_STOP_POSE", "0") == "1":
        window.pose.timer.stop()

    if os.environ.get("ARMHOST_STRESS_CROSSHAIR", "1") != "0":
        def keep_crosshair_active() -> None:
            x = window.scope._last_x
            if x is not None and len(x):
                window.scope._mouse_x = float(x[-1] - 0.5)

        crosshair_timer = QTimer(window, interval=50, timeout=keep_crosshair_active)
        crosshair_timer.start()
    else:
        window.scope.cross_btn.setChecked(False)
    duration_s = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    QTimer.singleShot(max(1, int(duration_s * 1000)), app.quit)
    app.aboutToQuit.connect(window.close)
    result = app.exec()
    print("scope stress finished", result)
    return result


if __name__ == "__main__":
    raise SystemExit(main())
