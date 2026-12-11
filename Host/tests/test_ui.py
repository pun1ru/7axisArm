"""界面冒烟测试：offscreen 平台下构造主窗口，接模拟设备跑一段时间。

    python -m unittest tests.test_ui
截图会存到 logs/ui_smoke.png，方便目视检查布局。
"""

import os
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QCoreApplication, QEvent, Qt  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402

from armhost.model.backend import MockBackend  # noqa: E402
from armhost.model.state import RobotSample  # noqa: E402
from armhost.protocol import ArmPosture, ArmState, PostureFlag  # noqa: E402
from armhost.protocol.msg_report import JointRecord  # noqa: E402
from armhost.protocol.enums import IkMethod  # noqa: E402
from armhost.ui import theme  # noqa: E402
from armhost.ui.joint_table import JointTable  # noqa: E402
from armhost.ui.main_window import MonitorWindow  # noqa: E402


def diy7():
    """七轴 DIY 臂 DH（含旧 TCP）：测试按 7 关节写，固定用它，不随固件机型变化。"""
    from armhost.kinematics import DHRow, DHTable
    rows = [(0.0, 0.0, 0.0626, 0.0), (90.0, 0.0, 0.0, 0.0), (90.0, 0.0, -0.148, 0.0),
            (90.0, 0.0, 0.0, 0.0), (90.0, 0.0, 0.1, 0.0), (90.0, 0.0, 0.0, 0.0),
            (90.0, 0.0, 0.0, 0.0)]
    return DHTable([DHRow(*r) for r in rows], "七轴 DIY 测试表",
                   tool_xyz_m=(0.0, 0.0, -0.045), tool_rpy_deg=(0.0, -90.0, 0.0))


app = QApplication.instance() or QApplication([])
theme.apply(app)


def pump(seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        QCoreApplication.processEvents()
        time.sleep(0.005)


def wait_until(pred, timeout: float = 3.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        pump(0.02)
    return False


class TestDecimate(unittest.TestCase):
    def test_keeps_peaks_and_latest(self):
        import numpy as np
        from armhost.ui.scope import decimate_minmax
        x = np.arange(10007, dtype=float)
        y = np.zeros((10007, 2), np.float32)
        y[1234, 0] = 99.0          # 单点尖峰
        y[5000, 1] = -42.0
        y[-1, 0] = 7.0             # 最新样本
        x2, y2 = decimate_minmax(x, y, 500)
        self.assertEqual(len(x2), 1000)
        self.assertEqual(y2[:, 0].max(), 99.0)
        self.assertEqual(y2[:, 1].min(), -42.0)
        self.assertEqual(x2[-1], x[-1])
        self.assertEqual(y2[-1, 0], 7.0)
        self.assertTrue(np.all(np.diff(x2) >= 0))

    def test_short_passthrough(self):
        import numpy as np
        from armhost.ui.scope import decimate_minmax
        x = np.arange(10.0)
        y = np.ones((10, 3))
        x2, y2 = decimate_minmax(x, y, 500)
        self.assertIs(x2, x)


class TestPlotCompat(unittest.TestCase):
    def test_curve_bounding_rect_skips_pixel_vectors(self):
        import pyqtgraph as pg
        from armhost.ui import scope  # noqa: F401  安装兼容补丁

        curve = pg.PlotCurveItem([0.0, 1.0], [0.0, 1.0], pen=pg.mkPen(width=1))
        curve.pixelVectors = lambda *args, **kwargs: self.fail("不应进入 Point(QPointF) 路径")
        self.assertEqual(curve.pixelPadding(), 0.0)
        curve.boundingRect()


class TestWindowLayout(unittest.TestCase):
    """小窗口可用：最小尺寸不能把窗口撑出常见屏幕，分隔条要能拖、不能把某块拖没。"""

    def setUp(self):
        self.w = MonitorWindow()
        self.w.show()
        pump(0.2)

    def tearDown(self):
        self.w.close()
        pump(0.1)

    def test_minimum_size_fits_small_screens(self):
        h = self.w.minimumSizeHint()
        # 1366x768 笔记本去掉任务栏约 1366x728；之前被撑到 1614x1086，工具区在屏幕外点不到
        self.assertLessEqual(h.width(), 1100, f"最小宽度 {h.width()} 太大，某个面板又把窗口撑宽了")
        self.assertLessEqual(h.height(), 700, f"最小高度 {h.height()} 太大，某个面板又把窗口撑高了")

    def test_tool_dock_reachable_in_small_window(self):
        w = self.w
        for size in ((1366, 700), (1000, 620)):
            w.resize(*size)
            pump(0.2)
            r = w.tool_dock.geometry()
            self.assertLessEqual(r.bottom(), w.height(), f"{size}: 工具区溢出窗口 {r.getRect()}")
            self.assertGreaterEqual(r.height(), 100)
            self.assertLessEqual(r.width(), w.width())

    def test_initial_size_clamped_to_screen(self):
        from PySide6.QtGui import QGuiApplication
        g = QGuiApplication.primaryScreen().availableGeometry()
        self.assertLessEqual(self.w.width(), max(g.width(), self.w.minimumSizeHint().width()))
        self.assertLessEqual(self.w.height(), max(g.height(), self.w.minimumSizeHint().height()))

    def test_splitters_drag_and_collapse_and_restore(self):
        w = self.w
        w.resize(1200, 760)
        pump(0.3)
        sp = w.center_split
        total = sum(sp.sizes())
        self.assertTrue(sp.childrenCollapsible(), "折叠到 0 的行为要保留")
        sp.moveSplitter(total, 1)                   # 关节表折叠到 0
        pump(0.1)
        self.assertEqual(sp.sizes()[1], 0)
        self.assertGreaterEqual(sp.handle(1).height(), 4, "折叠后把手必须仍可见可抓")
        sp.moveSplitter(total - 150, 1)             # 从折叠状态拖回来
        pump(0.1)
        self.assertGreater(sp.sizes()[1], 0)
        sp.moveSplitter(0, 1)                       # 标签页折叠到 0 也能拖回
        pump(0.1)
        self.assertEqual(sp.sizes()[0], 0)
        sp.moveSplitter(total // 2, 1)
        pump(0.1)
        self.assertGreater(sp.sizes()[1], 100, "关节表应该能被拉高")

        # 底部工具区、右栏宽度、右栏上下分隔都能调
        h0 = w.tool_dock.height()
        w.resizeDocks([w.tool_dock], [h0 + 80], Qt.Vertical)
        pump(0.1)
        self.assertGreater(w.tool_dock.height(), h0)
        w0 = w.status_dock.width()
        w.resizeDocks([w.status_dock], [w0 + 100], Qt.Horizontal)
        pump(0.1)
        self.assertGreater(w.status_dock.width(), w0)

    def test_default_layout_not_cramped(self):
        w = self.w
        w.resize(1500, 900)
        pump(0.4)
        self.assertGreaterEqual(w.tool_dock.height(), 180, "默认工具区太矮，重力拟合报告看不了")
        self.assertGreaterEqual(w.table.height(), 22 * 7, "默认关节表应显示全部 7 行")

    def test_mujoco_page_contains_ik_and_exchange(self):
        tabs = [self.w.center_tabs.tabText(i) for i in range(self.w.center_tabs.count())]
        self.assertIn("MuJoCo 仿真", tabs)
        inner = [self.w.mujoco_tabs.tabText(i) for i in range(self.w.mujoco_tabs.count())]
        self.assertEqual(inner, ["IK 闭环", "兑换站"])

    def test_joint_table_has_actual_and_target_pose_rows(self):
        self.assertEqual(self.w.table.rowCount(), 10)
        self.assertEqual([self.w.table.verticalHeaderItem(i).text() for i in (7, 8, 9)],
                         ["实际位姿", "目标位姿", "IK末端目标位姿"])

    def test_dh_preset_switch_updates_pose_table(self):
        w = self.w
        self.assertEqual(w.dh_combo.count(), 2)
        self.assertEqual(w.dh_combo.currentData(), "embedded")

        w.dh_combo.setCurrentIndex(w.dh_combo.findData("bigarm"))
        pump(0.1)
        bigarm = w._dh_presets["bigarm"]
        self.assertEqual([r.as_tuple() for r in w._pose_fk_dh.rows],
                         [r.as_tuple() for r in bigarm.rows])
        self.assertEqual([r.as_tuple() for r in w.pose.view.table.rows],
                         [r.as_tuple() for r in bigarm.rows])
        self.assertEqual([r.as_tuple() for r in w.pose.workspace._table.rows],
                         [r.as_tuple() for r in bigarm.rows])
        self.assertEqual(w.scope.table.tool_xyz_m, bigarm.tool_xyz_m)
        self.assertEqual(w.scope.table.tool_rpy_deg, bigarm.tool_rpy_deg)

    def test_three_axis_offers_ble_and_keeps_serial(self):
        seven_sources = [self.w.src.itemData(i) for i in range(self.w.src.count())]
        self.assertIn("serial", seven_sources)
        self.assertNotIn("ble", seven_sources)

        w = MonitorWindow(joint_count=3)
        try:
            sources = [w.src.itemData(i) for i in range(w.src.count())]
            self.assertIn("serial", sources)
            self.assertIn("ble", sources)
            w.src.setCurrentIndex(w.src.findData("ble"))
            w._on_src()
            self.assertFalse(w.port.isEnabled())
            self.assertFalse(w.baud.isEnabled())
        finally:
            w.close()


class TestJointPoseRows(unittest.TestCase):
    def test_rows_use_forward_kinematics_for_actual_and_target(self):
        from armhost.kinematics import DHTable

        table = diy7()
        widget = JointTable(7, table_provider=lambda: table)
        actual = [5.0, 15.0, -20.0, 10.0, 25.0, -10.0, 30.0]
        target = [8.0, 20.0, -15.0, 12.0, 28.0, -8.0, 33.0]
        sample = RobotSample(
            1, 1, 0, ArmState.HOST, 0, 0,
            tuple(JointRecord(angle_deg=a, target_deg=t)
                  for a, t in zip(actual, target)))

        widget.update_sample(sample)

        actual_text = widget.item(7, 0).text()
        target_text = widget.item(8, 0).text()
        self.assertEqual(actual_text, JointTable._pose_text(table, actual))
        self.assertEqual(target_text, JointTable._pose_text(table, target))
        from armhost.kinematics import forward_tcp
        actual_xyz = forward_tcp(table, actual)[:3, 3]
        target_xyz = forward_tcp(table, target)[:3, 3]
        self.assertIn(f"X={actual_xyz[0]:+.4f} m   Y={actual_xyz[1]:+.4f} m   "
                      f"Z={actual_xyz[2]:+.4f} m", actual_text)
        self.assertIn(f"X={target_xyz[0]:+.4f} m   Y={target_xyz[1]:+.4f} m   "
                      f"Z={target_xyz[2]:+.4f} m", target_text)
        self.assertIn("Roll=", actual_text)
        self.assertNotEqual(actual_text, target_text)
        widget.deleteLater()

    def test_raw_ik_target_pose_has_third_row(self):
        from armhost.kinematics import DHTable

        widget = JointTable(7, table_provider=lambda: diy7())
        posture = ArmPosture(target_valid=True, target_x=0.125, target_y=-0.25,
                             target_z=0.375, target_roll=4.0, target_pitch=5.0,
                             target_yaw=6.0)
        posture.target_meta_valid = True
        sample = RobotSample(1, 1, 0, ArmState.HOST_IK, 0, 0,
                             tuple(JointRecord(angle_deg=0.0, target_deg=0.0) for _ in range(7)),
                             posture)
        widget.update_sample(sample)
        text = widget.item(9, 0).text()
        self.assertIn("X=+0.1250 m", text)
        self.assertIn("Roll=+4.000°", text)
        widget.deleteLater()


class TestMonitorWindow(unittest.TestCase):
    def setUp(self):
        self.w = MonitorWindow()
        self.w.resize(1500, 920)
        self.w.show()

    def tearDown(self):
        self.w.close()
        pump(0.1)

    def test_live_mock(self):
        w = self.w
        w._switch(MockBackend(rate_hz=500))
        pump(1.5)
        self.assertGreater(w.ctrl.buffer.size, 400)
        # 默认勾选的曲线有数据
        x, y = w.scope.curves[(0, "angle_deg")].getData()
        self.assertIsNotNone(x)
        self.assertGreater(len(x), 100)
        # 未勾选的通道没有数据，也不可见
        self.assertFalse(w.scope.curves[(0, "torque_cmd_nm")].isVisible())
        self.assertNotEqual(w.table.item(0, 0).text(), "—")
        self.assertGreater(w.scope.frames, 20)            # 30 Hz 定时刷新在跑
        self.assertIn("Hz", w.status_panel.time.v["mcu_rate"].text())

        # 暂停：显示冻结，数据仍在进缓存
        w.scope.set_paused(True)
        n0 = len(w.scope.curves[(0, "angle_deg")].getData()[0])
        size0 = w.ctrl.buffer.total
        pump(0.3)
        self.assertEqual(len(w.scope.curves[(0, "angle_deg")].getData()[0]), n0)
        self.assertGreater(w.ctrl.buffer.total, size0)
        w.scope.set_paused(False)

        # 切换窗口长度 / 时间轴 / 通道
        w.scope.win_combo.setCurrentIndex(0)
        w.scope.base_combo.setCurrentIndex(1)
        w.scope.selector.toggle_column("torque_cmd_nm")
        pump(0.2)
        self.assertTrue(w.scope.curves[(3, "torque_cmd_nm")].isVisible())

        # 统计页
        w.tabs.setCurrentWidget(w.stats)
        pump(0.6)
        self.assertGreater(w.stats.rowCount(), 0)

        # 急停（模拟设备支持）
        w.estop_btn.click()
        pump(0.3)
        self.assertIn("急停", w.events.toPlainText())

        (ROOT / "logs").mkdir(exist_ok=True)
        w.grab().save(str(ROOT / "logs" / "ui_smoke.png"))

    def test_host_panel_has_explicit_per_joint_controls(self):
        w = self.w
        backend = MockBackend(rate_hz=200)
        w._switch(backend)
        self.assertTrue(wait_until(lambda: w.host._limits_ready))
        self.assertTrue(w.host.spins[0].isEnabled())
        self.assertEqual(w.host.spins[0].minimum(), -90.0)
        self.assertEqual(w.host.spins[0].maximum(), 90.0)
        self.assertEqual([b.text() for b in w.host.read_joint_buttons], ["读取角度"] * 7)
        self.assertEqual([b.text() for b in w.host.set_target_buttons], ["设置目标角度"] * 7)
        self.assertEqual([b.text() for b in w.host.enter_loop_buttons], ["进入闭环"] * 7)
        self.assertEqual([b.text() for b in w.host.exit_loop_buttons], ["退出闭环"] * 7)
        backend.device.arm_state = ArmState.HOST
        pump(0.4)
        self.assertTrue(wait_until(lambda: w.host.set_target_buttons[0].isEnabled()))

        w.host.spins[0].setValue(12.0)
        w.host.set_target_buttons[0].click()
        self.assertTrue(wait_until(lambda: backend.device.host_target_valid_mask == 1))
        self.assertEqual(backend.device.host_closed_loop_mask, 0)
        self.assertEqual(backend.device.host_target_valid_mask, 1)
        self.assertEqual(backend.device.joints[0].host_target, 12.0)
        self.assertTrue(wait_until(lambda: w.host.enter_loop_buttons[0].isEnabled()))
        w.host.enter_loop_buttons[0].click()
        self.assertTrue(wait_until(lambda: backend.device.host_closed_loop_mask == 1))
        self.assertTrue(wait_until(lambda: w.host.exit_loop_buttons[0].isEnabled()))
        w.host.exit_loop_buttons[0].click()
        self.assertTrue(wait_until(lambda: backend.device.host_closed_loop_mask == 0))
        self.assertEqual(backend.device.joints[0].host_target, 12.0)

        w.host.spins[1].setValue(20.0)
        self.assertTrue(wait_until(lambda: w.host.set_target_buttons[1].isEnabled()))
        w.host.set_target_buttons[1].click()
        self.assertTrue(wait_until(lambda: backend.device.joints[1].host_target == 20.0))
        self.assertEqual(backend.device.host_closed_loop_mask, 0)
        self.assertEqual(backend.device.joints[6].host_target, 0.0) # 未发送关节不变

        self.assertTrue(wait_until(lambda: w.host.stop_btn.isEnabled()))
        w.host.stop_btn.click()
        self.assertTrue(wait_until(lambda: backend.device.host_closed_loop_mask == 0))
        self.assertTrue(wait_until(lambda: "0/7" in w.host.state_label.text(), 5.0))

    def test_joint_angle_mode_closes_all_and_streams_slider_changes(self):
        w = self.w
        backend = MockBackend(rate_hz=200)
        w._switch(backend)
        self.assertTrue(wait_until(lambda: w.host._limits_ready))
        backend.device.arm_state = ArmState.HOST
        self.assertTrue(wait_until(lambda: w.host.mode_btn.isEnabled()))

        w.host.mode_btn.click()
        self.assertTrue(w.host.mode_btn.isChecked())
        self.assertTrue(wait_until(lambda: backend.device.host_closed_loop_mask == 0x7F, 5.0))
        self.assertEqual(backend.device.host_target_valid_mask, 0x7F)

        w.host.sliders[1].setValue(123)
        self.assertTrue(wait_until(lambda: abs(backend.device.joints[1].host_target - 12.3) < 1e-6))
        self.assertAlmostEqual(w.host.spins[1].value(), 12.3)
        self.assertEqual(backend.device.host_closed_loop_mask, 0x7F)

        w.host.spins[2].setValue(4.5)
        self.assertTrue(wait_until(lambda: abs(backend.device.joints[2].host_target - 4.5) < 1e-6))
        self.assertEqual(w.host.sliders[2].value(), 45)

        self.assertTrue(wait_until(lambda: w.host.mode_btn.isEnabled()))
        w.host.mode_btn.click()
        self.assertFalse(w.host.mode_btn.isChecked())
        self.assertTrue(wait_until(lambda: backend.device.host_closed_loop_mask == 0))

    def test_joint_slider_only_edits_target_until_explicitly_sent(self):
        w = self.w
        backend = MockBackend(rate_hz=200)
        w._switch(backend)
        self.assertTrue(wait_until(lambda: w.host._limits_ready))
        backend.device.arm_state = ArmState.HOST
        self.assertTrue(wait_until(lambda: w.host.sliders[0].isEnabled() and w.host._is_host_state()))
        self.assertFalse(w.host.mode_btn.isChecked())

        w.host.sliders[0].setValue(85)
        pump(0.2)
        self.assertAlmostEqual(w.host.spins[0].value(), 8.5)
        self.assertEqual(backend.device.joints[0].host_target, 0.0)
        self.assertEqual(backend.device.host_closed_loop_mask, 0)
        self.assertFalse(w.host.mode_btn.isChecked())

        w.host.set_target_buttons[0].click()
        self.assertTrue(wait_until(lambda: abs(backend.device.joints[0].host_target - 8.5) < 1e-6))
        self.assertEqual(backend.device.host_closed_loop_mask, 0)
        self.assertTrue(wait_until(lambda: w.host.enter_loop_buttons[0].isEnabled()))
        w.host.enter_loop_buttons[0].click()
        self.assertTrue(wait_until(lambda: backend.device.host_closed_loop_mask == 1))

        self.assertTrue(wait_until(lambda: w.host.stop_btn.isEnabled()))
        w.host.stop_btn.click()
        self.assertTrue(wait_until(lambda: backend.device.host_closed_loop_mask == 0))

    def test_joint_angle_mode_yields_to_ik(self):
        w = self.w
        backend = MockBackend(rate_hz=200)
        w._switch(backend)
        self.assertTrue(wait_until(lambda: w.host._limits_ready))
        backend.device.arm_state = ArmState.HOST
        self.assertTrue(wait_until(lambda: w.host.mode_btn.isEnabled()))

        w.host.mode_btn.click()
        self.assertTrue(wait_until(lambda: backend.device.host_closed_loop_mask == 0x7F, 5.0))
        self.assertTrue(wait_until(lambda: w.ik.toggle_btn.isEnabled()))
        w.ik.toggle_btn.click()
        self.assertTrue(wait_until(lambda: backend.device.arm_state == ArmState.HOST_IK, 5.0))
        self.assertTrue(wait_until(lambda: not w.host.mode_btn.isChecked()))
        self.assertFalse(w.host._mode_active)

        self.assertTrue(wait_until(lambda: w.ik.toggle_btn.isEnabled()))
        w.ik.toggle_btn.click()
        self.assertTrue(wait_until(lambda: backend.device.arm_state == ArmState.HOST))
        self.assertTrue(wait_until(lambda: backend.device.host_closed_loop_mask == 0))

    def test_ik_panel_shows_branch_and_toggles_host_ik(self):
        from armhost.ui.ik_panel import ScaledSlider

        w = self.w
        backend = MockBackend(rate_hz=200)
        w._switch(backend)
        self.assertTrue(wait_until(lambda: w.host._limits_ready))
        backend.device.arm_state = ArmState.HOST
        self.assertTrue(wait_until(lambda: w.ik.toggle_btn.isEnabled() and "λ2" in w.ik.branch_label.text()))
        self.assertIn("λ2", w.status_panel.dev.v["posture"].text())

        w.ik.toggle_btn.click()
        self.assertTrue(wait_until(lambda: backend.device.arm_state == ArmState.HOST_IK))
        self.assertTrue(wait_until(lambda: w.ik.apply_btn.isEnabled()))
        self.assertTrue(w.ik.fields["x"].isEnabled())
        self.assertIsInstance(w.ik.fields["x"], ScaledSlider)
        self.assertIn("ψ 可达区间", w.ik.psi_range_label.text())
        self.assertIn("非奇异", w.ik.psi_range_label.text())

        w.ik.fields["psi"].setValue(-12.5)
        w.ik.fields["x"].setValue(0.25)
        self.assertIn("尚未发送", w.ik.target_state_label.text())
        self.assertNotAlmostEqual(backend.device.ik_pose[0], 0.25, places=5)
        w.ik.apply_btn.click()
        self.assertTrue(wait_until(lambda: abs(backend.device.ik_psi_deg + 12.5) < 1e-6))
        self.assertAlmostEqual(backend.device.ik_pose[0], 0.25, places=5)
        w.ik.fields["x"].setValue(0.30)
        self.assertTrue(wait_until(lambda: w.ik.apply_btn.isEnabled()))
        w.ik.apply_btn.click()
        self.assertTrue(wait_until(lambda: abs(backend.device.ik_pose[0] - 0.30) < 1e-6))
        self.assertTrue(wait_until(lambda: "IK 闭环" in w.ik.ik_status.text()))

        w.ik.auto_psi.setChecked(True)
        self.assertFalse(w.ik.fields["psi"].isEnabled())
        self.assertTrue(wait_until(lambda: w.ik.apply_btn.isEnabled()))
        w.ik.apply_btn.click()
        self.assertTrue(wait_until(lambda: backend.device.ik_auto_psi))
        w.ik.weight_spins[2].setValue(3.5)
        self.assertTrue(wait_until(lambda: w.ik.apply_btn.isEnabled()))
        w.ik.apply_btn.click()
        self.assertTrue(wait_until(lambda: abs(backend.device.ik_cost_weights[2] - 3.5) < 1e-6))
        self.assertTrue(wait_until(lambda: "自动 ψ" in w.ik.ik_status.text()))
        w.ik.auto_psi.setChecked(False)
        self.assertTrue(w.ik.fields["psi"].isEnabled())

        self.assertTrue(wait_until(lambda: w.ik.toggle_btn.isEnabled()))
        w.ik.toggle_btn.click()
        self.assertTrue(wait_until(lambda: backend.device.arm_state == ArmState.HOST))
        self.assertEqual(backend.device.host_closed_loop_mask, 0)

    def test_psi_slider_wraps_at_both_ends(self):
        from armhost.ui.ik_panel import ScaledSlider, WrappedSlider

        widget = ScaledSlider(-180.0, 180.0, 10, 0.5, 1, "°", wrap=True)
        self.assertIsInstance(widget.slider, WrappedSlider)
        step = widget.slider.singleStep()

        widget.setValue(180.0)
        widget.slider.shift_steps(step)
        self.assertAlmostEqual(widget.value(), -179.5)

        widget.setValue(-180.0)
        widget.slider.shift_steps(-step)
        self.assertAlmostEqual(widget.value(), 179.5)
        widget.deleteLater()

    def test_numeric_planning_indicator_and_time(self):
        w = self.w
        backend = MockBackend(rate_hz=200)
        w._switch(backend)
        self.assertTrue(wait_until(lambda: w.host._limits_ready))
        backend.device.arm_state = ArmState.HOST
        self.assertTrue(wait_until(lambda: w.ik.toggle_btn.isEnabled()))
        w.ik.method_box.setCurrentIndex(w.ik.method_box.findData(int(IkMethod.NUMERIC)))
        w.ik.toggle_btn.click()
        self.assertTrue(wait_until(lambda: "计算中" in w.ik.plan_label.text(), 2.0))
        self.assertIn("保持不动", w.ik.ik_status.text())
        self.assertTrue(wait_until(lambda: "计算完成" in w.ik.plan_label.text(), 2.0))
        self.assertIn("ms CPU", w.ik.plan_label.text())

    def _fill(self, n=2000):
        from armhost.model.state import RobotSample
        from armhost.protocol import JointRecord
        for i in range(n):        # J{j} angle = i + j，便于核对读数
            self.w.ctrl.buffer.append(RobotSample(i * 5000, i * 5_000_000, i, 1, 3, 0,
                                                  tuple(JointRecord(angle_deg=float(i + j), torque_nm=0.01 * j)
                                                        for j in range(7))))
        self.w.scope.refresh(force=True)
        pump(0.1)

    def test_crosshair_reads_raw_value(self):
        s = self.w.scope
        self._fill()
        s.set_paused(True)
        s._mouse_x = -1.0                 # 最新样本前 1 s = 第 1999-200 = 1799 个样本
        s._update_crosshair()
        ro = s.readouts["angle"]
        self.assertTrue(ro.isVisible())
        text = ro.text()
        self.assertIn("1799.0000", text)   # J0 角度
        self.assertIn("1805.0000", text)   # J6 角度
        self.assertTrue(s.vlines["torque"].isVisible())
        self.assertAlmostEqual(s.vlines["angle"].value(), -1.0, places=6)
        # 力矩图只列力矩曲线
        self.assertNotIn("角度", s.readouts["torque"].text().replace("角度 (deg)", ""))
        # 关掉十字光标
        s.cross_btn.setChecked(False)
        self.assertFalse(ro.isVisible())

    def test_scope_uses_stable_antialias_safe_pen_width(self):
        """Windows Qt 6.8 的 1 px 复合路径绘制会偶发原生崩溃，波形保持 >=2 px。"""
        s = self.w.scope
        for curve in (*s.curves.values(), *s.pose_curves.values()):
            self.assertGreaterEqual(curve.opts["pen"].widthF(), 2.0)

    def test_solo_plot(self):
        s = self.w.scope
        self._fill()
        h_all = s.plots["torque"].getViewBox().height()
        s.set_solo("torque")
        pump(0.2)
        self.assertFalse(s.plots["angle"].isVisible())
        self.assertGreater(s.plots["torque"].getViewBox().height(), h_all * 2)
        self.assertTrue(s.plots["torque"].getAxis("bottom").style["showValues"])
        self.assertGreater(len(s.curves[(0, "torque_nm")].getData()[0]), 100)
        s.set_solo(None)
        pump(0.2)
        self.assertTrue(s.plots["angle"].isVisible())
        self.assertFalse(s.plots["angle"].getAxis("bottom").style["showValues"])
        self.assertEqual(s.solo_combo.currentIndex(), 0)
        s.set_solo("angle")
        pump(0.2)
        self.assertGreater(s.plots["angle"].getViewBox().height(), h_all * 2)   # 第二次放大也要占满
        s._mouse_x = -0.5
        s._update_crosshair()
        self.assertFalse(s.readouts["torque"].isVisible())
        self.assertTrue(s.readouts["angle"].isVisible())
        (ROOT / "logs").mkdir(exist_ok=True)
        self.w.grab().save(str(ROOT / "logs" / "ui_solo.png"))

    def test_tcp_position_and_attitude_plots_have_actual_and_target(self):
        s = self.w.scope
        self._fill(600)
        s.refresh(force=True)
        self.assertIn("position", s.plots)
        self.assertIn("attitude", s.plots)
        self.assertEqual(s.solo_combo.itemText(0), "全部五幅")
        for group in ("position", "attitude"):
            for source in ("actual", "target"):
                for axis in ("x", "y", "z"):
                    x, y = s.pose_curves[(group, source, axis)].getData()
                    self.assertIsNotNone(x)
                    self.assertGreater(len(x), 0)
        s._mouse_x = -1.0
        s._update_crosshair()
        self.assertIn("实际", s.readouts["position"].text())
        self.assertIn("目标", s.readouts["attitude"].text())

    def test_refresh_cost(self):
        """一次刷新（全部 47 条曲线、60 s @ 500 Hz 缓存）的耗时，保证不拖慢 GUI"""
        w = self.w
        from armhost.model.state import RobotSample
        from armhost.protocol import JointRecord
        for i in range(30000):
            w.ctrl.buffer.append(RobotSample(i * 2000, i * 2_000_000, i, 1, 3, 0,
                                             tuple(JointRecord(angle_deg=float(i % 360)) for _ in range(7))))
        for q in ("target_deg", "torque_cmd_nm"):
            w.scope.selector.toggle_column(q)
        w.scope.win_combo.setCurrentIndex(5)      # 60 s
        pump(0.2)
        t0 = time.perf_counter()
        for _ in range(10):
            w.scope.refresh(force=True)
            QCoreApplication.processEvents()
        dt = (time.perf_counter() - t0) / 10
        print(f"\n  refresh 47 curves x 30000 pts: {dt * 1e3:.1f} ms/frame")
        self.assertLess(dt, 0.1)


class TestHostMultiTurnPanel(unittest.TestCase):
    def test_current_angle_is_not_clamped_to_single_turn(self):
        from types import SimpleNamespace

        from armhost.ui.host_panel import HostPanel

        panel = HostPanel(None)
        panel._limits_abs = ((-180.0, 180.0),) * 7
        panel._last_sample = SimpleNamespace(
            joints=[SimpleNamespace(angle_deg=190.0)] + [SimpleNamespace(angle_deg=0.0)] * 6)
        panel._refresh_spin_ranges()

        self.assertAlmostEqual(panel.spins[0].minimum(), 180.0)
        self.assertAlmostEqual(panel.spins[0].maximum(), 540.0)
        panel.load_current()
        self.assertAlmostEqual(panel.spins[0].value(), 190.0)
        panel.spins[0].setValue(200.0)
        panel.read_joint_angle(0)
        self.assertAlmostEqual(panel.spins[0].value(), 190.0)
        panel.deleteLater()


class TestExchangePanel(unittest.TestCase):
    def test_phase_enables_only_next_assembly_action(self):
        from concurrent.futures import Future
        from types import SimpleNamespace

        from armhost.protocol import ExchangePhase, ExchangeState, ExchangeStateFlag
        from armhost.ui.exchange_panel import ExchangePanel

        class Ctrl:
            def __init__(self):
                self.calls = []

            def exchange_command(self, action, difficulty, q_target_deg, x, y, z, theta, phi, alpha,
                                 seed, use_pose):
                self.calls.append(action)
                f = Future()
                f.set_result(None)
                return f

        ctrl = Ctrl()
        panel = ExchangePanel(ctrl)
        panel.set_connected(True)
        state = ExchangeState(ExchangePhase.READY, 2,
                              ExchangeStateFlag.AVAILABLE | ExchangeStateFlag.POSE_VALID)
        panel.tick(SimpleNamespace(exchange=state))
        self.assertTrue(panel.insert_btn.isEnabled())
        self.assertFalse(panel.lift_btn.isEnabled())
        self.assertFalse(panel.confirm_btn.isEnabled())
        panel.insert_btn.click()
        self.assertEqual(ctrl.calls[-1].name, "INSERT")
        panel.tick(SimpleNamespace(exchange=state))
        self.assertIsNone(panel._pending)

        panel.auto_btn.click()
        self.assertTrue(panel.auto_btn.isChecked())
        panel.tick(SimpleNamespace(exchange=state))       # ACK 后可能先收到旧状态
        self.assertTrue(panel.auto_btn.isChecked())
        panel._auto_state_grace_until = 0.0
        auto_state = ExchangeState(ExchangePhase.MOVING_POSE, 2,
                                   ExchangeStateFlag.AVAILABLE | ExchangeStateFlag.AUTO_DEMO)
        panel.tick(SimpleNamespace(exchange=auto_state))
        self.assertTrue(panel.auto_btn.isChecked())
        panel.deleteLater()
        QCoreApplication.sendPostedEvents(None, QEvent.DeferredDelete)
        QCoreApplication.processEvents()

    def test_steps_follow_difficulty(self):
        from types import SimpleNamespace

        from armhost.protocol import ExchangePhase, ExchangeState, ExchangeStateFlag
        from armhost.ui.exchange_panel import ExchangePanel, steps_html

        self.assertNotIn("上移", steps_html(1, ExchangePhase.READY))
        self.assertIn("上移", steps_html(2, ExchangePhase.READY))
        self.assertIn("Q 轴", steps_html(3, ExchangePhase.READY))

        panel = ExchangePanel(SimpleNamespace(exchange_command=lambda *a, **k: None))
        panel.set_connected(True)
        flags = ExchangeStateFlag.AVAILABLE | ExchangeStateFlag.POSE_VALID
        # 一级：插入完成就可以确认，且不显示上移 / P / Q
        panel.tick(SimpleNamespace(exchange=ExchangeState(ExchangePhase.INSERTED, 1, flags)))
        self.assertTrue(panel.confirm_btn.isEnabled())
        self.assertTrue(panel.lift_btn.isHidden())
        self.assertTrue(panel.p_btn.isHidden())
        # 二级：插入完成还要上移，上移后才能确认
        panel.tick(SimpleNamespace(exchange=ExchangeState(ExchangePhase.INSERTED, 2, flags)))
        self.assertFalse(panel.confirm_btn.isEnabled())
        self.assertTrue(panel.lift_btn.isEnabled())
        panel.tick(SimpleNamespace(exchange=ExchangeState(ExchangePhase.LIFTED, 2, flags)))
        self.assertTrue(panel.confirm_btn.isEnabled())
        # 三级：上移后还要 P 轴，Q 轴到位才能确认
        panel.tick(SimpleNamespace(exchange=ExchangeState(ExchangePhase.LIFTED, 3, flags)))
        self.assertFalse(panel.confirm_btn.isEnabled())
        self.assertTrue(panel.p_btn.isEnabled())
        panel.tick(SimpleNamespace(exchange=ExchangeState(ExchangePhase.Q_READY, 3, flags)))
        self.assertTrue(panel.confirm_btn.isEnabled())
        panel.deleteLater()


if __name__ == "__main__":
    unittest.main()
