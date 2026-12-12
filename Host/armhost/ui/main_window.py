"""监视主窗口：组装工具栏、波形、关节表、状态面板与底部标签页。"""

from __future__ import annotations

import logging

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QAction, QGuiApplication
from PySide6.QtWidgets import (QComboBox, QDockWidget, QLabel, QMainWindow, QMessageBox, QPushButton,
                               QSplitter, QTabWidget, QToolBar)

from ..comm import FaultConfig, list_serial_ports
from ..controller import MonitorController
from ..kinematics import current_dh, default_dh
from ..model import channel_stats, timing_stats
from ..model.backend import BleBackend, MockBackend, ReplayBackend, SerialBackend
from ..model.sim import SimBackend
from ..robot_spec import SPECS, spec_for
from . import theme
from .friction_panel import FrictionFitPanel
from .gravity_panel import GravityFitPanel
from .host_panel import HostPanel
from .station_panel import StationPanel
from ..protocol.enums import StationMode
from .exchange_panel import ExchangePanel
from .ik_panel import IkPanel
from .joint_table import JointTable
from .layout_util import scrollable
from .panels import HexPanel, LogView, RecordPanel, StatsTable
from .pose_panel import PosePanel
from .scope import ScopeWidget
from .status_panel import StatusPanel

log = logging.getLogger("armhost.ui")

SRC_MOCK = "mock"
SRC_MOCK_NOISY = "mock_noisy"
SRC_SIM = "sim"
SRC_SERIAL = "serial"
SRC_BLE = "ble"
DH_EMBEDDED = "embedded"
DH_BIGARM = "bigarm"
DH_CUSTOM = "custom"
BAUDS = (115200, 460800, 921600, 1000000, 2000000)


class MonitorWindow(QMainWindow):
    arm_changed = Signal(int)       # 用户在工具栏选了另一种机型；界面按关节数生成，由 app 重建窗口

    def __init__(self, ctrl: MonitorController | None = None, joint_count: int = 7,
                 config: dict | None = None) -> None:
        super().__init__()
        from ..config import DEFAULTS
        self.cfg = config or DEFAULTS
        self.joint_count = joint_count
        self.spec = spec_for(joint_count)
        digit = {6: "六", 7: "七"}.get(joint_count, str(joint_count))
        self.setWindowTitle(f"{digit}轴机械臂上位机 — 监视")
        self._fit_to_screen(1500, 920)
        self.ctrl = ctrl or MonitorController(joint_count=joint_count)
        self._hex_last_ns = 0
        self._dh_presets = {DH_EMBEDDED: default_dh(joint_count).copy()}
        if joint_count == 7:            # BigArm 是七轴模型，六轴没有对应预设
            self._dh_presets[DH_BIGARM] = current_dh().copy()
        self._pose_fk_dh = self._dh_presets[DH_EMBEDDED].copy()
        self._custom_dh = None

        # ---------------------------------------------------------- 工具栏
        tb = QToolBar("连接")
        tb.setMovable(False)
        self.addToolBar(tb)
        tb.addWidget(QLabel(" 数据源 "))
        self.src = QComboBox()
        self.src.addItem("模拟设备", SRC_MOCK)
        self.src.addItem("模拟设备（含噪声/丢字节）", SRC_MOCK_NOISY)
        self.src.addItem("仿真（MuJoCo / 内置模型）", SRC_SIM)
        self.src.addItem("串口", SRC_SERIAL)
        if joint_count == 3:
            self.src.addItem("蓝牙（station）", SRC_BLE)
        self.src.currentIndexChanged.connect(self._on_src)
        tb.addWidget(self.src)
        tb.addWidget(QLabel(" 端口 "))
        self.port = QComboBox()
        self.port.setMinimumWidth(220)
        tb.addWidget(self.port)
        self.refresh_act = QAction("刷新", self)
        self.refresh_act.setToolTip("重新枚举串口")
        self.refresh_act.triggered.connect(self._refresh_ports)
        tb.addAction(self.refresh_act)
        tb.addWidget(QLabel(" 波特率 "))
        self.baud = QComboBox()
        for b in BAUDS:
            self.baud.addItem(str(b), b)
        b = int(self.cfg["serial"]["baudrate"])
        if b not in BAUDS:
            self.baud.addItem(str(b), b)
        self.baud.setCurrentIndex(self.baud.findData(b))
        tb.addWidget(self.baud)
        tb.addSeparator()
        self.conn_btn = QPushButton("连接")
        self.conn_btn.setCheckable(True)
        self.conn_btn.toggled.connect(self._on_connect)
        tb.addWidget(self.conn_btn)
        tb.addSeparator()
        tb.addWidget(QLabel(" 机型 "))
        self.arm_combo = QComboBox()
        for n in sorted(SPECS, reverse=True):
            self.arm_combo.addItem(SPECS[n].title, n)
        self.arm_combo.setCurrentIndex(self.arm_combo.findData(joint_count))
        self.arm_combo.setToolTip("选择三轴（兑换站）/ 六轴 / 七轴，界面按关节数重新生成；连接中不能切换")
        self.arm_combo.currentIndexChanged.connect(self._on_arm_combo)
        tb.addWidget(self.arm_combo)
        tb.addSeparator()
        tb.addWidget(QLabel(" DH 表 "))
        self.dh_combo = QComboBox()
        self.dh_combo.setMinimumWidth(150)
        self.dh_combo.addItem("嵌入式 DH", DH_EMBEDDED)
        if DH_BIGARM in self._dh_presets:
            self.dh_combo.addItem("BigArm DH", DH_BIGARM)
        self.dh_combo.setToolTip("切换三维位姿、关节位姿、工作空间和重力拟合使用的 DH 表")
        tb.addWidget(self.dh_combo)
        tb.addSeparator()
        self.estop_btn = QPushButton("急 停")
        self.estop_btn.setObjectName("estop")
        self.estop_btn.setToolTip("锁存急停：清除并拒绝上位机力矩设定（Ctrl+E）。遥控保护档仍是最高优先级")
        self.estop_btn.setShortcut("Ctrl+E")
        if joint_count == 3:
            self.estop_btn.setText("保护")
            self.estop_btn.setToolTip("请求进入保护模式（Ctrl+E），遥控器在线时由遥控器控制")
            self.estop_btn.clicked.connect(lambda: self.host.send(StationMode.PROTECTED))
        else:
            self.estop_btn.clicked.connect(lambda: self.ctrl.estop(True))
        tb.addWidget(self.estop_btn)
        self.release_btn = QPushButton("解除急停")
        self.release_btn.clicked.connect(self._release_estop)
        if joint_count != 3:
            tb.addWidget(self.release_btn)

        # ---------------------------------------------------------- 中央：波形 / 三维 / MuJoCo，关节表常驻下方
        self.scope = ScopeWidget(self.ctrl.buffer, joint_count, fps=int(self.cfg["ui"]["scope_fps"]),
                                 table=self._pose_fk_dh)
        i = self.scope.win_combo.findData(int(self.cfg["ui"]["default_window_s"]))
        if i >= 0:
            self.scope.win_combo.setCurrentIndex(i)
        self.pose = PosePanel(self.ctrl.latest, self._read_device_dh,
                              table=self._pose_fk_dh.copy(),
                              fps=int(self.cfg["ui"]["view3d_fps"]),
                              read_device_limits=self.ctrl.read_limits)
        self.host = StationPanel(self.ctrl) if joint_count == 3 else HostPanel(self.ctrl, joint_count)
        self.ik = IkPanel(self.ctrl, joint_count)
        self.exchange = ExchangePanel(self.ctrl)
        self.mujoco_tabs = QTabWidget()
        if joint_count != 3:
            self.mujoco_tabs.addTab(scrollable(self.ik), "IK 闭环")
        self.mujoco_tabs.addTab(scrollable(self.exchange), "兑换站")
        self.center_tabs = QTabWidget()
        self.center_tabs.addTab(self.scope, "实时波形")
        self.center_tabs.addTab(self.pose, "三维姿态")
        self.center_tabs.addTab(self.mujoco_tabs, "MuJoCo 仿真")
        # 固件源码在运行时不会变化，启动时读取一次，避免每个 UI 刷新周期重复解析 C 文件。
        self.table = JointTable(joint_count, table_provider=lambda: self._pose_fk_dh)
        self.pose.table_applied.connect(self._on_pose_table_applied)
        self.dh_combo.currentIndexChanged.connect(self._on_dh_preset_changed)
        split = QSplitter(Qt.Vertical)
        split.addWidget(self.center_tabs)
        split.addWidget(self.table)
        split.setStretchFactor(0, 4)
        split.setStretchFactor(1, 1)
        self.center_split = split                 # 保持 Qt 默认：可折叠到 0，把手（6px）仍可拖回
        self.setCentralWidget(split)

        # ---------------------------------------------------------- 右侧状态
        self.status_panel = StatusPanel()
        dock = QDockWidget("状态", self)
        dock.setObjectName("status_dock")
        dock.setWidget(scrollable(self.status_panel))
        dock.setFeatures(QDockWidget.DockWidgetMovable | QDockWidget.DockWidgetFloatable)
        self.addDockWidget(Qt.RightDockWidgetArea, dock)

        host_dock = QDockWidget("Station 模式" if joint_count == 3 else "Host 关节控制", self)
        host_dock.setObjectName("host_dock")
        host_dock.setWidget(scrollable(self.host))
        host_dock.setFeatures(QDockWidget.DockWidgetMovable | QDockWidget.DockWidgetFloatable)
        self.addDockWidget(Qt.RightDockWidgetArea, host_dock)
        self.splitDockWidget(dock, host_dock, Qt.Vertical)

        # ---------------------------------------------------------- 底部标签
        self.record = RecordPanel(self.ctrl.recorder, self.ctrl.snapshot, self.ctrl.latest,
                                  friction_recorder=self.ctrl.friction_recorder, joint_count=self.joint_count)
        self.friction = FrictionFitPanel(self.joint_count)
        self.record.friction_saved.connect(lambda p: self.friction.add_file(p))
        self.record.replay_requested.connect(self._start_replay)
        self.record.replay_pause.connect(self._replay_pause)
        self.record.replay_seek.connect(self._replay_seek)
        self.gravity = GravityFitPanel(lambda: self.pose.view.table, self.ctrl.latest)
        self.stats = StatsTable()
        self.events = LogView()
        self.hex = HexPanel()
        self.hex.enable.toggled.connect(self._hex_toggle)
        tabs = QTabWidget()
        tabs.addTab(self.record, "记录 / 回放")
        self.gravity_tab = scrollable(self.gravity)
        tabs.addTab(self.gravity_tab, "重力拟合")
        self.friction_tab = scrollable(self.friction)
        tabs.addTab(self.friction_tab, "摩擦拟合")
        tabs.addTab(self.stats, "统计")
        tabs.addTab(self.events, "事件")
        tabs.addTab(self.hex, "原始数据")
        self.tabs = tabs
        bdock = QDockWidget("工具", self)
        bdock.setObjectName("tool_dock")
        bdock.setWidget(tabs)
        bdock.setFeatures(QDockWidget.DockWidgetMovable | QDockWidget.DockWidgetFloatable)
        self.addDockWidget(Qt.BottomDockWidgetArea, bdock)
        self.status_dock, self.tool_dock = dock, bdock
        self._layout_done = False

        # ---------------------------------------------------------- 状态栏
        self.sb_conn = QLabel()
        self.sb_rate = QLabel()
        self.sb_time = QLabel()
        self.sb_err = QLabel()
        for w in (self.sb_conn, self.sb_rate, self.sb_time, self.sb_err):
            w.setObjectName("value")
            w.setTextFormat(Qt.PlainText)
            self.statusBar().addPermanentWidget(w)

        # ---------------------------------------------------------- 定时器（批量刷新，与数据到达解耦）
        self._t_fast = QTimer(self, interval=100, timeout=self._tick_fast)      # 10 Hz
        self._t_slow = QTimer(self, interval=500, timeout=self._tick_slow)      # 2 Hz
        self._t_fast.start()
        self._t_slow.start()

        self._refresh_ports()
        self._on_src()
        self.estop_btn.setEnabled(False)      # 连上支持急停的数据源后才可用
        self.release_btn.setEnabled(False)

    # ================================================================ 布局
    def showEvent(self, e) -> None:
        super().showEvent(e)
        if not self._layout_done:
            self._layout_done = True
            QTimer.singleShot(0, self._apply_default_layout)       # 等窗口有了真实尺寸再分配

    def _apply_default_layout(self) -> None:
        """默认分区按当前窗口大小分配（构造时窗口还没尺寸，resizeDocks 会被最小尺寸吃掉）。"""
        w, h = self.width(), self.height()
        self.resizeDocks([self.tool_dock], [min(260, max(120, int(h * 0.26)))], Qt.Vertical)
        self.resizeDocks([self.status_dock], [min(330, max(140, int(w * 0.22)))], Qt.Horizontal)
        total = self.center_split.height()
        # J0～J6 后新增实际/目标/IK 末端目标位姿三行；常规窗口默认完整显示 10 行。
        want = min(self.table.rowCount() * 22 + 46, int(total * 0.4))
        self.center_split.setSizes([max(1, total - want), max(1, want)])

    def _fit_to_screen(self, w: int, h: int) -> None:
        """初始窗口不超过当前屏幕可用区域（任务栏除外），小屏上不会一开始就溢出。"""
        scr = QGuiApplication.primaryScreen()
        if scr is not None:
            g = scr.availableGeometry()
            w, h = min(w, g.width()), min(h, g.height())
        self.resize(w, h)

    # ================================================================ 机型
    def _on_arm_combo(self, _index: int = 0) -> None:
        n = self.arm_combo.currentData()
        if n is not None and int(n) != self.joint_count:
            self.arm_changed.emit(int(n))

    def revert_arm_selection(self) -> None:
        """切换被取消（旧窗口拒绝关闭）时，把下拉框放回当前机型。"""
        self.arm_combo.blockSignals(True)
        self.arm_combo.setCurrentIndex(self.arm_combo.findData(self.joint_count))
        self.arm_combo.blockSignals(False)

    # ================================================================ 数据源
    def _on_src(self) -> None:
        """未连接时：只有选了串口，端口和波特率才可选；BLE 固定扫描 station。"""
        serial = self.src.currentData() == SRC_SERIAL
        for w in (self.port, self.baud):
            w.setEnabled(serial)
            w.setToolTip("" if serial else "蓝牙或模拟数据源不需要串口参数")
        self.refresh_act.setEnabled(serial)
        self.src.setToolTip("蓝牙选项仅三轴兑换站可用" if self.joint_count == 3 else "")

    def _refresh_ports(self) -> None:
        cur = self.port.currentData()
        self.port.clear()
        for p in list_serial_ports():
            self.port.addItem(f"{p.device}  {p.description}", p.device)
        if self.port.count() == 0:
            self.port.addItem("（没有串口）", None)
        i = self.port.findData(cur)
        if i >= 0:
            self.port.setCurrentIndex(i)

    def _on_connect(self, on: bool) -> None:
        if not on:
            self._switch(None)
            return
        src = self.src.currentData()
        try:
            if src == SRC_SERIAL:
                port = self.port.currentData()
                if not port:
                    raise ValueError("没有可用串口")
                backend = SerialBackend.open_port(port, int(self.baud.currentData()))
            elif src == SRC_BLE:
                if self.joint_count != 3:
                    raise ValueError("蓝牙连接仅支持三轴兑换站")
                backend = BleBackend.open_station()
            elif src == SRC_MOCK_NOISY:
                backend = MockBackend(faults=FaultConfig(noise_prob=0.03, corrupt_prob=0.02, drop_prob=0.02,
                                                         chunk_max=31), joint_count=self.joint_count)
            elif src == SRC_SIM:
                s = self.cfg["sim"]
                backend = SimBackend(s["rate_hz"], s["realtime"], s["prefer_mujoco"],
                                     joints=self.joint_count)
            else:
                backend = MockBackend(rate_hz=int(self.cfg["mock"]["rate_hz"]),
                                      joint_count=self.joint_count)
        except Exception as e:
            QMessageBox.warning(self, "连接失败", str(e))
            self.conn_btn.setChecked(False)
            return
        self._switch(backend)

    def _switch(self, backend) -> None:
        QGuiApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            self.ctrl.set_backend(backend)
        finally:
            QGuiApplication.restoreOverrideCursor()
        replay = isinstance(backend, ReplayBackend)
        # 下拉框跟随实际数据源（命令行 --sim / --mock 直接连接时也一致）
        src = {"sim": SRC_SIM, "mock": SRC_MOCK, "serial": SRC_SERIAL,
               "ble": SRC_BLE}.get(getattr(backend, "name", ""))
        if src is not None and isinstance(backend, MockBackend) and backend.device.faults.noise_prob:
            src = SRC_MOCK_NOISY
        if src is not None:
            self.src.blockSignals(True)
            self.src.setCurrentIndex(self.src.findData(src))
            self.src.blockSignals(False)
        self.record.set_replay_active(replay)
        host_supported = backend is not None and hasattr(backend, "set_host_target") \
            and hasattr(backend, "stop_host_loops") and hasattr(backend, "read_limits")
        ik_supported = host_supported and hasattr(backend, "set_ik_target") and hasattr(backend, "stop_ik")
        exchange_supported = backend is not None and hasattr(backend, "exchange_command")
        if self.joint_count == 3:
            host_supported = bool(getattr(backend, "is_hardware", False) and hasattr(backend, "set_station_mode"))
            ik_supported = False
        self.host.set_connected(host_supported)
        self.ik.set_connected(host_supported, ik_supported)
        self.exchange.set_connected(exchange_supported)
        if backend is None:
            self.src.setEnabled(True)
            self._on_src()
        else:
            # 连接期间锁定，避免在活动连接下改端口；断开后恢复
            for w in (self.src, self.port, self.baud):
                w.setEnabled(False)
                w.setToolTip("连接中不能修改，先点\"断开\"")
            self.refresh_act.setEnabled(False)
        self.conn_btn.blockSignals(True)
        self.conn_btn.setChecked(backend is not None)
        self.conn_btn.setText("断开" if backend is not None else "连接")
        self.conn_btn.blockSignals(False)
        self.arm_combo.setEnabled(backend is None)       # 连接中不能换机型
        can = backend is not None and backend.can_estop
        self.estop_btn.setEnabled(host_supported if self.joint_count == 3 else can)
        self.release_btn.setEnabled(can and self.joint_count != 3)
        self.scope.set_paused(False)
        self._hex_toggle(self.hex.enable.isChecked())

    def _start_replay(self, path: str, speed: float, loop: bool) -> None:
        try:
            backend = ReplayBackend(path, speed, loop)
        except Exception as e:
            QMessageBox.warning(self, "回放失败", f"{path}\n{e}")
            return
        self._switch(backend)

    def _replay_pause(self, p: bool) -> None:
        if isinstance(self.ctrl.backend, ReplayBackend):
            self.ctrl.backend.set_paused(p)

    def _replay_seek(self, f: float) -> None:
        if isinstance(self.ctrl.backend, ReplayBackend):
            self.ctrl.backend.seek(f)

    def _release_estop(self) -> None:
        if QMessageBox.question(self, "解除急停", "确认解除急停？解除后上位机力矩设定重新被接受。") \
                == QMessageBox.Yes:
            self.ctrl.estop(False)

    def _hex_toggle(self, on: bool) -> None:
        link = getattr(self.ctrl.backend, "link", None)
        if link is not None:
            link.hexlog.enabled = on

    # ================================================================ DH 表
    def _on_dh_preset_changed(self, _index: int = 0) -> None:
        key = self.dh_combo.currentData()
        if key in (DH_EMBEDDED, DH_BIGARM):
            self.pose.set_table(self._dh_presets[key].copy())

    @staticmethod
    def _same_dh(a, b) -> bool:
        return ([r.as_tuple() for r in a.rows] == [r.as_tuple() for r in b.rows]
                and a.base_xyz_m == b.base_xyz_m and a.base_rpy_deg == b.base_rpy_deg
                and a.tool_xyz_m == b.tool_xyz_m and a.tool_rpy_deg == b.tool_rpy_deg)

    def _on_pose_table_applied(self, table) -> None:
        self._pose_fk_dh = table.copy()
        self.scope.set_table(table)
        match = next((key for key, preset in self._dh_presets.items()
                      if self._same_dh(table, preset)), None)
        if match is None:
            match = DH_CUSTOM
            self._custom_dh = table.copy()
            if self.dh_combo.findData(DH_CUSTOM) < 0:
                self.dh_combo.addItem("自定义 DH", DH_CUSTOM)
        self.dh_combo.blockSignals(True)
        self.dh_combo.setCurrentIndex(self.dh_combo.findData(match))
        self.dh_combo.blockSignals(False)

    def _read_device_dh(self):
        b = self.ctrl.backend
        return b.read_dh() if b is not None and hasattr(b, "read_dh") else None

    # ================================================================ 定时刷新
    def _tick_fast(self) -> None:
        s = self.ctrl.latest()
        self.table.update_sample(s)
        self.host.tick(s)
        self.ik.tick(s)
        self.exchange.tick(s)
        st = self.ctrl.status()
        view = self.ctrl.buffer.view(3.0)
        timing = timing_stats(view)
        self.status_panel.update_all(st, s, timing, self.ctrl.buffer.size, self.ctrl.buffer.capacity)
        state = st.get("state", "—")
        alive = st.get("link_alive", False)
        color = theme.OK if alive else theme.ERR if state != "closed" else theme.MUTED
        self.sb_conn.setStyleSheet(f"color:{color}")
        self.sb_conn.setText(f"● {st.get('backend', '—')} {st.get('port', '')} {state}")
        self.sb_rate.setText(f"  MCU {timing.mcu_rate_hz:5.0f} Hz | 接收 {timing.host_rate_hz:5.0f} Hz  ")
        if s is not None:
            self.sb_time.setText(f"  MCU t={s.mcu_time_us / 1e6:10.3f}s  上位机 t={s.host_time_ns / 1e9:10.3f}s  ")
        p = st.get("parser", {})
        self.sb_err.setText(f"  丢帧 {st.get('lost_frames', 0)}  校验错 {p.get('crc_errors', 0) + p.get('header_errors', 0)}  "
                            if p else "")

        evs = self.ctrl.drain_events()
        if evs:
            self.events.append_lines([t for _, t, _ in evs])
            for kind, text, payload in evs:
                if kind == "replay_finished":
                    self.record.set_replay_active(False)
                if kind == "sim_error":
                    QMessageBox.warning(self, "仿真停止", f"仿真线程异常退出：\n{payload}\n\n可以重新连接再试。")
                if kind == "device_info" and payload.joint_count != self.joint_count:
                    self.events.append_lines([f"⚠ 设备关节数 {payload.joint_count} 与界面 {self.joint_count} 不一致，请断开后在工具栏切换机型再连接"])
            self.statusBar().showMessage(evs[-1][1], 5000)

        if self.hex.enable.isChecked():
            link = getattr(self.ctrl.backend, "link", None)
            if link is not None:
                recs = [r for r in link.hexlog.snapshot(400) if r.host_time_ns > self._hex_last_ns]
                if recs:
                    self._hex_last_ns = recs[-1].host_time_ns
                    self.hex.view.append_lines([r.format() for r in recs])
        self.record.tick(st)

    def _tick_slow(self) -> None:
        if self.tabs.currentWidget() is self.stats:
            self.stats.update_stats(channel_stats(self.scope.current_view(), self.scope.visible_channels()))

    # ================================================================ 关闭
    def closeEvent(self, ev) -> None:
        log.info("main window close requested")
        if self.ctrl.recorder.active and QMessageBox.question(
                self, "退出", "正在记录，确认停止记录并退出？") != QMessageBox.Yes:
            log.info("main window close cancelled")
            ev.ignore()
            return
        for t in (self._t_fast, self._t_slow, self.scope.timer, self.pose.timer):
            t.stop()
        self.record.stop_recording()
        self.ctrl.shutdown()              # 串口后端：发急停 + 清零，再关线程
        super().closeEvent(ev)
        log.info("main window closed")
