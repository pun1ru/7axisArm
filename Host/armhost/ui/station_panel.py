import time

from PySide6.QtWidgets import QLabel, QPushButton, QVBoxLayout, QWidget

from ..protocol.enums import JointFlag, StationMode, StatusFlag


class StationPanel(QWidget):
    names = ("保护", "使能（仅重力补偿）", "闭环（重力补偿 + PD）")
    reasons = {1: "遥控器已接管", 2: "心跳失效，请重新选择模式", 3: "另一条链路正在控制", 4: "三轴反馈不完整"}

    def __init__(self, ctrl):
        super().__init__()
        self.ctrl = ctrl
        self.connected = False
        self.pending = None
        self.state = QLabel("未连接")
        self.result = QLabel()
        self.result.setWordWrap(True)
        layout = QVBoxLayout(self)
        layout.addWidget(self.state)
        self.buttons = []
        for mode in StationMode:
            button = QPushButton(self.names[mode])
            button.clicked.connect(lambda checked=False, value=mode: self.send(value))
            layout.addWidget(button)
            self.buttons.append(button)
        layout.addWidget(self.result)
        hint = QLabel("闭环锁定切换时的关节角。控制链路心跳超时 300 ms 后进入保护，恢复通信后需重新选择模式。")
        hint.setWordWrap(True)
        layout.addWidget(hint)
        layout.addStretch()
        self.tick(None)

    def set_connected(self, connected):
        self.connected = connected
        self.pending = None
        self.result.clear()
        self.tick(None)

    def send(self, mode):
        if self.connected and self.buttons[mode].isEnabled():
            self.pending = self.ctrl.backend.set_station_mode(mode)
            self.result.setText("等待设备确认…")
            for button in self.buttons[1:]:
                button.setEnabled(False)

    def tick(self, sample):
        if self.pending is not None and self.pending.done():
            try:
                self.pending.result()
                self.result.setText("设备已确认")
            except Exception as exc:
                detail = getattr(getattr(exc, "reply", None), "detail", None)
                self.result.setText(self.reasons.get(detail, str(exc)))
            self.pending = None
        fresh = self.connected and sample is not None and len(sample.joints) == 3 and (
            time.monotonic_ns() - sample.host_time_ns < 300_000_000)
        ready = False
        text = "等待三轴数据" if self.connected else "未连接"
        if fresh and sample.arm_state in StationMode._value2member_map_:
            remote = bool(sample.status_flags & StatusFlag.RC_ONLINE)
            owner = bool(sample.status_flags & StatusFlag.STATION_OWNER)
            online = sum(bool(joint.joint_flags & JointFlag.ONLINE) for joint in sample.joints)
            source = "遥控器" if remote else "本机" if owner else "其他链路" if sample.arm_state else "待接管"
            text = f"{self.names[sample.arm_state]} · {source} · 反馈 {online}/3"
            ready = (not remote and online == 3 and (owner or not sample.arm_state)
                     and bool(sample.status_flags & StatusFlag.HOST_LINK_OK))
        self.state.setText(text)
        self.buttons[0].setEnabled(self.connected)
        for button in self.buttons[1:]:
            button.setEnabled(ready and self.pending is None)
