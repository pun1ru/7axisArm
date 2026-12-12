import time
import unittest
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

from PySide6.QtWidgets import QApplication

from armhost.protocol import (ArmState, DecodeError, JointFlag, JointRecord, JointState,
                              SetStationMode, StationMode, StatusFlag, decode_payload)
from armhost.ui.station_panel import StationPanel


class StationModeTests(unittest.TestCase):
    def test_protocol(self):
        for mode in StationMode:
            self.assertEqual(SetStationMode(mode).encode(), bytes([mode]))
            self.assertIs(decode_payload(0x25, bytes([mode])).mode, mode)
        for invalid in (b'', bytes([3]), bytes([1, 0])):
            with self.assertRaises(DecodeError):
                decode_payload(0x25, invalid)

    def test_three_axis_state(self):
        for count, expected in [(3, StationMode.PD), (6, ArmState.FEEDBACK), (7, ArmState.FEEDBACK)]:
            report = JointState(arm_state=2, joints=[JointRecord() for _ in range(count)])
            self.assertIs(JointState.decode(report.encode()).arm_state, expected)

    def test_panel_interlocks(self):
        self.app = QApplication.instance() or QApplication([])
        backend = Mock()
        backend.set_station_mode.return_value = Future()
        panel = StationPanel(SimpleNamespace(backend=backend))
        self.addCleanup(panel.close)
        panel.set_connected(True)
        sample = SimpleNamespace(host_time_ns=time.monotonic_ns(), arm_state=0,
                                 status_flags=StatusFlag.HOST_LINK_OK,
                                 joints=[JointRecord(joint_flags=JointFlag.ONLINE) for _ in range(3)])
        panel.tick(sample)
        self.assertTrue(panel.buttons[2].isEnabled())
        sample.status_flags |= StatusFlag.RC_ONLINE
        panel.tick(sample)
        self.assertFalse(panel.buttons[1].isEnabled())
        sample.status_flags = StatusFlag.HOST_LINK_OK
        sample.joints[0].joint_flags = JointFlag.NONE
        panel.tick(sample)
        self.assertFalse(panel.buttons[2].isEnabled())
        sample.joints[0].joint_flags = JointFlag.ONLINE
        sample.arm_state = 1
        panel.tick(sample)
        self.assertFalse(panel.buttons[2].isEnabled())
        sample.status_flags |= StatusFlag.STATION_OWNER
        panel.tick(sample)
        panel.buttons[2].click()
        backend.set_station_mode.assert_called_once_with(StationMode.PD)
        self.assertFalse(panel.buttons[1].isEnabled())
        panel.buttons[0].click()
        backend.set_station_mode.assert_called_with(StationMode.PROTECTED)
        backend.set_station_mode.return_value.set_result(None)
        sample.host_time_ns -= 400_000_000
        panel.tick(sample)
        self.assertFalse(panel.buttons[1].isEnabled())
