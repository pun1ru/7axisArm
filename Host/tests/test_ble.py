"""BLE 传输与三轴 UI 入口测试，不需要真实蓝牙硬件。"""
import os
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from armhost.comm.ble_transport import BleConfig, BleTransport, NUS_RX_UUID  # noqa: E402
from armhost.comm.transport import LinkState  # noqa: E402


def wait_until(pred, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.01)
    return False


class _Characteristic:
    max_write_without_response_size = 20


class _Services:
    def get_characteristic(self, uuid):
        return _Characteristic() if uuid == NUS_RX_UUID else None


class _Scanner:
    @staticmethod
    async def find_device_by_name(name, timeout):
        return {"name": name}


class _Client:
    instances = []

    def __init__(self, device, disconnected_callback=None):
        self.device = device
        self.disconnected_callback = disconnected_callback
        self.is_connected = False
        self.services = _Services()
        self.notify = None
        self.writes = []
        type(self).instances.append(self)

    async def __aenter__(self):
        self.is_connected = True
        return self

    async def __aexit__(self, *args):
        self.is_connected = False

    async def start_notify(self, _uuid, callback):
        self.notify = callback

    async def write_gatt_char(self, uuid, data, response=False):
        self.writes.append((uuid, bytes(data), response))


class TestBleTransport(unittest.TestCase):
    def setUp(self):
        _Client.instances.clear()
        self.transport = BleTransport(BleConfig(reconnect_backoff_s=(0.01,)),
                                      scanner_cls=_Scanner, client_cls=_Client)

    def tearDown(self):
        self.transport.close()

    def test_connect_receive_and_segmented_write(self):
        received = []
        states = []
        self.transport.add_rx_listener(lambda data, stamp: received.append((data, stamp)))
        self.transport.add_state_listener(lambda state, why: states.append(state))
        self.transport.open()
        self.assertTrue(self.transport.wait_connected(1.0))
        self.assertEqual(self.transport.state, LinkState.CONNECTED)

        client = _Client.instances[-1]
        client.notify(None, bytearray(b"reply"))
        self.assertTrue(wait_until(lambda: bool(received)))
        self.assertEqual(received[0][0], b"reply")

        frame = bytes(range(55))
        self.assertTrue(self.transport.write(frame))
        self.assertTrue(wait_until(lambda: len(client.writes) == 3))
        self.assertEqual(b"".join(chunk for _, chunk, _ in client.writes), frame)
        self.assertEqual([len(chunk) for _, chunk, _ in client.writes], [20, 20, 15])
        self.assertTrue(all(uuid == NUS_RX_UUID and not response
                            for uuid, _, response in client.writes))
        self.assertEqual(self.transport.stats.snapshot()["tx_frames"], 1)
        self.assertIn(LinkState.CONNECTED, states)

    def test_ble_backend_uses_relaxed_link_timing(self):
        from armhost.model.backend import BleBackend

        backend = BleBackend.open_station()
        self.assertEqual(backend.link.heartbeat_period_s, 0.1)
        self.assertEqual(backend.link.link_timeout_s, 1.5)
        self.assertEqual(backend.link.ack_timeout_s, 0.8)

    def test_write_rejected_before_connection(self):
        self.assertFalse(self.transport.write(b"old command"))
        self.assertEqual(self.transport.stats.snapshot()["tx_dropped"], 1)


if __name__ == "__main__":
    unittest.main()
