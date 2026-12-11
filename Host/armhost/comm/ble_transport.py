"""BLE 字节传输：Nordic UART Service，接口与 SerialTransport 一致。

Bleak 的 asyncio 循环运行在独立线程。通知回调把字节流交给 ArmLink；发送队列中的
完整协议帧按协商的 GATT 写入长度分片，断线时清空，绝不在重连后补发旧命令。
"""
from __future__ import annotations

import asyncio
import logging
import queue
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable

from .transport import BytesCallback, LinkState, StateCallback, TransportStats

log = logging.getLogger("armhost.comm.ble")

NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  # 上位机 -> 设备
NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # 设备 -> 上位机通知


@dataclass
class BleConfig:
    device_name: str = "station"
    scan_timeout_s: float = 5.0
    tx_queue_size: int = 256
    auto_reconnect: bool = True
    reconnect_backoff_s: tuple[float, ...] = (0.5, 1.0, 2.0, 5.0)


class BleTransport:
    def __init__(self, config: BleConfig | None = None, *,
                 scanner_cls=None, client_cls=None) -> None:
        self.config = config or BleConfig()
        self._scanner_cls = scanner_cls
        self._client_cls = client_cls
        self._txq: queue.Queue[bytes] = queue.Queue(self.config.tx_queue_size)
        self._stop = threading.Event()
        self._connected = threading.Event()
        self._thread: threading.Thread | None = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self._main_task: asyncio.Task | None = None
        self._state = LinkState.CLOSED
        self._on_bytes: list[BytesCallback] = []
        self._on_tx: list[Callable[[bytes], None]] = []
        self._on_state: list[StateCallback] = []
        self.stats = TransportStats()

    def add_rx_listener(self, cb: BytesCallback) -> None:
        self._on_bytes.append(cb)

    def add_tx_listener(self, cb: Callable[[bytes], None]) -> None:
        self._on_tx.append(cb)

    def add_state_listener(self, cb: StateCallback) -> None:
        self._on_state.append(cb)

    @property
    def state(self) -> LinkState:
        return self._state

    @property
    def is_connected(self) -> bool:
        return self._connected.is_set()

    def _set_state(self, state: LinkState, reason: str = "") -> None:
        if state == self._state:
            return
        self._state = state
        log.info("BLE transport %s %s", state.value, reason)
        for cb in list(self._on_state):
            try:
                cb(state, reason)
            except Exception:
                log.exception("BLE state listener failed")

    def open(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._load_bleak()
        self._stop.clear()
        self._set_state(LinkState.CONNECTING, self.config.device_name)
        self._thread = threading.Thread(target=self._thread_main, name="ble-transport", daemon=True)
        self._thread.start()

    def close(self, timeout: float = 3.0) -> None:
        self._stop.set()
        self._connected.clear()
        loop = self._loop
        task = self._main_task
        if loop and loop.is_running() and task is not None:
            loop.call_soon_threadsafe(task.cancel)
        if self._thread and self._thread.is_alive() and self._thread is not threading.current_thread():
            self._thread.join(timeout)
        self._drain_txq()
        self._set_state(LinkState.CLOSED)

    def reopen(self) -> None:
        self.close()
        self.open()

    def wait_connected(self, timeout: float) -> bool:
        return self._connected.wait(timeout)

    def write(self, frame: bytes) -> bool:
        if not self._connected.is_set():
            self.stats.add(tx_dropped=1)
            return False
        try:
            self._txq.put_nowait(bytes(frame))
            return True
        except queue.Full:
            self.stats.add(tx_dropped=1)
            return False

    def _load_bleak(self) -> None:
        if self._scanner_cls is not None and self._client_cls is not None:
            return
        try:
            from bleak import BleakClient, BleakScanner
        except ImportError as exc:
            raise RuntimeError("蓝牙连接需要 bleak，请执行 pip install -r requirements.txt") from exc
        self._scanner_cls = BleakScanner
        self._client_cls = BleakClient

    def _thread_main(self) -> None:
        async def runner() -> None:
            self._main_task = asyncio.current_task()
            try:
                await self._run()
            finally:
                self._main_task = None

        try:
            asyncio.run(runner())
        except asyncio.CancelledError:
            pass
        except Exception:
            log.exception("BLE transport thread failed")
            self._set_state(LinkState.CLOSED, "BLE thread failed")

    async def _run(self) -> None:
        self._loop = asyncio.get_running_loop()
        attempt = 0
        while not self._stop.is_set():
            if attempt and not self.config.auto_reconnect:
                break
            state = LinkState.CONNECTING if attempt == 0 else LinkState.RECONNECTING
            self._set_state(state, f"扫描 {self.config.device_name}")
            try:
                device = await self._scanner_cls.find_device_by_name(
                    self.config.device_name, timeout=self.config.scan_timeout_s)
            except Exception as exc:
                device = None
                log.warning("BLE scan failed: %s", exc)
            if device is None:
                attempt += 1
                await self._backoff(attempt, "未发现设备")
                continue

            disconnected = asyncio.Event()

            def on_disconnect(_client) -> None:
                self._connected.clear()
                self._loop.call_soon_threadsafe(disconnected.set)

            try:
                async with self._client_cls(device, disconnected_callback=on_disconnect) as client:
                    await client.start_notify(NUS_TX_UUID, self._on_notify)
                    self._connected.set()
                    self._set_state(LinkState.CONNECTED, self.config.device_name)
                    if attempt:
                        self.stats.add(reconnects=1)
                    attempt = 0
                    await self._connected_loop(client, disconnected)
            except Exception as exc:
                if not self._stop.is_set():
                    log.warning("BLE connection failed: %s", exc)
                    self.stats.add(rx_errors=1)
            finally:
                self._connected.clear()
                self._drain_txq()
            if not self._stop.is_set():
                attempt += 1
                self._set_state(LinkState.RECONNECTING, "连接断开")
                await self._backoff(attempt, "连接断开")
        self._connected.clear()
        self._loop = None

    async def _backoff(self, attempt: int, reason: str) -> None:
        self._set_state(LinkState.RECONNECTING, reason)
        delays = self.config.reconnect_backoff_s
        delay = delays[min(max(attempt - 1, 0), len(delays) - 1)]
        end = time.monotonic() + delay
        while not self._stop.is_set() and time.monotonic() < end:
            await asyncio.sleep(min(0.1, end - time.monotonic()))

    async def _connected_loop(self, client, disconnected: asyncio.Event) -> None:
        while not self._stop.is_set() and not disconnected.is_set() and client.is_connected:
            try:
                frame = self._txq.get_nowait()
            except queue.Empty:
                try:
                    await asyncio.wait_for(disconnected.wait(), timeout=0.02)
                except asyncio.TimeoutError:
                    pass
                continue
            try:
                limit = self._write_size(client)
                for offset in range(0, len(frame), limit):
                    await client.write_gatt_char(NUS_RX_UUID, frame[offset:offset + limit], response=False)
            except Exception as exc:
                self.stats.add(tx_errors=1)
                log.warning("BLE write failed: %s", exc)
                return
            self.stats.add(tx_bytes=len(frame), tx_frames=1)
            for cb in list(self._on_tx):
                try:
                    cb(frame)
                except Exception:
                    log.exception("BLE tx listener failed")

    @staticmethod
    def _write_size(client) -> int:
        try:
            char = client.services.get_characteristic(NUS_RX_UUID)
            size = int(getattr(char, "max_write_without_response_size", 20))
            return max(20, min(size, 244))
        except Exception:
            return 20

    def _on_notify(self, _sender: Any, data: bytearray) -> None:
        raw = bytes(data)
        if not raw:
            return
        now = time.monotonic_ns()
        self.stats.add(rx_bytes=len(raw))
        for cb in list(self._on_bytes):
            try:
                cb(raw, now)
            except Exception:
                log.exception("BLE rx listener failed")

    def _drain_txq(self) -> None:
        count = 0
        while True:
            try:
                self._txq.get_nowait()
                count += 1
            except queue.Empty:
                break
        if count:
            self.stats.add(tx_dropped=count)
