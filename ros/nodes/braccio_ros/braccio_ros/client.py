import asyncio
from concurrent.futures import Future
from threading import Thread
from typing import Callable

from bleak import BleakClient

from braccio_ros.models import BraccioCommand, CommandStatus

Result = tuple[bool, CommandStatus, float]

class BraccioClient:
    """BLE connection to the Braccio. Runs its own asyncio loop in a background thread."""
    CMD = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
    STATUS = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
    CHUNK_SIZE = 20
    RECONNECT_DELAY = 2.0

    def __init__(self, address: str, logger, on_first_connect: Callable[[], None] | None = None):
        self._address = address
        self._logger = logger
        self._on_first_connect = on_first_connect
        self._first_connect_done = False
        self._loop = asyncio.new_event_loop()
        self._thread = Thread(target=self._loop.run_forever, daemon=True)
        self._client: BleakClient | None = None
        self._status: asyncio.Future | None = None
        self._lock: asyncio.Lock | None = None
        self._stopping = False

    @property
    def connected(self) -> bool:
        return bool(self._client and self._client.is_connected)

    def start(self):
        self._thread.start()
        asyncio.run_coroutine_threadsafe(self._connection_loop(), self._loop)

    def stop(self):
        self._stopping = True
        client = self._client
        if client:
            try:
                asyncio.run_coroutine_threadsafe(client.disconnect(), self._loop).result(5)
            except Exception as e:
                self._logger.error(f"Braccio {self._address} disconnect error: {e!r}")
        self._loop.call_soon_threadsafe(self._loop.stop)
        self._thread.join(5)

    def send(self, command: BraccioCommand, timeout: float) -> "Future[Result]":
        """Queue a command. The returned future resolves with (ok, status, elapsed seconds)."""
        return asyncio.run_coroutine_threadsafe(self._send(command, timeout), self._loop)

    def _on_status(self, _, data: bytearray):
        try:
            status = CommandStatus(data.decode())
        except ValueError:
            self._logger.warning(f"Unknown status received: {data!r}")
            return

        if status is not CommandStatus.EXECUTING and self._status and not self._status.done():
            self._status.set_result(status)

    async def _connection_loop(self):
        while not self._stopping:
            self._client = BleakClient(self._address)
            try:
                await self._client.connect()
                await self._client.start_notify(self.STATUS, self._on_status)
                self._logger.info(f"Braccio {self._address} connected")

                if not self._first_connect_done:
                    self._first_connect_done = True
                    if self._on_first_connect:
                        self._on_first_connect()
            except Exception as e:
                self._logger.error(f"Braccio {self._address} connection error: {e!r}")

            while self.connected and not self._stopping:
                await asyncio.sleep(0.5)

            if not self._stopping:
                self._logger.warning(f"Braccio {self._address} disconnected. Retrying...")
                await asyncio.sleep(self.RECONNECT_DELAY)

    async def _send(self, command: BraccioCommand, timeout: float) -> Result:
        if self._lock is None:
            self._lock = asyncio.Lock()

        async with self._lock:
            if not self._client or not self.connected:
                return (False, CommandStatus.DISCONNECTED, 0.0)

            start = self._loop.time()
            self._status = self._loop.create_future()
            payload = f"{command.toString()}|".encode()

            try:
                while payload:
                    await self._client.write_gatt_char(self.CMD, payload[:self.CHUNK_SIZE])
                    payload = payload[self.CHUNK_SIZE:]

                status = await asyncio.wait_for(self._status, timeout)
            except asyncio.TimeoutError:
                status = CommandStatus.TIMEOUT
            except Exception as e:
                self._logger.error(f"Braccio command error: {e!r}")
                status = CommandStatus.DISCONNECTED
            finally:
                self._status = None

            return (status is CommandStatus.OK, status, self._loop.time() - start)
