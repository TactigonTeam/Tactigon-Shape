import asyncio
import logging
import os
import threading
import time

from bleak import BleakScanner
from bleak.exc import BleakError

logger = logging.getLogger("Bluetooth")

WAIT_ENV = "BLUETOOTH_WAIT_TIMEOUT"

_connect_lock = threading.Lock()
_gate_installed = False


def install_connect_gate():
    """Allow only one pending BlueZ `Device1.Connect` at a time, across all BLE threads of the process.

    The adapter can handle a single pending LE connection: while a device that is weak or out of range is being
    connected, every other connect attempt (TSkin, Braccio, IronBoy...) stalls until it times out.
    Waiting here (instead of calling BlueZ) leaves scanning and already connected devices untouched, and the wait
    is still bounded by the caller's own connect timeout. Works with every library built on bleak.
    """
    global _gate_installed

    if _gate_installed:
        return

    try:
        from dbus_fast.aio import MessageBus
    except ImportError:  # not BlueZ (Windows/macOS)
        return

    original_call = MessageBus.call

    async def call(self, msg, *args, **kwargs):
        if msg.interface != "org.bluez.Device1" or msg.member != "Connect":
            return await original_call(self, msg, *args, **kwargs)

        # polling (not a blocking acquire) so that a cancelled/timed out waiter never ends up owning the lock
        deferred = False
        while not _connect_lock.acquire(blocking=False):
            if not deferred:
                logger.debug("Connect to %s deferred: another BLE connection is pending", msg.path)
                deferred = True
            await asyncio.sleep(0.1)

        try:
            return await original_call(self, msg, *args, **kwargs)
        finally:
            _connect_lock.release()

    MessageBus.call = call
    _gate_installed = True


async def _adapter_ready() -> bool:
    try:
        async with BleakScanner():
            await asyncio.sleep(0.5)
        return True
    except (BleakError, OSError) as e:
        logger.warning("Bluetooth adapter not ready: %s", e)
        return False


def wait_for_bluetooth(interval: float = 2.0) -> bool:
    """Block until BlueZ exposes a powered adapter (e.g. USB dongle at boot).

    Timeout in seconds comes from the BLUETOOTH_WAIT_TIMEOUT env var; 0 or unset disables the wait.
    """
    try:
        timeout = float(os.environ.get(WAIT_ENV, "0"))
    except ValueError:
        timeout = 0

    if timeout <= 0:
        return True

    deadline = time.monotonic() + timeout
    while True:
        if asyncio.run(_adapter_ready()):
            logger.info("Bluetooth adapter ready")
            return True

        if time.monotonic() >= deadline:
            logger.error("Bluetooth adapter not ready after %ss, continuing anyway", timeout)
            return False

        time.sleep(interval)
