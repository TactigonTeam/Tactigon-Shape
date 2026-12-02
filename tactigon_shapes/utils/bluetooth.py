import asyncio
import logging
import os
import time

from bleak import BleakScanner
from bleak.exc import BleakError

logger = logging.getLogger("Bluetooth")

WAIT_ENV = "BLUETOOTH_WAIT_TIMEOUT"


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
