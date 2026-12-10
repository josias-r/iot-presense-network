"""Thread- and process-safe GrovePi digital I/O wrapper shared across nodes."""

import fcntl
import importlib
import logging
import os
import tempfile
import threading
import time
from collections.abc import Generator
from contextlib import contextmanager
from pathlib import Path
from typing import Literal, Protocol, cast

logger = logging.getLogger(__name__)

VALID_DIGITAL_PINS: frozenset[int] = frozenset(range(2, 9))
_I2C_LOCK = threading.RLock()
_DEFAULT_I2C_LOCK_PATH = Path(tempfile.gettempdir()) / "mesh_activity_grovepi_i2c.lock"


class GrovePiModule(Protocol):
    """Minimal subset of the Raspberry Pi `grovepi` module used by mesh nodes."""

    def pinMode(self, pin: int, mode: str) -> int: ...

    def digitalRead(self, pin: int) -> int: ...

    def digitalWrite(self, pin: int, value: int) -> int: ...


def load_grovepi() -> GrovePiModule:
    """Dynamically imports `grovepi` on Raspberry Pi hardware."""
    try:
        module = importlib.import_module("grovepi")
    except ImportError as exc:
        raise RuntimeError(
            "Could not import 'grovepi'. Hardware nodes require a Raspberry Pi "
            "with the GrovePi Python package installed."
        ) from exc
    return cast(GrovePiModule, module)


class GrovePiDigitalIO:
    """Synchronized digital pin helper with cross-process lock, retries, and glitch filter."""

    def __init__(
        self,
        grovepi_module: GrovePiModule | None = None,
        i2c_retries: int = 2,
        retry_delay_sec: float = 0.02,
        lock_file_path: Path | None = _DEFAULT_I2C_LOCK_PATH,
    ) -> None:
        if i2c_retries < 0:
            raise ValueError("i2c_retries must be non-negative")
        if retry_delay_sec < 0:
            raise ValueError("retry_delay_sec must be non-negative")

        self._grovepi = grovepi_module if grovepi_module is not None else load_grovepi()
        self._i2c_retries = i2c_retries
        self._retry_delay_sec = retry_delay_sec
        self._lock_file_path = lock_file_path

    @staticmethod
    def validate_pin(pin: int) -> None:
        """Ensures the selected GrovePi digital port is in D2..D8."""
        if pin not in VALID_DIGITAL_PINS:
            raise ValueError(
                f"Invalid GrovePi digital pin D{pin}; expected one of D2..D8."
            )

    @contextmanager
    def _i2c_bus_lock(self) -> Generator[None, None, None]:
        """Serializes GrovePi I2C access across threads and OS processes."""
        with _I2C_LOCK:
            if self._lock_file_path is None:
                yield
                return
            with self._lock_file_path.open("a+", encoding="utf-8") as lock_file:
                try:
                    os.chmod(self._lock_file_path, 0o666)
                except OSError:
                    pass
                fcntl.flock(lock_file.fileno(), fcntl.LOCK_EX)
                try:
                    yield
                finally:
                    fcntl.flock(lock_file.fileno(), fcntl.LOCK_UN)

    def _sleep_retry(self, attempt: int) -> bool:
        if attempt >= self._i2c_retries:
            return False
        if self._retry_delay_sec > 0:
            time.sleep(self._retry_delay_sec)
        return True

    def set_pin_mode(self, pin: int, mode: Literal["INPUT", "OUTPUT"]) -> None:
        """Configures a GrovePi digital pin direction with I2C retries."""
        self.validate_pin(pin)
        last_exc: OSError | None = None
        for attempt in range(self._i2c_retries + 1):
            try:
                with self._i2c_bus_lock():
                    res = int(self._grovepi.pinMode(pin, mode))
            except (OSError, TypeError, ValueError) as exc:
                last_exc = (
                    exc
                    if isinstance(exc, OSError)
                    else OSError(f"GrovePi pinMode(D{pin}, {mode}) I2C error: {exc}")
                )
                if self._sleep_retry(attempt):
                    continue
                if isinstance(exc, OSError):
                    raise
                raise last_exc from exc

            if res != -1:
                return
            last_exc = OSError(f"GrovePi pinMode(D{pin}, {mode}) returned -1")
            if self._sleep_retry(attempt):
                continue
        assert last_exc is not None
        raise last_exc

    def digital_read(self, pin: int) -> int | None:
        """Reads a digital pin (0 or 1), returning None on I2C error or glitch."""
        self.validate_pin(pin)
        for attempt in range(self._i2c_retries + 1):
            try:
                with self._i2c_bus_lock():
                    value = int(self._grovepi.digitalRead(pin))
            except (OSError, TypeError, ValueError) as exc:
                if self._sleep_retry(attempt):
                    continue
                logger.warning("GrovePi digitalRead(D%d) failed: %s", pin, exc)
                return None

            if value in (0, 1):
                return value
            if value == -1:
                if self._sleep_retry(attempt):
                    continue
                logger.warning(
                    "GrovePi digitalRead(D%d) returned -1 (I2C communication error); ignoring.",
                    pin,
                )
                return None

            logger.warning(
                "GrovePi digitalRead(D%d) returned out-of-range value %d; ignoring.",
                pin,
                value,
            )
            return None
        return None

    def digital_write(self, pin: int, high: bool) -> bool:
        """Writes HIGH/LOW to a digital pin, returning False if all retries fail."""
        self.validate_pin(pin)
        level = 1 if high else 0
        for attempt in range(self._i2c_retries + 1):
            try:
                with self._i2c_bus_lock():
                    res = int(self._grovepi.digitalWrite(pin, level))
            except (OSError, TypeError, ValueError) as exc:
                if self._sleep_retry(attempt):
                    continue
                logger.warning(
                    "GrovePi digitalWrite(D%d, %d) failed: %s", pin, level, exc
                )
                return False

            if res != -1:
                return True
            if self._sleep_retry(attempt):
                continue
            logger.warning(
                "GrovePi digitalWrite(D%d, %d) returned -1 (I2C communication error).",
                pin,
                level,
            )
            return False
        return False
