"""Thin thread- and process-safe wrapper around the GrovePi Python module."""

import fcntl
import importlib
import logging
import os
import tempfile
import threading
from collections.abc import Generator
from contextlib import contextmanager
from pathlib import Path
from typing import Literal, Protocol, cast

logger = logging.getLogger(__name__)

VALID_DIGITAL_PINS: frozenset[int] = frozenset(range(2, 9))
_LOCK = threading.RLock()
_DEFAULT_LOCK_PATH = Path(tempfile.gettempdir()) / "mesh_activity_grovepi.lock"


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
    """Synchronized digital pin helper delegating directly to `grovepi`."""

    def __init__(
        self,
        grovepi_module: GrovePiModule | None = None,
        lock_file_path: Path | None = _DEFAULT_LOCK_PATH,
    ) -> None:
        self._grovepi = grovepi_module if grovepi_module is not None else load_grovepi()
        self._lock_file_path = lock_file_path

    @staticmethod
    def validate_pin(pin: int) -> None:
        """Ensures the selected GrovePi digital port is in D2..D8."""
        if pin not in VALID_DIGITAL_PINS:
            raise ValueError(
                f"Invalid GrovePi digital pin D{pin}; expected one of D2..D8."
            )

    @contextmanager
    def _call_lock(self) -> Generator[None, None, None]:
        with _LOCK:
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

    def set_pin_mode(self, pin: int, mode: Literal["INPUT", "OUTPUT"]) -> None:
        """Configures a GrovePi digital pin direction."""
        self.validate_pin(pin)
        try:
            with self._call_lock():
                res = int(self._grovepi.pinMode(pin, mode))
        except (OSError, TypeError, ValueError) as exc:
            if isinstance(exc, OSError):
                raise
            raise OSError(f"GrovePi pinMode(D{pin}, {mode}) failed: {exc}") from exc
        if res == -1:
            raise OSError(f"GrovePi pinMode(D{pin}, {mode}) returned -1")

    def digital_read(self, pin: int) -> int | None:
        """Reads a digital pin (0 or 1), returning None on communication error or glitch."""
        self.validate_pin(pin)
        try:
            with self._call_lock():
                value = int(self._grovepi.digitalRead(pin))
        except (OSError, TypeError, ValueError) as exc:
            logger.warning("GrovePi digitalRead(D%d) failed: %s", pin, exc)
            return None

        if value in (0, 1):
            return value
        logger.warning(
            "GrovePi digitalRead(D%d) returned out-of-range value %d; ignoring.",
            pin,
            value,
        )
        return None

    def digital_write(self, pin: int, high: bool) -> bool:
        """Writes HIGH/LOW to a digital pin, returning False on communication error."""
        self.validate_pin(pin)
        level = 1 if high else 0
        try:
            with self._call_lock():
                res = int(self._grovepi.digitalWrite(pin, level))
        except (OSError, TypeError, ValueError) as exc:
            logger.warning("GrovePi digitalWrite(D%d, %d) failed: %s", pin, level, exc)
            return False

        if res == -1:
            logger.warning("GrovePi digitalWrite(D%d, %d) returned -1.", pin, level)
            return False
        return True
