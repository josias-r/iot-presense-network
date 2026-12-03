"""Thread-safe GrovePi digital I/O wrapper shared across hardware nodes."""

import importlib
import logging
import threading
import time
from typing import Literal, Protocol, cast

logger = logging.getLogger(__name__)

VALID_DIGITAL_PINS: frozenset[int] = frozenset(range(2, 9))
_I2C_LOCK = threading.RLock()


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
    """Synchronized digital pin helper with I2C retries and glitch filtering."""

    def __init__(
        self,
        grovepi_module: GrovePiModule | None = None,
        i2c_retries: int = 2,
        retry_delay_sec: float = 0.02,
    ) -> None:
        if i2c_retries < 0:
            raise ValueError("i2c_retries must be non-negative")
        if retry_delay_sec < 0:
            raise ValueError("retry_delay_sec must be non-negative")

        self._grovepi = grovepi_module if grovepi_module is not None else load_grovepi()
        self._i2c_retries = i2c_retries
        self._retry_delay_sec = retry_delay_sec

    @staticmethod
    def validate_pin(pin: int) -> None:
        """Ensures the selected GrovePi digital port is in D2..D8."""
        if pin not in VALID_DIGITAL_PINS:
            raise ValueError(
                f"Invalid GrovePi digital pin D{pin}; expected one of D2..D8."
            )

    def set_pin_mode(self, pin: int, mode: Literal["INPUT", "OUTPUT"]) -> None:
        """Configures a GrovePi digital pin direction with I2C retries."""
        self.validate_pin(pin)
        last_exc: OSError | None = None
        for attempt in range(self._i2c_retries + 1):
            try:
                with _I2C_LOCK:
                    self._grovepi.pinMode(pin, mode)
                return
            except OSError as exc:
                last_exc = exc
                if attempt < self._i2c_retries and self._retry_delay_sec > 0:
                    time.sleep(self._retry_delay_sec)
        assert last_exc is not None
        raise last_exc

    def digital_read(self, pin: int) -> int | None:
        """Reads a digital pin (0 or 1), returning None on I2C error or glitch."""
        self.validate_pin(pin)
        for attempt in range(self._i2c_retries + 1):
            try:
                with _I2C_LOCK:
                    value = int(self._grovepi.digitalRead(pin))
            except OSError as exc:
                if attempt < self._i2c_retries:
                    if self._retry_delay_sec > 0:
                        time.sleep(self._retry_delay_sec)
                    continue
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
        return None

    def digital_write(self, pin: int, high: bool) -> bool:
        """Writes HIGH/LOW to a digital pin, returning False if all retries fail."""
        self.validate_pin(pin)
        level = 1 if high else 0
        for attempt in range(self._i2c_retries + 1):
            try:
                with _I2C_LOCK:
                    self._grovepi.digitalWrite(pin, level)
                return True
            except OSError as exc:
                if attempt < self._i2c_retries:
                    if self._retry_delay_sec > 0:
                        time.sleep(self._retry_delay_sec)
                    continue
                logger.warning(
                    "GrovePi digitalWrite(D%d, %d) failed: %s", pin, level, exc
                )
                return False
        return False
