"""Thread- and process-safe GrovePi digital I/O wrapper shared across nodes."""

import fcntl
import importlib
import logging
import math
import os
import subprocess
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
_DEFAULT_RESET_TS_PATH = Path(tempfile.gettempdir()) / "mesh_activity_grovepi_reset.ts"
_WARNING_THROTTLE_SEC = 5.0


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
    """Synchronized digital pin helper with cross-process lock, retries, and hang recovery."""

    def __init__(
        self,
        grovepi_module: GrovePiModule | None = None,
        i2c_retries: int = 2,
        retry_delay_sec: float = 0.02,
        lock_file_path: Path | None = _DEFAULT_I2C_LOCK_PATH,
        i2c_settle_sec: float = 0.005,
        auto_reset_on_hang: bool | None = None,
        reset_cooldown_sec: float = 10.0,
        failures_before_reset: int = 5,
        reset_ts_path: Path | None = _DEFAULT_RESET_TS_PATH,
    ) -> None:
        if i2c_retries < 0:
            raise ValueError("i2c_retries must be non-negative")
        if retry_delay_sec < 0:
            raise ValueError("retry_delay_sec must be non-negative")
        if i2c_settle_sec < 0:
            raise ValueError("i2c_settle_sec must be non-negative")
        if reset_cooldown_sec < 0:
            raise ValueError("reset_cooldown_sec must be non-negative")
        if failures_before_reset < 1:
            raise ValueError("failures_before_reset must be at least 1")

        self._grovepi = grovepi_module if grovepi_module is not None else load_grovepi()
        self._i2c_retries = i2c_retries
        self._retry_delay_sec = retry_delay_sec
        self._lock_file_path = lock_file_path
        self._i2c_settle_sec = i2c_settle_sec
        self._auto_reset_on_hang = (
            (grovepi_module is None)
            if auto_reset_on_hang is None
            else auto_reset_on_hang
        )
        self._reset_cooldown_sec = reset_cooldown_sec
        self._failures_before_reset = failures_before_reset
        self._reset_ts_path = reset_ts_path

        self._pin_modes: dict[int, Literal["INPUT", "OUTPUT"]] = {}
        self._consecutive_failures = 0
        self._last_seen_reset_ts = self._read_reset_ts()
        self._last_warn_mono = -math.inf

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
                try:
                    yield
                finally:
                    if self._i2c_settle_sec > 0:
                        time.sleep(self._i2c_settle_sec)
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
                    try:
                        if self._i2c_settle_sec > 0:
                            time.sleep(self._i2c_settle_sec)
                    finally:
                        fcntl.flock(lock_file.fileno(), fcntl.LOCK_UN)

    def _read_reset_ts(self) -> float:
        if self._reset_ts_path is None:
            return 0.0
        try:
            raw = self._reset_ts_path.read_text(encoding="utf-8").strip()
            return float(raw) if raw else 0.0
        except (OSError, ValueError):
            return 0.0

    def _write_reset_ts(self, ts: float) -> None:
        if self._reset_ts_path is None:
            return
        try:
            self._reset_ts_path.write_text(f"{ts:.6f}\n", encoding="utf-8")
            os.chmod(self._reset_ts_path, 0o666)
        except OSError:
            pass

    def _log_throttled_warning(self, msg: str, *args: object) -> None:
        now_mono = time.monotonic()
        if now_mono - self._last_warn_mono >= _WARNING_THROTTLE_SEC:
            self._last_warn_mono = now_mono
            logger.warning(msg, *args)

    def reset_board(self) -> bool:
        """Pulses Raspberry Pi GPIO 8 (ATmega RST) via pinctrl with cross-process cooldown."""
        with self._i2c_bus_lock():
            now_wall = time.time()
            last_ts = self._read_reset_ts()
            if last_ts > 0.0 and (now_wall - last_ts) < self._reset_cooldown_sec:
                self._last_seen_reset_ts = max(self._last_seen_reset_ts, last_ts)
                return False

            logger.warning(
                "GrovePi I2C unresponsive; resetting ATmega chip via GPIO 8..."
            )
            try:
                subprocess.run(
                    ["pinctrl", "set", "8", "op", "dl"],
                    check=True,
                    capture_output=True,
                    timeout=2.0,
                )
                time.sleep(0.15)
                subprocess.run(
                    ["pinctrl", "set", "8", "ip", "pu"],
                    check=True,
                    capture_output=True,
                    timeout=2.0,
                )
            except (FileNotFoundError, subprocess.SubprocessError, OSError) as exc:
                logger.warning("GrovePi GPIO 8 reset via pinctrl failed: %s", exc)
                return False

            time.sleep(0.6)
            done_ts = time.time()
            self._write_reset_ts(done_ts)
            self._last_seen_reset_ts = done_ts
            return True

    def _reapply_pin_modes(self) -> None:
        for pin, mode in list(self._pin_modes.items()):
            try:
                with self._i2c_bus_lock():
                    self._grovepi.pinMode(pin, mode)
            except (OSError, TypeError, ValueError) as exc:
                logger.debug(
                    "Failed to reapply pinMode(D%d, %s) after reset: %s",
                    pin,
                    mode,
                    exc,
                )

    def _sync_pin_modes_after_external_reset(self) -> None:
        latest_ts = self._read_reset_ts()
        if latest_ts > self._last_seen_reset_ts:
            self._last_seen_reset_ts = latest_ts
            self._reapply_pin_modes()

    def _record_success(self) -> None:
        self._consecutive_failures = 0
        self._last_warn_mono = -math.inf

    def _record_failure(self) -> None:
        self._consecutive_failures += 1
        if (
            self._auto_reset_on_hang
            and self._consecutive_failures >= self._failures_before_reset
        ):
            self._consecutive_failures = 0
            if self.reset_board():
                self._reapply_pin_modes()

    def _sleep_retry(self, attempt: int) -> bool:
        if attempt >= self._i2c_retries:
            return False
        if self._retry_delay_sec > 0:
            time.sleep(self._retry_delay_sec)
        return True

    def _try_set_pin_mode_once(
        self, pin: int, mode: Literal["INPUT", "OUTPUT"]
    ) -> OSError | None:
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
                last_exc.__cause__ = exc
                if self._sleep_retry(attempt):
                    continue
                return last_exc

            if res != -1:
                self._record_success()
                return None
            last_exc = OSError(f"GrovePi pinMode(D{pin}, {mode}) returned -1")
            if self._sleep_retry(attempt):
                continue
        return last_exc

    def set_pin_mode(self, pin: int, mode: Literal["INPUT", "OUTPUT"]) -> None:
        """Configures a GrovePi digital pin direction with I2C retries and optional reset."""
        self.validate_pin(pin)
        self._pin_modes[pin] = mode
        ts_before = self._read_reset_ts()
        err = self._try_set_pin_mode_once(pin, mode)
        if err is None:
            return

        if self._auto_reset_on_hang:
            did_reset = self.reset_board()
            if did_reset or self._read_reset_ts() > ts_before:
                retry_err = self._try_set_pin_mode_once(pin, mode)
                if retry_err is None:
                    return
                err = retry_err

        raise err

    def digital_read(self, pin: int) -> int | None:
        """Reads a digital pin (0 or 1), returning None on I2C error or glitch."""
        self.validate_pin(pin)
        self._sync_pin_modes_after_external_reset()

        for attempt in range(self._i2c_retries + 1):
            try:
                with self._i2c_bus_lock():
                    value = int(self._grovepi.digitalRead(pin))
            except (OSError, TypeError, ValueError) as exc:
                if self._sleep_retry(attempt):
                    continue
                self._log_throttled_warning(
                    "GrovePi digitalRead(D%d) failed: %s", pin, exc
                )
                self._record_failure()
                return None

            if value in (0, 1):
                self._record_success()
                return value
            if value == -1:
                if self._sleep_retry(attempt):
                    continue
                self._log_throttled_warning(
                    "GrovePi digitalRead(D%d) returned -1 (I2C communication error); ignoring.",
                    pin,
                )
                self._record_failure()
                return None

            self._log_throttled_warning(
                "GrovePi digitalRead(D%d) returned out-of-range value %d; ignoring.",
                pin,
                value,
            )
            return None
        return None

    def digital_write(self, pin: int, high: bool) -> bool:
        """Writes HIGH/LOW to a digital pin, returning False if all retries fail."""
        self.validate_pin(pin)
        self._sync_pin_modes_after_external_reset()

        level = 1 if high else 0
        for attempt in range(self._i2c_retries + 1):
            try:
                with self._i2c_bus_lock():
                    res = int(self._grovepi.digitalWrite(pin, level))
            except (OSError, TypeError, ValueError) as exc:
                if self._sleep_retry(attempt):
                    continue
                self._log_throttled_warning(
                    "GrovePi digitalWrite(D%d, %d) failed: %s", pin, level, exc
                )
                self._record_failure()
                return False

            if res != -1:
                self._record_success()
                return True
            if self._sleep_retry(attempt):
                continue
            self._log_throttled_warning(
                "GrovePi digitalWrite(D%d, %d) returned -1 (I2C communication error).",
                pin,
                level,
            )
            self._record_failure()
            return False
        return False
