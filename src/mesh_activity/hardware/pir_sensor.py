"""GrovePi PIR Motion Sensor Node backed by real digital GPIO hardware."""

import argparse
import logging
import math
import threading
import time

from mesh_activity.common.models import GeoPoint
from mesh_activity.hardware.grove import GrovePiDigitalIO
from mesh_activity.nodes.sensor import SensorNode

logger = logging.getLogger(__name__)


class GrovePIRSensorNode(SensorNode):
    """SensorNode implementation that polls a physical Grove - PIR Motion Sensor."""

    def __init__(
        self,
        sensor_id: str,
        location: GeoPoint,
        pin: int,
        heartbeat_interval_sec: float = 30.0,
        battery_pct: float = 100.0,
        poll_interval_sec: float = 0.1,
        cooldown_sec: float = 2.0,
        warmup_sec: float = 0.0,
        motion_confidence: float = 1.0,
        debounce_samples: int = 1,
        active_high: bool = True,
        io: GrovePiDigitalIO | None = None,
    ) -> None:
        GrovePiDigitalIO.validate_pin(pin)
        if poll_interval_sec <= 0:
            raise ValueError("poll_interval_sec must be positive")
        if cooldown_sec < 0:
            raise ValueError("cooldown_sec must be non-negative")
        if warmup_sec < 0:
            raise ValueError("warmup_sec must be non-negative")
        if not (0.0 < motion_confidence <= 1.0):
            raise ValueError("motion_confidence must be in (0, 1]")
        if debounce_samples < 1:
            raise ValueError("debounce_samples must be at least 1")

        super().__init__(
            sensor_id=sensor_id,
            location=location,
            heartbeat_interval_sec=heartbeat_interval_sec,
            battery_pct=battery_pct,
        )

        self.pin = pin
        self.poll_interval_sec = poll_interval_sec
        self.cooldown_sec = cooldown_sec
        self.warmup_sec = warmup_sec
        self.motion_confidence = motion_confidence
        self.debounce_samples = debounce_samples
        self.active_high = active_high
        self._io = io if io is not None else GrovePiDigitalIO()
        self._io.set_pin_mode(self.pin, "INPUT")

        self._poll_thread: threading.Thread | None = None

    def on_connected(self) -> None:
        """Starts heartbeats and begins polling the GrovePi PIR sensor pin."""
        super().on_connected()
        self._start_polling_loop()

    def _start_polling_loop(self) -> None:
        if self._poll_thread is not None and self._poll_thread.is_alive():
            return

        self._poll_thread = threading.Thread(
            target=self._poll_loop,
            name=f"pir-poll-{self.sensor_id}",
            daemon=True,
        )
        self._poll_thread.start()

    def _poll_loop(self) -> None:
        if self.warmup_sec > 0:
            logger.info(
                "[%s] Warming up PIR sensor on D%d for %.1fs...",
                self.sensor_id,
                self.pin,
                self.warmup_sec,
            )
            if self._stop_event.wait(self.warmup_sec):
                return

        consecutive_active = 0
        latched_high = False
        last_trigger_mono = -math.inf

        while not self._stop_event.is_set():
            val = self._io.digital_read(self.pin)
            if val is not None:
                is_active = (val == 1) if self.active_high else (val == 0)
                if is_active:
                    consecutive_active += 1
                    if not latched_high and consecutive_active >= self.debounce_samples:
                        latched_high = True
                        now_mono = time.monotonic()
                        if now_mono - last_trigger_mono >= self.cooldown_sec:
                            last_trigger_mono = now_mono
                            self.trigger_motion(confidence=self.motion_confidence)
                else:
                    consecutive_active = 0
                    latched_high = False

            if self._stop_event.wait(self.poll_interval_sec):
                break

    def stop(self) -> None:
        """Stops PIR polling, heartbeats, and disconnects cleanly from MQTT."""
        self._stop_event.set()
        if self._poll_thread is not None and self._poll_thread.is_alive():
            self._poll_thread.join(timeout=2.0)
        super().stop()


class GroveDigitalPIRSensorNode(GrovePIRSensorNode):
    """SensorNode tuned for the Grove - Digital PIR Sensor (fast digital ASIC pulses)."""

    def __init__(
        self,
        sensor_id: str,
        location: GeoPoint,
        pin: int,
        heartbeat_interval_sec: float = 30.0,
        battery_pct: float = 100.0,
        poll_interval_sec: float = 0.05,
        cooldown_sec: float = 2.0,
        warmup_sec: float = 0.0,
        motion_confidence: float = 1.0,
        debounce_samples: int = 2,
        active_high: bool = True,
        io: GrovePiDigitalIO | None = None,
    ) -> None:
        super().__init__(
            sensor_id=sensor_id,
            location=location,
            pin=pin,
            heartbeat_interval_sec=heartbeat_interval_sec,
            battery_pct=battery_pct,
            poll_interval_sec=poll_interval_sec,
            cooldown_sec=cooldown_sec,
            warmup_sec=warmup_sec,
            motion_confidence=motion_confidence,
            debounce_samples=debounce_samples,
            active_high=active_high,
            io=io,
        )


class GroveButtonSensorNode(GrovePIRSensorNode):
    """SensorNode tuned for a physical Grove - Button (triggers once per press)."""

    def __init__(
        self,
        sensor_id: str,
        location: GeoPoint,
        pin: int,
        heartbeat_interval_sec: float = 30.0,
        battery_pct: float = 100.0,
        poll_interval_sec: float = 0.05,
        cooldown_sec: float = 0.25,
        warmup_sec: float = 0.0,
        motion_confidence: float = 1.0,
        debounce_samples: int = 1,
        active_high: bool = True,
        io: GrovePiDigitalIO | None = None,
    ) -> None:
        super().__init__(
            sensor_id=sensor_id,
            location=location,
            pin=pin,
            heartbeat_interval_sec=heartbeat_interval_sec,
            battery_pct=battery_pct,
            poll_interval_sec=poll_interval_sec,
            cooldown_sec=cooldown_sec,
            warmup_sec=warmup_sec,
            motion_confidence=motion_confidence,
            debounce_samples=debounce_samples,
            active_high=active_high,
            io=io,
        )


_MODEL_CONFIGS: dict[str, tuple[type[GrovePIRSensorNode], float, float, int]] = {
    "pir": (GrovePIRSensorNode, 0.1, 2.0, 1),
    "digital-pir": (GroveDigitalPIRSensorNode, 0.05, 2.0, 2),
    "button": (GroveButtonSensorNode, 0.05, 0.25, 1),
}


def main() -> None:
    """CLI entry point to run a GrovePi digital trigger sensor node."""
    parser = argparse.ArgumentParser(
        description="Run a GrovePi PIR / Button Sensor Node"
    )
    parser.add_argument(
        "--id", required=True, help="Unique sensor identifier (e.g. pir_d2)"
    )
    parser.add_argument(
        "--lat", type=float, required=True, help="Latitude coordinate (e.g. 47.3760)"
    )
    parser.add_argument(
        "--lon", type=float, required=True, help="Longitude coordinate (e.g. 8.5410)"
    )
    parser.add_argument(
        "--pin",
        type=int,
        required=True,
        help="GrovePi digital port number (2..8 for D2..D8)",
    )
    parser.add_argument(
        "--model",
        choices=("pir", "digital-pir", "button"),
        default="pir",
        help=(
            "Sensor hardware variant: 'pir' (Grove PIR Motion Sensor), "
            "'digital-pir' (Grove Digital PIR Sensor), or 'button' (Grove Button)"
        ),
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=30.0,
        help="Heartbeat interval in seconds (default: 30.0)",
    )
    parser.add_argument(
        "--poll-interval",
        type=float,
        default=None,
        help="GPIO polling interval in seconds (default: 0.1 for pir, 0.05 for digital-pir/button)",
    )
    parser.add_argument(
        "--cooldown",
        type=float,
        default=None,
        help="Minimum seconds between rising-edge triggers (default: 2.0 for pir/digital-pir, 0.25 for button)",
    )
    parser.add_argument(
        "--warmup",
        type=float,
        default=0.0,
        help="Optional stabilization warmup delay in seconds (default: 0.0)",
    )
    parser.add_argument(
        "--debounce",
        type=int,
        default=None,
        help="Consecutive active reads required before triggering (default: 1 for pir/button, 2 for digital-pir)",
    )

    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s"
    )
    sensor_cls, default_poll, default_cooldown, default_debounce = _MODEL_CONFIGS[
        args.model
    ]
    node = sensor_cls(
        sensor_id=args.id,
        location=GeoPoint(latitude=args.lat, longitude=args.lon),
        pin=args.pin,
        heartbeat_interval_sec=args.interval,
        poll_interval_sec=(
            args.poll_interval if args.poll_interval is not None else default_poll
        ),
        cooldown_sec=(args.cooldown if args.cooldown is not None else default_cooldown),
        warmup_sec=args.warmup,
        debounce_samples=(
            args.debounce if args.debounce is not None else default_debounce
        ),
    )
    node.connect()

    print(
        f"\n[Grove {args.model} Sensor {args.id}] Polling D{args.pin} at "
        f"({args.lat}, {args.lon}). Press Ctrl+C to exit...\n"
    )

    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print(f"\nShutting down Grove {args.model} sensor {args.id}...")
    finally:
        node.stop()


if __name__ == "__main__":
    main()
