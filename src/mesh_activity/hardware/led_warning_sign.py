"""GrovePi LED Warning Sign Node backed by real digital GPIO hardware."""

import argparse
import logging
import threading
import time

from mesh_activity.common.models import GeoPoint
from mesh_activity.hardware.grove import GrovePiDigitalIO
from mesh_activity.nodes.warning_sign import WarningSignNode

logger = logging.getLogger(__name__)


class GroveLEDWarningSignNode(WarningSignNode):
    """WarningSignNode that drives a physical GrovePi LED when alerting."""

    def __init__(
        self,
        sign_id: str,
        location: GeoPoint,
        pin: int,
        warning_radius_meters: float = 80.0,
        prediction_horizon_sec: float = 10.0,
        warning_hold_sec: float = 10.0,
        blink_interval_sec: float | None = None,
        io: GrovePiDigitalIO | None = None,
    ) -> None:
        GrovePiDigitalIO.validate_pin(pin)
        if blink_interval_sec is not None and blink_interval_sec <= 0:
            raise ValueError("blink_interval_sec must be positive")

        super().__init__(
            sign_id=sign_id,
            location=location,
            warning_radius_meters=warning_radius_meters,
            prediction_horizon_sec=prediction_horizon_sec,
            warning_hold_sec=warning_hold_sec,
        )

        self.pin = pin
        self.blink_interval_sec = blink_interval_sec
        self._io = io if io is not None else GrovePiDigitalIO()
        self._io.set_pin_mode(self.pin, "OUTPUT")
        self._io.digital_write(self.pin, False)

        self.led_on = False
        self._led_lock = threading.Lock()
        self._blink_stop = threading.Event()
        self._blink_thread: threading.Thread | None = None

    def on_warning_state_changed(self, active: bool) -> None:
        """Turns on, blinks, or turns off the physical LED when warning state changes."""
        self._set_led_active(active)

    def _blink_loop(self, interval_sec: float) -> None:
        next_state = True
        while not self._blink_stop.is_set():
            with self._led_lock:
                if self._blink_stop.is_set():
                    break
                self._io.digital_write(self.pin, next_state)
                self.led_on = next_state
            next_state = not next_state
            if self._blink_stop.wait(interval_sec):
                break

    def _set_led_active(self, active: bool) -> None:
        while True:
            with self._led_lock:
                thread = self._blink_thread
                if thread is None:
                    if not active:
                        self._io.digital_write(self.pin, False)
                        self.led_on = False
                        return
                    if self.blink_interval_sec is None:
                        self._io.digital_write(self.pin, True)
                        self.led_on = True
                        return
                    self._blink_stop.clear()
                    new_thread = threading.Thread(
                        target=self._blink_loop,
                        args=(self.blink_interval_sec,),
                        name=f"led-blink-{self.sign_id}",
                        daemon=True,
                    )
                    self._blink_thread = new_thread
                    new_thread.start()
                    return

                self._blink_thread = None
                self._blink_stop.set()

            if thread.is_alive() and thread is not threading.current_thread():
                thread.join(timeout=2.0)

    def stop(self) -> None:
        """Stops timers, turns off the LED, and disconnects cleanly from MQTT."""
        try:
            super().stop()
        finally:
            self._set_led_active(False)


def main() -> None:
    """CLI entry point to run a GrovePi LED warning sign node."""
    parser = argparse.ArgumentParser(description="Run a GrovePi LED Warning Sign Node")
    parser.add_argument(
        "--id", required=True, help="Unique sign identifier (e.g. sign_led_west)"
    )
    parser.add_argument(
        "--lat", type=float, required=True, help="Latitude coordinate (e.g. 47.3780)"
    )
    parser.add_argument(
        "--lon", type=float, required=True, help="Longitude coordinate (e.g. 8.5430)"
    )
    parser.add_argument(
        "--pin",
        type=int,
        required=True,
        help="GrovePi digital port number (2..8 for D2..D8)",
    )
    parser.add_argument(
        "--radius",
        type=float,
        default=80.0,
        help="Warning activation radius in meters (default: 80.0)",
    )
    parser.add_argument(
        "--horizon",
        type=float,
        default=10.0,
        help="Approach evaluation horizon in seconds (default: 10.0)",
    )
    parser.add_argument(
        "--hold",
        type=float,
        default=10.0,
        help="Minimum alert hold duration in seconds (default: 10.0)",
    )
    parser.add_argument(
        "--blink",
        type=float,
        default=None,
        help="Optional LED blink toggle interval in seconds (default: steady ON)",
    )

    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s"
    )
    sign = GroveLEDWarningSignNode(
        sign_id=args.id,
        location=GeoPoint(latitude=args.lat, longitude=args.lon),
        pin=args.pin,
        warning_radius_meters=args.radius,
        prediction_horizon_sec=args.horizon,
        warning_hold_sec=args.hold,
        blink_interval_sec=args.blink,
    )
    sign.connect()

    print(
        f"\n[Grove LED Sign {args.id}] Driving D{args.pin} at ({args.lat}, {args.lon}) "
        f"with radius {args.radius}m. Press Ctrl+C to exit...\n"
    )

    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print(f"\nShutting down Grove LED sign {args.id}...")
    finally:
        sign.stop()


if __name__ == "__main__":
    main()
