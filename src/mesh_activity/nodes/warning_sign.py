"""Warning Sign Node: lightweight radius actuator reacting to published tracks."""

import logging
import math
import threading
import time
from typing import Any

from mesh_activity.common.config import FOREST_ROOT_TOPIC, Topics
from mesh_activity.common.geo import haversine_distance, offset_meters
from mesh_activity.common.models import GeoPoint, TrackedObject, WarningSignStatus
from mesh_activity.common.mqtt_base import BaseMQTTNode

logger = logging.getLogger(__name__)


class WarningSignNode(BaseMQTTNode):
    """Headless warning sign that alerts when a moving object enters or approaches its radius."""

    def __init__(
        self,
        sign_id: str,
        location: GeoPoint,
        warning_radius_meters: float = 80.0,
        prediction_horizon_sec: float = 10.0,
        warning_hold_sec: float = 10.0,
    ) -> None:
        if warning_radius_meters <= 0:
            raise ValueError("warning_radius_meters must be positive")
        if prediction_horizon_sec <= 0:
            raise ValueError("prediction_horizon_sec must be positive")
        if warning_hold_sec <= 0:
            raise ValueError("warning_hold_sec must be positive")

        self.sign_id = sign_id
        self.location = location
        self.warning_radius_meters = warning_radius_meters
        self.prediction_horizon_sec = prediction_horizon_sec
        self.warning_hold_sec = warning_hold_sec

        self._tracks_prefix = f"{FOREST_ROOT_TOPIC}/tracks/"
        self._lock = threading.Lock()
        self.is_warning_active = False
        self._triggering_track_id: str | None = None
        self._eta_sec: float | None = None
        self._distance_m: float | None = None
        self._clear_timer: threading.Timer | None = None
        self._timer_generation = 0

        super().__init__(
            client_id=f"warning_sign_{sign_id}",
            lwt_topic=Topics.warning_sign_status(sign_id),
            lwt_payload={
                "sign_id": sign_id,
                "state": "offline",
                "location": {
                    "latitude": location.latitude,
                    "longitude": location.longitude,
                },
                "warning_radius_meters": warning_radius_meters,
                "warning_active": False,
                "triggering_track_id": None,
                "eta_sec": None,
                "distance_m": None,
            },
        )

    def _announce_online(self) -> None:
        """Defers online announcement to on_connected()'s full status publish."""

    def _publish_status(self, state: str = "online") -> None:
        with self._lock:
            status = WarningSignStatus(
                sign_id=self.sign_id,
                state=state,
                location=self.location,
                warning_radius_meters=self.warning_radius_meters,
                warning_active=self.is_warning_active,
                triggering_track_id=self._triggering_track_id,
                eta_sec=self._eta_sec,
                distance_m=self._distance_m,
            )
        self.publish_json(
            Topics.warning_sign_status(self.sign_id),
            status.to_json(),
            qos=1,
            retain=True,
        )

    def on_connected(self) -> None:
        """Subscribes to published moving-object tracks and publishes sign metadata."""
        self.subscribe(Topics.TRACKS_PATTERN, qos=1)
        self._publish_status(state="online")
        logger.info(
            "WarningSign [%s] active at (%.6f, %.6f) with warning radius %.1fm.",
            self.sign_id,
            self.location.latitude,
            self.location.longitude,
            self.warning_radius_meters,
        )

    def on_message_received(self, topic: str, payload: dict[str, Any]) -> None:
        """Evaluates incoming TrackedObject messages against this sign's radius."""
        if not topic.startswith(self._tracks_prefix):
            return
        try:
            track = TrackedObject.from_dict(payload)
        except (KeyError, TypeError, ValueError) as exc:
            logger.warning(
                "[%s] Ignoring malformed track payload on %s: %s",
                self.sign_id,
                topic,
                exc,
            )
            return
        self._handle_track(track)

    def evaluate_track(self, track: TrackedObject) -> tuple[bool, float, float]:
        """Checks if a tracked object is currently inside or approaching this sign's radius."""
        curr_dist = haversine_distance(self.location, track.current_location)
        if curr_dist <= self.warning_radius_meters:
            return (True, 0.0, curr_dist)

        px, py = offset_meters(self.location, track.current_location)
        bearing_rad = math.radians(track.bearing_deg)
        vx = track.speed_mps * math.sin(bearing_rad)
        vy = track.speed_mps * math.cos(bearing_rad)
        v_sq = vx * vx + vy * vy
        if v_sq <= 0.0:
            return (False, 0.0, curr_dist)

        t_cpa = -(px * vx + py * vy) / v_sq
        if t_cpa <= 0.0:
            return (False, 0.0, curr_dist)

        horizon = (
            min(self.prediction_horizon_sec, track.prediction_horizon_sec)
            if track.prediction_horizon_sec > 0
            else self.prediction_horizon_sec
        )
        eta = min(t_cpa, horizon)
        closest_dist = math.hypot(px + vx * eta, py + vy * eta)
        return (closest_dist <= self.warning_radius_meters, eta, closest_dist)

    def on_warning_state_changed(self, active: bool) -> None:
        """Hook invoked when the warning state transitions between active and idle."""

    def _cancel_timer_locked(self) -> int:
        self._timer_generation += 1
        if self._clear_timer is not None:
            self._clear_timer.cancel()
            self._clear_timer = None
        return self._timer_generation

    def _handle_track(self, track: TrackedObject) -> None:
        should_alert, eta_sec, closest_dist = self.evaluate_track(track)
        if not should_alert:
            logger.debug(
                "[%s] Track [%s] outside/missing radius (closest=%.1fm > %.1fm).",
                self.sign_id,
                track.track_id,
                closest_dist,
                self.warning_radius_meters,
            )
            return

        hold_sec = max(eta_sec + 2.0, self.warning_hold_sec)
        with self._lock:
            was_active = self.is_warning_active
            self.is_warning_active = True
            self._triggering_track_id = track.track_id
            self._eta_sec = eta_sec
            self._distance_m = closest_dist
            generation = self._cancel_timer_locked()
            timer = threading.Timer(
                hold_sec, self._on_warning_timeout, args=(generation,)
            )
            timer.daemon = True
            self._clear_timer = timer
            timer.start()

        if not was_active:
            self.on_warning_state_changed(True)

        logger.warning(
            "[%s] ALERT LIT UP for %s (closest=%.1fm, eta=%.1fs, hold=%.1fs).",
            self.sign_id,
            track.track_id,
            closest_dist,
            eta_sec,
            hold_sec,
        )
        self._publish_status(state="online")

    def _on_warning_timeout(self, generation: int) -> None:
        with self._lock:
            if generation != self._timer_generation:
                return
            was_active = self.is_warning_active
            self.is_warning_active = False
            self._triggering_track_id = None
            self._eta_sec = None
            self._distance_m = None
            self._clear_timer = None

        if was_active:
            self.on_warning_state_changed(False)

        logger.info("[%s] Warning cleared. Returning to IDLE.", self.sign_id)
        self._publish_status(state="online")

    def stop(self) -> None:
        """Cancels timers and disconnects from the MQTT broker."""
        with self._lock:
            self._cancel_timer_locked()
            was_active = self.is_warning_active
            self.is_warning_active = False
            self._triggering_track_id = None
            self._eta_sec = None
            self._distance_m = None
        if was_active:
            self.on_warning_state_changed(False)
        self.disconnect()


def main() -> None:
    """CLI entry point to run a headless autonomous warning sign node."""
    import argparse

    parser = argparse.ArgumentParser(description="Run an Autonomous Warning Sign Node")
    parser.add_argument(
        "--id", required=True, help="Unique sign identifier (e.g. sign_km12)"
    )
    parser.add_argument(
        "--lat", type=float, required=True, help="Latitude coordinate (e.g. 47.3780)"
    )
    parser.add_argument(
        "--lon", type=float, required=True, help="Longitude coordinate (e.g. 8.5430)"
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

    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s"
    )
    sign = WarningSignNode(
        sign_id=args.id,
        location=GeoPoint(latitude=args.lat, longitude=args.lon),
        warning_radius_meters=args.radius,
        prediction_horizon_sec=args.horizon,
    )
    sign.connect()

    print(
        f"\n[Warning Sign {args.id}] Active at ({args.lat}, {args.lon}) "
        f"with radius {args.radius}m."
    )
    print("Listening for published tracks (Press Ctrl+C to exit)...\n")

    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print(f"\nShutting down sign {args.id}...")
    finally:
        sign.stop()


if __name__ == "__main__":
    main()
