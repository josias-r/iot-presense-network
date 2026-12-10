"""Movement Tracker Node: single global compute node publishing tracks & serving the map."""

import logging
import threading
import time
from typing import Any

from mesh_activity.common.config import (
    FOREST_ROOT_TOPIC,
    MQTT_BROKER_HOST,
    MQTT_BROKER_PORT,
    MQTT_KEEPALIVE_SEC,
    Topics,
)
from mesh_activity.common.geo import offset_meters
from mesh_activity.common.models import (
    GeoPoint,
    MotionEvent,
    TrackedObject,
    WarningSignStatus,
)
from mesh_activity.common.mqtt_base import BaseMQTTNode
from mesh_activity.nodes.local_sensors_aggregation import LocalSensorsAggregation
from mesh_activity.nodes.movement_projector import MovementProjector
from mesh_activity.nodes.tracker_web import TrackerWebServer

logger = logging.getLogger(__name__)


class MovementTrackerNode(BaseMQTTNode):
    """Subscribes blindly to all sensors, publishes global tracks, and serves the live map."""

    def __init__(
        self,
        tracker_id: str = "main",
        http_port: int | None = 8080,
        http_host: str = "127.0.0.1",
        prediction_horizon_sec: float = 10.0,
        min_hits: int = 3,
    ) -> None:
        self.tracker_id = tracker_id
        self.http_host = http_host
        self.http_port = http_port
        self.prediction_horizon_sec = prediction_horizon_sec
        self.min_hits = min_hits

        super().__init__(
            client_id=f"movement_tracker_{tracker_id}",
            lwt_topic=Topics.tracker_status(tracker_id),
            lwt_payload={"state": "offline", "tracker_id": tracker_id},
        )

        self.sensors = LocalSensorsAggregation(
            node=self,
            on_motion=self._on_sensor_motion,
        )
        self.projector = MovementProjector(
            prediction_horizon_sec=prediction_horizon_sec,
            min_hits=min_hits,
            known_sensors_provider=self._get_online_sensor_locations,
        )

        self._signs_lock = threading.Lock()
        self._warning_signs: dict[str, WarningSignStatus] = {}
        self._warning_sign_prefix = f"{FOREST_ROOT_TOPIC}/warning_signs/"

        self.web_server: TrackerWebServer | None = (
            TrackerWebServer(
                host=self.http_host,
                port=self.http_port,
                state_provider=self.get_state_snapshot,
            )
            if self.http_port is not None
            else None
        )

    def _get_online_sensor_locations(self) -> list[tuple[str, GeoPoint]]:
        return [
            (sid, info.location)
            for sid, info in self.sensors.get_online_sensors().items()
        ]

    def start_http_server(self) -> int | None:
        """Starts the embedded global map HTTP server if configured."""
        if self.web_server is None:
            return None
        bound_port = self.web_server.start()
        self.http_port = bound_port
        logger.info(
            "MovementTracker [%s] global map listening at http://%s:%d/",
            self.tracker_id,
            self.http_host,
            bound_port,
        )
        return bound_port

    def stop_http_server(self) -> None:
        """Stops the embedded HTTP server if running."""
        if self.web_server is not None:
            self.web_server.stop()

    def connect(
        self,
        host: str = MQTT_BROKER_HOST,
        port: int = MQTT_BROKER_PORT,
        keepalive: int = MQTT_KEEPALIVE_SEC,
    ) -> None:
        """Starts the global map HTTP server and connects to the MQTT broker."""
        self.start_http_server()
        try:
            super().connect(host=host, port=port, keepalive=keepalive)
        except Exception:
            self.stop_http_server()
            raise

    def on_connected(self) -> None:
        """Subscribes globally to all sensors and warning sign status updates."""
        self.sensors.subscribe()
        self.subscribe(Topics.WARNING_SIGN_STATUS_PATTERN, qos=1)
        logger.info(
            "MovementTracker [%s] listening globally for sensors and warning signs.",
            self.tracker_id,
        )

    def on_message_received(self, topic: str, payload: dict[str, Any]) -> None:
        """Routes incoming sensor and warning sign messages."""
        if self.sensors.handle_received_message(topic, payload):
            return
        if topic.startswith(self._warning_sign_prefix) and topic.endswith("/status"):
            self._handle_warning_sign_status(topic, payload)

    def _handle_warning_sign_status(self, topic: str, payload: dict[str, Any]) -> None:
        remainder = topic[len(self._warning_sign_prefix) :]
        parts = remainder.split("/")
        if len(parts) != 2 or not parts[0]:
            return
        sign_id = str(payload.get("sign_id") or parts[0])

        if "location" in payload and "warning_radius_meters" in payload:
            try:
                status = WarningSignStatus.from_dict(payload)
            except (KeyError, TypeError, ValueError) as exc:
                logger.warning(
                    "[%s] Ignoring malformed warning sign status from [%s]: %s",
                    self.tracker_id,
                    sign_id,
                    exc,
                )
                return
            with self._signs_lock:
                prev = self._warning_signs.get(status.sign_id)
                prev_state = prev.state if prev is not None else None
                self._warning_signs[status.sign_id] = status
            if status.state == "offline" and prev_state != "offline":
                logger.warning(
                    "[%s] Warning sign [%s] is OFFLINE (LWT).",
                    self.tracker_id,
                    status.sign_id,
                )
            elif status.state == "online" and prev_state == "offline":
                logger.info(
                    "[%s] Warning sign [%s] is back online.",
                    self.tracker_id,
                    status.sign_id,
                )
            return

        state = payload.get("state")
        if state not in ("online", "offline"):
            return
        with self._signs_lock:
            existing = self._warning_signs.get(sign_id)
            if existing is None:
                return
            prev_state = existing.state
            existing.state = str(state)
            if state == "offline":
                existing.warning_active = False
                existing.triggering_track_id = None
                existing.eta_sec = None
                existing.distance_m = None
        if state == "offline" and prev_state != "offline":
            logger.warning(
                "[%s] Warning sign [%s] is OFFLINE (LWT).",
                self.tracker_id,
                sign_id,
            )
        elif state == "online" and prev_state == "offline":
            logger.info(
                "[%s] Warning sign [%s] is back online.",
                self.tracker_id,
                sign_id,
            )

    def _on_sensor_motion(self, event: MotionEvent, _distance_m: float | None) -> None:
        """Updates the global heatmap peak tracker and publishes confirmed moving tracks."""
        track = self.projector.add_event(event)
        if track is None:
            return
        self.publish_json(Topics.track(track.track_id), track.to_json(), qos=1)
        logger.info(
            "[%s] Published %s (hits=%d, speed=%.1fm/s, bearing=%.1fdeg).",
            self.tracker_id,
            track.track_id,
            track.hit_count,
            track.speed_mps,
            track.bearing_deg,
        )

    def _compute_map_center(
        self,
        sensor_points: list[GeoPoint],
        sign_statuses: list[WarningSignStatus],
    ) -> GeoPoint:
        all_pts = sensor_points + [s.location for s in sign_statuses]
        if not all_pts:
            return GeoPoint(latitude=0.0, longitude=0.0)
        lats = [p.latitude for p in all_pts]
        lons = [p.longitude for p in all_pts]
        return GeoPoint(
            latitude=(min(lats) + max(lats)) / 2.0,
            longitude=(min(lons) + max(lons)) / 2.0,
        )

    def _serialize_point(self, center: GeoPoint, point: GeoPoint) -> dict[str, float]:
        x_m, y_m = offset_meters(center, point)
        return {
            "latitude": point.latitude,
            "longitude": point.longitude,
            "x_m": x_m,
            "y_m": y_m,
        }

    def _serialize_track(
        self, center: GeoPoint, track: TrackedObject
    ) -> dict[str, Any]:
        return {
            "track_id": track.track_id,
            "current_location": self._serialize_point(center, track.current_location),
            "predicted_location": self._serialize_point(
                center, track.predicted_location
            ),
            "prediction_horizon_sec": track.prediction_horizon_sec,
            "speed_mps": track.speed_mps,
            "bearing_deg": track.bearing_deg,
            "hit_count": track.hit_count,
            "path": [self._serialize_point(center, pt) for pt in track.path],
            "timestamp": track.timestamp,
        }

    def get_state_snapshot(self) -> dict[str, Any]:
        """Builds a JSON-serializable global snapshot of all sensors, signs, and tracks."""
        now = time.time()
        sensors_snapshot = sorted(
            self.sensors.sensors.values(), key=lambda s: s.sensor_id
        )
        with self._signs_lock:
            signs_snapshot = sorted(
                self._warning_signs.values(), key=lambda s: s.sign_id
            )

        center = self._compute_map_center(
            [s.location for s in sensors_snapshot], signs_snapshot
        )

        xs_for_bounds: list[float] = []
        ys_for_bounds: list[float] = []

        sensors_payload: list[dict[str, Any]] = []
        for info in sensors_snapshot:
            sx_m, sy_m = offset_meters(center, info.location)
            xs_for_bounds.append(sx_m)
            ys_for_bounds.append(sy_m)
            sensors_payload.append(
                {
                    "sensor_id": info.sensor_id,
                    "location": {
                        "latitude": info.location.latitude,
                        "longitude": info.location.longitude,
                    },
                    "x_m": sx_m,
                    "y_m": sy_m,
                    "is_online": info.is_online,
                    "battery_pct": info.battery_pct,
                    "last_heartbeat_ts": info.last_heartbeat_ts,
                    "last_motion_ts": info.last_motion_ts,
                }
            )

        signs_payload: list[dict[str, Any]] = []
        for sign in signs_snapshot:
            sx_m, sy_m = offset_meters(center, sign.location)
            r = sign.warning_radius_meters
            xs_for_bounds.extend((sx_m - r, sx_m + r))
            ys_for_bounds.extend((sy_m - r, sy_m + r))
            signs_payload.append(
                {
                    "sign_id": sign.sign_id,
                    "state": sign.state,
                    "location": {
                        "latitude": sign.location.latitude,
                        "longitude": sign.location.longitude,
                    },
                    "x_m": sx_m,
                    "y_m": sy_m,
                    "warning_radius_meters": sign.warning_radius_meters,
                    "warning_active": sign.warning_active,
                    "triggering_track_id": sign.triggering_track_id,
                    "eta_sec": sign.eta_sec,
                    "distance_m": sign.distance_m,
                    "timestamp": sign.timestamp,
                }
            )

        active_tracks = [
            self._serialize_track(center, track)
            for track in self.projector.get_active_tracks()
        ]

        if xs_for_bounds and ys_for_bounds:
            min_x = min(xs_for_bounds)
            max_x = max(xs_for_bounds)
            min_y = min(ys_for_bounds)
            max_y = max(ys_for_bounds)
            if max_x - min_x < 100.0:
                mid_x = (min_x + max_x) / 2.0
                min_x, max_x = mid_x - 50.0, mid_x + 50.0
            if max_y - min_y < 100.0:
                mid_y = (min_y + max_y) / 2.0
                min_y, max_y = mid_y - 50.0, mid_y + 50.0
        else:
            min_x, max_x, min_y, max_y = -200.0, 200.0, -200.0, 200.0

        return {
            "timestamp": now,
            "tracker": {
                "tracker_id": self.tracker_id,
                "prediction_horizon_sec": self.prediction_horizon_sec,
                "min_hits": self.min_hits,
            },
            "map_center": {
                "latitude": center.latitude,
                "longitude": center.longitude,
            },
            "bounds": {
                "min_x_m": min_x,
                "max_x_m": max_x,
                "min_y_m": min_y,
                "max_y_m": max_y,
            },
            "warning_signs": signs_payload,
            "active_tracks": active_tracks,
            "sensors": sensors_payload,
        }

    def stop(self) -> None:
        """Stops the HTTP server and disconnects from the MQTT broker."""
        self.stop_http_server()
        self.disconnect()


def main() -> None:
    """CLI entry point to run the global Movement Tracker Node."""
    import argparse

    parser = argparse.ArgumentParser(description="Run the Global Movement Tracker Node")
    parser.add_argument(
        "--id", default="main", help="Unique tracker identifier (default: main)"
    )
    parser.add_argument(
        "--port",
        type=int,
        default=8080,
        help="HTTP port for the global live map UI (default: 8080)",
    )
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="HTTP bind host for the global live map UI",
    )
    parser.add_argument(
        "--no-web",
        action="store_true",
        help="Disable the embedded HTTP live map server",
    )
    parser.add_argument(
        "--horizon",
        type=float,
        default=10.0,
        help="Movement prediction horizon in seconds",
    )
    parser.add_argument(
        "--min-hits",
        type=int,
        default=3,
        help="Minimum correlated sensor hits required to publish a track",
    )

    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s"
    )
    tracker = MovementTrackerNode(
        tracker_id=args.id,
        http_port=None if args.no_web else args.port,
        http_host=args.host,
        prediction_horizon_sec=args.horizon,
        min_hits=args.min_hits,
    )
    tracker.connect()

    print(f"\n[Movement Tracker {args.id}] Active and listening to all sensors.")
    if tracker.http_port is not None:
        print(f"Global live map: http://{args.host}:{tracker.http_port}/")
    print("Press Ctrl+C to exit...\n")

    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print(f"\nShutting down tracker {args.id}...")
    finally:
        tracker.stop()


if __name__ == "__main__":
    main()
