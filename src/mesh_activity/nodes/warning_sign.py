"""Warning Sign Node: autonomous edge actuator reacting to projected local motion."""

import logging
import threading
import time
from typing import Any

from mesh_activity.common.config import (
    MQTT_BROKER_HOST,
    MQTT_BROKER_PORT,
    MQTT_KEEPALIVE_SEC,
    Topics,
)
from mesh_activity.common.geo import offset_meters, project_point
from mesh_activity.common.models import GeoPoint, MotionEvent
from mesh_activity.common.mqtt_base import BaseMQTTNode
from mesh_activity.nodes.local_sensors_aggregation import LocalSensorsAggregation
from mesh_activity.nodes.movement_projector import (
    MovementProjection,
    MovementProjector,
)
from mesh_activity.nodes.warning_sign_web import WarningSignWebServer

logger = logging.getLogger(__name__)


class WarningSignNode(BaseMQTTNode):
    """An autonomous road sign that projects multi-sensor motion and serves a live map."""

    def __init__(
        self,
        sign_id: str,
        location: GeoPoint,
        http_port: int,
        warning_radius_meters: float = 250.0,
        target_location: GeoPoint | None = None,
        target_radius_meters: float = 30.0,
        prediction_horizon_sec: float = 10.0,
        min_hits: int = 2,
        http_host: str = "127.0.0.1",
    ) -> None:
        self.sign_id = sign_id
        self.location = location
        self.http_host = http_host
        self.http_port = http_port
        self.warning_radius_meters = warning_radius_meters
        self.target_location = target_location or location
        self.target_radius_meters = target_radius_meters
        self.prediction_horizon_sec = prediction_horizon_sec
        self.min_hits = min_hits

        super().__init__(
            client_id=f"warning_sign_{sign_id}",
            lwt_topic=Topics.warning_sign_status(sign_id),
            lwt_payload={"state": "offline", "sign_id": sign_id},
        )

        self.projector = MovementProjector(
            target_location=self.target_location,
            target_radius_m=target_radius_meters,
            prediction_horizon_sec=prediction_horizon_sec,
            min_hits=min_hits,
            known_sensors_provider=self._get_online_sensor_locations,
        )

        self.local_sensors = LocalSensorsAggregation(
            node=self,
            location=self.location,
            radius_of_interest_m=self.warning_radius_meters,
            on_motion=self._on_local_motion,
        )

        self._state_lock = threading.Lock()
        self._active_warning_projection: MovementProjection | None = None
        self._warning_triggered_at: float | None = None
        self._warning_expires_at: float = 0.0

        self.web_server = WarningSignWebServer(
            host=self.http_host,
            port=self.http_port,
            state_provider=self.get_state_snapshot,
        )

    def _get_online_sensor_locations(self) -> list[tuple[str, GeoPoint]]:
        return [
            (sid, info.location)
            for sid, info in self.local_sensors.get_online_sensors().items()
        ]

    def start_http_server(self) -> int:
        """Starts the embedded HTTP map server and returns the bound port."""
        bound_port = self.web_server.start()
        self.http_port = bound_port
        logger.info(
            "WarningSign [%s] web map listening at http://%s:%d/",
            self.sign_id,
            self.http_host,
            bound_port,
        )
        return bound_port

    def stop_http_server(self) -> None:
        """Stops the embedded HTTP map server."""
        self.web_server.stop()

    def connect(
        self,
        host: str = MQTT_BROKER_HOST,
        port: int = MQTT_BROKER_PORT,
        keepalive: int = MQTT_KEEPALIVE_SEC,
    ) -> None:
        """Starts the live map HTTP server and connects to the MQTT broker."""
        self.start_http_server()
        try:
            super().connect(host=host, port=port, keepalive=keepalive)
        except Exception:
            self.stop_http_server()
            raise

    def on_connected(self) -> None:
        """Subscribes to local sensor channels upon MQTT connection."""
        self.local_sensors.subscribe()
        logger.info(
            "WarningSign [%s] active at (%.6f, %.6f) with warning radius %.1fm.",
            self.sign_id,
            self.location.latitude,
            self.location.longitude,
            self.warning_radius_meters,
        )

    def on_message_received(self, topic: str, payload: dict[str, Any]) -> None:
        """Delegates incoming sensor MQTT messages to the local aggregator."""
        self.local_sensors.handle_received_message(topic, payload)

    def _on_local_motion(self, event: MotionEvent, distance_m: float) -> None:
        """Projects movement across correlated sensors and alerts if heading close to target."""
        projection = self.projector.add_event(event)
        if projection is None:
            logger.debug(
                "[%s] Ignored isolated/uncorrelated motion from [%s] (%.1fm away).",
                self.sign_id,
                event.sensor_id,
                distance_m,
            )
            return

        if projection.will_reach_target:
            now = time.time()
            with self._state_lock:
                self._active_warning_projection = projection
                self._warning_triggered_at = now
                self._warning_expires_at = now + max(projection.eta_sec + 3.0, 5.0)
            logger.warning(
                "[%s] Projected arrival within %.1fm in %.1fs "
                "(speed=%.1fm/s, bearing=%.1fdeg, hits=%d).",
                self.sign_id,
                projection.distance_to_target_m,
                projection.eta_sec,
                projection.speed_mps,
                projection.bearing_deg,
                len(projection.source_events),
            )
        else:
            logger.debug(
                "[%s] Projected movement (speed=%.1fm/s, bearing=%.1fdeg) misses target "
                "(closest=%.1fm, eta=%.1fs).",
                self.sign_id,
                projection.speed_mps,
                projection.bearing_deg,
                projection.distance_to_target_m,
                projection.eta_sec,
            )

    def _serialize_event(self, event: MotionEvent) -> dict[str, Any]:
        x_m, y_m = offset_meters(self.location, event.location)
        return {
            "event_id": event.event_id,
            "sensor_id": event.sensor_id,
            "location": {
                "latitude": event.location.latitude,
                "longitude": event.location.longitude,
            },
            "timestamp": event.timestamp,
            "confidence": event.confidence,
            "x_m": x_m,
            "y_m": y_m,
        }

    def _serialize_projection(self, proj: MovementProjection) -> dict[str, Any]:
        cpa_x, cpa_y = offset_meters(self.location, proj.projected_point)
        horizon_loc = project_point(
            proj.source_events[-1].location,
            proj.bearing_deg,
            proj.speed_mps * self.prediction_horizon_sec,
        )
        hz_x, hz_y = offset_meters(self.location, horizon_loc)
        return {
            "projected_point": {
                "latitude": proj.projected_point.latitude,
                "longitude": proj.projected_point.longitude,
                "x_m": cpa_x,
                "y_m": cpa_y,
            },
            "horizon_point": {
                "latitude": horizon_loc.latitude,
                "longitude": horizon_loc.longitude,
                "x_m": hz_x,
                "y_m": hz_y,
            },
            "distance_to_target_m": proj.distance_to_target_m,
            "eta_sec": proj.eta_sec,
            "speed_mps": proj.speed_mps,
            "bearing_deg": proj.bearing_deg,
            "will_reach_target": proj.will_reach_target,
            "source_events": [self._serialize_event(ev) for ev in proj.source_events],
        }

    def get_state_snapshot(self) -> dict[str, Any]:
        """Builds a JSON-serializable snapshot of the sign, sensors, tracks, and warning."""
        now = time.time()
        with self._state_lock:
            active_proj = self._active_warning_projection
            triggered_at = self._warning_triggered_at
            expires_at = self._warning_expires_at

        warning_active = active_proj is not None and now < expires_at
        target_x_m, target_y_m = offset_meters(self.location, self.target_location)

        sensors_payload: list[dict[str, Any]] = []
        for info in sorted(
            self.local_sensors.sensors.values(), key=lambda s: s.sensor_id
        ):
            sx_m, sy_m = offset_meters(self.location, info.location)
            sensors_payload.append(
                {
                    "sensor_id": info.sensor_id,
                    "location": {
                        "latitude": info.location.latitude,
                        "longitude": info.location.longitude,
                    },
                    "distance_m": info.distance_m,
                    "x_m": sx_m,
                    "y_m": sy_m,
                    "is_online": info.is_online,
                    "battery_pct": info.battery_pct,
                    "last_heartbeat_ts": info.last_heartbeat_ts,
                    "last_motion_ts": info.last_motion_ts,
                }
            )

        active_projections = [
            self._serialize_projection(proj)
            for proj in self.projector.get_active_projections()
        ]
        recent_events = [
            self._serialize_event(ev) for ev in self.projector.get_recent_events()
        ]

        return {
            "timestamp": now,
            "sign": {
                "sign_id": self.sign_id,
                "location": {
                    "latitude": self.location.latitude,
                    "longitude": self.location.longitude,
                },
                "target_location": {
                    "latitude": self.target_location.latitude,
                    "longitude": self.target_location.longitude,
                },
                "target_x_m": target_x_m,
                "target_y_m": target_y_m,
                "warning_radius_meters": self.warning_radius_meters,
                "target_radius_meters": self.target_radius_meters,
                "prediction_horizon_sec": self.prediction_horizon_sec,
                "min_hits": self.min_hits,
            },
            "warning": {
                "active": warning_active,
                "message": (
                    "ALERT MOVEMENT CLOSE TO SIGN DETECTED" if warning_active else None
                ),
                "triggered_at": triggered_at if warning_active else None,
                "expires_at": expires_at if warning_active else None,
                "projection": (
                    self._serialize_projection(active_proj)
                    if warning_active and active_proj is not None
                    else None
                ),
            },
            "active_projections": active_projections,
            "sensors": sensors_payload,
            "recent_events": recent_events,
        }

    def stop(self) -> None:
        """Stops the HTTP server and disconnects from the MQTT broker."""
        self.stop_http_server()
        self.disconnect()


def main() -> None:
    """CLI entry point to run an autonomous warning sign node."""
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
        "--port",
        type=int,
        required=True,
        help="HTTP port for the live map web UI (e.g. 8080)",
    )
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="HTTP bind host for the live map web UI",
    )
    parser.add_argument(
        "--radius",
        type=float,
        default=200.0,
        help="Warning activation radius in meters",
    )
    parser.add_argument(
        "--target-radius",
        type=float,
        default=30.0,
        help="Target proximity radius around sign in meters",
    )
    parser.add_argument(
        "--horizon",
        type=float,
        default=10.0,
        help="Movement projection horizon in seconds",
    )
    parser.add_argument(
        "--min-hits",
        type=int,
        default=2,
        help="Minimum correlated sensor hits required before projecting",
    )

    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO, format="%(asctime)s [%(levelname)s] %(name)s: %(message)s"
    )
    sign = WarningSignNode(
        sign_id=args.id,
        location=GeoPoint(latitude=args.lat, longitude=args.lon),
        http_port=args.port,
        http_host=args.host,
        warning_radius_meters=args.radius,
        target_radius_meters=args.target_radius,
        prediction_horizon_sec=args.horizon,
        min_hits=args.min_hits,
    )
    sign.connect()

    print(
        f"\n[Warning Sign {args.id}] Active at ({args.lat}, {args.lon}) "
        f"with radius {args.radius}m."
    )
    print(f"Live map: http://{args.host}:{sign.http_port}/")
    print("Listening for local sensor motion events (Press Ctrl+C to exit)...\n")

    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print(f"\nShutting down sign {args.id}...")
    finally:
        sign.stop()


if __name__ == "__main__":
    main()
