"""Warning Sign Node: autonomous edge actuator reacting to projected local motion."""

import logging
import time
from typing import Any, Dict, Optional

from mesh_activity.common.config import Topics
from mesh_activity.common.models import GeoPoint, MotionEvent
from mesh_activity.common.mqtt_base import BaseMQTTNode
from mesh_activity.nodes.local_sensors_aggregation import LocalSensorsAggregation
from mesh_activity.nodes.movement_projector import MovementProjector

logger = logging.getLogger(__name__)


class WarningSignNode(BaseMQTTNode):
    """An autonomous road sign that projects multi-sensor motion toward a target."""

    def __init__(
        self,
        sign_id: str,
        location: GeoPoint,
        warning_radius_meters: float = 250.0,
        target_location: Optional[GeoPoint] = None,
        target_radius_meters: float = 30.0,
        prediction_horizon_sec: float = 10.0,
        min_hits: int = 2,
    ) -> None:
        self.sign_id = sign_id
        self.location = location
        self.warning_radius_meters = warning_radius_meters
        self.target_location = target_location or location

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
        )

        self.local_sensors = LocalSensorsAggregation(
            node=self,
            location=self.location,
            radius_of_interest_m=self.warning_radius_meters,
            on_motion=self._on_local_motion,
        )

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

    def on_message_received(self, topic: str, payload: Dict[str, Any]) -> None:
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
            print("ALERT MOVEMENT CLOSE TO SIGN DETECTED")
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

    def stop(self) -> None:
        """Disconnects from the MQTT broker."""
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
