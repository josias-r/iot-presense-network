"""Base abstraction for aggregating multiple sensors in a local area defined by radius."""

import logging
import threading
from dataclasses import dataclass
from typing import Any, Callable, Dict, Optional

from mesh_activity.common.config import FOREST_ROOT_TOPIC, Topics
from mesh_activity.common.geo import haversine_distance
from mesh_activity.common.models import GeoPoint, MotionEvent, SensorHeartbeat
from mesh_activity.common.mqtt_base import BaseMQTTNode

logger = logging.getLogger(__name__)


@dataclass
class LocalSensorInfo:
    """Latest known state and telemetry for a sensor within the local radius."""

    sensor_id: str
    location: GeoPoint
    distance_m: float
    is_online: bool = True
    battery_pct: Optional[float] = None
    last_heartbeat_ts: Optional[float] = None
    last_motion_ts: Optional[float] = None
    last_motion_event: Optional[MotionEvent] = None


class LocalSensorsAggregation:
    """Subscribes to sensor MQTT channels and filters/aggregates sensors within a radius."""

    def __init__(
        self,
        node: BaseMQTTNode,
        location: GeoPoint,
        radius_of_interest_m: float,
        on_motion: Optional[Callable[[MotionEvent, float], None]] = None,
        on_heartbeat: Optional[Callable[[SensorHeartbeat, float], None]] = None,
    ) -> None:
        if radius_of_interest_m < 0:
            raise ValueError("radius_of_interest_m must be non-negative")

        self.node = node
        self.location = location
        self.radius_of_interest_m = radius_of_interest_m
        self._on_motion = on_motion
        self._on_heartbeat = on_heartbeat

        self._sensors: Dict[str, LocalSensorInfo] = {}
        self._lock = threading.Lock()
        self._sensor_topic_prefix = f"{FOREST_ROOT_TOPIC}/sensors/"

    def subscribe(self) -> None:
        """Subscribes to all sensor telemetry, motion, and status channels."""
        self.node.subscribe(Topics.SENSOR_HEARTBEAT_PATTERN, qos=0)
        self.node.subscribe(Topics.SENSOR_MOTION_PATTERN, qos=1)
        self.node.subscribe(Topics.SENSOR_STATUS_PATTERN, qos=1)
        logger.info(
            "Node [%s] subscribed to sensor channels around (%.6f, %.6f) within %.1fm.",
            self.node.client_id,
            self.location.latitude,
            self.location.longitude,
            self.radius_of_interest_m,
        )

    @property
    def sensors(self) -> Dict[str, LocalSensorInfo]:
        """Returns a shallow snapshot of tracked local sensors."""
        with self._lock:
            return dict(self._sensors)

    def get_online_sensors(self) -> Dict[str, LocalSensorInfo]:
        """Returns currently online sensors tracked within the radius."""
        with self._lock:
            return {sid: info for sid, info in self._sensors.items() if info.is_online}

    def is_within_radius(self, point: GeoPoint) -> tuple[bool, float]:
        """Checks whether a geographic point is within the configured radius."""
        distance_m = haversine_distance(self.location, point)
        return (distance_m <= self.radius_of_interest_m, distance_m)

    def handle_received_message(self, topic: str, payload: Dict[str, Any]) -> bool:
        """Routes incoming sensor MQTT messages to the corresponding handler."""
        if not topic.startswith(self._sensor_topic_prefix):
            return False

        remainder = topic[len(self._sensor_topic_prefix) :]
        parts = remainder.split("/")
        if len(parts) != 2:
            return False

        sensor_id, channel = parts
        if not sensor_id:
            return False

        if channel == "heartbeat":
            self._handle_heartbeat(payload)
            return True
        if channel == "motion":
            self._handle_motion(payload)
            return True
        if channel == "status":
            self._handle_status(sensor_id, payload)
            return True
        return False

    def _upsert_sensor_locked(
        self, sensor_id: str, location: GeoPoint, distance_m: float
    ) -> LocalSensorInfo:
        info = self._sensors.get(sensor_id)
        if info is None:
            info = LocalSensorInfo(
                sensor_id=sensor_id,
                location=location,
                distance_m=distance_m,
                is_online=True,
            )
            self._sensors[sensor_id] = info
        else:
            info.location = location
            info.distance_m = distance_m
            info.is_online = True
        return info

    def _handle_heartbeat(self, payload: Dict[str, Any]) -> None:
        try:
            heartbeat = SensorHeartbeat.from_dict(payload)
        except (KeyError, TypeError, ValueError) as exc:
            logger.warning(
                "[%s] Ignoring malformed heartbeat payload: %s",
                self.node.client_id,
                exc,
            )
            return

        in_range, dist_m = self.is_within_radius(heartbeat.location)
        with self._lock:
            if not in_range:
                removed = self._sensors.pop(heartbeat.sensor_id, None)
                if removed is not None:
                    logger.debug(
                        "[%s] Removed sensor [%s] (moved outside radius: %.1fm > %.1fm).",
                        self.node.client_id,
                        heartbeat.sensor_id,
                        dist_m,
                        self.radius_of_interest_m,
                    )
                return

            info = self._upsert_sensor_locked(
                sensor_id=heartbeat.sensor_id,
                location=heartbeat.location,
                distance_m=dist_m,
            )
            info.battery_pct = heartbeat.battery_pct
            info.last_heartbeat_ts = heartbeat.timestamp

        if self._on_heartbeat is not None:
            self._on_heartbeat(heartbeat, dist_m)

    def _handle_status(self, topic_sensor_id: str, payload: Dict[str, Any]) -> None:
        sensor_id = payload.get("sensor_id") or topic_sensor_id
        state = payload.get("state")
        if state not in ("online", "offline"):
            return

        is_online = state == "online"
        with self._lock:
            info = self._sensors.get(sensor_id)
            if info is None:
                return
            if info.is_online != is_online:
                info.is_online = is_online
                logger.info(
                    "[%s] Local sensor [%s] status changed to %s.",
                    self.node.client_id,
                    sensor_id,
                    state,
                )

    def _handle_motion(self, payload: Dict[str, Any]) -> None:
        try:
            event = MotionEvent.from_dict(payload)
        except (KeyError, TypeError, ValueError) as exc:
            logger.warning(
                "[%s] Ignoring malformed motion payload: %s",
                self.node.client_id,
                exc,
            )
            return

        in_range, dist_m = self.is_within_radius(event.location)
        if not in_range:
            logger.debug(
                "[%s] Motion event [%s] from [%s] outside radius (%.1fm > %.1fm).",
                self.node.client_id,
                event.event_id,
                event.sensor_id,
                dist_m,
                self.radius_of_interest_m,
            )
            return

        with self._lock:
            info = self._upsert_sensor_locked(
                sensor_id=event.sensor_id,
                location=event.location,
                distance_m=dist_m,
            )
            info.last_motion_ts = event.timestamp
            info.last_motion_event = event

        logger.info(
            "[%s] Local motion event [%s] from sensor [%s] at %.1fm.",
            self.node.client_id,
            event.event_id,
            event.sensor_id,
            dist_m,
        )

        if self._on_motion is not None:
            self._on_motion(event, dist_m)
