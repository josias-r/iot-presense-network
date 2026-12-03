"""Domain data models and message schemas for the IoT Wildlife Mesh system."""

import json
from dataclasses import asdict, dataclass, field
from datetime import UTC, datetime
from typing import Any


@dataclass(frozen=True)
class GeoPoint:
    """Represents a geographic point in WGS84 coordinate system."""

    latitude: float
    longitude: float


@dataclass
class SensorHeartbeat:
    """Sensor health and telemetry payload for alive infos."""

    sensor_id: str
    location: GeoPoint
    battery_pct: float
    timestamp: float = field(default_factory=lambda: datetime.now(UTC).timestamp())

    def to_json(self) -> str:
        return json.dumps(asdict(self))

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> SensorHeartbeat:
        location = GeoPoint(**data["location"])
        return cls(
            sensor_id=data["sensor_id"],
            location=location,
            battery_pct=data["battery_pct"],
            timestamp=data["timestamp"],
        )


@dataclass
class MotionEvent:
    """Event when sensors detect motion aka movement at their location."""

    event_id: str
    sensor_id: str
    location: GeoPoint
    timestamp: float = field(default_factory=lambda: datetime.now(UTC).timestamp())
    confidence: float = 1.0

    def to_json(self) -> str:
        return json.dumps(asdict(self))

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> MotionEvent:
        location = GeoPoint(**data["location"])
        return cls(
            event_id=data["event_id"],
            sensor_id=data["sensor_id"],
            location=location,
            timestamp=data["timestamp"],
            confidence=data.get("confidence", 1.0),
        )


@dataclass
class TrackedObject:
    """Confirmed moving object track with observed path and predicted position."""

    track_id: str
    current_location: GeoPoint
    predicted_location: GeoPoint
    prediction_horizon_sec: float
    speed_mps: float
    bearing_deg: float
    hit_count: int
    path: list[GeoPoint]
    source_event_ids: list[str]
    timestamp: float = field(default_factory=lambda: datetime.now(UTC).timestamp())

    def to_json(self) -> str:
        return json.dumps(asdict(self))

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> TrackedObject:
        return cls(
            track_id=str(data["track_id"]),
            current_location=GeoPoint(**data["current_location"]),
            predicted_location=GeoPoint(**data["predicted_location"]),
            prediction_horizon_sec=float(data["prediction_horizon_sec"]),
            speed_mps=float(data["speed_mps"]),
            bearing_deg=float(data["bearing_deg"]),
            hit_count=int(data["hit_count"]),
            path=[GeoPoint(**pt) for pt in data["path"]],
            source_event_ids=[str(eid) for eid in data.get("source_event_ids", [])],
            timestamp=float(data["timestamp"]),
        )


@dataclass
class WarningSignStatus:
    """Published live status and alert state for a warning sign node."""

    sign_id: str
    state: str
    location: GeoPoint
    warning_radius_meters: float
    warning_active: bool = False
    triggering_track_id: str | None = None
    eta_sec: float | None = None
    distance_m: float | None = None
    timestamp: float = field(default_factory=lambda: datetime.now(UTC).timestamp())

    def to_json(self) -> str:
        return json.dumps(asdict(self))

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> WarningSignStatus:
        eta_raw = data.get("eta_sec")
        dist_raw = data.get("distance_m")
        return cls(
            sign_id=str(data["sign_id"]),
            state=str(data["state"]),
            location=GeoPoint(**data["location"]),
            warning_radius_meters=float(data["warning_radius_meters"]),
            warning_active=bool(data.get("warning_active", False)),
            triggering_track_id=(
                str(data["triggering_track_id"])
                if data.get("triggering_track_id") is not None
                else None
            ),
            eta_sec=float(eta_raw) if eta_raw is not None else None,
            distance_m=float(dist_raw) if dist_raw is not None else None,
            timestamp=float(data.get("timestamp", datetime.now(UTC).timestamp())),
        )
