"""Multi-sensor kinematic movement projection using a sliding-window space-time DAG."""

import math
import threading
import time
from dataclasses import dataclass

from mesh_activity.common.geo import (
    calculate_bearing,
    haversine_distance,
    offset_meters,
    project_point,
)
from mesh_activity.common.models import GeoPoint, MotionEvent


@dataclass(frozen=True)
class MovementProjection:
    """Projected movement vector and Closest Point of Approach relative to a target."""

    projected_point: GeoPoint
    distance_to_target_m: float
    eta_sec: float
    speed_mps: float
    bearing_deg: float
    will_reach_target: bool
    source_events: tuple[MotionEvent, ...]


@dataclass(frozen=True)
class _DAGNode:
    node_id: int
    event: MotionEvent
    received_wall_ts: float


def _angular_diff_deg(b1: float, b2: float) -> float:
    """Returns the smallest angular difference between two compass bearings in [0, 180]."""
    return abs((b1 - b2 + 180.0) % 360.0 - 180.0)


class MovementProjector:
    """Tracks asynchronous sensor motion events and projects multi-hit trajectories."""

    def __init__(
        self,
        target_location: GeoPoint,
        target_radius_m: float = 30.0,
        prediction_horizon_sec: float = 10.0,
        max_event_age_sec: float = 15.0,
        min_hits: int = 2,
        min_speed_mps: float = 0.3,
        max_speed_mps: float = 50.0,
        sensor_spacing_tolerance_m: float = 5.0,
        sensor_refractory_sec: float = 2.0,
        max_turn_deg: float = 75.0,
        max_path_length: int = 6,
        min_displacement_m: float = 1.0,
    ) -> None:
        if target_radius_m < 0:
            raise ValueError("target_radius_m must be non-negative")
        if prediction_horizon_sec <= 0:
            raise ValueError("prediction_horizon_sec must be positive")
        if max_event_age_sec <= 0:
            raise ValueError("max_event_age_sec must be positive")
        if min_hits < 2:
            raise ValueError("min_hits must be at least 2")
        if min_speed_mps <= 0 or max_speed_mps <= min_speed_mps:
            raise ValueError(
                "speed bounds must satisfy 0 < min_speed_mps < max_speed_mps"
            )
        if sensor_spacing_tolerance_m < 0:
            raise ValueError("sensor_spacing_tolerance_m must be non-negative")
        if sensor_refractory_sec < 0:
            raise ValueError("sensor_refractory_sec must be non-negative")
        if max_turn_deg <= 0 or max_turn_deg > 180:
            raise ValueError("max_turn_deg must be in (0, 180]")
        if max_path_length < min_hits:
            raise ValueError("max_path_length must be >= min_hits")
        if min_displacement_m <= 0:
            raise ValueError("min_displacement_m must be positive")

        self.target_location = target_location
        self.target_radius_m = target_radius_m
        self.prediction_horizon_sec = prediction_horizon_sec
        self.max_event_age_sec = max_event_age_sec
        self.min_hits = min_hits
        self.min_speed_mps = min_speed_mps
        self.max_speed_mps = max_speed_mps
        self.sensor_spacing_tolerance_m = sensor_spacing_tolerance_m
        self.sensor_refractory_sec = sensor_refractory_sec
        self.max_turn_deg = max_turn_deg
        self.max_path_length = max_path_length
        self.min_displacement_m = min_displacement_m

        self._lock = threading.Lock()
        self._next_node_id = 0
        self._nodes: dict[int, _DAGNode] = {}
        self._incoming: dict[int, list[tuple[int, float, float]]] = {}
        self._best_edge_path: dict[tuple[int, int], tuple[tuple[int, ...], float]] = {}
        self._best_node_path: dict[int, tuple[int, ...]] = {}

    def _prune_expired_locked(self, current_ts: float) -> None:
        expired = {
            nid
            for nid, node in self._nodes.items()
            if current_ts - node.event.timestamp > self.max_event_age_sec
        }
        if not expired:
            return

        for nid in expired:
            self._nodes.pop(nid, None)
            self._incoming.pop(nid, None)

        for nid, edges in self._incoming.items():
            self._incoming[nid] = [edge for edge in edges if edge[0] not in expired]

        stale_edge_keys = [
            key
            for key, (path, _) in self._best_edge_path.items()
            if any(nid in expired for nid in path)
        ]
        for key in stale_edge_keys:
            self._best_edge_path.pop(key, None)

        stale_node_keys = [
            nid
            for nid, path in self._best_node_path.items()
            if nid in expired or any(pid in expired for pid in path)
        ]
        for nid in stale_node_keys:
            self._best_node_path.pop(nid, None)

    def _to_local_xy(self, point: GeoPoint) -> tuple[float, float]:
        """Converts geographic coordinates to local (east_m, north_m) around target."""
        return offset_meters(self.target_location, point)

    def _is_refractory_or_duplicate_locked(self, event: MotionEvent) -> bool:
        for node in self._nodes.values():
            if node.event.sensor_id != event.sensor_id:
                continue
            if event.timestamp <= node.event.timestamp:
                return True
            if event.timestamp - node.event.timestamp <= self.sensor_refractory_sec:
                return True
        return False

    def _extend_edge_path_locked(
        self, prev_id: int, curr_id: int, sensor_id: str, bearing: float
    ) -> tuple[tuple[int, ...], float]:
        best_path: tuple[int, ...] = (prev_id, curr_id)
        best_turn = 0.0

        for grand_id, _gdt, prev_bearing in self._incoming.get(prev_id, ()):
            turn = _angular_diff_deg(prev_bearing, bearing)
            if turn > self.max_turn_deg:
                continue
            prev_entry = self._best_edge_path.get((grand_id, prev_id))
            if prev_entry is None:
                continue
            prev_path, prev_turn = prev_entry
            if len(prev_path) >= self.max_path_length:
                continue
            if sensor_id in {self._nodes[nid].event.sensor_id for nid in prev_path}:
                continue

            cand_path = prev_path + (curr_id,)
            cand_turn = prev_turn + turn
            if (len(cand_path), -cand_turn) > (len(best_path), -best_turn):
                best_path = cand_path
                best_turn = cand_turn

        return (best_path, best_turn)

    def add_event(self, event: MotionEvent) -> MovementProjection | None:
        """Adds an asynchronous motion event and projects movement if a path is confirmed."""
        chain: tuple[MotionEvent, ...] | None = None

        with self._lock:
            self._prune_expired_locked(event.timestamp)
            if self._is_refractory_or_duplicate_locked(event):
                return None

            curr_id = self._next_node_id
            self._next_node_id += 1
            self._nodes[curr_id] = _DAGNode(
                node_id=curr_id, event=event, received_wall_ts=time.time()
            )
            self._incoming[curr_id] = []

            best_candidate: (
                tuple[tuple[int, float, float, float], tuple[int, ...]] | None
            ) = None

            for prev_id, prev_node in self._nodes.items():
                if prev_id == curr_id:
                    continue
                prev_ev = prev_node.event
                if prev_ev.sensor_id == event.sensor_id:
                    continue

                dt = event.timestamp - prev_ev.timestamp
                if dt <= 0 or dt > self.max_event_age_sec:
                    continue

                dist = haversine_distance(prev_ev.location, event.location)
                if dist < self.min_displacement_m:
                    continue
                if dist < self.min_speed_mps * dt:
                    continue
                if dist > self.max_speed_mps * dt + self.sensor_spacing_tolerance_m:
                    continue

                bearing = calculate_bearing(prev_ev.location, event.location)
                self._incoming[curr_id].append((prev_id, dt, bearing))

                best_path, best_turn = self._extend_edge_path_locked(
                    prev_id=prev_id,
                    curr_id=curr_id,
                    sensor_id=event.sensor_id,
                    bearing=bearing,
                )
                self._best_edge_path[(prev_id, curr_id)] = (best_path, best_turn)

                score = (len(best_path), -best_turn, -dist, -dt)
                if best_candidate is None or score > best_candidate[0]:
                    best_candidate = (score, best_path)

            if best_candidate is None:
                return None

            winning_ids = best_candidate[1]
            if len(winning_ids) < self.min_hits:
                return None

            self._best_node_path[curr_id] = winning_ids
            chain = tuple(self._nodes[nid].event for nid in winning_ids)

        return self._compute_projection(chain)

    def get_recent_events(self) -> list[MotionEvent]:
        """Returns recent motion events currently retained in the sliding window."""
        now_wall = time.time()
        with self._lock:
            live_nodes = [
                node
                for node in self._nodes.values()
                if now_wall - node.received_wall_ts <= self.max_event_age_sec
            ]
            live_nodes.sort(key=lambda node: node.event.timestamp)
            return [node.event for node in live_nodes]

    def get_active_projections(self) -> list[MovementProjection]:
        """Returns active confirmed multi-hit trajectories ordered by urgency."""
        now_wall = time.time()
        chains: list[tuple[MotionEvent, ...]] = []

        with self._lock:
            live_ids = {
                nid
                for nid, node in self._nodes.items()
                if now_wall - node.received_wall_ts <= self.max_event_age_sec
            }
            has_outgoing = {
                prev_id
                for nid in live_ids
                for prev_id, _, _ in self._incoming.get(nid, ())
                if prev_id in live_ids
            }
            tip_ids = [
                nid
                for nid in live_ids
                if nid not in has_outgoing and nid in self._best_node_path
            ]
            for nid in tip_ids:
                path = self._best_node_path[nid]
                if all(pid in live_ids for pid in path):
                    chains.append(tuple(self._nodes[pid].event for pid in path))

        projections: list[MovementProjection] = []
        for chain in chains:
            proj = self._compute_projection(chain)
            if proj is not None:
                projections.append(proj)

        projections.sort(key=lambda p: (not p.will_reach_target, p.eta_sec))
        return projections

    def _compute_projection(
        self, chain: tuple[MotionEvent, ...]
    ) -> MovementProjection | None:
        ts = [ev.timestamp for ev in chain]
        coords = [self._to_local_xy(ev.location) for ev in chain]
        xs = [c[0] for c in coords]
        ys = [c[1] for c in coords]

        n = len(chain)
        t_mean = sum(ts) / n
        x_mean = sum(xs) / n
        y_mean = sum(ys) / n

        denom = sum((t - t_mean) ** 2 for t in ts)
        if denom <= 0:
            return None

        vx = sum((t - t_mean) * (x - x_mean) for t, x in zip(ts, xs)) / denom
        vy = sum((t - t_mean) * (y - y_mean) for t, y in zip(ts, ys)) / denom

        speed_mps = math.hypot(vx, vy)
        total_dt = max(ts[-1] - ts[0], 1e-6)
        max_allowed_speed = self.max_speed_mps + (
            self.sensor_spacing_tolerance_m / total_dt
        )
        if speed_mps < self.min_speed_mps or speed_mps > max_allowed_speed:
            return None

        bearing_deg = (math.degrees(math.atan2(vx, vy)) + 360.0) % 360.0
        px, py = xs[-1], ys[-1]
        v_sq = vx * vx + vy * vy
        t_cpa_unclamped = -(px * vx + py * vy) / v_sq

        latest_event = chain[-1]
        if t_cpa_unclamped < 0:
            return MovementProjection(
                projected_point=latest_event.location,
                distance_to_target_m=math.hypot(px, py),
                eta_sec=0.0,
                speed_mps=speed_mps,
                bearing_deg=bearing_deg,
                will_reach_target=False,
                source_events=chain,
            )

        eta_sec = min(t_cpa_unclamped, self.prediction_horizon_sec)
        proj_x = px + vx * eta_sec
        proj_y = py + vy * eta_sec
        distance_to_target_m = math.hypot(proj_x, proj_y)
        projected_point = project_point(
            latest_event.location, bearing_deg, speed_mps * eta_sec
        )

        return MovementProjection(
            projected_point=projected_point,
            distance_to_target_m=distance_to_target_m,
            eta_sec=eta_sec,
            speed_mps=speed_mps,
            bearing_deg=bearing_deg,
            will_reach_target=distance_to_target_m <= self.target_radius_m,
            source_events=chain,
        )
