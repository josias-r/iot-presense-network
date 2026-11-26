"""Multi-sensor kinematic movement projection using a sliding-window space-time DAG."""

import math
import threading
import time
from collections.abc import Callable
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
        min_speed_mps: float = 0.5,
        max_speed_mps: float = 25.0,
        sensor_spacing_tolerance_m: float = 5.0,
        sensor_refractory_sec: float = 2.0,
        max_turn_deg: float = 45.0,
        max_path_length: int = 6,
        min_displacement_m: float = 1.0,
        max_step_distance_m: float = 80.0,
        min_step_dt_sec: float = 0.15,
        max_step_dt_sec: float = 8.0,
        max_speed_ratio: float = 2.2,
        corridor_half_width_m: float = 16.0,
        max_missed_sensors: int = 1,
        known_sensors_provider: Callable[[], list[tuple[str, GeoPoint]]] | None = None,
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
        if max_step_distance_m <= min_displacement_m:
            raise ValueError("max_step_distance_m must be > min_displacement_m")
        if (
            min_step_dt_sec <= 0
            or max_step_dt_sec <= min_step_dt_sec
            or max_step_dt_sec > max_event_age_sec
        ):
            raise ValueError(
                "step dt bounds must satisfy 0 < min_step_dt_sec < max_step_dt_sec <= max_event_age_sec"
            )
        if max_speed_ratio < 1.0:
            raise ValueError("max_speed_ratio must be >= 1.0")
        if corridor_half_width_m < 0:
            raise ValueError("corridor_half_width_m must be non-negative")
        if max_missed_sensors < 0:
            raise ValueError("max_missed_sensors must be non-negative")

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
        self.max_step_distance_m = max_step_distance_m
        self.min_step_dt_sec = min_step_dt_sec
        self.max_step_dt_sec = max_step_dt_sec
        self.max_speed_ratio = max_speed_ratio
        self.corridor_half_width_m = corridor_half_width_m
        self.max_missed_sensors = max_missed_sensors
        self._known_sensors_provider = known_sensors_provider

        self._lock = threading.Lock()
        self._next_node_id = 0
        self._nodes: dict[int, _DAGNode] = {}
        # Incoming edges per node: (prev_id, dt_sec, dist_m, bearing_deg, speed_mps)
        self._incoming: dict[int, list[tuple[int, float, float, float, float]]] = {}
        # Best path per edge: (prev_id, curr_id) -> (node_id_path, cumulative_penalty)
        self._best_edge_path: dict[tuple[int, int], tuple[tuple[int, ...], float]] = {}
        # Winning confirmed path ending at node_id: (node_id_path, cumulative_penalty)
        self._best_node_path: dict[int, tuple[tuple[int, ...], float]] = {}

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
            for nid, (path, _) in self._best_node_path.items()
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

    def _exceeds_missed_sensors_locked(
        self,
        prev_ev: MotionEvent,
        curr_ev: MotionEvent,
        dist_m: float,
        known_sensors_xy: list[tuple[str, float, float]],
    ) -> bool:
        """Vetoes jumps across intermediate sensors that remained silent."""
        if not known_sensors_xy or dist_m <= 35.0:
            return False

        ax, ay = self._to_local_xy(prev_ev.location)
        bx, by = self._to_local_xy(curr_ev.location)
        dx = bx - ax
        dy = by - ay
        len_sq = dx * dx + dy * dy
        if len_sq <= 0.0:
            return False

        t_min = prev_ev.timestamp - 1.5
        t_max = curr_ev.timestamp + 1.5
        fired_in_window = {
            node.event.sensor_id
            for node in self._nodes.values()
            if t_min <= node.event.timestamp <= t_max
        }

        missed = 0
        for sid, sx, sy in known_sensors_xy:
            if sid == prev_ev.sensor_id or sid == curr_ev.sensor_id:
                continue
            u = ((sx - ax) * dx + (sy - ay) * dy) / len_sq
            if u <= 0.15 or u >= 0.85:
                continue
            proj_x = ax + u * dx
            proj_y = ay + u * dy
            if (
                math.hypot(sx - proj_x, sy - proj_y) <= self.corridor_half_width_m
                and sid not in fired_in_window
            ):
                missed += 1
                if missed > self.max_missed_sensors:
                    return True
        return False

    def _extend_edge_path_locked(
        self,
        prev_id: int,
        curr_id: int,
        sensor_id: str,
        bearing: float,
        curr_speed: float,
    ) -> tuple[tuple[int, ...], float]:
        best_path: tuple[int, ...] = (prev_id, curr_id)
        best_penalty = 0.0

        for grand_id, _gdt, _gdist, prev_bearing, prev_speed in self._incoming.get(
            prev_id, ()
        ):
            turn = _angular_diff_deg(prev_bearing, bearing)
            if turn > self.max_turn_deg:
                continue

            ratio = max(prev_speed, curr_speed) / max(min(prev_speed, curr_speed), 1e-6)
            if ratio > self.max_speed_ratio:
                continue

            prev_entry = self._best_edge_path.get((grand_id, prev_id))
            if prev_entry is None:
                continue
            prev_path, prev_penalty = prev_entry
            if len(prev_path) >= self.max_path_length:
                continue
            if sensor_id in {self._nodes[nid].event.sensor_id for nid in prev_path}:
                continue

            cand_path = prev_path + (curr_id,)
            cand_penalty = prev_penalty + turn + 20.0 * math.log(ratio)
            if (len(cand_path), -cand_penalty) > (len(best_path), -best_penalty):
                best_path = cand_path
                best_penalty = cand_penalty

        return (best_path, best_penalty)

    def add_event(self, event: MotionEvent) -> MovementProjection | None:
        """Adds an asynchronous motion event and projects movement if a path is confirmed."""
        known_sensors_xy: list[tuple[str, float, float]] = []
        if self._known_sensors_provider is not None:
            known_sensors_xy = [
                (sid, *self._to_local_xy(loc))
                for sid, loc in self._known_sensors_provider()
            ]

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
                if dt < self.min_step_dt_sec or dt > self.max_step_dt_sec:
                    continue

                dist = haversine_distance(prev_ev.location, event.location)
                if dist < self.min_displacement_m or dist > self.max_step_distance_m:
                    continue
                if dist < self.min_speed_mps * dt:
                    continue
                if dist > self.max_speed_mps * dt + self.sensor_spacing_tolerance_m:
                    continue
                if self._exceeds_missed_sensors_locked(
                    prev_ev, event, dist, known_sensors_xy
                ):
                    continue

                bearing = calculate_bearing(prev_ev.location, event.location)
                speed = dist / dt
                self._incoming[curr_id].append((prev_id, dt, dist, bearing, speed))

                best_path, best_penalty = self._extend_edge_path_locked(
                    prev_id=prev_id,
                    curr_id=curr_id,
                    sensor_id=event.sensor_id,
                    bearing=bearing,
                    curr_speed=speed,
                )
                self._best_edge_path[(prev_id, curr_id)] = (best_path, best_penalty)

                score = (len(best_path), -best_penalty, -dist, -dt)
                if best_candidate is None or score > best_candidate[0]:
                    best_candidate = (score, best_path)

            if best_candidate is None:
                return None

            winning_ids = best_candidate[1]
            if len(winning_ids) < self.min_hits:
                return None

            winning_penalty = -best_candidate[0][1]
            self._best_node_path[curr_id] = (winning_ids, winning_penalty)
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
        """Returns non-overlapping active confirmed trajectories ordered by urgency."""
        now_wall = time.time()
        selected_chains: list[tuple[MotionEvent, ...]] = []

        with self._lock:
            live_ids = {
                nid
                for nid, node in self._nodes.items()
                if now_wall - node.received_wall_ts <= self.max_event_age_sec
            }
            live_paths: dict[int, tuple[tuple[int, ...], float]] = {
                nid: (path, pen)
                for nid, (path, pen) in self._best_node_path.items()
                if nid in live_ids and all(pid in live_ids for pid in path)
            }
            interior_ids = {pid for path, _ in live_paths.values() for pid in path[:-1]}
            candidate_tips = [
                (nid, path, pen)
                for nid, (path, pen) in live_paths.items()
                if nid not in interior_ids
            ]
            candidate_tips.sort(
                key=lambda item: (
                    len(item[1]),
                    self._nodes[item[0]].event.timestamp,
                    -item[2],
                ),
                reverse=True,
            )

            claimed_nodes: set[int] = set()
            for _nid, path, _pen in candidate_tips:
                if any(pid in claimed_nodes for pid in path):
                    continue
                claimed_nodes.update(path)
                selected_chains.append(tuple(self._nodes[pid].event for pid in path))

        projections: list[MovementProjection] = []
        for chain in selected_chains:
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
