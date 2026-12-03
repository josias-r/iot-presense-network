"""Global multi-sensor tracking via 2D heatmap Mean-Shift peaks and alpha-beta filtering."""

import math
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass, field

from mesh_activity.common.geo import (
    calculate_bearing,
    haversine_distance,
    offset_meters,
    project_point,
)
from mesh_activity.common.models import GeoPoint, MotionEvent, TrackedObject


@dataclass(frozen=True)
class _TimedEvent:
    event: MotionEvent
    received_wall_ts: float


@dataclass
class _PeakTrack:
    track_id: str
    location: GeoPoint
    last_ts: float
    last_refine_ts: float
    last_wall_ts: float
    vx: float = 0.0
    vy: float = 0.0
    has_velocity: bool = False
    motion_steps: int = 1
    prev_step_location: GeoPoint | None = None
    prev_step_ts: float | None = None
    prev_vx: float = 0.0
    prev_vy: float = 0.0
    prev_has_velocity: bool = False
    path: list[GeoPoint] = field(default_factory=list[GeoPoint])
    source_event_ids: list[str] = field(default_factory=list[str])
    distinct_sensors: set[str] = field(default_factory=set[str])


def _angular_diff_deg(b1: float, b2: float) -> float:
    """Returns the smallest angular difference between two compass bearings in [0, 180]."""
    return abs((b1 - b2 + 180.0) % 360.0 - 180.0)


def _shift_point(origin: GeoPoint, dx_east_m: float, dy_north_m: float) -> GeoPoint:
    dist = math.hypot(dx_east_m, dy_north_m)
    if dist <= 1e-6:
        return origin
    bearing = (math.degrees(math.atan2(dx_east_m, dy_north_m)) + 360.0) % 360.0
    return project_point(origin, bearing, dist)


class MovementProjector:
    """Finds continuous heatmap peaks between sensors and tracks them over time."""

    def __init__(
        self,
        prediction_horizon_sec: float = 10.0,
        max_event_age_sec: float = 45.0,
        min_hits: int = 2,
        min_speed_mps: float = 0.5,
        max_speed_mps: float = 15.0,
        sensor_spacing_tolerance_m: float = 5.0,
        sensor_refractory_sec: float = 2.0,
        max_turn_deg: float = 55.0,
        max_path_length: int = 8,
        min_displacement_m: float = 1.0,
        max_step_distance_m: float = 55.0,
        min_step_dt_sec: float = 0.8,
        max_step_dt_sec: float = 20.0,
        corridor_half_width_m: float = 16.0,
        max_missed_sensors: int = 1,
        heatmap_sigma_m: float = 18.0,
        heatmap_tau_sec: float = 1.0,
        cluster_merge_radius_m: float = 28.0,
        alpha: float = 0.65,
        beta: float = 0.35,
        known_sensors_provider: Callable[[], list[tuple[str, GeoPoint]]] | None = None,
    ) -> None:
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
        if corridor_half_width_m < 0:
            raise ValueError("corridor_half_width_m must be non-negative")
        if max_missed_sensors < 0:
            raise ValueError("max_missed_sensors must be non-negative")
        if heatmap_sigma_m <= 0 or heatmap_tau_sec <= 0:
            raise ValueError("heatmap_sigma_m and heatmap_tau_sec must be positive")
        if cluster_merge_radius_m <= 0:
            raise ValueError("cluster_merge_radius_m must be positive")
        if not (0.0 < alpha <= 1.0) or not (0.0 < beta <= 1.0):
            raise ValueError("alpha and beta must be in (0, 1]")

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
        self.corridor_half_width_m = corridor_half_width_m
        self.max_missed_sensors = max_missed_sensors
        self.heatmap_sigma_m = heatmap_sigma_m
        self.heatmap_tau_sec = heatmap_tau_sec
        self.cluster_merge_radius_m = cluster_merge_radius_m
        self.alpha = alpha
        self.beta = beta
        self._known_sensors_provider = known_sensors_provider

        self._lock = threading.Lock()
        self._events: list[_TimedEvent] = []
        self._tracks: dict[str, _PeakTrack] = {}
        self._next_track_num = 1

    def _prune_expired_locked(self, current_ts: float) -> None:
        self._events = [
            te
            for te in self._events
            if current_ts - te.event.timestamp <= self.max_event_age_sec
        ]
        expired_tracks = [
            tid
            for tid, tr in self._tracks.items()
            if current_ts - tr.last_refine_ts > self.max_step_dt_sec
        ]
        for tid in expired_tracks:
            self._tracks.pop(tid, None)

    def _is_refractory_or_duplicate_locked(self, event: MotionEvent) -> bool:
        for te in self._events:
            if te.event.sensor_id != event.sensor_id:
                continue
            if event.timestamp <= te.event.timestamp:
                return True
            if event.timestamp - te.event.timestamp <= self.sensor_refractory_sec:
                return True
        return False

    def _find_heatmap_peak_locked(
        self, event: MotionEvent
    ) -> tuple[GeoPoint, list[str]]:
        """Runs local Gaussian Mean-Shift around event to find continuous heatmap peak."""
        window_sec = 2.5 * self.heatmap_tau_sec
        cutoff_m = 3.5 * self.heatmap_sigma_m
        two_sigma_sq = 2.0 * self.heatmap_sigma_m * self.heatmap_sigma_m

        neighbors: list[tuple[MotionEvent, float, float, float]] = []
        for te in self._events:
            ev = te.event
            dt = event.timestamp - ev.timestamp
            if dt < 0.0 or dt > window_sec:
                continue
            if haversine_distance(event.location, ev.location) > cutoff_m:
                continue
            xi, yi = offset_meters(event.location, ev.location)
            tw = max(0.05, ev.confidence) * math.exp(-dt / self.heatmap_tau_sec)
            neighbors.append((ev, xi, yi, tw))

        px, py = 0.0, 0.0
        for _ in range(6):
            w_sum = 0.0
            nx, ny = 0.0, 0.0
            for _ev, xi, yi, tw in neighbors:
                d_sq = (px - xi) ** 2 + (py - yi) ** 2
                w = tw * math.exp(-d_sq / two_sigma_sq)
                w_sum += w
                nx += w * xi
                ny += w * yi
            if w_sum <= 0.0:
                break
            nx /= w_sum
            ny /= w_sum
            shift = math.hypot(nx - px, ny - py)
            px, py = nx, ny
            if shift < 0.05:
                break

        peak_loc = _shift_point(event.location, px, py)
        cluster_radius = 1.8 * self.heatmap_sigma_m
        cluster_ids = [
            ev.event_id
            for ev, xi, yi, _tw in neighbors
            if math.hypot(px - xi, py - yi) <= cluster_radius
        ]
        if event.event_id not in cluster_ids:
            cluster_ids.append(event.event_id)
        return (peak_loc, cluster_ids)

    def _exceeds_missed_sensors_locked(
        self,
        start_loc: GeoPoint,
        start_ts: float,
        end_loc: GeoPoint,
        end_ts: float,
        dist_m: float,
        known_sensors: list[tuple[str, GeoPoint]],
        exclude_sensors: set[str],
    ) -> bool:
        """Vetoes steps jumping across intermediate sensors that remained silent."""
        if not known_sensors or dist_m <= 35.0:
            return False

        dx, dy = offset_meters(start_loc, end_loc)
        len_sq = dx * dx + dy * dy
        if len_sq <= 0.0:
            return False

        t_min = start_ts - 1.5
        t_max = end_ts + 1.5
        fired_in_window = {
            te.event.sensor_id
            for te in self._events
            if t_min <= te.event.timestamp <= t_max
        }

        origin_lat = start_loc.latitude
        origin_lon = start_loc.longitude
        missed = 0
        for sid, loc in known_sensors:
            if sid in exclude_sensors:
                continue
            if (
                abs(loc.latitude - origin_lat) > 0.002
                or abs(loc.longitude - origin_lon) > 0.003
            ):
                continue

            sx, sy = offset_meters(start_loc, loc)
            u = (sx * dx + sy * dy) / len_sq
            if u <= 0.15 or u >= 0.85:
                continue
            proj_x = u * dx
            proj_y = u * dy
            if (
                math.hypot(sx - proj_x, sy - proj_y) <= self.corridor_half_width_m
                and sid not in fired_in_window
            ):
                missed += 1
                if missed > self.max_missed_sensors:
                    return True
        return False

    def _absorb_event_ids(self, track: _PeakTrack, new_ids: list[str]) -> None:
        existing = set(track.source_event_ids)
        for eid in new_ids:
            if eid not in existing:
                track.source_event_ids.append(eid)
                existing.add(eid)
        if len(track.source_event_ids) > 32:
            track.source_event_ids = track.source_event_ids[-32:]

    def _apply_alpha_beta(
        self,
        prev_loc: GeoPoint,
        prev_vx: float,
        prev_vy: float,
        dt: float,
        meas_loc: GeoPoint,
    ) -> tuple[GeoPoint, float, float] | None:
        pred_loc = _shift_point(prev_loc, prev_vx * dt, prev_vy * dt)
        rx, ry = offset_meters(pred_loc, meas_loc)
        new_vx = prev_vx + (self.beta / dt) * rx
        new_vy = prev_vy + (self.beta / dt) * ry
        speed = math.hypot(new_vx, new_vy)
        max_allowed = self.max_speed_mps + (self.sensor_spacing_tolerance_m / dt)
        if speed < self.min_speed_mps or speed > max_allowed:
            return None
        filtered_loc = _shift_point(pred_loc, self.alpha * rx, self.alpha * ry)
        return (filtered_loc, new_vx, new_vy)

    def _try_cluster_refinement_locked(
        self,
        event: MotionEvent,
        peak_loc: GeoPoint,
        cluster_ids: list[str],
        now_wall: float,
    ) -> tuple[bool, TrackedObject | None]:
        best_track: _PeakTrack | None = None
        best_score: tuple[int, float] | None = None

        for tr in self._tracks.values():
            dt_ref = event.timestamp - tr.last_refine_ts
            if dt_ref < 0.0 or dt_ref >= self.min_step_dt_sec:
                continue
            dist_peak = haversine_distance(tr.location, peak_loc)
            dist_raw = haversine_distance(tr.location, event.location)
            if (
                dist_peak > self.cluster_merge_radius_m
                or dist_raw > self.cluster_merge_radius_m * 1.4
            ):
                continue
            priority = 0 if tr.motion_steps >= self.min_hits else 1
            score = (priority, dist_peak)
            if best_score is None or score < best_score:
                best_score = score
                best_track = tr

        if best_track is None:
            return (False, None)

        tr = best_track
        tr.distinct_sensors.add(event.sensor_id)
        self._absorb_event_ids(tr, cluster_ids)
        tr.last_refine_ts = event.timestamp
        tr.last_wall_ts = now_wall

        if tr.motion_steps == 1:
            tr.location = peak_loc
            if tr.path:
                tr.path[-1] = peak_loc
            else:
                tr.path.append(peak_loc)
        elif tr.prev_step_location is not None and tr.prev_step_ts is not None:
            dt_step = event.timestamp - tr.prev_step_ts
            if dt_step > 0.0:
                if tr.motion_steps == 2 or not tr.prev_has_velocity:
                    dx, dy = offset_meters(tr.prev_step_location, peak_loc)
                    spd = math.hypot(dx, dy) / dt_step
                    if (
                        self.min_speed_mps
                        <= spd
                        <= self.max_speed_mps
                        + (self.sensor_spacing_tolerance_m / dt_step)
                    ):
                        tr.vx = dx / dt_step
                        tr.vy = dy / dt_step
                        tr.has_velocity = True
                        tr.location = peak_loc
                        tr.last_ts = event.timestamp
                        if tr.path:
                            tr.path[-1] = peak_loc
                else:
                    updated = self._apply_alpha_beta(
                        tr.prev_step_location,
                        tr.prev_vx,
                        tr.prev_vy,
                        dt_step,
                        peak_loc,
                    )
                    if updated is not None:
                        filtered_loc, new_vx, new_vy = updated
                        tr.location = filtered_loc
                        tr.vx = new_vx
                        tr.vy = new_vy
                        tr.last_ts = event.timestamp
                        if tr.path:
                            tr.path[-1] = filtered_loc

        if (
            tr.motion_steps >= self.min_hits
            and len(tr.distinct_sensors) >= self.min_hits
            and tr.has_velocity
        ):
            return (True, self._to_tracked_object(tr))
        return (True, None)

    def _find_best_track_for_step_locked(
        self,
        event: MotionEvent,
        peak_loc: GeoPoint,
        known_sensors: list[tuple[str, GeoPoint]],
    ) -> _PeakTrack | None:
        best_track: _PeakTrack | None = None
        best_score: tuple[int, float] | None = None

        for tr in self._tracks.values():
            dt = event.timestamp - tr.last_ts
            if dt < self.min_step_dt_sec or dt > self.max_step_dt_sec:
                continue
            if event.sensor_id in tr.distinct_sensors and len(tr.distinct_sensors) == 1:
                continue

            dist = haversine_distance(tr.location, peak_loc)
            if dist < self.min_displacement_m or dist > self.max_step_distance_m:
                continue

            if not tr.has_velocity:
                if dist < self.min_speed_mps * dt:
                    continue
                if dist > self.max_speed_mps * dt + self.sensor_spacing_tolerance_m:
                    continue
                cand_score = (0, dist)
            else:
                step_speed = dist / dt
                max_step_spd = self.max_speed_mps + (
                    self.sensor_spacing_tolerance_m / dt
                )
                if step_speed < self.min_speed_mps * 0.5 or step_speed > max_step_spd:
                    continue

                cur_bearing = (math.degrees(math.atan2(tr.vx, tr.vy)) + 360.0) % 360.0
                step_bearing = calculate_bearing(tr.location, peak_loc)
                if _angular_diff_deg(cur_bearing, step_bearing) > self.max_turn_deg:
                    continue

                pred_loc = _shift_point(tr.location, tr.vx * dt, tr.vy * dt)
                innov = haversine_distance(pred_loc, peak_loc)
                cur_speed = math.hypot(tr.vx, tr.vy)
                gate_m = min(self.max_step_distance_m, 22.0 + 0.35 * cur_speed * dt)
                if innov > gate_m:
                    continue

                priority = -1 if tr.motion_steps >= self.min_hits else 0
                cand_score = (priority, innov)

            if self._exceeds_missed_sensors_locked(
                start_loc=tr.location,
                start_ts=tr.last_ts,
                end_loc=peak_loc,
                end_ts=event.timestamp,
                dist_m=dist,
                known_sensors=known_sensors,
                exclude_sensors={event.sensor_id} | tr.distinct_sensors,
            ):
                continue

            if best_score is None or cand_score < best_score:
                best_score = cand_score
                best_track = tr

        return best_track

    def _to_tracked_object(self, tr: _PeakTrack) -> TrackedObject:
        speed_mps = math.hypot(tr.vx, tr.vy)
        bearing_deg = (math.degrees(math.atan2(tr.vx, tr.vy)) + 360.0) % 360.0
        predicted_location = project_point(
            tr.location,
            bearing_deg,
            speed_mps * self.prediction_horizon_sec,
        )
        return TrackedObject(
            track_id=tr.track_id,
            current_location=tr.location,
            predicted_location=predicted_location,
            prediction_horizon_sec=self.prediction_horizon_sec,
            speed_mps=speed_mps,
            bearing_deg=bearing_deg,
            hit_count=tr.motion_steps,
            path=list(tr.path),
            source_event_ids=list(tr.source_event_ids),
            timestamp=tr.last_ts,
        )

    def add_event(self, event: MotionEvent) -> TrackedObject | None:
        """Adds an asynchronous motion event and returns an updated TrackedObject if confirmed."""
        known_sensors: list[tuple[str, GeoPoint]] = []
        if self._known_sensors_provider is not None:
            known_sensors = self._known_sensors_provider()

        now_wall = time.time()
        with self._lock:
            self._prune_expired_locked(event.timestamp)
            if self._is_refractory_or_duplicate_locked(event):
                return None

            self._events.append(_TimedEvent(event=event, received_wall_ts=now_wall))
            peak_loc, cluster_ids = self._find_heatmap_peak_locked(event)

            refined, refined_obj = self._try_cluster_refinement_locked(
                event=event,
                peak_loc=peak_loc,
                cluster_ids=cluster_ids,
                now_wall=now_wall,
            )
            if refined:
                return refined_obj

            matched = self._find_best_track_for_step_locked(
                event=event,
                peak_loc=peak_loc,
                known_sensors=known_sensors,
            )
            if matched is None:
                tid = f"track_{self._next_track_num:03d}"
                self._next_track_num += 1
                self._tracks[tid] = _PeakTrack(
                    track_id=tid,
                    location=peak_loc,
                    last_ts=event.timestamp,
                    last_refine_ts=event.timestamp,
                    last_wall_ts=now_wall,
                    path=[peak_loc],
                    source_event_ids=list(cluster_ids),
                    distinct_sensors={event.sensor_id},
                )
                return None

            dt = event.timestamp - matched.last_ts
            prev_loc = matched.location
            prev_ts = matched.last_ts
            prev_vx = matched.vx
            prev_vy = matched.vy
            prev_has_vel = matched.has_velocity

            if not matched.has_velocity:
                dx, dy = offset_meters(prev_loc, peak_loc)
                new_loc = peak_loc
                new_vx = dx / dt
                new_vy = dy / dt
            else:
                updated = self._apply_alpha_beta(
                    prev_loc, prev_vx, prev_vy, dt, peak_loc
                )
                if updated is None:
                    return None
                new_loc, new_vx, new_vy = updated

            matched.prev_step_location = prev_loc
            matched.prev_step_ts = prev_ts
            matched.prev_vx = prev_vx
            matched.prev_vy = prev_vy
            matched.prev_has_velocity = prev_has_vel

            matched.location = new_loc
            matched.vx = new_vx
            matched.vy = new_vy
            matched.has_velocity = True
            matched.motion_steps += 1
            matched.last_ts = event.timestamp
            matched.last_refine_ts = event.timestamp
            matched.last_wall_ts = now_wall
            matched.distinct_sensors.add(event.sensor_id)
            self._absorb_event_ids(matched, cluster_ids)
            matched.path.append(new_loc)
            if len(matched.path) > self.max_path_length:
                matched.path = matched.path[-self.max_path_length :]

            if (
                matched.motion_steps >= self.min_hits
                and len(matched.distinct_sensors) >= self.min_hits
            ):
                return self._to_tracked_object(matched)
            return None

    def get_recent_events(self) -> list[MotionEvent]:
        """Returns recent motion events currently retained in the sliding window."""
        now_wall = time.time()
        with self._lock:
            live = [
                te.event
                for te in self._events
                if now_wall - te.received_wall_ts <= self.max_event_age_sec
            ]
            live.sort(key=lambda ev: ev.timestamp)
            return live

    def get_active_tracks(self) -> list[TrackedObject]:
        """Returns active confirmed moving objects."""
        now_wall = time.time()
        with self._lock:
            active = [
                self._to_tracked_object(tr)
                for tr in self._tracks.values()
                if tr.motion_steps >= self.min_hits
                and len(tr.distinct_sensors) >= self.min_hits
                and tr.has_velocity
                and (now_wall - tr.last_wall_ts) <= self.max_step_dt_sec
            ]
            active.sort(key=lambda tr: tr.timestamp, reverse=True)
            return active
