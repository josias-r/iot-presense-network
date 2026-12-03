"""Simulation harness: dense forest sensors, 1 tracker node, 2 warning signs, and moving animals."""

import logging
import math
import random
import threading
import time
import uuid
from dataclasses import dataclass

from mesh_activity.common.config import Topics
from mesh_activity.common.geo import haversine_distance, offset_meters, project_point
from mesh_activity.common.models import GeoPoint, MotionEvent, SensorHeartbeat
from mesh_activity.common.mqtt_base import BaseMQTTNode
from mesh_activity.nodes.movement_tracker import MovementTrackerNode
from mesh_activity.nodes.warning_sign import WarningSignNode

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
)
logger = logging.getLogger(__name__)

FOREST_CENTER = GeoPoint(latitude=47.3780, longitude=8.5430)
SENSOR_FIELD_RADIUS_M = 180.0
SIGN_WARNING_RADIUS_M = 70.0
SIGN_OFFSET_X_M = 130.0
GRID_STEP_M = 20.0


def _point_from_offset(origin: GeoPoint, east_m: float, north_m: float) -> GeoPoint:
    if east_m == 0.0 and north_m == 0.0:
        return origin
    distance_m = math.hypot(east_m, north_m)
    bearing_deg = (math.degrees(math.atan2(east_m, north_m)) + 360.0) % 360.0
    return project_point(origin, bearing_deg, distance_m)


def _generate_dense_sensor_specs(
    west_loc: GeoPoint,
    east_loc: GeoPoint,
    radius_m: float,
) -> list[tuple[str, GeoPoint, float]]:
    """Generates a dense jittered sensor array covering both forest halves."""
    rng = random.Random(42)
    east_cols = [float(x) for x in range(-300, 301, int(GRID_STEP_M))]
    north_rows = [float(y) for y in range(-180, 181, int(GRID_STEP_M))]

    specs: list[tuple[str, GeoPoint, float]] = []
    idx = 1
    for north_m in north_rows:
        for east_m in east_cols:
            jitter_e = rng.uniform(-4.0, 4.0)
            jitter_n = rng.uniform(-4.0, 4.0)
            pt = _point_from_offset(
                FOREST_CENTER, east_m + jitter_e, north_m + jitter_n
            )
            in_west = haversine_distance(west_loc, pt) <= radius_m - 5.0
            in_east = haversine_distance(east_loc, pt) <= radius_m - 5.0
            if not (in_west or in_east):
                continue

            battery_pct = round(rng.uniform(72.0, 100.0), 1)
            specs.append((f"sensor_{idx:03d}", pt, battery_pct))
            idx += 1

    return specs


class SimulatedSensorFleet(BaseMQTTNode):
    """Publishes telemetry and motion events for many virtual sensors over one MQTT client."""

    def __init__(
        self,
        specs: list[tuple[str, GeoPoint, float]],
        heartbeat_interval_sec: float = 30.0,
    ) -> None:
        if heartbeat_interval_sec <= 0:
            raise ValueError("heartbeat_interval_sec must be positive")

        self.specs = specs
        self.sensor_locations: dict[str, GeoPoint] = {sid: loc for sid, loc, _ in specs}
        self.sensor_batteries: dict[str, float] = {sid: bat for sid, _, bat in specs}
        self.heartbeat_interval_sec = heartbeat_interval_sec

        self._stop_event = threading.Event()
        self._heartbeat_thread: threading.Thread | None = None

        super().__init__(client_id="simulated_sensor_fleet")

    def on_connected(self) -> None:
        """Announces sensors online, emits initial heartbeats, and starts heartbeat loop."""
        for sensor_id in self.sensor_locations:
            self.publish_json(
                Topics.sensor_status(sensor_id),
                {"state": "online", "sensor_id": sensor_id},
                qos=1,
                retain=True,
            )
        self.publish_all_heartbeats()
        self._start_heartbeat_loop()

    def publish_all_heartbeats(self) -> None:
        """Publishes a heartbeat packet for every simulated sensor."""
        for sensor_id, loc in self.sensor_locations.items():
            heartbeat = SensorHeartbeat(
                sensor_id=sensor_id,
                location=loc,
                battery_pct=self.sensor_batteries[sensor_id],
            )
            self.publish_json(
                Topics.sensor_heartbeat(sensor_id),
                heartbeat.to_json(),
                qos=0,
            )

    def trigger_motion(self, sensor_id: str, confidence: float = 1.0) -> None:
        """Publishes a motion event for the specified simulated sensor."""
        loc = self.sensor_locations[sensor_id]
        event = MotionEvent(
            event_id=str(uuid.uuid4()),
            sensor_id=sensor_id,
            location=loc,
            confidence=confidence,
        )
        self.publish_json(
            Topics.sensor_motion(sensor_id),
            event.to_json(),
            qos=1,
        )

    def _start_heartbeat_loop(self) -> None:
        if self._heartbeat_thread is not None and self._heartbeat_thread.is_alive():
            return

        def _loop() -> None:
            while not self._stop_event.wait(self.heartbeat_interval_sec):
                self.publish_all_heartbeats()

        self._heartbeat_thread = threading.Thread(
            target=_loop,
            name="sim-sensor-fleet-hb",
            daemon=True,
        )
        self._heartbeat_thread.start()

    def stop(self) -> None:
        """Stops the heartbeat loop and disconnects from the broker."""
        self._stop_event.set()
        if self._heartbeat_thread is not None and self._heartbeat_thread.is_alive():
            self._heartbeat_thread.join(timeout=1.0)
        self.disconnect()


@dataclass(frozen=True)
class SimulatedAnimal:
    """Represents an animal moving linearly across the forest at a fixed speed."""

    name: str
    start_xy: tuple[float, float]
    end_xy: tuple[float, float]
    speed_mps: float
    start_delay_sec: float = 0.0
    trigger_radius_m: float = 14.5

    def position_at(self, elapsed_sec: float) -> tuple[float, float] | None:
        """Returns the animal's local (east_m, north_m) position or None if inactive."""
        if elapsed_sec < self.start_delay_sec:
            return None
        dx = self.end_xy[0] - self.start_xy[0]
        dy = self.end_xy[1] - self.start_xy[1]
        total_dist = math.hypot(dx, dy)
        if total_dist <= 0.0:
            return None
        traveled = (elapsed_sec - self.start_delay_sec) * self.speed_mps
        if traveled > total_dist:
            return None
        frac = traveled / total_dist
        return (self.start_xy[0] + dx * frac, self.start_xy[1] + dy * frac)

    @property
    def finish_elapsed_sec(self) -> float:
        """Total wave seconds until this animal finishes crossing."""
        total_dist = math.hypot(
            self.end_xy[0] - self.start_xy[0], self.end_xy[1] - self.start_xy[1]
        )
        return self.start_delay_sec + (total_dist / self.speed_mps)


def _default_animals() -> list[SimulatedAnimal]:
    return [
        SimulatedAnimal(
            name="fast_deer_west",
            start_xy=(-245.0, -135.0),
            end_xy=(-30.0, 125.0),
            speed_mps=14.0,
            start_delay_sec=0.5,
        ),
        SimulatedAnimal(
            name="slow_boar_east",
            start_xy=(250.0, -130.0),
            end_xy=(20.0, 125.0),
            speed_mps=5.5,
            start_delay_sec=1.5,
        ),
        SimulatedAnimal(
            name="passing_fox_north",
            start_xy=(-250.0, 115.0),
            end_xy=(250.0, 115.0),
            speed_mps=9.5,
            start_delay_sec=3.0,
        ),
        SimulatedAnimal(
            name="brisk_wolf_east",
            start_xy=(250.0, 120.0),
            end_xy=(15.0, -120.0),
            speed_mps=12.0,
            start_delay_sec=6.0,
        ),
        SimulatedAnimal(
            name="fast_stag_crossing",
            start_xy=(25.0, -135.0),
            end_xy=(-250.0, 115.0),
            speed_mps=18.0,
            start_delay_sec=9.0,
        ),
    ]


def step_animals(
    animals: list[SimulatedAnimal],
    sensor_offsets: dict[str, tuple[float, float]],
    elapsed_sec: float,
    now_sec: float,
    last_triggered: dict[str, float],
    cooldown_sec: float = 3.0,
) -> list[tuple[str, str]]:
    """Advances animals and returns (animal_name, sensor_id) pairs triggered now."""
    triggers: list[tuple[str, str]] = []
    for animal in animals:
        pos = animal.position_at(elapsed_sec)
        if pos is None:
            continue
        ax, ay = pos
        for sensor_id, (sx, sy) in sensor_offsets.items():
            if now_sec - last_triggered.get(sensor_id, -1e9) < cooldown_sec:
                continue
            if math.hypot(ax - sx, ay - sy) <= animal.trigger_radius_m:
                last_triggered[sensor_id] = now_sec
                triggers.append((animal.name, sensor_id))
    return triggers


def run_demo_simulation() -> None:
    """Starts 1 tracker node (with global web map), 2 warning signs, and 440 sensors."""
    print("\n=== STARTING IOT WILDLIFE MESH SIMULATION ===\n")

    west_loc = _point_from_offset(FOREST_CENTER, -SIGN_OFFSET_X_M, 0.0)
    east_loc = _point_from_offset(FOREST_CENTER, SIGN_OFFSET_X_M, 0.0)

    tracker = MovementTrackerNode(
        tracker_id="forest_main",
        http_port=8080,
        prediction_horizon_sec=10.0,
        min_hits=3,
    )
    sign_west = WarningSignNode(
        sign_id="sign_road_west",
        location=west_loc,
        warning_radius_meters=SIGN_WARNING_RADIUS_M,
        prediction_horizon_sec=10.0,
    )
    sign_east = WarningSignNode(
        sign_id="sign_road_east",
        location=east_loc,
        warning_radius_meters=SIGN_WARNING_RADIUS_M,
        prediction_horizon_sec=10.0,
    )

    tracker.connect()
    sign_west.connect()
    sign_east.connect()

    sensor_specs = _generate_dense_sensor_specs(
        west_loc, east_loc, SENSOR_FIELD_RADIUS_M
    )
    fleet = SimulatedSensorFleet(specs=sensor_specs, heartbeat_interval_sec=30.0)
    fleet.connect()

    sensor_offsets: dict[str, tuple[float, float]] = {
        sensor_id: offset_meters(FOREST_CENTER, loc)
        for sensor_id, loc, _ in sensor_specs
    }
    sensor_ids = [sensor_id for sensor_id, _, _ in sensor_specs]
    west_count = sum(
        1
        for _, loc, _ in sensor_specs
        if haversine_distance(west_loc, loc) <= SENSOR_FIELD_RADIUS_M
    )
    east_count = sum(
        1
        for _, loc, _ in sensor_specs
        if haversine_distance(east_loc, loc) <= SENSOR_FIELD_RADIUS_M
    )

    animals = _default_animals()
    wave_duration_sec = max(a.finish_elapsed_sec for a in animals) + 1.0

    print(
        f"Deployed {len(sensor_specs)} sensors "
        f"(west half: {west_count}, east half: {east_count})."
    )
    print(f"Global live map: http://127.0.0.1:{tracker.http_port}/")
    print(
        f"Warning signs (radius {SIGN_WARNING_RADIUS_M:.0f}m): "
        f"sign_road_west, sign_road_east"
    )
    print("Simulated animals:")
    for animal in animals:
        print(
            f"  - {animal.name}: {animal.speed_mps:.1f} m/s "
            f"(starts at +{animal.start_delay_sec:.1f}s)"
        )
    print("\nRunning continuous simulation waves (Press Ctrl+C to exit)...\n")

    time.sleep(1.5)  # Let MQTT connections and initial heartbeats settle

    rng = random.Random(7)
    dt_sec = 0.2
    sim_clock = 0.0
    last_triggered: dict[str, float] = {}
    last_fp_sec = -10.0

    try:
        wave_num = 1
        while True:
            print(f"--- Wave {wave_num}: animals entering forest ---")
            elapsed = 0.0
            while elapsed <= wave_duration_sec:
                for animal_name, sensor_id in step_animals(
                    animals=animals,
                    sensor_offsets=sensor_offsets,
                    elapsed_sec=elapsed,
                    now_sec=sim_clock,
                    last_triggered=last_triggered,
                ):
                    logger.debug("[%s] triggered %s", animal_name, sensor_id)
                    fleet.trigger_motion(sensor_id)

                # Inject frequent isolated false positives across the dense grid
                if sim_clock - last_fp_sec >= 1.2 and sensor_ids:
                    fp_sensor_id = rng.choice(sensor_ids)
                    if sim_clock - last_triggered.get(fp_sensor_id, -1e9) >= 3.0:
                        last_triggered[fp_sensor_id] = sim_clock
                        fleet.trigger_motion(fp_sensor_id, confidence=0.4)
                    last_fp_sec = sim_clock

                time.sleep(dt_sec)
                elapsed += dt_sec
                sim_clock += dt_sec

            wave_num += 1
            time.sleep(4.0)
            sim_clock += 4.0
    except KeyboardInterrupt:
        print("\n--- Stopping simulation ---")
    finally:
        fleet.stop()
        sign_west.stop()
        sign_east.stop()
        tracker.stop()
        print("Simulation ended cleanly.")


if __name__ == "__main__":
    run_demo_simulation()
