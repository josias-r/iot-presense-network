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
    """Represents an animal moving linearly across the forest on a looping cycle."""

    name: str
    start_xy: tuple[float, float]
    end_xy: tuple[float, float]
    speed_mps: float
    start_delay_sec: float = 0.0
    respawn_pause_sec: float = 10.0
    trigger_radius_m: float = 14.5

    @property
    def crossing_duration_sec(self) -> float:
        total_dist = math.hypot(
            self.end_xy[0] - self.start_xy[0], self.end_xy[1] - self.start_xy[1]
        )
        return total_dist / self.speed_mps

    def position_in_cycle(self, sim_clock: float) -> tuple[float, float] | None:
        """Returns the animal's local (east_m, north_m) position on its repeating cycle."""
        if sim_clock < self.start_delay_sec:
            return None

        cycle_sec = self.crossing_duration_sec + self.respawn_pause_sec
        local_t = (sim_clock - self.start_delay_sec) % cycle_sec
        crossing_sec = self.crossing_duration_sec
        if local_t > crossing_sec or crossing_sec <= 0.0:
            return None

        frac = local_t / crossing_sec
        return (
            self.start_xy[0] + (self.end_xy[0] - self.start_xy[0]) * frac,
            self.start_xy[1] + (self.end_xy[1] - self.start_xy[1]) * frac,
        )


def _default_animals() -> list[SimulatedAnimal]:
    return [
        SimulatedAnimal(
            name="walking_boar_east",
            start_xy=(230.0, -110.0),
            end_xy=(40.0, 100.0),
            speed_mps=1.8,
            start_delay_sec=1.0,
            respawn_pause_sec=8.0,
        ),
        SimulatedAnimal(
            name="trotting_fox_north",
            start_xy=(-240.0, 115.0),
            end_xy=(240.0, 115.0),
            speed_mps=3.5,
            start_delay_sec=2.0,
            respawn_pause_sec=10.0,
        ),
        SimulatedAnimal(
            name="trotting_wolf_east",
            start_xy=(245.0, 115.0),
            end_xy=(15.0, -115.0),
            speed_mps=4.8,
            start_delay_sec=5.0,
            respawn_pause_sec=10.0,
        ),
        SimulatedAnimal(
            name="running_deer_west",
            start_xy=(-245.0, -135.0),
            end_xy=(-30.0, 125.0),
            speed_mps=7.5,
            start_delay_sec=0.5,
            respawn_pause_sec=9.0,
        ),
        SimulatedAnimal(
            name="sprinting_stag_crossing",
            start_xy=(25.0, -135.0),
            end_xy=(-250.0, 115.0),
            speed_mps=11.5,
            start_delay_sec=8.0,
            respawn_pause_sec=12.0,
        ),
    ]


def step_animals(
    animals: list[SimulatedAnimal],
    sensor_offsets: dict[str, tuple[float, float]],
    sim_clock: float,
    last_triggered: dict[str, float],
    inside_sensors: dict[str, set[str]],
    cooldown_sec: float = 2.5,
) -> list[tuple[str, str]]:
    """Triggers sensors only upon animal entry into a sensor footprint."""
    triggers: list[tuple[str, str]] = []
    for animal in animals:
        currently_inside = inside_sensors.setdefault(animal.name, set())
        pos = animal.position_in_cycle(sim_clock)
        if pos is None:
            currently_inside.clear()
            continue

        ax, ay = pos
        now_inside: set[str] = set()
        for sensor_id, (sx, sy) in sensor_offsets.items():
            if math.hypot(ax - sx, ay - sy) <= animal.trigger_radius_m:
                now_inside.add(sensor_id)
                if (
                    sensor_id not in currently_inside
                    and sim_clock - last_triggered.get(sensor_id, -1e9) >= cooldown_sec
                ):
                    last_triggered[sensor_id] = sim_clock
                    triggers.append((animal.name, sensor_id))

        currently_inside.clear()
        currently_inside.update(now_inside)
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

    print(
        f"Deployed {len(sensor_specs)} sensors "
        f"(west half: {west_count}, east half: {east_count})."
    )
    print(f"Global live map: http://127.0.0.1:{tracker.http_port}/")
    print(
        f"Warning signs (radius {SIGN_WARNING_RADIUS_M:.0f}m): "
        "sign_road_west, sign_road_east"
    )
    print("Simulated wildlife:")
    for animal in animals:
        kmh = animal.speed_mps * 3.6
        print(
            f"  - {animal.name}: {animal.speed_mps:.1f} m/s ({kmh:.1f} km/h) "
            f"[starts +{animal.start_delay_sec:.1f}s]"
        )
    print("\nRunning continuous wildlife simulation (Press Ctrl+C to exit)...\n")

    time.sleep(1.5)  # Let MQTT connections and initial heartbeats settle

    rng = random.Random(7)
    dt_sec = 0.2
    sim_clock = 0.0
    last_triggered: dict[str, float] = {}
    inside_sensors: dict[str, set[str]] = {}
    last_fp_sec = -10.0

    try:
        while True:
            for animal_name, sensor_id in step_animals(
                animals=animals,
                sensor_offsets=sensor_offsets,
                sim_clock=sim_clock,
                last_triggered=last_triggered,
                inside_sensors=inside_sensors,
            ):
                logger.debug("[%s] triggered %s", animal_name, sensor_id)
                fleet.trigger_motion(sensor_id)

            # Inject occasional isolated false positives across the dense grid
            if sim_clock - last_fp_sec >= 2.5 and sensor_ids:
                fp_sensor_id = rng.choice(sensor_ids)
                if sim_clock - last_triggered.get(fp_sensor_id, -1e9) >= 3.0:
                    last_triggered[fp_sensor_id] = sim_clock
                    fleet.trigger_motion(fp_sensor_id, confidence=0.4)
                last_fp_sec = sim_clock

            time.sleep(dt_sec)
            sim_clock += dt_sec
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
