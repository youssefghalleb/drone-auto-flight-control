"""Run the autonomous indoor surveillance drone simulation."""

from __future__ import annotations

import time
from typing import Optional

import numpy as np
import pybullet as p

from config import FLAGGED_OBJECTS, SimConfig
from detector import MockDetector
from docking import DockingController, DockingStation
from drone import Drone, MissionStatus
from environment import IndoorEnvironment
from logger import MissionLogger
from mission_planner import MissionPlanner
from obstacle_avoidance import ObstacleAvoider
from telemetry import DroneTelemetry, TelemetryBus


class Simulation:
    def __init__(self, gui: bool = True) -> None:
        self.config = SimConfig(gui=gui)
        self.env = IndoorEnvironment(self.config)
        self.drone = Drone(self.config.drone, self.config.start_position)
        self.planner = MissionPlanner(self.config.room, self.config.mission)
        self.avoider = ObstacleAvoider(self.config.avoidance)
        self.detector = MockDetector(self.config.detection, FLAGGED_OBJECTS)
        self.dock_station = DockingStation(self.config.dock)
        self.docking = DockingController(self.config.dock, self.dock_station)
        self.telemetry = TelemetryBus()
        self.log = MissionLogger()
        self.previous_status: Optional[MissionStatus] = None
        self.sim_time = 0.0
        self.completed_report_written = False
        self.last_waypoint_log_index: int | None = None
        self.last_coverage_log = -1
        self.zero_velocity_scan_time = 0.0
        self.warned_early_return = False
        self.last_avoid_state: str | None = None

    def setup(self, start_telemetry: bool = True) -> None:
        self.env.connect()
        self.reset()
        if start_telemetry:
            self.telemetry.start_console_publisher(self.get_telemetry, self.config.mission.telemetry_dt)

    def reset(self) -> None:
        self.env.reset()
        self.drone.create_body()
        self.drone.reset()
        waypoints = self.planner.generate_lawnmower(self.config.drone.scan_altitude)
        self.env.draw_waypoints(waypoints)
        self.detector.reset()
        self.docking.reset()
        self.avoider.reset()
        self.sim_time = 0.0
        self.completed_report_written = False
        self.last_waypoint_log_index = None
        self.last_coverage_log = -1
        self.zero_velocity_scan_time = 0.0
        self.warned_early_return = False
        self.last_avoid_state = None
        self.log.status("Simulation reset. Press S to start mission.")

    def get_telemetry(self) -> DroneTelemetry:
        return DroneTelemetry(
            position=[round(float(v), 3) for v in self.drone.position],
            velocity=[round(float(v), 3) for v in self.drone.velocity],
            yaw=round(float(self.drone.yaw), 3),
            battery=round(float(self.drone.battery), 2),
            mission_status=self.drone.status.value,
            coverage_percent=round(self.planner.coverage_percent, 1),
        )

    def handle_keyboard(self) -> None:
        keys = p.getKeyboardEvents()
        key_map = {
            ord("s"): "START_MISSION",
            ord("S"): "START_MISSION",
            ord("p"): "PAUSE",
            ord("P"): "PAUSE",
            ord("r"): "RETURN_TO_DOCK",
            ord("R"): "RETURN_TO_DOCK",
            ord("e"): "EMERGENCY_HOVER",
            ord("E"): "EMERGENCY_HOVER",
            ord("x"): "RESET_SIMULATION",
            ord("X"): "RESET_SIMULATION",
            ord("c"): "CYCLE_CAMERA",
            ord("C"): "CYCLE_CAMERA",
        }
        for key, command in key_map.items():
            if keys.get(key, 0) & p.KEY_WAS_TRIGGERED:
                if command == "CYCLE_CAMERA":
                    self.env.cycle_camera_mode()
                else:
                    self.telemetry.send_command(command)

    def apply_command(self, command: str) -> None:
        if command == "START_MISSION" and self.drone.status == MissionStatus.DOCKED:
            self.log.start_mission(self.drone.battery)
            self.transition_to(MissionStatus.TAKING_OFF, "START_MISSION command received")
            self.log.status("Mission started.")
        elif command == "PAUSE" and self.drone.status != MissionStatus.DOCKED:
            self.previous_status = self.drone.status
            self.transition_to(MissionStatus.PAUSED, "PAUSE command received")
        elif command == "RESUME" and self.drone.status == MissionStatus.PAUSED:
            self.transition_to(self.previous_status or MissionStatus.SCANNING, "RESUME command received")
        elif command == "RETURN_TO_DOCK":
            if self.planner.current_index == 0 and not self.warned_early_return:
                self.log.warning("Return-to-dock triggered before any waypoint was reached.", self.sim_time)
                self.warned_early_return = True
            self.transition_to(MissionStatus.RETURNING_TO_DOCK, "RETURN_TO_DOCK command received")
            self.docking.reset()
        elif command == "EMERGENCY_HOVER":
            self.previous_status = self.drone.status
            self.transition_to(MissionStatus.EMERGENCY_HOVER, "EMERGENCY_HOVER command received")
        elif command == "RESET_SIMULATION":
            self.reset()

    def mission_target(self) -> tuple[np.ndarray, float]:
        if self.drone.status == MissionStatus.TAKING_OFF:
            target = self.drone.position.copy()
            target[2] = self.config.drone.scan_altitude
            altitude_error = abs(self.drone.position[2] - target[2])
            if altitude_error <= self.config.drone.takeoff_altitude_tolerance:
                self.transition_to(MissionStatus.SCANNING, "scan altitude reached")
                self.log_current_waypoint()
            return target, self.config.drone.max_speed * 0.7
        if self.drone.status == MissionStatus.SCANNING:
            waypoint = self.planner.current_waypoint()
            if not self.planner.waypoints:
                self.log.warning("No waypoints exist; returning to dock.", self.sim_time)
                self.transition_to(MissionStatus.RETURNING_TO_DOCK, "no waypoints")
                self.docking.reset()
                return self.drone.position.copy(), 0.0
            if waypoint is None:
                self.log.warning("Waypoint index is out of range; returning to dock.", self.sim_time)
                self.transition_to(MissionStatus.RETURNING_TO_DOCK, "waypoint index out of range")
                self.docking.reset()
                return self.drone.position.copy(), 0.0
            done = self.planner.update_progress(tuple(self.drone.position))
            if self.planner.last_reached_index is not None:
                print(f"[WAYPOINT] Reached waypoint {self.planner.last_reached_index + 1} / {len(self.planner.waypoints)}")
                coverage = int(self.planner.coverage_percent)
                if coverage != self.last_coverage_log:
                    self.last_coverage_log = coverage
                    print(f"[COVERAGE] {self.planner.coverage_percent:.1f}%")
                self.log_current_waypoint()
            if done:
                self.transition_to(MissionStatus.RETURNING_TO_DOCK, "coverage complete")
                self.docking.reset()
                self.log.status("Coverage complete. Returning to dock.")
                return self.drone.position.copy(), 0.0
            return waypoint, self.config.drone.max_speed
        if self.drone.status in {MissionStatus.RETURNING_TO_DOCK, MissionStatus.DOCKING_APPROACH, MissionStatus.DOCKING_DESCENT}:
            if self.drone.status == MissionStatus.RETURNING_TO_DOCK:
                self.transition_to(MissionStatus.DOCKING_APPROACH, "dock approach started")
            target, docked = self.docking.target_for(tuple(self.drone.position), self.config.drone.docking_speed)
            if self.docking.phase.value == "descend" and self.drone.status != MissionStatus.DOCKING_DESCENT:
                self.transition_to(MissionStatus.DOCKING_DESCENT, "horizontal alignment complete")
            if docked:
                self.transition_to(MissionStatus.DOCKED, "docking complete")
                self.log.status("Docking complete.")
                self.write_report(completed=True, docking_success=True)
            return target, self.config.drone.docking_speed
        return self.drone.position.copy(), 0.0

    def transition_to(self, new_status: MissionStatus, reason: str) -> None:
        if self.drone.status == new_status:
            return
        old_status = self.drone.status
        self.drone.status = new_status
        self.log.add_transition(old_status.value, new_status.value, reason, self.sim_time)

    def log_current_waypoint(self) -> None:
        waypoint = self.planner.current_waypoint()
        total = len(self.planner.waypoints)
        if waypoint is None:
            return
        if self.last_waypoint_log_index != self.planner.current_index:
            self.last_waypoint_log_index = self.planner.current_index
            print(f"[MISSION] Current waypoint: {self.planner.current_index + 1} / {total}")
            print(f"[WAYPOINT] Target: {[round(float(v), 3) for v in waypoint]}")
        self.env.highlight_current_waypoint(waypoint, self.planner.current_index, total)

    def write_report(self, completed: bool, docking_success: bool) -> None:
        if self.completed_report_written:
            return
        self.completed_report_written = True
        self.log.write_report(
            "mission_report.json",
            completed=completed,
            final_state=self.drone.status.value,
            coverage_percentage=self.planner.coverage_percent,
            battery_end=self.drone.battery,
            docking_success=docking_success,
        )

    def step(self) -> None:
        self.handle_keyboard()
        while command := self.telemetry.poll_command():
            self.apply_command(command)

        if self.drone.battery <= self.config.drone.battery_low_threshold and self.drone.status == MissionStatus.SCANNING:
            if self.planner.current_index == 0 and not self.warned_early_return:
                self.log.warning("Battery return-to-dock triggered before any waypoint was reached.", self.sim_time)
                self.warned_early_return = True
            self.transition_to(MissionStatus.RETURNING_TO_DOCK, "battery low")
            self.docking.reset()
            self.log.status("Battery low. Returning to dock.")

        if self.drone.status in {MissionStatus.PAUSED, MissionStatus.EMERGENCY_HOVER, MissionStatus.DOCKED}:
            velocity = np.zeros(3)
        else:
            target, speed = self.mission_target()
            if self.drone.status == MissionStatus.DOCKED:
                velocity = np.zeros(3)
            else:
                tolerance = None
                if self.drone.status == MissionStatus.TAKING_OFF:
                    tolerance = self.config.drone.takeoff_altitude_tolerance
                elif self.drone.status in {MissionStatus.DOCKING_APPROACH, MissionStatus.DOCKING_DESCENT}:
                    tolerance = min(0.04, self.config.dock.align_tolerance / 2.0)
                desired, _ = self.drone.desired_velocity_to(target, speed, tolerance=tolerance)
                if self.drone.status in {MissionStatus.DOCKING_APPROACH, MissionStatus.DOCKING_DESCENT}:
                    velocity = desired
                else:
                    readings = self.avoider.sense(tuple(self.drone.position), self.drone.yaw, desired)
                    velocity, avoid_state = self.avoider.avoid(desired, readings, self.drone.yaw, tuple(self.drone.position), self.config.mission.control_dt)
                    if avoid_state != "clear" and avoid_state != "rejoin_waypoint" and avoid_state != self.last_avoid_state:
                        print(f"[AVOIDANCE] {avoid_state} distances={readings.distances}")
                    self.last_avoid_state = avoid_state
                    if avoid_state == "blocked_timeout":
                        self.transition_to(MissionStatus.EMERGENCY_HOVER, "obstacle avoidance blocked for more than 2 seconds")
                        self.log.warning("Obstacle avoidance blocked movement for more than 2 seconds.", self.sim_time)
                        velocity = np.zeros(3)
                    elif avoid_state.endswith("hover"):
                        self.log.status(f"Obstacle avoidance state: {avoid_state}")

        if self.drone.status == MissionStatus.SCANNING and np.linalg.norm(velocity) < 1e-4:
            self.zero_velocity_scan_time += self.config.mission.control_dt
            if self.zero_velocity_scan_time >= 1.0:
                self.log.warning("Velocity is zero while state is SCANNING.", self.sim_time)
                self.zero_velocity_scan_time = 0.0
        else:
            self.zero_velocity_scan_time = 0.0

        drain_battery = self.drone.status != MissionStatus.DOCKED
        self.drone.step(velocity, self.config.mission.control_dt, drain_battery=drain_battery)
        self.env.draw_path_trail(self.drone.position)
        self.env.update_camera(self.drone.position, self.drone.yaw, self.planner.current_waypoint())
        for alert in self.detector.scan(self.sim_time, tuple(self.drone.position), self.drone.yaw, self.env.occluder_body_ids):
            self.log.add_alert(alert)
            self.env.mark_alert(alert)
        p.stepSimulation()
        self.env.update_moving_obstacles(self.config.mission.control_dt)
        self.sim_time += self.config.mission.control_dt
        time.sleep(self.config.mission.control_dt)

    def run(self) -> None:
        self.setup()
        try:
            while p.isConnected():
                self.step()
        finally:
            self.telemetry.stop()
            p.disconnect()


if __name__ == "__main__":
    Simulation().run()
