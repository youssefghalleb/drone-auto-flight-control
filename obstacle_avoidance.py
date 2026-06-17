"""Raycast-based local obstacle avoidance."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Tuple

import numpy as np
import pybullet as p

from config import AvoidanceConfig, Vec3


@dataclass
class SensorReadings:
    distances: Dict[str, float]
    emergency_hover: bool = False


class ObstacleAvoider:
    def __init__(self, config: AvoidanceConfig) -> None:
        self.config = config
        self.blocked_time = 0.0
        self.local_target: np.ndarray | None = None
        self.previous_velocity = np.zeros(3)
        self.last_direction_name: str | None = None

    def reset(self) -> None:
        self.blocked_time = 0.0
        self.local_target = None
        self.previous_velocity = np.zeros(3)
        self.last_direction_name = None

    def sense(self, position: Vec3, yaw: float, desired_velocity: np.ndarray | None = None) -> SensorReadings:
        origin = np.array(position, dtype=float)
        if desired_velocity is not None and np.linalg.norm(desired_velocity[:2]) > 1e-4:
            heading = self._unit(np.array([desired_velocity[0], desired_velocity[1], 0.0]))
        else:
            heading = np.array([np.cos(yaw), np.sin(yaw), 0.0])
        left = np.array([-heading[1], heading[0], 0.0])
        right = -left
        directions = {
            "front": heading,
            "front_left": self._unit(heading + left),
            "front_right": self._unit(heading + right),
            "left": left,
            "right": right,
            "down": np.array([0.0, 0.0, -1.0]),
        }
        starts = []
        ends = []
        for direction in directions.values():
            start = origin + direction * self.config.ray_origin_offset
            starts.append(start.tolist())
            ends.append((start + direction * self.config.ray_length).tolist())
        hits = p.rayTestBatch(starts, ends)
        distances = {}
        for name, hit, start, end in zip(directions.keys(), hits, starts, ends):
            distances[name] = self.config.ray_length if hit[0] < 0 else hit[2] * self.config.ray_length
            if self.config.debug_rays:
                color = [0.0, 0.9, 0.2] if distances[name] > self.config.slow_distance else [1.0, 0.1, 0.1]
                p.addUserDebugLine(start, end, color, 1, 0.08)
        return SensorReadings(distances, emergency_hover=False)

    def avoid(self, desired_velocity: np.ndarray, readings: SensorReadings, yaw: float, position: Vec3, dt: float) -> Tuple[np.ndarray, str]:
        if readings.emergency_hover:
            return np.zeros(3), "emergency_hover"

        desired_direction = self._direction_from_velocity(desired_velocity, yaw)
        left = np.array([-desired_direction[1], desired_direction[0], 0.0])
        right = -left
        candidate_dirs = {
            "front": desired_direction,
            "front_left": self._unit(desired_direction + left),
            "front_right": self._unit(desired_direction + right),
            "left": left,
            "right": right,
        }

        if self.local_target is not None:
            delta = self.local_target - np.array(position, dtype=float)
            if np.linalg.norm(delta) < self.config.target_reached_radius:
                self.local_target = None
                self.blocked_time = 0.0
                return self._smooth(desired_velocity), "rejoin_waypoint"
            if readings.distances["front"] < self.config.stop_distance * 0.85:
                self.local_target = None
            else:
                velocity = self._unit(delta) * min(self.config.side_step_speed, np.linalg.norm(delta) * 1.5)
                return self._smooth(velocity), "local_avoidance_target"

        front = readings.distances["front"]
        if front > self.config.slow_distance:
            self.blocked_time = 0.0
            self.last_direction_name = None
            return self._smooth(desired_velocity), "clear"

        safe = [(name, readings.distances[name]) for name in candidate_dirs if readings.distances[name] > self.config.stop_distance]
        if front < self.config.stop_distance and not safe:
            self.blocked_time += dt
            if self.blocked_time >= self.config.blocked_timeout_seconds:
                return np.zeros(3), "blocked_timeout"
            return self._smooth(np.zeros(3)), "blocked_hover"

        best_name, _ = max(
            safe,
            key=lambda item: self._score_candidate(
                item[0],
                item[1],
                candidate_dirs[item[0]],
                desired_direction,
                np.array(position, dtype=float),
            ),
        )
        direction = candidate_dirs[best_name]
        if best_name == self.last_direction_name:
            direction = self._unit(direction * 1.2)
        self.last_direction_name = best_name
        self.local_target = self._clamp_room(np.array(position, dtype=float) + direction * self.config.local_target_distance)
        self.local_target[2] = position[2]
        side_velocity = direction * self.config.side_step_speed
        if front < self.config.stop_distance:
            return self._smooth(side_velocity), f"sidestep_{best_name}"
        speed_scale = np.clip((front - self.config.stop_distance) / max(self.config.slow_distance - self.config.stop_distance, 1e-6), 0.25, 0.85)
        blended = desired_velocity * speed_scale + side_velocity * (1.0 - speed_scale)
        return self._smooth(blended), f"slow_avoid_{best_name}"

    def _score_candidate(self, name: str, distance: float, direction: np.ndarray, desired_direction: np.ndarray, position: np.ndarray) -> float:
        progress = float(np.dot(direction, desired_direction))
        hysteresis = 0.15 if name == self.last_direction_name else 0.0
        target = self._clamp_room(position.copy() + direction * self.config.local_target_distance)
        boundary_penalty = self._boundary_penalty(target)
        switch_penalty = self.config.direction_switch_penalty if self._is_opposite_side(name, self.last_direction_name) else 0.0
        return distance + 0.35 * progress + hysteresis - boundary_penalty - switch_penalty

    def _direction_from_velocity(self, desired_velocity: np.ndarray, yaw: float) -> np.ndarray:
        if np.linalg.norm(desired_velocity[:2]) > 1e-4:
            return self._unit(np.array([desired_velocity[0], desired_velocity[1], 0.0]))
        return np.array([np.cos(yaw), np.sin(yaw), 0.0])

    def _smooth(self, velocity: np.ndarray) -> np.ndarray:
        alpha = self.config.velocity_smoothing
        smoothed = self.previous_velocity * (1.0 - alpha) + velocity * alpha
        self.previous_velocity = smoothed
        return smoothed

    def _clamp_room(self, target: np.ndarray) -> np.ndarray:
        margin = self.config.room_margin
        target[0] = float(np.clip(target[0], margin, self.config.room_width - margin))
        target[1] = float(np.clip(target[1], margin, self.config.room_depth - margin))
        return target

    def _boundary_penalty(self, target: np.ndarray) -> float:
        clearance = min(
            target[0],
            self.config.room_width - target[0],
            target[1],
            self.config.room_depth - target[1],
        )
        return max(0.0, self.config.wall_penalty_margin - clearance) * 1.4

    @staticmethod
    def _is_opposite_side(name: str, previous: str | None) -> bool:
        opposites = {
            "left": "right",
            "right": "left",
            "front_left": "front_right",
            "front_right": "front_left",
        }
        return previous is not None and opposites.get(name) == previous

    @staticmethod
    def _unit(vector: np.ndarray) -> np.ndarray:
        norm = np.linalg.norm(vector)
        if norm < 1e-6:
            return np.zeros(3)
        return vector / norm
