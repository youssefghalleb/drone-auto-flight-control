"""Drone state, visual model, and waypoint following control."""

from __future__ import annotations

from enum import Enum
from typing import Tuple

import numpy as np
import pybullet as p

from config import DroneConfig, Vec3


class MissionStatus(str, Enum):
    DOCKED = "docked"
    TAKING_OFF = "taking_off"
    SCANNING = "scanning"
    RETURNING_TO_DOCK = "returning_to_dock"
    DOCKING_APPROACH = "docking_approach"
    DOCKING_DESCENT = "docking_descent"
    PAUSED = "paused"
    EMERGENCY_HOVER = "emergency_hover"


class Drone:
    def __init__(self, config: DroneConfig, start_position: Vec3) -> None:
        self.config = config
        self.start_position = np.array(start_position, dtype=float)
        self.position = self.start_position.copy()
        self.velocity = np.zeros(3)
        self.yaw = 0.0
        self.battery = config.battery_capacity
        self.status = MissionStatus.DOCKED
        self.body_id: int | None = None
        self.visual_parts: list[tuple[int, np.ndarray]] = []

    def create_body(self) -> int:
        visual = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.18, 0.18, 0.055], rgbaColor=[0.1, 0.35, 0.9, 1])
        collision = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.18, 0.18, 0.055])
        self.body_id = p.createMultiBody(baseMass=0.8, baseCollisionShapeIndex=collision, baseVisualShapeIndex=visual, basePosition=self.position)
        arm_x = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.42, 0.025, 0.018], rgbaColor=[0.05, 0.05, 0.06, 1])
        arm_y = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.025, 0.42, 0.018], rgbaColor=[0.05, 0.05, 0.06, 1])
        rotor = p.createVisualShape(p.GEOM_CYLINDER, radius=0.09, length=0.018, rgbaColor=[0.02, 0.02, 0.025, 0.85])
        camera = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.055, 0.045, 0.035], rgbaColor=[0.02, 0.02, 0.02, 1])
        self.visual_parts = [
            (p.createMultiBody(baseMass=0, baseVisualShapeIndex=arm_x, basePosition=self.position), np.array([0.0, 0.0, 0.0])),
            (p.createMultiBody(baseMass=0, baseVisualShapeIndex=arm_y, basePosition=self.position), np.array([0.0, 0.0, 0.0])),
            (p.createMultiBody(baseMass=0, baseVisualShapeIndex=rotor, basePosition=self.position), np.array([0.42, 0.42, 0.035])),
            (p.createMultiBody(baseMass=0, baseVisualShapeIndex=rotor, basePosition=self.position), np.array([0.42, -0.42, 0.035])),
            (p.createMultiBody(baseMass=0, baseVisualShapeIndex=rotor, basePosition=self.position), np.array([-0.42, 0.42, 0.035])),
            (p.createMultiBody(baseMass=0, baseVisualShapeIndex=rotor, basePosition=self.position), np.array([-0.42, -0.42, 0.035])),
            (p.createMultiBody(baseMass=0, baseVisualShapeIndex=camera, basePosition=self.position), np.array([0.22, 0.0, -0.025])),
        ]
        return self.body_id

    def reset(self) -> None:
        self.position = self.start_position.copy()
        self.velocity[:] = 0.0
        self.yaw = 0.0
        self.battery = self.config.battery_capacity
        self.status = MissionStatus.DOCKED
        self.sync_body()

    def sync_body(self) -> None:
        if self.body_id is not None:
            orientation = p.getQuaternionFromEuler([0.0, 0.0, self.yaw])
            p.resetBasePositionAndOrientation(
                self.body_id,
                self.position.tolist(),
                orientation,
            )
            rotation = np.array(
                [
                    [np.cos(self.yaw), -np.sin(self.yaw), 0.0],
                    [np.sin(self.yaw), np.cos(self.yaw), 0.0],
                    [0.0, 0.0, 1.0],
                ]
            )
            for visual_id, offset in self.visual_parts:
                part_position = self.position + rotation @ offset
                p.resetBasePositionAndOrientation(visual_id, part_position.tolist(), orientation)

    def desired_velocity_to(self, target: np.ndarray, max_speed: float | None = None, tolerance: float | None = None) -> Tuple[np.ndarray, bool]:
        delta = target - self.position
        distance = np.linalg.norm(delta)
        if distance < (tolerance if tolerance is not None else self.config.waypoint_tolerance):
            return np.zeros(3), True
        speed = min(max_speed or self.config.max_speed, distance * 1.6)
        return delta / max(distance, 1e-6) * speed, False

    def step(self, velocity_command: np.ndarray, dt: float, drain_battery: bool = True) -> None:
        velocity = np.array(velocity_command, dtype=float)
        speed = np.linalg.norm(velocity)
        if speed > self.config.max_speed:
            velocity = velocity / speed * self.config.max_speed
        next_pos = self.position + velocity * dt
        next_pos[2] = float(np.clip(next_pos[2], 0.12, self.config.max_altitude))
        self.velocity = velocity
        self.position = next_pos
        if np.linalg.norm(velocity[:2]) > 0.02:
            self.yaw = float(np.arctan2(velocity[1], velocity[0]))
        if drain_battery:
            self.battery = max(0.0, self.battery - self.config.battery_drain_per_second * dt)
        self.sync_body()
