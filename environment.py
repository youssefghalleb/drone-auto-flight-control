"""PyBullet world construction for the indoor surveillance mission."""

from __future__ import annotations

from typing import Dict, Iterable, List, Set

import numpy as np
import pybullet as p
import pybullet_data

from config import FLAGGED_OBJECTS, MOVING_OBSTACLE, OBSTACLES, RoomConfig, SimConfig


class IndoorEnvironment:
    def __init__(self, config: SimConfig) -> None:
        self.config = config
        self.client_id: int | None = None
        self.obstacle_body_ids: Set[int] = set()
        self.occluder_body_ids: Set[int] = set()
        self.flagged_body_ids: Dict[int, int] = {}
        self.waypoint_debug_ids: List[int] = []
        self.current_waypoint_debug_id: int | None = None
        self.path_points: List[np.ndarray] = []
        self.moving_obstacle_id: int | None = None
        self._moving_direction = 1.0
        self.camera_modes = ["follow", "overview", "waypoint"]
        self.camera_mode_index = 0
        self.camera_distance = 6.4
        self.camera_yaw = 42.0
        self.camera_pitch = -48.0
        self.camera_target = np.array([4.8, 2.4, 1.2], dtype=float)
        self.floor_debug_ids: List[int] = []

    def connect(self) -> None:
        self.client_id = p.connect(p.GUI if self.config.gui else p.DIRECT)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(*self.config.gravity)
        p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
        p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1)
        p.resetDebugVisualizerCamera(cameraDistance=6.4, cameraYaw=42, cameraPitch=-48, cameraTargetPosition=[4.8, 2.4, 1.2])

    def reset(self) -> None:
        p.resetSimulation()
        p.setGravity(*self.config.gravity)
        self.obstacle_body_ids.clear()
        self.occluder_body_ids.clear()
        self.flagged_body_ids.clear()
        self.waypoint_debug_ids.clear()
        self.current_waypoint_debug_id = None
        self.path_points.clear()
        self.floor_debug_ids.clear()
        self.moving_obstacle_id = None
        self._create_room(self.config.room)
        self._create_dock()
        self._create_obstacles(OBSTACLES)
        if self.config.enable_moving_obstacle:
            self._create_moving_obstacle()
        self._create_flagged_objects(FLAGGED_OBJECTS)

    def _box(self, position, half_extents, color, mass=0.0) -> int:
        visual = p.createVisualShape(p.GEOM_BOX, halfExtents=half_extents, rgbaColor=color)
        collision = p.createCollisionShape(p.GEOM_BOX, halfExtents=half_extents)
        body_id = p.createMultiBody(baseMass=mass, baseCollisionShapeIndex=collision, baseVisualShapeIndex=visual, basePosition=position)
        if mass == 0.0:
            self.occluder_body_ids.add(body_id)
        return body_id

    def _create_room(self, room: RoomConfig) -> None:
        p.loadURDF("plane.urdf")
        floor_visual = p.createVisualShape(p.GEOM_BOX, halfExtents=[room.width / 2, room.depth / 2, 0.006], rgbaColor=[0.88, 0.89, 0.86, 1])
        p.createMultiBody(baseMass=0, baseVisualShapeIndex=floor_visual, basePosition=[room.width / 2, room.depth / 2, 0.003])
        t = room.wall_thickness
        self._box([room.width / 2, -t / 2, room.height / 2], [room.width / 2, t / 2, room.height / 2], [0.62, 0.65, 0.68, 0.72])
        self._box([room.width / 2, room.depth + t / 2, room.height / 2], [room.width / 2, t / 2, room.height / 2], [0.62, 0.65, 0.68, 0.72])
        self._box([-t / 2, room.depth / 2, room.height / 2], [t / 2, room.depth / 2, room.height / 2], [0.62, 0.65, 0.68, 0.72])
        self._box([room.width + t / 2, room.depth / 2, room.height / 2], [t / 2, room.depth / 2, room.height / 2], [0.62, 0.65, 0.68, 0.72])
        for x in np.arange(0, room.width + 0.001, 1.0):
            self.floor_debug_ids.append(p.addUserDebugLine([x, 0, 0.012], [x, room.depth, 0.012], [0.72, 0.74, 0.72], 1, 0))
        for y in np.arange(0, room.depth + 0.001, 1.0):
            self.floor_debug_ids.append(p.addUserDebugLine([0, y, 0.012], [room.width, y, 0.012], [0.72, 0.74, 0.72], 1, 0))

    def _create_dock(self) -> None:
        pos = self.config.dock.position
        self._box(pos, [0.48, 0.34, 0.05], [0.0, 0.62, 0.24, 1])
        self._box([pos[0], pos[1], pos[2] + 0.075], [0.32, 0.2, 0.015], [0.02, 0.95, 0.38, 1])

    def _create_obstacles(self, obstacles: Iterable[Dict]) -> None:
        colors = {
            "storage_box": [0.52, 0.38, 0.24, 1],
            "desk_block": [0.34, 0.29, 0.22, 1],
            "shelf": [0.42, 0.36, 0.3, 1],
            "pillar_a": [0.55, 0.56, 0.58, 1],
            "pillar_b": [0.55, 0.56, 0.58, 1],
        }
        for obstacle in obstacles:
            body_id = self._box(obstacle["position"], obstacle["half_extents"], colors.get(obstacle["name"], [0.45, 0.32, 0.22, 1]))
            self.obstacle_body_ids.add(body_id)
            label_pos = list(obstacle["position"])
            label_pos[2] += obstacle["half_extents"][2] + 0.12
            p.addUserDebugText(obstacle["name"], label_pos, [0.2, 0.18, 0.14], 0.85, 0)

    def _create_moving_obstacle(self) -> None:
        self.moving_obstacle_id = self._box(
            MOVING_OBSTACLE["position"],
            MOVING_OBSTACLE["half_extents"],
            [0.8, 0.18, 0.18, 1],
            mass=0.0,
        )
        self.obstacle_body_ids.add(self.moving_obstacle_id)

    def update_moving_obstacles(self, dt: float) -> None:
        if self.moving_obstacle_id is None:
            return
        position, orientation = p.getBasePositionAndOrientation(self.moving_obstacle_id)
        pos = list(position)
        axis_index = {"x": 0, "y": 1, "z": 2}[MOVING_OBSTACLE["axis"]]
        pos[axis_index] += self._moving_direction * MOVING_OBSTACLE["speed"] * dt
        if pos[axis_index] > MOVING_OBSTACLE["max"]:
            pos[axis_index] = MOVING_OBSTACLE["max"]
            self._moving_direction = -1.0
        elif pos[axis_index] < MOVING_OBSTACLE["min"]:
            pos[axis_index] = MOVING_OBSTACLE["min"]
            self._moving_direction = 1.0
        p.resetBasePositionAndOrientation(self.moving_obstacle_id, pos, orientation)

    def _create_flagged_objects(self, objects: Iterable[Dict]) -> None:
        colors = {
            "intrusion_person": [0.95, 0.2, 0.2, 1],
            "water_leak": [0.1, 0.4, 1.0, 1],
            "suspicious_object": [1.0, 0.85, 0.1, 1],
            "smoke_fire_placeholder": [1.0, 0.35, 0.0, 1],
            "unknown_anomaly": [0.6, 0.2, 0.8, 1],
        }
        for index, obj in enumerate(objects):
            visual = p.createVisualShape(p.GEOM_SPHERE, radius=0.14, rgbaColor=colors.get(obj["type"], [1, 0, 1, 1]))
            self.flagged_body_ids[index] = p.createMultiBody(baseMass=0, baseVisualShapeIndex=visual, basePosition=obj["position"])
            label_pos = [obj["position"][0], obj["position"][1], obj["position"][2] + 0.25]
            p.addUserDebugText(obj["type"], label_pos, colors.get(obj["type"], [1, 0, 1, 1])[:3], 0.8, 0)

    def draw_waypoints(self, waypoints: List[np.ndarray]) -> None:
        for debug_id in self.waypoint_debug_ids:
            p.removeUserDebugItem(debug_id)
        self.waypoint_debug_ids = []
        for a, b in zip(waypoints[:-1], waypoints[1:]):
            self.waypoint_debug_ids.append(p.addUserDebugLine(a.tolist(), b.tolist(), [0.15, 0.45, 0.95], 1, 0))

    def highlight_current_waypoint(self, waypoint: np.ndarray | None, index: int, total: int) -> None:
        if self.current_waypoint_debug_id is not None:
            p.removeUserDebugItem(self.current_waypoint_debug_id)
            self.current_waypoint_debug_id = None
        if waypoint is None:
            return
        label_pos = [float(waypoint[0]), float(waypoint[1]), float(waypoint[2] + 0.18)]
        self.current_waypoint_debug_id = p.addUserDebugText(f"WP {index + 1}/{total}", label_pos, [0.0, 0.1, 1.0], 1.25, 0.35)

    def draw_path_trail(self, position: np.ndarray) -> None:
        if self.path_points and np.linalg.norm(position - self.path_points[-1]) < 0.2:
            return
        if self.path_points:
            p.addUserDebugLine(self.path_points[-1].tolist(), position.tolist(), [0.0, 0.85, 0.85], 2, 0)
        self.path_points.append(position.copy())

    def mark_alert(self, alert: Dict) -> None:
        position = alert["position"]
        top = [position[0], position[1], min(self.config.room.height, position[2] + 0.7)]
        p.addUserDebugLine(position, top, [1.0, 0.0, 0.0], 3, 0)
        p.addUserDebugLine(alert["drone_position"], position, [1.0, 0.0, 0.0], 2, 1.5)
        p.addUserDebugText(alert["type"], top, [1.0, 0.0, 0.0], 1.2, 0)
        object_index = alert.get("_object_index")
        if object_index in self.flagged_body_ids:
            p.changeVisualShape(self.flagged_body_ids[object_index], -1, rgbaColor=[1.0, 0.0, 0.0, 1.0])

    def cycle_camera_mode(self) -> None:
        self.camera_mode_index = (self.camera_mode_index + 1) % len(self.camera_modes)
        print(f"[CAMERA] mode={self.camera_modes[self.camera_mode_index]}")

    def update_camera(self, drone_position: np.ndarray, yaw: float, waypoint: np.ndarray | None) -> None:
        if not self.config.gui:
            return
        mode = self.camera_modes[self.camera_mode_index]
        if mode == "overview":
            desired_distance = self.config.camera.overview_distance
            desired_yaw = 45.0
            desired_pitch = -58.0
            desired_target = np.array([5.0, 2.5, 1.05], dtype=float)
        elif mode == "waypoint" and waypoint is not None:
            target = (drone_position + waypoint) / 2.0
            desired_distance = self.config.camera.waypoint_distance
            desired_yaw = np.degrees(yaw) + 35
            desired_pitch = -38.0
            desired_target = target
        else:
            desired_distance = self.config.camera.follow_distance
            desired_yaw = np.degrees(yaw) + 145
            desired_pitch = -28.0
            desired_target = drone_position + np.array([0.45 * np.cos(yaw), 0.45 * np.sin(yaw), 0.18])
        self._apply_smooth_camera(desired_distance, desired_yaw, desired_pitch, desired_target)

    def _apply_smooth_camera(self, desired_distance: float, desired_yaw: float, desired_pitch: float, desired_target: np.ndarray) -> None:
        alpha = self.config.camera.smoothing
        yaw_delta = ((desired_yaw - self.camera_yaw + 180.0) % 360.0) - 180.0
        self.camera_yaw += yaw_delta * alpha
        self.camera_pitch += (desired_pitch - self.camera_pitch) * alpha
        self.camera_distance += (desired_distance - self.camera_distance) * alpha
        self.camera_target = self.camera_target * (1.0 - alpha) + desired_target * alpha
        p.resetDebugVisualizerCamera(
            cameraDistance=float(self.camera_distance),
            cameraYaw=float(self.camera_yaw),
            cameraPitch=float(self.camera_pitch),
            cameraTargetPosition=self.camera_target.tolist(),
        )
