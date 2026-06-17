"""Mission waypoint generation and coverage tracking."""

from __future__ import annotations

from typing import List, Sequence, Tuple

import numpy as np

from config import MissionConfig, OBSTACLES, RoomConfig, Vec3


class MissionPlanner:
    def __init__(self, room: RoomConfig, mission: MissionConfig) -> None:
        self.room = room
        self.config = mission
        self.waypoints: List[np.ndarray] = []
        self.current_index = 0
        self.visited: set[int] = set()
        self.last_reached_index: int | None = None

    def generate_lawnmower(self, altitude: float) -> List[np.ndarray]:
        margin = self.config.path_margin
        xs = np.arange(margin, self.room.width - margin + 0.001, self.config.waypoint_spacing)
        y_values = np.arange(margin, self.room.depth - margin + 0.001, self.config.waypoint_spacing)
        waypoints: List[np.ndarray] = []
        for row, y in enumerate(y_values):
            row_xs: Sequence[float] = xs if row % 2 == 0 else xs[::-1]
            for x in row_xs:
                point = self._push_clear_of_obstacles(np.array([x, y, altitude], dtype=float))
                if not waypoints or np.linalg.norm(point - waypoints[-1]) > self.config.coverage_radius * 0.35:
                    waypoints.append(point)
        self.waypoints = self._smooth_short_segments(waypoints)
        self.current_index = 0
        self.visited.clear()
        self.last_reached_index = None
        self.validate_waypoints(altitude)
        return self.waypoints

    def _push_clear_of_obstacles(self, point: np.ndarray) -> np.ndarray:
        adjusted = point.copy()
        for obstacle in OBSTACLES:
            pos = np.array(obstacle["position"], dtype=float)
            half = np.array(obstacle["half_extents"], dtype=float)
            min_xy = pos[:2] - half[:2] - self.config.obstacle_clearance
            max_xy = pos[:2] + half[:2] + self.config.obstacle_clearance
            if min_xy[0] <= adjusted[0] <= max_xy[0] and min_xy[1] <= adjusted[1] <= max_xy[1]:
                adjusted = self._best_clear_point(adjusted, min_xy, max_xy)
        adjusted[0] = float(np.clip(adjusted[0], self.config.path_margin, self.room.width - self.config.path_margin))
        adjusted[1] = float(np.clip(adjusted[1], self.config.path_margin, self.room.depth - self.config.path_margin))
        return adjusted

    def _best_clear_point(self, point: np.ndarray, min_xy: np.ndarray, max_xy: np.ndarray) -> np.ndarray:
        candidates = [
            np.array([min_xy[0], point[1], point[2]], dtype=float),
            np.array([max_xy[0], point[1], point[2]], dtype=float),
            np.array([point[0], min_xy[1], point[2]], dtype=float),
            np.array([point[0], max_xy[1], point[2]], dtype=float),
        ]
        viable: List[np.ndarray] = []
        for candidate in candidates:
            candidate[0] = float(np.clip(candidate[0], self.config.path_margin, self.room.width - self.config.path_margin))
            candidate[1] = float(np.clip(candidate[1], self.config.path_margin, self.room.depth - self.config.path_margin))
            if not self._inside_inflated_obstacle(candidate):
                viable.append(candidate)
        if not viable:
            return point
        return min(viable, key=lambda candidate: self._clear_point_score(point, candidate))

    def _inside_inflated_obstacle(self, point: np.ndarray) -> bool:
        for obstacle in OBSTACLES:
            pos = np.array(obstacle["position"], dtype=float)
            half = np.array(obstacle["half_extents"], dtype=float)
            min_xy = pos[:2] - half[:2] - self.config.obstacle_clearance
            max_xy = pos[:2] + half[:2] + self.config.obstacle_clearance
            if min_xy[0] <= point[0] <= max_xy[0] and min_xy[1] <= point[1] <= max_xy[1]:
                return True
        return False

    def _clear_point_score(self, original: np.ndarray, candidate: np.ndarray) -> float:
        boundary_clearance = min(
            candidate[0] - self.config.path_margin,
            self.room.width - self.config.path_margin - candidate[0],
            candidate[1] - self.config.path_margin,
            self.room.depth - self.config.path_margin - candidate[1],
        )
        boundary_penalty = max(0.0, self.config.obstacle_clearance - boundary_clearance) * 4.0
        return float(np.linalg.norm(candidate[:2] - original[:2]) + boundary_penalty)

    def _smooth_short_segments(self, waypoints: List[np.ndarray]) -> List[np.ndarray]:
        if len(waypoints) < 3:
            return waypoints
        smoothed = [waypoints[0]]
        min_segment = self.config.coverage_radius * 0.45
        for waypoint in waypoints[1:]:
            if np.linalg.norm(waypoint - smoothed[-1]) >= min_segment:
                smoothed.append(waypoint)
        return smoothed

    def validate_waypoints(self, altitude: float) -> None:
        for waypoint in self.waypoints:
            x, y, z = waypoint
            if not (0.0 <= x <= self.room.width and 0.0 <= y <= self.room.depth):
                raise ValueError(f"Waypoint outside room bounds: {waypoint.tolist()}")
            if not np.isclose(z, altitude):
                raise ValueError(f"Waypoint altitude mismatch: {waypoint.tolist()}")

    def current_waypoint(self) -> np.ndarray | None:
        if self.current_index >= len(self.waypoints):
            return None
        return self.waypoints[self.current_index]

    def update_progress(self, position: Vec3) -> bool:
        waypoint = self.current_waypoint()
        self.last_reached_index = None
        if waypoint is None:
            return True
        if np.linalg.norm(np.array(position) - waypoint) <= self.config.coverage_radius:
            self.visited.add(self.current_index)
        if np.linalg.norm(np.array(position) - waypoint) <= 0.25:
            self.last_reached_index = self.current_index
            self.current_index += 1
        return self.current_index >= len(self.waypoints)

    @property
    def coverage_percent(self) -> float:
        if not self.waypoints:
            return 0.0
        return 100.0 * len(self.visited) / len(self.waypoints)
