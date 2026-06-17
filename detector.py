"""Mock anomaly detector with range, field-of-view, and line-of-sight checks."""

from __future__ import annotations

import math
import random
from typing import Dict, Iterable, List, Set

import numpy as np
import pybullet as p

from config import DetectionConfig, Vec3
from logger import utc_now_iso


class MockDetector:
    def __init__(self, config: DetectionConfig, flagged_objects: Iterable[Dict]) -> None:
        self.config = config
        self.flagged_objects = list(flagged_objects)
        self.detected: Set[int] = set()
        self._last_scan = 0.0

    def reset(self) -> None:
        self.detected.clear()
        self._last_scan = 0.0

    def scan(self, sim_time: float, drone_position: Vec3, yaw: float, obstacle_body_ids: Set[int]) -> List[Dict]:
        if sim_time - self._last_scan < self.config.scan_period_seconds:
            return []
        self._last_scan = sim_time
        alerts: List[Dict] = []
        origin = np.array(drone_position, dtype=float)
        forward = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        half_fov = math.radians(self.config.fov_degrees / 2.0)

        for index, obj in enumerate(self.flagged_objects):
            if index in self.detected:
                continue
            target = np.array(obj["position"], dtype=float)
            delta = target - origin
            distance = np.linalg.norm(delta)
            if distance > self.config.range_m:
                continue
            flat = delta.copy()
            flat[2] = 0.0
            angle = 0.0
            if np.linalg.norm(flat) > 1e-6:
                angle = math.acos(float(np.clip(np.dot(flat / np.linalg.norm(flat), forward), -1.0, 1.0)))
                if angle > half_fov:
                    continue
            hit = p.rayTest(origin.tolist(), target.tolist())[0]
            if hit[0] >= 0 and hit[0] in obstacle_body_ids:
                continue
            distance_penalty = 0.18 * (distance / max(self.config.range_m, 1e-6))
            angle_penalty = 0.14 * (angle / max(half_fov, 1e-6))
            confidence = float(np.clip(obj["confidence"] - distance_penalty - angle_penalty + random.uniform(-0.025, 0.025), 0.0, 0.99))
            if confidence < self.config.confidence_threshold:
                continue
            self.detected.add(index)
            alerts.append(
                {
                    "_object_index": index,
                    "type": obj["type"],
                    "position": [round(float(v), 3) for v in target],
                    "confidence": round(confidence, 2),
                    "timestamp": utc_now_iso(),
                    "drone_position": [round(float(v), 3) for v in origin],
                }
            )
        return alerts
