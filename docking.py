"""Docking station model and autonomous docking sequence."""

from __future__ import annotations

from enum import Enum
from typing import Tuple

import numpy as np

from config import DockConfig, Vec3


class DockingPhase(str, Enum):
    APPROACH = "approach"
    HOVER_ABOVE = "hover_above"
    ALIGN = "align"
    DESCEND = "descend"
    DOCKED = "docked"


class DockingStation:
    def __init__(self, config: DockConfig) -> None:
        self.position = np.array(config.position, dtype=float)
        self.velocity = np.array(config.velocity, dtype=float)

    def predict_dock_position(self, time_to_arrival: float) -> np.ndarray:
        return self.position + self.velocity * max(0.0, time_to_arrival)


class DockingController:
    def __init__(self, config: DockConfig, station: DockingStation) -> None:
        self.config = config
        self.station = station
        self.phase = DockingPhase.APPROACH

    def reset(self) -> None:
        self.phase = DockingPhase.APPROACH

    def target_for(self, drone_position: Vec3, speed: float) -> Tuple[np.ndarray, bool]:
        pos = np.array(drone_position, dtype=float)
        predicted = self.station.predict_dock_position(np.linalg.norm(pos - self.station.position) / max(speed, 0.1))
        above = np.array([predicted[0], predicted[1], self.config.approach_altitude], dtype=float)
        landed = np.array([predicted[0], predicted[1], self.config.landed_altitude], dtype=float)
        horizontal_error = np.linalg.norm(pos[:2] - predicted[:2])

        if self.phase == DockingPhase.APPROACH:
            if np.linalg.norm(pos - above) < 0.45:
                self.phase = DockingPhase.HOVER_ABOVE
            return above, False
        if self.phase == DockingPhase.HOVER_ABOVE:
            if horizontal_error < 0.25:
                self.phase = DockingPhase.ALIGN
            return above, False
        if self.phase == DockingPhase.ALIGN:
            if horizontal_error < self.config.align_tolerance:
                self.phase = DockingPhase.DESCEND
            return above, False
        if self.phase == DockingPhase.DESCEND:
            if horizontal_error > 0.18:
                self.phase = DockingPhase.ALIGN
                return above, False
            if pos[2] <= self.config.landed_altitude + 0.04:
                self.phase = DockingPhase.DOCKED
                return landed, True
            return landed, False
        return landed, True
