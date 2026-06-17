"""Configuration for the indoor autonomous surveillance drone simulation."""

from dataclasses import dataclass, field
from typing import Dict, List, Tuple


Vec3 = Tuple[float, float, float]


@dataclass(frozen=True)
class RoomConfig:
    width: float = 10.0
    depth: float = 5.0
    height: float = 3.0
    wall_thickness: float = 0.08


@dataclass(frozen=True)
class DroneConfig:
    max_altitude: float = 2.7
    min_safe_altitude: float = 0.5
    scan_altitude: float = 1.8
    max_speed: float = 1.25
    docking_speed: float = 0.35
    waypoint_tolerance: float = 0.22
    takeoff_altitude_tolerance: float = 0.05
    battery_capacity: float = 100.0
    battery_drain_per_second: float = 0.42
    battery_low_threshold: float = 24.0


@dataclass(frozen=True)
class MissionConfig:
    waypoint_spacing: float = 1.0
    control_dt: float = 1.0 / 60.0
    telemetry_dt: float = 0.1
    coverage_radius: float = 0.65
    path_trail_interval: float = 0.35
    obstacle_clearance: float = 0.55
    path_margin: float = 0.85


@dataclass(frozen=True)
class AvoidanceConfig:
    ray_length: float = 1.45
    stop_distance: float = 0.42
    slow_distance: float = 0.85
    side_step_speed: float = 0.75
    emergency_clearance: float = 0.33
    ray_origin_offset: float = 0.28
    local_target_distance: float = 0.75
    blocked_timeout_seconds: float = 2.0
    debug_rays: bool = True
    velocity_smoothing: float = 0.28
    target_reached_radius: float = 0.18
    room_margin: float = 0.55
    room_width: float = 10.0
    room_depth: float = 5.0
    wall_penalty_margin: float = 0.85
    direction_switch_penalty: float = 0.35


@dataclass(frozen=True)
class CameraConfig:
    smoothing: float = 0.11
    follow_distance: float = 3.6
    overview_distance: float = 7.6
    waypoint_distance: float = 4.8


@dataclass(frozen=True)
class DetectionConfig:
    range_m: float = 2.2
    fov_degrees: float = 85.0
    confidence_threshold: float = 0.62
    scan_period_seconds: float = 0.35


@dataclass(frozen=True)
class DockConfig:
    position: Vec3 = (0.75, 0.75, 0.08)
    velocity: Vec3 = (0.0, 0.0, 0.0)
    approach_altitude: float = 1.35
    align_tolerance: float = 0.09
    landed_altitude: float = 0.18


@dataclass(frozen=True)
class SimConfig:
    room: RoomConfig = field(default_factory=RoomConfig)
    drone: DroneConfig = field(default_factory=DroneConfig)
    mission: MissionConfig = field(default_factory=MissionConfig)
    avoidance: AvoidanceConfig = field(default_factory=AvoidanceConfig)
    camera: CameraConfig = field(default_factory=CameraConfig)
    detection: DetectionConfig = field(default_factory=DetectionConfig)
    dock: DockConfig = field(default_factory=DockConfig)
    start_position: Vec3 = (0.75, 0.75, 0.22)
    gravity: Vec3 = (0.0, 0.0, -9.81)
    gui: bool = True
    enable_moving_obstacle: bool = True


OBSTACLES: List[Dict] = [
    {"name": "storage_box", "position": (3.0, 1.0, 0.45), "half_extents": (0.55, 0.45, 0.45)},
    {"name": "desk_block", "position": (5.8, 3.9, 0.45), "half_extents": (0.95, 0.35, 0.45)},
    {"name": "shelf", "position": (8.4, 1.25, 0.75), "half_extents": (0.35, 0.85, 0.75)},
    {"name": "pillar_a", "position": (4.4, 2.55, 1.2), "half_extents": (0.22, 0.22, 1.2)},
    {"name": "pillar_b", "position": (7.25, 2.45, 1.2), "half_extents": (0.22, 0.22, 1.2)},
]


FLAGGED_OBJECTS: List[Dict] = [
    {"type": "intrusion_person", "position": (8.6, 4.1, 0.9), "confidence": 0.91},
    {"type": "water_leak", "position": (2.2, 4.3, 0.03), "confidence": 0.87},
    {"type": "suspicious_object", "position": (6.7, 0.85, 0.25), "confidence": 0.76},
    {"type": "smoke_fire_placeholder", "position": (4.7, 3.2, 1.15), "confidence": 0.69},
    {"type": "unknown_anomaly", "position": (1.4, 2.3, 0.5), "confidence": 0.64},
]


MOVING_OBSTACLE: Dict = {
    "name": "walking_person_proxy",
    "position": (5.0, 0.9, 0.85),
    "half_extents": (0.18, 0.18, 0.85),
    "axis": "y",
    "min": 0.8,
    "max": 4.2,
    "speed": 0.45,
}
