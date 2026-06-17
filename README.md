# Autonomous Indoor Surveillance Drone Simulation

Simulation-only local project for a small autonomous surveillance drone operating inside a 10 m x 5 m x 3 m indoor zone. It uses Python, PyBullet, and NumPy to model a drone that takes off from a dock, scans a room, detects simulated anomalies, avoids obstacles, returns home, and docks.

## Run Locally

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install pybullet numpy matplotlib
python main.py
```

On this Mac, PyBullet is installed through conda-forge in the local micromamba environment because PyPI does not publish a compatible macOS wheel:

```bash
cd "/Users/youss/Desktop/repo/flight control"
/usr/local/opt/micromamba/bin/micromamba run -p "/Users/youss/Desktop/repo/flight control/.mamba-env" python setup_check.py
/usr/local/opt/micromamba/bin/micromamba run -p "/Users/youss/Desktop/repo/flight control/.mamba-env" python main.py
```

If pip reports `No matching distribution found for pybullet`, use conda-forge or a Linux Python environment where PyBullet wheels are available.

PyBullet opens a local 3D window. Keyboard controls:

- `S`: start mission
- `P`: pause
- `R`: return to dock
- `E`: emergency hover
- `X`: reset simulation
- `C`: cycle camera mode between smoothed follow, overview, and waypoint views

## Architecture

- `main.py`: simulation loop, keyboard commands, mission state machine
- `config.py`: room, drone, detection, avoidance, dock, obstacle, and anomaly settings
- `environment.py`: PyBullet room, obstacles, dock, flagged objects, waypoints, path trail, alert highlights
- `drone.py`: drone visual body, state, battery, yaw, waypoint following
- `mission_planner.py`: lawnmower waypoint generation and coverage tracking
- `obstacle_avoidance.py`: PyBullet raycast sensors and local avoidance decisions
- `detector.py`: mock anomaly detection using range, camera FOV, confidence, and line of sight
- `docking.py`: fixed-dock MVP with modular moving-dock prediction support
- `telemetry.py`: local queue command interface plus future adapter stubs
- `logger.py`: mission status, alert logging, state transitions, and JSON reports

## Mission Logic

The drone starts docked. Press `S` to take off vertically to the normal scan altitude of 1.8 m. State transitions are printed as `[STATE] ...` lines. The mission planner generates a configurable lawnmower pattern over the 50 square meter room, pushes scan points away from inflated obstacle footprints, keeps the optimized route inside a comfortable room margin, highlights the current target, and updates coverage as the drone reaches scan cells. When coverage completes or battery drops below the configured threshold, the drone switches to return-to-dock.

## Obstacle Avoidance

The avoidance module casts simulated distance sensor rays front, front-left, front-right, left, right, and down using `pybullet.rayTestBatch`. If an obstacle is inside the slow zone, the drone scores candidate sidesteps by ray clearance, progress toward the mission route, wall clearance, and side-switch stability. It creates a temporary avoidance target, moves toward it, then rejoins the original waypoint. If no safe direction is available for more than two seconds, it enters emergency hover and logs the cause.

## Detection Logic

Flagged objects are placed in the scene:

- `intrusion_person`
- `water_leak`
- `suspicious_object`
- `smoke_fire_placeholder`
- `unknown_anomaly`

The mock detector reports an object when it is within range, inside the camera field of view, not blocked by an obstacle raycast, and above the confidence threshold. Confidence is derived from base confidence, distance penalty, angle penalty, and small noise. Detected objects are highlighted and connected to the drone with a short debug line. Alerts print in this format:

```json
{
  "type": "water_leak",
  "position": [x, y, z],
  "confidence": 0.87,
  "timestamp": "...",
  "drone_position": [x, y, z]
}
```

## Docking Logic

The MVP uses a fixed dock. The docking controller navigates above the dock, aligns horizontally, reduces speed, descends vertically, and marks the mission complete once landed.

Moving station support is prepared through `DockingStation.position`, `DockingStation.velocity`, and `predict_dock_position(time_to_arrival)`. The approach planner already uses the predicted dock location, so a later moving-dock version can update station velocity without replacing the controller.

## Telemetry And Commands

`TelemetryBus` publishes drone state every 100 ms:

- position
- velocity
- yaw
- battery
- mission status
- coverage percentage

It accepts these commands:

- `START_MISSION`
- `PAUSE`
- `RESUME`
- `RETURN_TO_DOCK`
- `EMERGENCY_HOVER`
- `RESET_SIMULATION`

The default bus is local and in-process. Future adapter placeholders are defined for WebSocket, MQTT, Bluetooth/BLE, and ZeroMQ. WebSocket is best for a local dashboard, MQTT for smart-home events, Bluetooth for secondary close-range control, and ZeroMQ for high-frequency local robotics telemetry.

## Mission Reports

When the drone docks or the mission ends, the simulator writes `mission_report.json` with mission start/end time, duration, completion status, final state, coverage, battery start/end, alerts, state transitions, warnings, and docking success.

## Hardware Notes

For the current PyBullet simulation, a normal laptop CPU is enough. Use 8 GB RAM minimum and 16 GB for more comfortable development. A GPU is not required unless you add heavy rendering or AI vision. For a future apartment command center, a mini PC or old laptop is the easiest option; a Raspberry Pi is useful as a lightweight MQTT/smart-home hub but weaker for simulation. Future real drone work would need a companion computer such as Raspberry Pi 5 or Jetson, real sensors, safety systems, and a separate robotics stack.

## Future Improvements

- Add ROS 2 nodes for mission, state estimation, perception, and docking
- Replace direct velocity control with PX4 SITL or MAVLink command streams
- Add richer quadrotor dynamics and propeller visuals
- Add camera rendering and real CV models for anomaly detection
- Add moving-person obstacle trajectories
- Expand moving-dock tracking with prediction filters
- Export mission reports with matplotlib charts
- Add replay files for alerts, coverage, and battery history
