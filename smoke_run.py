"""Headless PyBullet smoke run for CI/container verification."""

from __future__ import annotations

import main as sim_main
from main import Simulation


def main() -> None:
    sim_main.time.sleep = lambda _dt: None
    sim = Simulation(gui=False)
    sim.setup(start_telemetry=False)
    sim.telemetry.send_command("START_MISSION")
    max_steps = 7000
    for _ in range(max_steps):
        sim.step()
        if sim.drone.status.value == "scanning" and sim.planner.current_index >= 5:
            break
    telemetry = sim.get_telemetry()
    sim.telemetry.stop()
    reached = sim.planner.current_index
    if telemetry.mission_status != "scanning" or reached < 5:
        raise SystemExit(f"SMOKE_FAIL status={telemetry.mission_status} reached={reached} pos={telemetry.position}")
    print(
        "SMOKE_OK",
        telemetry.mission_status,
        telemetry.position,
        f"reached_waypoints={reached}",
        f"battery={telemetry.battery}",
        f"coverage={telemetry.coverage_percent}",
    )


if __name__ == "__main__":
    main()
