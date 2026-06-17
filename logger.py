"""Mission logging helpers for simulation events, alerts, and reports."""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, List, Optional


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


class MissionLogger:
    def __init__(self) -> None:
        self.alerts: List[Dict] = []
        self.state_transitions: List[Dict] = []
        self.warnings: List[Dict] = []
        self.mission_start: Optional[str] = None
        self.mission_end: Optional[str] = None
        self.battery_start: Optional[float] = None

    def add_alert(self, alert: Dict) -> None:
        self.alerts.append(alert)
        public_alert = {k: v for k, v in alert.items() if not k.startswith("_")}
        print("ALERT", json.dumps(public_alert, sort_keys=True))

    def start_mission(self, battery: float) -> None:
        self.mission_start = utc_now_iso()
        self.mission_end = None
        self.battery_start = battery
        self.alerts.clear()
        self.state_transitions.clear()
        self.warnings.clear()

    def add_transition(self, old_state: str, new_state: str, reason: str, sim_time: float) -> None:
        transition = {
            "timestamp": utc_now_iso(),
            "sim_time": round(sim_time, 3),
            "from": old_state,
            "to": new_state,
            "reason": reason,
        }
        self.state_transitions.append(transition)
        print(f"[STATE] {old_state.upper()} -> {new_state.upper()} ({reason})")

    def warning(self, message: str, sim_time: float) -> None:
        warning = {"timestamp": utc_now_iso(), "sim_time": round(sim_time, 3), "message": message}
        self.warnings.append(warning)
        print(f"[WARN] {message}")

    def status(self, message: str) -> None:
        print(f"[{utc_now_iso()}] {message}")

    def write_report(
        self,
        path: str,
        completed: bool,
        final_state: str,
        coverage_percentage: float,
        battery_end: float,
        docking_success: bool,
    ) -> None:
        self.mission_end = utc_now_iso()
        start = datetime.fromisoformat(self.mission_start) if self.mission_start else None
        end = datetime.fromisoformat(self.mission_end)
        duration = (end - start).total_seconds() if start else 0.0
        report = {
            "mission_start": self.mission_start,
            "mission_end": self.mission_end,
            "duration_seconds": round(duration, 2),
            "completed": completed,
            "final_state": final_state,
            "coverage_percentage": round(coverage_percentage, 1),
            "battery_start": round(self.battery_start or 0.0, 2),
            "battery_end": round(battery_end, 2),
            "alerts": [{k: v for k, v in alert.items() if not k.startswith("_")} for alert in self.alerts],
            "state_transitions": self.state_transitions,
            "warnings": self.warnings,
            "docking_success": docking_success,
        }
        Path(path).write_text(json.dumps(report, indent=2, sort_keys=True), encoding="utf-8")
        print(f"[REPORT] Wrote {path}")
