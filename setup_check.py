"""Check local dependencies and explain the PyBullet wheel situation."""

from __future__ import annotations

import importlib.util
import platform
import sys


def status(name: str) -> str:
    return "ok" if importlib.util.find_spec(name) else "missing"


def main() -> int:
    print(f"python: {sys.version.split()[0]} ({platform.machine()} {platform.system()})")
    print(f"numpy: {status('numpy')}")
    print(f"matplotlib: {status('matplotlib')}")
    print(f"pybullet: {status('pybullet')}")
    if not importlib.util.find_spec("pybullet"):
        print()
        print("PyBullet is not installed in this interpreter.")
        print("Use a Python environment with a compatible PyBullet wheel, or install through conda-forge.")
        print("Current pip wheel-only command:")
        print("  python -m pip install --only-binary=:all: pybullet")
        print("If pip says 'No matching distribution found', this macOS/Python/CPU combo has no wheel.")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
