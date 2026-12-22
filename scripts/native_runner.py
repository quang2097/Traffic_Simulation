"""Locate the Native runner produced by the configured CMake build."""
import os
from pathlib import Path


def native_runner_path(project_root):
    build = Path(project_root).resolve() / "build"
    cache = build / "CMakeCache.txt"
    configurations = []
    if cache.is_file():
        for line in cache.read_text(encoding="utf-8-sig").splitlines():
            if line.startswith("CMAKE_CONFIGURATION_TYPES:"):
                configurations = line.split("=", 1)[1].split(";")
                break
    # Visual Studio and Ninja Multi-Config place executables below Release/.
    # Never choose an old root-level executable left by a previous generator.
    if any(configurations):
        if "Release" not in configurations:
            raise FileNotFoundError("Configure the Native build with a Release configuration first")
        build = build / "Release"
    binary = build / ("traffic_training.exe" if os.name == "nt" else "traffic_training")
    if not binary.is_file():
        raise FileNotFoundError(f"Native runner not found: {binary}. Build traffic_training with --config Release first")
    return binary
