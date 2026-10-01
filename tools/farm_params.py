#!/usr/bin/env python3
"""
farm_params.py : the farm demo's parameters, read from the same YAML files
farm.launch.py loads, so offline checks test exactly what the robot runs.

    from farm_params import detector, mission
    P = detector("red")          # stem_detector parameters
    M = mission("red")           # mission.yaml + mission_red.yaml, merged
"""

from __future__ import annotations

import os

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CFG = os.path.join(ROOT, "src", "hexapod_bringup", "config", "farm")
TARGETS = {"red": ("detector_red.yaml", "mission_red.yaml"),
           "yellow": ("detector_yellow.yaml", "mission_yellow.yaml")}


def load(name: str) -> dict:
    """{node_name: {param: value}} from one file."""
    with open(os.path.join(CFG, name)) as f:
        d = yaml.safe_load(f) or {}
    return {node: (body or {}).get("ros__parameters", {})
            for node, body in d.items()}


def detector(target: str = "red") -> dict:
    return dict(load(TARGETS[target][0])["stem_detector"])


def mission(target: str = "red") -> dict:
    return {**load("mission.yaml")["stem_mission"],
            **load(TARGETS[target][1])["stem_mission"]}


def files() -> list[str]:
    return sorted(f for f in os.listdir(CFG) if f.endswith(".yaml"))
