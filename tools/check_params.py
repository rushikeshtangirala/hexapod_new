#!/usr/bin/env python3
"""
check_params.py : every YAML parameter exists in its node, with the right type.

    python3 tools/check_params.py

Two ROS 2 behaviours make a wrong parameter file dangerous:

  * A key the node never declares is IGNORED, silently. A typo such as
    spray_reatch: 0.60 leaves the default in force and nothing says so.
  * A value whose type differs from the declaration kills the node at
    startup (InvalidParameterTypeException): 12 is an int, 12.0 a float.

This reads the declare_parameter calls out of each node's source and checks
config/farm/*.yaml against them. No ROS needed.
"""

from __future__ import annotations

import ast
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import farm_params  # noqa: E402

NODES = {
    "stem_detector": "src/hexapod_vision/hexapod_vision/stem_detector.py",
    "stem_mission": "src/hexapod_vision/hexapod_vision/stem_mission.py",
    "weed_mapper": "src/hexapod_vision/hexapod_vision/weed_mapper.py",
    "hexapod_body_driver": "src/hexapod_gait/hexapod_gait/body_driver.py",
    "leg_odometry": "src/hexapod_gait/hexapod_gait/leg_odometry.py",
}
UNKNOWN = "unknown"


def kind(node) -> str:
    """Type of a declare_parameter default, from its AST."""
    try:
        v = ast.literal_eval(node)
        if isinstance(v, bool):
            return "bool"
        if isinstance(v, int):
            return "int"
        if isinstance(v, float):
            return "float"
        if isinstance(v, str):
            return "str"
        if isinstance(v, list):
            return "float[]" if all(isinstance(x, float) for x in v) else UNKNOWN
    except Exception:
        pass
    src = ast.unparse(node)
    if src.endswith("DOUBLE_ARRAY"):
        return "float[]"
    if isinstance(node, ast.BinOp) and any(
            isinstance(n, ast.Constant) and isinstance(n.value, float)
            for n in ast.walk(node)):
        return "float"
    return UNKNOWN


def declarations(path: str) -> dict:
    tree = ast.parse(open(os.path.join(ROOT, path)).read())
    out = {}
    for n in ast.walk(tree):
        if not isinstance(n, ast.Call) or len(n.args) < 2:
            continue
        f = n.func
        name = f.attr if isinstance(f, ast.Attribute) else \
            f.id if isinstance(f, ast.Name) else ""
        if name not in ("declare_parameter", "d"):
            continue
        if isinstance(n.args[0], ast.Constant) and isinstance(n.args[0].value, str):
            out[n.args[0].value] = kind(n.args[1])
    return out


def kind_of_value(v) -> str:
    if isinstance(v, bool):
        return "bool"
    if isinstance(v, int):
        return "int"
    if isinstance(v, float):
        return "float"
    if isinstance(v, str):
        return "str"
    if isinstance(v, list):
        return "float[]" if all(isinstance(x, float) for x in v) else \
            "mixed list (write every number with a decimal point)"
    return type(v).__name__


def main() -> int:
    failed = 0
    decl = {n: declarations(p) for n, p in NODES.items()}
    for fname in farm_params.files():
        print(f"config/farm/{fname}")
        for node, params in farm_params.load(fname).items():
            if node not in decl:
                print(f"  FAIL  node '{node}' is not one this checker knows; "
                      f"is the name right?")
                failed += 1
                continue
            for k, v in params.items():
                want = decl[node].get(k)
                got = kind_of_value(v)
                if want is None:
                    print(f"  FAIL  {node}.{k}: not declared by the node, "
                          f"would be IGNORED (typo?)")
                    failed += 1
                elif want != UNKNOWN and want != got:
                    print(f"  FAIL  {node}.{k} = {v!r}: node declares {want}, "
                          f"file gives {got}")
                    failed += 1
                else:
                    print(f"  ok    {node}.{k:<22} {got}")
    print("\n" + ("all parameters match their declarations" if not failed
                  else f"{failed} problem(s)"))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
