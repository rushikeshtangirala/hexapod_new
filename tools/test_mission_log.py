#!/usr/bin/env python3
"""
test_mission_log.py : the mission log and report, end to end, offline.

    python3 tools/test_mission_log.py            # checks, in a temp dir
    python3 tools/test_mission_log.py --sample   # also refresh
                                                 # docs/examples/mission_log_sample

Runs the real MissionLogic and MissionRecorder through a simulated red-weed
mission (the robot walks, the camera sees what is in its field of view),
then runs tools/mission_report.py on the directory it wrote. Checks that
every weed has a complete record, the event stream is in order, the summary
adds up, and the report matches the log against the world file.
"""

from __future__ import annotations

import csv
import math
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src", "hexapod_vision"))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import farm_params                                     # noqa: E402
import mission_report                                  # noqa: E402
from hexapod_vision.stem_mission import (MissionLogic, MissionRecorder,  # noqa
                                         _pairs, wrap)

FAILED = 0


def check(ok, label, detail=""):
    global FAILED
    print(f"  {'PASS' if ok else 'FAIL'}  {label}")
    if detail:
        print(f"        {detail}")
    if not ok:
        FAILED += 1


def simulate(run_dir: str, scale_err=0.0, yaw_err=0.0, target="red"):
    M = farm_params.mission(target)
    L = MissionLogic(max_lin=M["max_linear_speed"], max_ang=M["max_angular_speed"],
                     standoff=M["standoff"], spray_time=M["spray_time"],
                     max_stems=M["max_stems"],
                     safety_distance=M["safety_distance"],
                     waypoints=_pairs(M["patrol_waypoints"]),
                     waypoint_tol=M["waypoint_tol"], spray_reach=M["spray_reach"],
                     face_before_spray=M.get("face_before_spray", False),
                     face_tol=math.radians(M.get("face_tol_deg", 5.0)),
                     face_timeout=M.get("face_timeout", 20.0))
    meta = {**M, "run_label": target, "world_frame": "map",
            "note": "offline simulation, tools/test_mission_log.py"}
    rec = MissionRecorder(run_dir, meta)
    weeds = [(t[1], t[2]) for t in mission_report.true_weeds(target)]
    tx = ty = tyaw = ex = ey = eyaw = 0.0
    t, dt, next_flush = 0.0, 0.1, 0.0
    while t < 900 and L.state != "DONE":
        for w in weeds:
            dxw, dyw = w[0] - tx, w[1] - ty
            if math.hypot(dxw, dyw) < 3.5 and \
                    abs(wrap(math.atan2(dyw, dxw) - tyaw)) < math.radians(55):
                c, s = math.cos(-tyaw), math.sin(-tyaw)
                bx, by = c * dxw - s * dyw, s * dxw + c * dyw
                L.on_detection((ex + bx * math.cos(eyaw) - by * math.sin(eyaw),
                                ey + bx * math.sin(eyaw) + by * math.cos(eyaw)), t)
        vx, wz, _ = L.step(ex, ey, eyaw, t)
        tyaw += wz * dt
        tx += vx * math.cos(tyaw) * dt
        ty += vx * math.sin(tyaw) * dt
        eyaw += wz * (1 + yaw_err) * dt
        ex += vx * (1 + scale_err) * math.cos(eyaw) * dt
        ey += vx * (1 + scale_err) * math.sin(eyaw) * dt
        if t >= next_flush:
            rec.flush(L, t)
            next_flush += 1.0
        t += dt
    rec.close(L)
    return L


def main() -> int:
    sample = "--sample" in sys.argv
    tmp = tempfile.mkdtemp(prefix="mission_logs_")
    try:
        print("=" * 72)
        print("MISSION LOG + REPORT")
        print("=" * 72)
        runs = [("20261001_100000_red", 0.0, 0.0),
                ("20261001_101500_red", 0.03, 0.02),
                ("20261001_103000_red", -0.03, -0.02)]
        for name, se, ye in runs:
            simulate(os.path.join(tmp, name), se, ye)
        d = os.path.join(tmp, runs[0][0])

        print("\n1. FILES")
        for f in ("events.csv", "weeds.csv", "path.csv", "summary.yaml"):
            check(os.path.getsize(os.path.join(d, f)) > 0, f"{f} written")

        print("\n2. WEED RECORDS")
        rows = list(csv.DictReader(open(os.path.join(d, "weeds.csv"))))
        check(len(rows) == 2 and all(r["status"] == "sprayed" for r in rows),
              f"{len(rows)} weeds, all sprayed")
        need = ("found_t", "face_t", "spray_t", "spray_end_t", "spray_range",
                "spray_heading_err_deg", "camera_hits_while_facing")
        gaps = [(r["id"], k) for r in rows for k in need if r[k] == ""]
        check(not gaps, "every record complete: found, faced, sprayed, finished",
              str(gaps) if gaps else "")
        order = all(float(r["found_t"]) <= float(r["face_t"]) <=
                    float(r["spray_t"]) < float(r["spray_end_t"]) for r in rows)
        check(order, "times in order: found <= face <= spray < spray end")

        print("\n3. EVENTS")
        ev = [e["event"] for e in csv.DictReader(open(os.path.join(d, "events.csv")))]
        seq = [e for e in ev if e in ("START", "WEED_FOUND", "FACE", "SPRAY",
                                      "SPRAYED", "DONE")]
        check(seq[0] == "START" and seq[-1] == "DONE", "starts with START, ends with DONE")
        for k in ("WEED_FOUND", "FACE", "SPRAY", "SPRAYED"):
            check(seq.count(k) == 2, f"{k} x{seq.count(k)}")

        print("\n4. SUMMARY + REPORT")
        s = mission_report.read_summary(os.path.join(d, "summary.yaml"))
        check(s["summary"]["weeds_sprayed"] == 2 and
              s["summary"]["final_state"] == "DONE",
              f"summary says {s['summary']['weeds_sprayed']} sprayed, "
              f"{s['summary']['final_state']}")
        check(s["parameters"].get("spray_reach") == 0.60,
              "summary records the parameters the run used")
        text = mission_report.report(d)
        check("sprayed **2**" in text and "missed (never found): 0" in text,
              "report: 2 sprayed, none missed")
        check(os.path.exists(os.path.join(d, "report.png")), "report.png drawn")
        _, _, _, _, _, _, by_pos, missed, false = mission_report.analyse(d)
        errs = [v[2] for v in by_pos.values()]
        check(len(errs) == 2 and max(errs) < 0.05 and not false,
              "mapped weeds match the world within 5 cm, no false weeds",
              ", ".join(f"{e * 100:.1f} cm" for e in errs))
        table = mission_report.all_runs(tmp)
        check(table.count("| 2/2 |") == 3,
              "--all table: 2/2 sprayed in 3 of 3 runs (incl. 3% odometry drift)")
        print("\n" + table)

        if sample:
            dst = os.path.join(ROOT, "docs", "examples", "mission_log_sample")
            shutil.copytree(d, dst, dirs_exist_ok=True)
            print(f"\nsample refreshed: {dst}")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print("\n" + "=" * 72)
    print(" all checks passed" if FAILED == 0 else f" {FAILED} check(s) FAILED")
    print("=" * 72)
    return 1 if FAILED else 0


if __name__ == "__main__":
    sys.exit(main())
