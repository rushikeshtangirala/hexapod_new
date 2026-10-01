#!/usr/bin/env python3
"""
mission_report.py : turn a mission log into the results table.

    python3 tools/mission_report.py                   # latest run
    python3 tools/mission_report.py ~/.ros/mission_logs/20261001_101500_red
    python3 tools/mission_report.py --all             # one line per run

stem_mission writes, per run: events.csv, weeds.csv, path.csv, summary.yaml.
Those hold only what the ROBOT believed. This script adds what was TRUE,
from the world file, and writes into the run directory:

    report.md     summary, per-weed table with position error, timeline
    report.png    top-down plot: path, true weeds, mapped weeds, sprays

--all prints one row per run, which is the repeatability table for the
review ("sprayed 2/2 in 5 of 5 runs").
"""

from __future__ import annotations

import argparse
import csv
import glob
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
from slam_eval import match_weeds  # noqa: E402

WORLD = os.path.join(ROOT, "src", "hexapod_gazebo", "worlds", "hexapod_farm.world")
LOG_ROOT = os.path.expanduser("~/.ros/mission_logs")


def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def read_summary(path):
    """summary.yaml -> {"summary": {...}, "parameters": {...}}."""
    out, sec = {"summary": {}, "parameters": {}}, None
    if not os.path.exists(path):
        return out
    for line in open(path):
        if not line.strip():
            continue
        if not line.startswith(" "):
            sec = line.strip().rstrip(":")
            out.setdefault(sec, {})
            continue
        k, _, v = line.strip().partition(": ")
        v = v.strip()
        try:
            import ast
            v = ast.literal_eval(v.replace("null", "None")
                                  .replace("true", "True").replace("false", "False"))
        except Exception:
            v = v.strip('"')
        out[sec][k] = v
    return out


def true_weeds(target: str, world: str = WORLD):
    """Stems of the plants that ARE weeds for this target colour."""
    import xml.etree.ElementTree as ET
    prefix = "decoy" if target == "red" else "weed_"
    out = []
    for vis in ET.parse(world).getroot().iter("visual"):
        n = vis.get("name", "")
        if n.startswith(prefix) and n.endswith("_stem"):
            v = [float(a) for a in vis.find("pose").text.split()]
            out.append((n[:-5], v[0], v[1]))
    return out


def f(v, default=float("nan")):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def analyse(run_dir: str, world: str = WORLD):
    s = read_summary(os.path.join(run_dir, "summary.yaml"))
    weeds = read_csv(os.path.join(run_dir, "weeds.csv"))
    events = read_csv(os.path.join(run_dir, "events.csv"))
    path = read_csv(os.path.join(run_dir, "path.csv"))
    target = str(s["parameters"].get("run_label") or "red")
    truth = true_weeds(target, world)
    est = [(f(w["x"]), f(w["y"])) for w in weeds]
    pairs, missed, false = match_weeds(est, truth)
    by_pos = {(round(e[0], 3), round(e[1], 3)): (name, t, d)
              for name, t, e, d in pairs}
    return s, weeds, events, path, target, truth, by_pos, missed, false


def report(run_dir: str, world: str = WORLD, plot: bool = True) -> str:
    s, weeds, events, path, target, truth, by_pos, missed, false = \
        analyse(run_dir, world)
    sm = s["summary"]
    L = [f"# Mission report: {os.path.basename(run_dir.rstrip('/'))}", ""]
    L += [f"- target: **{target}** weeds, frame `{s['parameters'].get('world_frame', '?')}`",
          f"- final state: **{sm.get('final_state')}**, duration "
          f"{sm.get('duration_s')} s (sim time), path {sm.get('path_length_m')} m",
          f"- weeds in the world: {len(truth)}; found {sm.get('weeds_found')}, "
          f"sprayed **{sm.get('weeds_sprayed')}**, skipped {sm.get('weeds_skipped')}, "
          f"not reached {sm.get('weeds_not_reached')}",
          f"- missed (never found): {len(missed)} {missed if missed else ''}; "
          f"false weeds: {len(false)}",
          f"- heading error when spraying: mean "
          f"{sm.get('mean_spray_heading_err_deg')} deg, max "
          f"{sm.get('max_spray_heading_err_deg')} deg",
          f"- safety stops: {sm.get('safety_stops')}", ""]
    L += ["| weed | status | mapped (x, y) | true plant | error | found at range "
          "| found → sprayed | spray heading err |",
          "|---|---|---|---|---|---|---|---|"]
    errs = []
    for w in weeds:
        key = (round(f(w["x"]), 3), round(f(w["y"]), 3))
        m = by_pos.get(key)
        if m:
            errs.append(m[2])
        dt = f(w["spray_t"]) - f(w["found_t"])
        L.append(
            f"| W{w['id']} | {w['status']} | ({f(w['x']):.2f}, {f(w['y']):.2f}) | "
            f"{m[0] + ' (%.2f, %.2f)' % m[1] if m else 'none (false)'} | "
            f"{'%.1f cm' % (m[2] * 100) if m else '-'} | "
            f"{f(w['found_range']):.2f} m | "
            f"{'%.1f s' % dt if not math.isnan(dt) else '-'} | "
            f"{w['spray_heading_err_deg'] or '-'} |")
    if errs:
        L += ["", f"Mapped position error: mean {100 * sum(errs) / len(errs):.1f} cm, "
                  f"max {100 * max(errs):.1f} cm."]
    L += ["", "## Timeline", "", "| t (s) | event | detail |", "|---|---|---|"]
    for e in events:
        if e["event"] in ("START", "WEED_FOUND", "FACE", "SPRAY", "SPRAYED",
                          "SKIPPED", "SAFETY_STOP", "DONE"):
            L.append(f"| {e['t']} | {e['event']} | {e['detail']} |")
    text = "\n".join(L) + "\n"
    with open(os.path.join(run_dir, "report.md"), "w") as fh:
        fh.write(text)
    if plot:
        _plot(run_dir, path, weeds, truth, by_pos, target)
    return text


def _context(world: str = WORLD):
    """Crop trunks and the other colour's plants, for the plot background."""
    import xml.etree.ElementTree as ET
    crops = []
    root = ET.parse(world).getroot()
    for m in root.iter("model"):
        if m.get("name") == "crop_rows":
            for c in m.iter("collision"):
                p = c.find("pose")
                if p is not None:
                    v = [float(a) for a in p.text.split()]
                    crops.append((v[0], v[1]))
    return crops


def _plot(run_dir, path, weeds, truth, by_pos, target="red"):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(figsize=(9, 5.2), dpi=150)
    crops = _context()
    if crops:
        ax.scatter([c[0] for c in crops], [c[1] for c in crops], s=260,
                   color="#2e7d32", alpha=0.35, label="crop")
    other = true_weeds("yellow" if target == "red" else "red")
    if other:
        ax.scatter([o[1] for o in other], [o[2] for o in other], s=40,
                   color="#f9a825", label="not a weed (left alone)")
    if path:
        ax.plot([f(p["x"]) for p in path], [f(p["y"]) for p in path],
                color="#424242", lw=1.6, label="robot path (believed)")
    ax.scatter([t[1] for t in truth], [t[2] for t in truth], s=170,
               facecolors="none", edgecolors="#c62828", lw=2,
               label="true weed (world file)")
    for w in weeds:
        if w["spray_robot_x"]:
            ax.plot([f(w["spray_robot_x"]), f(w["x"])],
                    [f(w["spray_robot_y"]), f(w["y"])],
                    color="#42a5f5", lw=2.2, alpha=0.9)
        done = w["status"] == "sprayed"
        ax.scatter(f(w["x"]), f(w["y"]), marker="x", s=80, lw=2,
                   color="#1565c0" if done else "#ef6c00", zorder=5)
        ax.annotate(f"W{w['id']}", (f(w["x"]), f(w["y"])),
                    textcoords="offset points", xytext=(8, -14), fontsize=9)
    ax.scatter([], [], marker="x", color="#1565c0", label="mapped weed, sprayed")
    ax.scatter([], [], marker="x", color="#ef6c00", label="mapped weed, not sprayed")
    ax.plot([], [], color="#42a5f5", lw=2, label="spray (robot to weed)")
    ax.set_xlim(-0.3, 4.8)
    ax.set_ylim(-1.5, 1.5)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.grid(alpha=0.25)
    ax.legend(fontsize=7, loc="upper center", bbox_to_anchor=(0.5, -0.14),
              ncol=4, frameon=False)
    ax.set_title(os.path.basename(run_dir.rstrip("/")), fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(run_dir, "report.png"))
    plt.close(fig)


def all_runs(root: str = LOG_ROOT, world: str = WORLD) -> str:
    rows = ["| run | target | state | found | sprayed | missed | false "
            "| mean err | time (s) |", "|---|---|---|---|---|---|---|---|---|"]
    for d in sorted(glob.glob(os.path.join(root, "*"))):
        if not os.path.isdir(d):
            continue
        s, weeds, _, _, target, truth, by_pos, missed, false = analyse(d, world)
        sm = s["summary"]
        errs = [v[2] for v in by_pos.values()]
        me = f"{100 * sum(errs) / len(errs):.1f} cm" if errs else "-"
        rows.append(f"| {os.path.basename(d)} | {target} | {sm.get('final_state')} | "
                    f"{sm.get('weeds_found')} | {sm.get('weeds_sprayed')}/{len(truth)} | "
                    f"{len(missed)} | {len(false)} | {me} | {sm.get('duration_s')} |")
    return "\n".join(rows)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("run", nargs="?", help="run directory (default: latest)")
    ap.add_argument("--all", action="store_true", help="table of every run")
    ap.add_argument("--root", default=LOG_ROOT)
    ap.add_argument("--world", default=WORLD)
    a = ap.parse_args()
    if a.all:
        print(all_runs(a.root, a.world))
        return 0
    run = a.run
    if run is None:
        runs = sorted(d for d in glob.glob(os.path.join(a.root, "*"))
                      if os.path.isdir(d))
        if not runs:
            print(f"no runs under {a.root}")
            return 1
        run = runs[-1]
    print(report(run, a.world))
    print(f"written: {os.path.join(run, 'report.md')} and report.png")
    return 0


if __name__ == "__main__":
    sys.exit(main())
