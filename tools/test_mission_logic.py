#!/usr/bin/env python3
"""
test_mission_logic.py : the mission's DECISIONS, tested without a simulator.

    python3 tools/test_mission_logic.py          (plain, no pytest needed)
    pytest tools/test_mission_logic.py           (if you prefer)

=============================================================================
WHY THIS IS SEPARATE FROM GAZEBO
=============================================================================
A Gazebo run takes three minutes, needs a GUI, and when the robot does
something odd it cannot tell you WHICH decision was wrong. The mission node is
deliberately split so that every decision lives in MissionLogic, a pure Python
class with no ROS and no simulator: pose and detections in, velocity and spray
out. That class is what this file tests, in about 30 milliseconds.

What this covers that the Gazebo run cannot:
  * the cases that are hard to stage on purpose -- a stem detected while
    already approaching another, a target that never gets closer, a search
    that finds nothing at all
  * exact numbers: the stop distance, the speed clamp, the confirm count
  * regressions, because it runs on every change instead of once a day

What it deliberately does NOT cover: whether the detector sees a real stem,
whether the legs actually move the robot. Those need the simulation, and that
is the right split.
"""

from __future__ import annotations

import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src", "hexapod_vision"))

from hexapod_vision.stem_mission import MissionLogic, wrap    # noqa: E402

FAILED = 0


def check(ok: bool, label: str, detail: str = "") -> None:
    global FAILED
    if ok:
        print(f"  PASS  {label}")
    else:
        FAILED += 1
        print(f"  FAIL  {label}")
        if detail:
            print(f"        {detail}")


# ---------------------------------------------------------------------------
def test_target_needs_confirmation() -> None:
    """One frame is not a target. Three agreeing frames are."""
    print("\n1. A target must be confirmed before it is chased")
    m = MissionLogic(confirm_hits=3)
    m.on_detection((1.0, 0.0), 0.0)
    check(m.state == "SEARCH", "one detection does not lock a target")
    m.on_detection((1.01, 0.0), 0.1)
    check(m.state == "SEARCH", "two detections do not lock a target")
    m.on_detection((0.99, 0.01), 0.2)
    check(m.state == "APPROACH", "three agreeing detections lock the target")

    # A flicker somewhere else restarts the count rather than being averaged
    # in: two different objects seen alternately must not add up to a target.
    m2 = MissionLogic(confirm_hits=3)
    m2.on_detection((1.0, 0.0), 0.0)
    m2.on_detection((3.0, 2.0), 0.1)
    m2.on_detection((1.0, 0.0), 0.2)
    check(m2.state == "SEARCH", "alternating detections do not accumulate")


def test_sprayed_stems_are_ignored() -> None:
    """The detector keeps reporting a sprayed stem; we must not re-target it."""
    print("\n2. A sprayed stem is never targeted again")
    m = MissionLogic(confirm_hits=1, spray_time=1.0, max_stems=3)
    m.on_detection((1.0, 0.0), 0.0)
    m.step(0.72, 0.0, 0.0, 0.0)         # inside the 0.30 standoff
    check(m.state == "SPRAY", "arrival triggers SPRAY")
    m.step(0.72, 0.0, 0.0, 1.5)         # spray finishes
    check(m.state == "SEARCH" and len(m.sprayed) == 1,
          "after spraying, back to SEARCH with the stem remembered")

    for i in range(10):
        m.on_detection((1.0, 0.0), 2.0 + i * 0.1)
    check(m.state == "SEARCH", "ten more detections of the same stem are ignored")

    m.on_detection((1.8, 0.35), 4.0)
    check(m.state == "APPROACH" and m.target == (1.8, 0.35),
          "a DIFFERENT stem is still accepted")


def test_other_stems_cannot_hijack_an_approach() -> None:
    """A nearer stem entering the frame must not steal the current target."""
    print("\n3. The locked target survives other detections")
    m = MissionLogic(confirm_hits=1)
    m.on_detection((2.0, 0.0), 0.0)
    target = m.target
    m.on_detection((0.5, 1.5), 0.1)          # something else entirely
    check(m.target == target, "an unrelated detection does not move the target")

    m.on_detection((2.05, 0.02), 0.2)        # the same stem, slightly off
    check(m.target != target and abs(m.target[0] - 2.0) < 0.05,
          "a detection AGREEING with the target refines it, gently",
          f"target moved to {m.target}")


def test_approach_geometry() -> None:
    """Turn first, walk when facing, stop at the standoff distance."""
    print("\n4. Approach: turn, walk, stop")
    m = MissionLogic(confirm_hits=1, standoff=0.30, max_lin=0.08, max_ang=0.30)
    m.on_detection((1.0, 0.0), 0.0)

    vx, wz, _ = m.step(0.0, 0.0, math.radians(90), 0.1)
    check(vx == 0.0 and wz < 0, "facing 90 deg away: turns, does not walk",
          f"vx={vx:.3f} wz={wz:.3f}")

    vx, wz, _ = m.step(0.0, 0.0, 0.0, 0.2)
    check(vx > 0.0 and abs(wz) < 1e-6, "facing the target: walks straight",
          f"vx={vx:.3f} wz={wz:.3f}")
    check(vx <= 0.08 + 1e-9, "speed never exceeds max_linear_speed")

    vx, wz, spray = m.step(0.72, 0.0, 0.0, 0.3)
    check(m.state == "SPRAY" and spray and vx == 0.0,
          "inside 0.30 m it stops and sprays", f"state={m.state}")


def test_speed_envelope() -> None:
    """Every command must stay inside what the gait will actually deliver."""
    print("\n5. Commanded velocity stays inside the gait envelope")
    m = MissionLogic(confirm_hits=1, max_lin=0.08, max_ang=0.30)
    m.on_detection((2.0, 1.0), 0.0)
    worst = 0.0
    for i in range(400):
        vx, wz, _ = m.step(random.uniform(-1, 1), random.uniform(-1, 1),
                           random.uniform(-math.pi, math.pi), i * 0.1)
        check_ok = abs(vx) <= 0.08 + 1e-9 and abs(wz) <= 0.30 + 1e-9
        if not check_ok:
            check(False, "velocity inside limits", f"vx={vx} wz={wz}")
            return
        # The stride clamp: (v + w * r_furthest) * stance_time <= max_stride,
        # with r_furthest 0.377 m and stance_time 1.0 s at cycle_time 2.0.
        worst = max(worst, abs(vx) + abs(wz) * 0.377)
    check(True, "400 random poses: vx and wz inside limits")
    check(worst <= 0.20 + 1e-9, "worst stride demand within max_stride 0.20 m",
          f"worst {worst:.3f} m")


def test_search_terminates() -> None:
    """An empty field must end, not spin forever."""
    print("\n6. Search gives up after the full sweep")
    m = MissionLogic()
    yaw, t = 0.0, 0.0
    for _ in range(20000):
        vx, wz, _ = m.step(0.0, 0.0, yaw, t)
        yaw = wrap(yaw + wz * 0.1)
        t += 0.1
        if m.state == "DONE":
            break
    check(m.state == "DONE", "search with no detections reaches DONE")
    check(t < 200.0, "and does so in reasonable time", f"took {t:.0f} s")


def test_approach_timeout() -> None:
    """A target that never gets closer is abandoned, not chased forever."""
    print("\n7. A stuck approach times out and moves on")
    m = MissionLogic(confirm_hits=1, approach_timeout=10.0)
    m.on_detection((1.0, 0.0), 0.0)
    m.step(0.0, 0.0, 0.0, 0.1)
    m.step(0.0, 0.0, 0.0, 20.0)              # no progress, past the timeout
    check(m.state == "SEARCH", "times out back to SEARCH")
    check(len(m.sprayed) == 1,
          "the unreachable stem is remembered so it is not re-targeted")


def test_lidar_safety_stop() -> None:
    """An obstacle in front stops the walk, but never the turn."""
    print("\n9. Lidar safety stop")
    m = MissionLogic(confirm_hits=1, safety_distance=0.35, blocked_timeout=15.0)
    m.on_detection((2.0, 0.0), 0.0)

    vx, _, _ = m.step(0.0, 0.0, 0.0, 0.1)
    check(vx > 0, "clear ahead: walks", f"vx={vx:.3f}")

    m.set_obstacle(0.25, 0.2)
    vx, wz, _ = m.step(0.0, 0.0, math.radians(30), 0.3)
    check(vx == 0.0, "obstacle at 0.25 m: stops advancing", f"vx={vx:.3f}")
    check(abs(wz) > 0.0, "but is still allowed to turn away", f"wz={wz:.3f}")

    m.set_obstacle(1.5, 0.4)
    vx, _, _ = m.step(0.0, 0.0, 0.0, 0.5)
    check(vx > 0, "way clear again: resumes", f"vx={vx:.3f}")

    # Something that does not move: the target is unreachable, so give up on
    # it rather than standing there for the rest of the demonstration.
    m.set_obstacle(0.20, 1.0)
    m.step(0.0, 0.0, 0.0, 2.0)
    check(m.state == "APPROACH", "still trying a second later")
    m.step(0.0, 0.0, 0.0, 30.0)
    check(m.state == "SEARCH", "after blocked_timeout, abandons the stem")
    check(len(m.sprayed) == 1, "and remembers not to re-target it")

    # A node with no lidar at all must behave exactly as before.
    m2 = MissionLogic(confirm_hits=1)
    m2.on_detection((2.0, 0.0), 0.0)
    vx, _, _ = m2.step(0.0, 0.0, 0.0, 0.1)
    check(vx > 0, "no /scan at all: unchanged behaviour", f"vx={vx:.3f}")


def test_full_run_against_a_fake_field() -> None:
    """
    Closed loop: three stems, a camera model, and a kinematic robot.

    The camera model is deliberately crude but honest about the two properties
    that drive the mission: only the NEAREST qualifying stem is reported (the
    detector picks the largest blob), and only within the real field of view
    and range window from hexapod.sensors.xacro.
    """
    print("\n8. Full run: three stems in a fake field")
    stems = [(1.0, 0.0), (1.8, 0.35), (2.6, -0.30)]
    random.seed(7)
    m = MissionLogic()
    x = y = yaw = 0.0
    t, dt = 0.0, 0.1

    while t < 900 and m.state != "DONE":
        best = None
        for s in stems:
            bx = (s[0] - x) * math.cos(yaw) + (s[1] - y) * math.sin(yaw)
            by = -(s[0] - x) * math.sin(yaw) + (s[1] - y) * math.cos(yaw)
            cx = bx - 0.156                       # camera sits forward of base
            if cx < 0.11 or cx > 3.6:             # range window
                continue
            if abs(math.atan2(by, cx)) > math.radians(55):   # 110 deg FOV   # 90 deg FOV
                continue
            d = math.hypot(bx, by)
            if best is None or d < best[0]:
                best = (d, bx, by)
        if best and int(t * 10) % 2 == 0:         # detector runs slower than control
            _, bx, by = best
            bx += random.gauss(0, 0.01)           # 1 cm of noise, like the real one
            by += random.gauss(0, 0.01)
            m.on_detection((x + bx * math.cos(yaw) - by * math.sin(yaw),
                            y + bx * math.sin(yaw) + by * math.cos(yaw)), t)

        vx, wz, _ = m.step(x, y, yaw, t)
        yaw += wz * dt
        x += vx * math.cos(yaw) * dt
        y += vx * math.sin(yaw) * dt
        t += dt

    check(len(m.sprayed) == 3, "all three stems sprayed",
          f"sprayed {len(m.sprayed)}")
    for truth, got in zip(stems, m.sprayed):
        err = math.dist(truth, got)
        check(err < 0.10, f"stem at {truth} located within 10 cm",
              f"error {err*100:.1f} cm")
    check(t < 180.0, "mission completes inside three minutes of sim time",
          f"took {t:.0f} s")
    print(f"  finished at t={t:.0f}s, sprayed "
          f"{[(round(a,2), round(b,2)) for a, b in m.sprayed]}")


def _drive(m, stems, x=0.0, y=0.0, yaw=0.0, t_max=900.0, dt=0.1, seed=7):
    """
    Closed loop with the same crude-but-honest camera model as test 8:
    nearest qualifying stem only, real field of view, real range window.
    Returns (sprayed, t, x, y).
    """
    random.seed(seed)
    t = 0.0
    closest = {s: 9.9 for s in stems}
    while t < t_max and m.state != "DONE":
        for s in stems:
            closest[s] = min(closest[s], math.dist((x, y), s))
        # every stem in view, nearest first, matching the detector which
        # now reports all qualifying blobs rather than only the largest
        visible = []
        for s in stems:
            bx = (s[0] - x) * math.cos(yaw) + (s[1] - y) * math.sin(yaw)
            by = -(s[0] - x) * math.sin(yaw) + (s[1] - y) * math.cos(yaw)
            cx = bx - 0.156
            if cx < 0.11 or cx > 3.6:
                continue
            if abs(math.atan2(by, cx)) > math.radians(55):   # 110 deg FOV
                continue
            visible.append((math.hypot(bx, by), bx, by))
        visible.sort()
        if visible and int(t * 10) % 2 == 0:
            for _, bx, by in visible[:5]:
                bx += random.gauss(0, 0.01)
                by += random.gauss(0, 0.01)
                m.on_detection((x + bx * math.cos(yaw) - by * math.sin(yaw),
                                y + bx * math.sin(yaw) + by * math.cos(yaw)), t)
        vx, wz, _ = m.step(x, y, yaw, t)
        yaw += wz * dt
        x += vx * math.cos(yaw) * dt
        y += vx * math.sin(yaw) * dt
        t += dt
    return m.sprayed, t, x, y, closest


def test_patrol_covers_the_route() -> None:
    """
    The failure this state exists to fix: with no route, SEARCH turns on the
    spot, sweeps a full circle, sees nothing new and declares DONE a metre
    into a four metre field. The robot must DRIVE to cover ground.
    """
    print("\n9. Patrol drives the route")
    route = [(0.8, 0.0), (1.6, 0.0), (2.4, 0.0), (3.2, 0.0), (4.0, 0.0)]

    m0 = MissionLogic()
    check(m0.state == "SEARCH", "with no waypoints the old behaviour is kept")
    _, _, x0, _, _ = _drive(m0, [], t_max=400.0)
    check(abs(x0) < 0.05, "and it does not travel: it turns on the spot",
          f"ended at x = {x0:.3f} m")

    m = MissionLogic(waypoints=route)
    check(m.state == "PATROL", "with waypoints it starts on the route")
    _, t, x, y, _ = _drive(m, [], t_max=900.0)
    check(m.state == "DONE", "reaches the end of the route")
    check(x > 3.7, "and actually crosses the field",
          f"ended at x = {x:.2f} m, y = {y:.2f} m after {t:.0f} s")
    check(m.wp_i >= len(route), "every waypoint visited",
          f"{m.wp_i} of {len(route)}")


def test_patrol_sprays_the_whole_field() -> None:
    """The real mission: four weeds spread along the lane, as in the world."""
    print("\n10. Patrol finds and sprays every weed in the field")
    # the offset lane and the geometric standoff, exactly as farm.launch.py
    # sets them. See the comment there for where 0.45 comes from.
    route = [(0.8, 0.51), (1.6, 0.51), (2.4, 0.51), (3.2, 0.51), (4.2, 0.51)]
    weeds = [(1.05, 0.03), (1.95, -0.10), (2.85, 0.09), (3.75, -0.05)]

    m = MissionLogic(max_stems=4, standoff=0.45, spray_reach=0.70,
                     waypoints=route)
    sprayed, t, x, _, closest = _drive(m, weeds, t_max=1800.0)

    check(len(sprayed) == 4, "all four weeds sprayed",
          f"sprayed {len(sprayed)} of 4 in {t:.0f} s")
    for truth in weeds:
        near = min((math.dist(truth, s) for s in sprayed), default=9.9)
        check(near < 0.12, f"weed at {truth} treated within 12 cm",
              f"nearest spray {near*100:.1f} cm away")
    check(m.state == "DONE", "mission ends cleanly")

    # THE TRAMPLING GATE.
    # The body is 0.508 m across the feet and a weed is 0.17 m across, so the
    # centre must never come within 0.254 + 0.085 = 0.339 m of a stem. A run
    # that sprays everything while walking over the plants is not a pass.
    CLEAR = 0.339
    worst = min(closest.values())
    for w, d in sorted(closest.items()):
        check(d >= CLEAR, f"never trampled the weed at {w}",
              f"closest approach {d:.3f} m, needs {CLEAR:.3f} m")

    # COVERAGE: every weed treated, and NO weed treated twice.
    # Double treatment is not cosmetic. On a real machine it is twice the
    # chemical on one plant and a regulator's question about application
    # rates, and it is the classic failure of a memory keyed on a noisy
    # position estimate.
    check(len(sprayed) == len(weeds),
          "exactly as many sprays as there are weeds: none missed, none repeated",
          f"{len(sprayed)} sprays for {len(weeds)} weeds")
    dupes = [(a, b) for i, a in enumerate(sprayed) for b in sprayed[i + 1:]
             if math.dist(a, b) < 0.25]
    check(not dupes, "no two sprays landed on the same plant",
          "" if not dupes else f"{len(dupes)} pairs closer than 25 cm: {dupes[:2]}")
    for w in weeds:
        n_near = sum(1 for s in sprayed if math.dist(w, s) < 0.25)
        check(n_near == 1, f"weed at {w} treated exactly once",
              f"treated {n_near} times")
    print(f"  finished at t={t:.0f}s, x={x:.2f} m, state {m.state}, "
          f"closest approach to any weed {worst:.3f} m")


def test_patrol_resumes_after_a_spray() -> None:
    """A weed must not end the route: the robot goes back to covering ground."""
    print("\n11. The route resumes after each spray")
    route = [(1.0, 0.0), (2.0, 0.0), (3.0, 0.0)]
    m = MissionLogic(max_stems=4, waypoints=route)
    m.wp_i = 1
    m.target = (1.0, 0.0)
    m._set("SPRAY", 0.0, "test")
    m.step(1.0, 0.0, 0.0, 99.0)          # spray_time elapsed
    check(m.state == "PATROL", "returns to PATROL, not SEARCH",
          f"state is {m.state}")
    check(m.wp_i == 1, "and picks the route up where it left off",
          f"waypoint index {m.wp_i}")

    # with the route exhausted there is nothing to resume, so it searches
    m2 = MissionLogic(max_stems=4, waypoints=route)
    m2.wp_i = len(route)
    m2.target = (1.0, 0.0)
    m2._set("SPRAY", 0.0, "test")
    m2.step(1.0, 0.0, 0.0, 99.0)
    check(m2.state == "SEARCH", "falls back to SEARCH once the route is done",
          f"state is {m2.state}")


def test_sweep_up_catches_a_weed_the_route_misses() -> None:
    """
    A weed too far off the lane to treat in passing must still be treated.

    Reaching the last waypoint is not the same as finishing the job. This puts
    a weed 1.26 m from the lane, well outside the 0.70 m nozzle reach, so the
    route cannot treat it on the way past. The mission has to notice at the
    end of the route and go back for it.
    """
    print("\n12. A weed the route cannot reach in passing")
    route = [(0.8, 0.51), (1.6, 0.51), (2.4, 0.51), (3.2, 0.51), (4.2, 0.51)]
    weeds = [(1.05, 0.03), (2.40, -0.75)]

    m = MissionLogic(max_stems=4, standoff=0.45, spray_reach=0.70,
                     waypoints=route)
    sprayed, t, x, _, closest = _drive(m, weeds, t_max=2000.0)

    check(len(m.known) == 2, "both weeds were found",
          f"found {len(m.known)}")
    check(len(sprayed) == 2, "both were treated, including the far one",
          f"treated {len(sprayed)} in {t:.0f} s")
    far = min((math.dist((2.40, -0.75), s) for s in sprayed), default=9.9)
    check(far < 0.25, "the far weed was reached, not just noticed",
          f"nearest spray {far*100:.0f} cm from it")
    check(m.sweeps >= 1, "the route was extended to go back for it",
          f"{m.sweeps} extra waypoints queued")
    check(closest[(2.40, -0.75)] >= 0.339, "and it was not trampled on arrival",
          f"closest approach {closest[(2.40, -0.75)]:.3f} m")
    check(m.state == "DONE", "mission still ends cleanly")
    print(f"  {m.log[-1]}")


def test_sweep_up_is_bounded_and_honest() -> None:
    """
    The going-back-for-it behaviour must terminate, and must not claim
    success when it gives up.

    A first attempt at this test put a weed 40 m away and called it
    unreachable. It was not: the robot drove 42 m and treated it, which is the
    right behaviour and the wrong test. What actually needs bounding is the
    NUMBER of detours, so this caps max_sweeps at 2 and leaves five weeds on
    the books.
    """
    print("\n13. Going back for weeds is bounded, and reported honestly")
    route = [(0.8, 0.51), (1.6, 0.51), (2.4, 0.51)]
    m = MissionLogic(max_stems=10, standoff=0.45, spray_reach=0.70,
                     waypoints=route)
    m.max_sweeps = 2
    for i in range(5):
        m.known.append([1.0 + 0.7 * i, -2.5 - 0.4 * i])
    _, t, _, _, _ = _drive(m, [], t_max=4000.0)

    check(m.state == "DONE", "the mission terminates",
          f"ended in {m.state} after {t:.0f} s")
    check(m.sweeps <= 2, "it stops after max_sweeps detours",
          f"{m.sweeps} detours, limit 2")
    check(len(m._untreated()) > 0, "weeds are genuinely left over")
    check("NOT reached" in m.log[-1],
          "and the final report says so instead of claiming success",
          f"final: {m.log[-1]}")


# ---------------------------------------------------------------------------
def main() -> int:
    print("=" * 74)
    print("MISSION LOGIC UNIT TESTS")
    print("=" * 74)
    for fn in (test_target_needs_confirmation,
               test_sprayed_stems_are_ignored,
               test_other_stems_cannot_hijack_an_approach,
               test_approach_geometry,
               test_speed_envelope,
               test_search_terminates,
               test_approach_timeout,
               test_lidar_safety_stop,
               test_full_run_against_a_fake_field,
               test_patrol_covers_the_route,
               test_patrol_sprays_the_whole_field,
               test_patrol_resumes_after_a_spray,
               test_sweep_up_catches_a_weed_the_route_misses,
               test_sweep_up_is_bounded_and_honest):
        fn()
    print("\n" + "=" * 74)
    print(f" {'FAILED: ' + str(FAILED) if FAILED else 'all checks passed'}")
    print("=" * 74)
    return 1 if FAILED else 0


# pytest picks up the test_* functions directly; this is for running it plainly.
if __name__ == "__main__":
    raise SystemExit(main())
