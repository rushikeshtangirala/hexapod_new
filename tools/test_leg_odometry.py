#!/usr/bin/env python3
"""
test_leg_odometry.py : does the leg odometry recover the motion the gait made?

    python3 tools/test_leg_odometry.py

=============================================================================
HOW THIS TESTS SOMETHING REAL WITHOUT A SIMULATOR
=============================================================================
The gait generator produces foot targets in the body frame for a commanded
velocity. Inverse kinematics turns those into joint angles. Those angles are
exactly what /joint_states would carry if every servo tracked perfectly.

So: run the gait, convert to angles, feed the angles to LegOdometry, and
compare the pose it reconstructs against the pose the command implies. If the
estimator is right the two agree to within numerical noise, and the whole
chain -- gait, IK, FK, stance detection, the Procrustes fit and the
integration -- is exercised end to end.

The last two cases go further and inject faults that the command-integrating
body_driver cannot represent at all: joint-angle noise, and a foot that slips.
Those show what the estimator does when the world misbehaves, which is the
entire reason for measuring rather than assuming.
"""

from __future__ import annotations

import math
import os
import random
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src", "hexapod_gait"))

from hexapod_gait.gait import GaitParams, foot_target                # noqa: E402
from hexapod_gait.kinematics import LEGS, inverse_kinematics_body    # noqa: E402
from hexapod_gait.leg_odometry import LegOdometry                    # noqa: E402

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


def run(vx: float, vy: float, wz: float, seconds: float = 6.0,
        rate: float = 100.0, noise: float = 0.0, slip_leg: str | None = None,
        slip_rate: float = 0.0, params: GaitParams | None = None):
    """
    Walk at a constant command and reconstruct the pose from the joints.

    Returns (estimate, truth, odometry object). Truth integrates the command
    in the world frame, which is what the gait's non-slip geometry promises
    the body will do.
    """
    p = params or GaitParams()
    odo = LegOdometry()
    dt = 1.0 / rate
    tx = ty = tyaw = 0.0
    rng = random.Random(4)

    for i in range(int(seconds * rate)):
        phase = (i * dt / p.cycle_time) % 1.0
        angles = {}
        for leg in LEGS:
            target, _ = foot_target(leg, p, phase, vx, vy, wz)
            if slip_leg and leg.name == slip_leg:
                # A foot that slides backwards along x while it is planted:
                # the body does not move with it, but the joints say it did.
                target = (target[0] - slip_rate * i * dt, target[1], target[2])
            t1, t2, t3 = inverse_kinematics_body(leg, target)
            if noise:
                t1 += rng.gauss(0, noise); t2 += rng.gauss(0, noise); t3 += rng.gauss(0, noise)
            angles[f"{leg.name}_coxa_joint"] = t1
            angles[f"{leg.name}_femur_joint"] = t2
            angles[f"{leg.name}_tibia_joint"] = t3
        odo.update(angles, dt)

        tyaw += wz * dt
        tx += (vx * math.cos(tyaw) - vy * math.sin(tyaw)) * dt
        ty += (vx * math.sin(tyaw) + vy * math.cos(tyaw)) * dt

    return (odo.x, odo.y, odo.yaw), (tx, ty, tyaw), odo


# ---------------------------------------------------------------------------
def test_straight_line() -> None:
    print("\n1. Walking straight")
    for v in (0.04, 0.08):
        est, tru, odo = run(v, 0.0, 0.0)
        err = math.dist(est[:2], tru[:2])
        check(err < 0.01 * abs(tru[0]) + 0.002,
              f"{v:.2f} m/s for 6 s: position within 1 percent",
              f"estimate {est[0]:.4f} m, truth {tru[0]:.4f} m, error {err*1000:.1f} mm")
        check(abs(est[2]) < math.radians(1.0), f"{v:.2f} m/s: heading stays straight",
              f"yaw {math.degrees(est[2]):+.2f} deg")
        print(f"        travelled {est[0]:.3f} m vs {tru[0]:.3f} m commanded, "
              f"{odo.n_stance} feet down, {odo.skipped} intervals skipped")


def test_backwards_and_sideways() -> None:
    print("\n2. Backwards and sideways")
    est, tru, _ = run(-0.06, 0.0, 0.0)
    check(math.dist(est[:2], tru[:2]) < 0.01 * abs(tru[0]) + 0.002, "backwards 0.06 m/s",
          f"estimate {est[0]:.4f} vs truth {tru[0]:.4f}")
    est, tru, _ = run(0.0, 0.05, 0.0)
    check(math.dist(est[:2], tru[:2]) < 0.01 * abs(tru[1]) + 0.002, "strafing 0.05 m/s",
          f"estimate {est[1]:.4f} vs truth {tru[1]:.4f}")


def test_turning() -> None:
    print("\n3. Turning on the spot")
    for w in (0.20, -0.30):
        est, tru, _ = run(0.0, 0.0, w)
        derr = abs(math.degrees(est[2] - tru[2]))
        check(derr < 0.04 * abs(math.degrees(tru[2])), f"{w:+.2f} rad/s: heading within 4 percent",
              f"estimate {math.degrees(est[2]):+.1f} deg, truth {math.degrees(tru[2]):+.1f} deg")
        check(math.dist(est[:2], (0, 0)) < 0.02,
              f"{w:+.2f} rad/s: does not drift off the spot",
              f"drifted {math.dist(est[:2], (0,0))*1000:.0f} mm")


def test_arc() -> None:
    print("\n4. Driving an arc (both at once)")
    est, tru, _ = run(0.06, 0.0, 0.25, seconds=8.0)
    perr = math.dist(est[:2], tru[:2])
    check(perr < 0.05 * math.hypot(*tru[:2]), "8 s arc: position within 5 percent",
          # On an arc a small heading error rotates the WHOLE remaining path,
          # so position error is dominated by heading error rather than by
          # the per-step measurement. 5 percent of path length is the honest
          # bound for dead reckoning; SLAM is what removes the growth.
          f"estimate ({est[0]:.3f}, {est[1]:.3f}), truth ({tru[0]:.3f}, {tru[1]:.3f})")
    check(abs(math.degrees(est[2] - tru[2])) < 0.05 * abs(math.degrees(tru[2])), "8 s arc: heading within 5 percent")
    print(f"        travelled {math.hypot(*est[:2]):.3f} m, "
          f"turned {math.degrees(est[2]):.1f} deg")


def test_standing_still() -> None:
    print("\n5. Standing still")
    est, _, odo = run(0.0, 0.0, 0.0, seconds=10.0)
    drift = math.dist(est[:2], (0.0, 0.0))
    check(drift < 0.002, "10 s stationary: under 2 mm of drift",
          f"{drift*1000:.2f} mm")
    check(abs(math.degrees(est[2])) < 0.5, "10 s stationary: under 0.5 deg of yaw drift")


def test_joint_noise() -> None:
    print("\n6. With noisy joint measurements")
    # 0.2 deg of noise per joint, which is about what a decent servo's
    # position feedback manages. Three stance feet average it down.
    est, tru, _ = run(0.08, 0.0, 0.0, noise=math.radians(0.2))
    err = math.dist(est[:2], tru[:2])
    check(err < 0.05, "0.2 deg joint noise: error under 50 mm over 6 s",
          f"{err*1000:.0f} mm")
    print(f"        that is {err/max(1e-9, math.hypot(*tru[:2]))*100:.1f}% of distance travelled")


def test_slipping_foot() -> None:
    print("\n7. When a foot slips (the known limitation)")
    est, tru, _ = run(0.08, 0.0, 0.0, slip_leg="lf", slip_rate=0.02)
    err = math.dist(est[:2], tru[:2])
    check(err > 0.002, "a slipping foot DOES corrupt the estimate",
          "if this passes silently the test is not exercising slip")
    check(err < 0.20, "but one slipping leg out of three does not dominate",
          f"error {err*1000:.0f} mm over {math.hypot(*tru[:2]):.2f} m")
    print("        this is why the output is odometry, not a pose estimate:")
    print("        slip is unobservable from joints alone and SLAM corrects it")


def main() -> int:
    print("=" * 74)
    print("LEG ODOMETRY VERIFICATION")
    print("=" * 74)
    for fn in (test_straight_line, test_backwards_and_sideways, test_turning,
               test_arc, test_standing_still, test_joint_noise,
               test_slipping_foot):
        fn()
    print("\n" + "=" * 74)
    print(f" {'FAILED: ' + str(FAILED) if FAILED else 'all checks passed'}")
    print("=" * 74)
    return 1 if FAILED else 0


if __name__ == "__main__":
    raise SystemExit(main())
