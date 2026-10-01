#!/usr/bin/env python3
"""
stem_mission.py : the agricultural loop.  SEARCH -> APPROACH -> SPRAY -> repeat

RUN (demo.launch.py and stem_detector already running):
    python3 ~/hexapod_ws/tools/stem_mission.py --ros-args -p use_sim_time:=true

=============================================================================
THE IDEA
=============================================================================
The detector only answers "where is the BIGGEST green stem in view, relative
to me?"  That alone is not enough, for two reasons:

  1. After spraying stem A, stem A is still the biggest thing in the camera.
     A controller that just follows the detector would spray A forever.
  2. While walking to stem B, stem A can come back into view and "steal" the
     detection.

So this node converts every detection into the WORLD frame, using the robot
pose (TF world -> base_link, published by body_driver). In the world frame a
stem never moves, which gives us two things for free:

  * a MEMORY of sprayed stems: any detection within `same_stem_radius` of a
    sprayed stem is ignored.
  * a LOCKED TARGET: once a new stem is confirmed, we steer to its stored
    world position using odometry. Fresh detections only refine it if they
    agree with it, so a different stem entering the frame cannot hijack us.

=============================================================================
STATES
=============================================================================
  SEARCH    turn in place: left to +60 deg, right to -60 deg, then a full turn.
            A stem seen `confirm_hits` times at the same place becomes target.
  APPROACH  turn toward the target, walk when roughly facing it, stop at
            `standoff` metres from base_link.
  FACE      (face_before_spray) turn on the spot until the weed is dead ahead,
            so camera and lidar point at it, before spraying.
  SPRAY     stand still, publish /spray = True for `spray_time` s, remember it.
  DONE      all stems sprayed, or a full search turn found nothing new.

Topics
  sub  /stem/position   geometry_msgs/PointStamped   (base_link)
  sub  /scan            sensor_msgs/LaserScan        forward-arc safety stop
  pub  /cmd_vel         geometry_msgs/Twist
  pub  /spray           std_msgs/Bool
  pub  /mission/state   std_msgs/String
  pub  /spray/marker    visualization_msgs/Marker    the jet, for RViz
  pub  /spray/target    geometry_msgs/PointStamped   world point being sprayed
  call /spawn_entity    gazebo_msgs/SpawnEntity      wet patch + live jet
  call /delete_entity   gazebo_msgs/DeleteEntity     jet removed after SPRAY

THE NOZZLE
The jet is drawn from the spray_nozzle_tip frame in the URDF (under the body,
see hexapod.sensors.xacro) to the weed, looked up in TF at the moment SPRAY
starts. So what the examiner sees leaving the robot comes from where the real
nozzle is bolted, not from a number typed into this file.

WHY THE LIDAR IS IN THE CONTROL LOOP, NOT JUST THE MAP
The lidar earns its place twice. slam_toolbox uses it to build the map, and
this node uses it to refuse to walk into anything: the closest return inside a
forward arc is checked every scan, and while something is nearer than
`safety_distance` the robot may turn but may not advance. If the way stays
blocked for `blocked_timeout` the target is abandoned and the search resumes,
because a target you cannot reach is not worth standing in front of.

Stems are visual-only in the world and so are invisible to the lidar, which is
convenient here: the safety stop fires on walls, crates and the pillar, never
on the plant the robot is deliberately approaching.

WHY A MARKER IN GAZEBO RATHER THAN RVIZ
A log line proves the spray happened to whoever reads the log. The examiner
watches the simulation, so the evidence has to be in the picture: a blue
sphere is spawned at the stem the moment SPRAY begins, it is static and
visual-only, and it stays there for the rest of the run. Three spheres at the
end of the mission is the whole result in one frame.
"""

from __future__ import annotations

import math

# ----------------------------------------------------------------------------
# PART 1: pure logic, no ROS. Testable on its own.
# ----------------------------------------------------------------------------


def wrap(a: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def jet_geometry(start, end):
    """
    Length and orientation of a jet from start to end, both (x, y, z).

    SDF cylinders run along their local +Z, so the orientation is the
    shortest rotation taking +Z onto the start->end direction. Returns
    (length, (qx, qy, qz, qw)). Pure maths, tested without ROS.
    """
    dx, dy, dz = (end[i] - start[i] for i in range(3))
    L = math.sqrt(dx * dx + dy * dy + dz * dz)
    if L < 1e-9:
        return 0.0, (0.0, 0.0, 0.0, 1.0)
    ux, uy, uz = dx / L, dy / L, dz / L
    # axis = z x u = (-uy, ux, 0), angle = acos(uz)
    ang = math.acos(max(-1.0, min(1.0, uz)))
    ax, ay = -uy, ux
    n = math.hypot(ax, ay)
    if n < 1e-9:                         # straight up or straight down
        return L, ((1.0, 0.0, 0.0, 0.0) if uz < 0 else (0.0, 0.0, 0.0, 1.0))
    s = math.sin(ang / 2.0) / n
    return L, (ax * s, ay * s, 0.0, math.cos(ang / 2.0))


class MissionLogic:
    def __init__(self, max_lin=0.08, max_ang=0.30, standoff=0.30,
                 same_stem_radius=0.25, confirm_hits=3, spray_time=3.0,
                 max_stems=3, approach_timeout=180.0,
                 safety_distance=0.35, blocked_timeout=15.0,
                 waypoints=None, waypoint_tol=0.25, spray_reach=None,
                 face_before_spray=False, face_tol=math.radians(5.0),
                 face_timeout=20.0):
        self.max_lin = max_lin
        self.max_ang = max_ang
        self.standoff = standoff
        self.same_r = same_stem_radius
        self.confirm_hits = confirm_hits
        self.spray_time = spray_time
        self.max_stems = max_stems
        self.approach_timeout = approach_timeout
        self.safety_distance = safety_distance
        self.blocked_timeout = blocked_timeout

        # PATROL: the coverage route, in world coordinates.
        #
        # Without this the mission could only ever treat weeds that happened
        # to be visible from where the robot was standing when it started.
        # SEARCH turns on the spot and returns vx = 0 by design, so once it
        # had swept a full turn it declared "nothing new" and stopped, a few
        # body lengths into a four metre field. Turning is how you LOOK;
        # driving a route is how you COVER GROUND, and they are different
        # jobs.
        #
        # Given an empty list the class behaves exactly as it did before, so
        # every existing test still describes something real.
        self.waypoints = [tuple(w) for w in (waypoints or [])]
        self.waypoint_tol = waypoint_tol
        self.wp_i = 0

        # TREATING FROM THE LANE.
        #
        # The obvious behaviour, driving at each weed until you are standoff
        # metres from it, is wrong in a row crop and the trace shows why: from
        # the lane the robot locked a weed 2.2 m away, turned, drove straight
        # at it across the bed, and walked over a NEARER weed on the way --
        # which it then never treated, because it was busy. Chasing also
        # leaves the robot somewhere arbitrary afterwards, so rejoining the
        # route sends it backwards.
        #
        # A real spot sprayer does not chase. It drives the lane and fires a
        # side nozzle as it draws level. That is one straight line per leg,
        # every clearance known in advance, and no plant ever underfoot.
        #
        # spray_reach is how far that nozzle throws. Set it and the robot
        # treats in passing; leave it None and the old drive-at-it behaviour
        # is unchanged, which is what the no-route tests still exercise.
        self.spray_reach = spray_reach
        self.treat_from_lane = bool(self.waypoints) and spray_reach is not None

        # FACE THE WEED BEFORE SPRAYING.
        #
        # The camera and the lidar are bolted to the body, so the only way to
        # point them at the weed is to turn the whole robot. When a weed
        # comes within reach the robot stops, turns on the spot until the
        # weed is dead ahead (within face_tol), and only then sprays. That
        # puts the plant in the middle of the camera frame, where the range
        # estimate is best and every frame refines the stored position, and
        # puts the lidar's forward arc on the line the jet will travel, so the
        # safety check covers the spray path too. Turning in place keeps the
        # feet inside the same 0.254 m circle, so no plant is stepped on.
        #
        # face_timeout stops a robot that cannot settle its heading from
        # spinning forever: it sprays from where it is and says so.
        self.face_before_spray = face_before_spray
        self.face_tol = face_tol
        self.face_timeout = face_timeout
        self.face_hits = 0

        self.state = "PATROL" if self.waypoints else "SEARCH"
        self.sprayed: list[tuple[float, float]] = []
        self.target: tuple[float, float] | None = None
        # ONE CONFIRMATION COUNTER PER PLANT.
        #
        # This was a single (candidate, hits) pair, which works only while the
        # frame reports one weed. The detector now reports every qualifying
        # blob, so consecutive calls are DIFFERENT plants, each one resetting
        # the candidate the previous one had just set. The count never reached
        # three and the robot locked nothing until a single weed was the only
        # thing left in view.
        #
        # Each entry is [x, y, hits, last_seen]. A detection joins the entry it
        # is within same_stem_radius of, or starts a new one.
        self.cands: list[list] = []

        # Confirmed, untreated weeds, in world coordinates. A plant enters this
        # list once and stays until it is sprayed.
        #
        # The mission used to hold ONE target and drop every other detection
        # until that one was dealt with. In a row of weeds that loses plants:
        # while the robot was steering back onto the lane after a spray its
        # heading swung, the next weed fell outside the frame, a further one
        # got locked instead, and when the missed weed came back into view it
        # was discarded because a target was already held. It was then driven
        # past untreated.
        #
        # A boom sprayer does not have one target. It knows where the weeds are
        # and fires at whichever comes within reach. This list is that
        # knowledge, and it survives the plant leaving the frame.
        self.known: list[list] = []

        # COVERAGE. Reaching the last waypoint is not the same as finishing
        # the job. If a weed was found but never came inside the nozzle's
        # reach -- the robot was steering, or it sat further off the lane than
        # the others -- the route would simply end with that plant untreated
        # and the mission would report success.
        #
        # So the end of the route is a checkpoint, not the finish. Any weed
        # still on the books gets a waypoint of its own, offset to the lane
        # side so the robot draws level with it without standing on it.
        self.sweep_offset = 0.45
        self.sweeps = 0
        self.max_sweeps = 8
        self.cand_ttl = 1.5          # seconds before an unrefreshed entry dies
        self.px = 0.0                # last known robot position, from step()
        self.py = 0.0
        self.t_state = 0.0          # time the current state started
        self.log: list[str] = []

        # STRUCTURED LOG. self.log above is for humans reading a terminal;
        # these are for tables and graphs. events is every state change and
        # notable moment, one dict each; weeds is one record per weed with
        # when and where it was found, faced and sprayed. The node writes
        # both to CSV as they happen, tools/mission_report.py turns them into
        # the results table.
        self.events: list[dict] = []
        self.weeds: list[dict] = []
        self.pyaw = 0.0
        self.path_len = 0.0
        self.t_start: float | None = None
        self.t_end: float | None = None

        # Closest obstacle in the forward arc, and since when. inf means the
        # way is clear OR no scan has arrived yet: a node with no lidar
        # behaves exactly as before, which is why /scan is optional.
        self.obstacle = float("inf")
        self.blocked_since: float | None = None

        # search sweep: accumulated turn targets relative to search start
        self.sweep = [math.radians(60), math.radians(-60),
                      math.radians(-60) + 2 * math.pi]
        self.sweep_i = 0
        self.turned = 0.0
        self.last_yaw: float | None = None

    # -- helpers -------------------------------------------------------------
    def _set(self, state: str, now: float, msg: str) -> None:
        self.state = state
        self.t_state = now
        self.log.append(f"[{now:7.1f}s] {state:8s} {msg}")
        self._event(now, state, msg)
        if state == "DONE" and self.t_end is None:
            self.t_end = now
        if state == "FACE":
            self._mark(now, "face")
        elif state == "SPRAY":
            self._mark(now, "spray")

    # -- structured log ------------------------------------------------------
    def _event(self, now: float, event: str, detail: str = "",
               weed: dict | None = None) -> None:
        self.events.append({
            "t": round(now, 2), "event": event, "state": self.state,
            "robot_x": round(self.px, 3), "robot_y": round(self.py, 3),
            "robot_yaw_deg": round(math.degrees(self.pyaw), 1),
            "weed_id": weed["id"] if weed else "",
            "detail": detail,
        })

    def _record(self, p) -> dict | None:
        """The weed record for world point p, or None."""
        best, bd = None, self.same_r
        for w in self.weeds:
            d = math.dist(p, (w["x"], w["y"]))
            if d < bd:
                best, bd = w, d
        return best

    def _new_record(self, p, now: float) -> dict:
        w = {"id": len(self.weeds) + 1, "x": p[0], "y": p[1],
             "found_t": round(now, 2),
             "found_robot_x": round(self.px, 3),
             "found_robot_y": round(self.py, 3),
             "found_range": round(math.dist(p, (self.px, self.py)), 3),
             "face_t": "", "face_turn_deg": "",
             "spray_t": "", "spray_end_t": "",
             "spray_robot_x": "", "spray_robot_y": "",
             "spray_range": "", "spray_heading_err_deg": "",
             "camera_hits_while_facing": "", "status": "found"}
        self.weeds.append(w)
        return w

    def _mark(self, now: float, kind: str) -> None:
        """Fill the current target's record for FACE / SPRAY / done / skip."""
        if self.target is None:
            return
        w = self._record(self.target) or self._new_record(self.target, now)
        w["x"], w["y"] = round(self.target[0], 3), round(self.target[1], 3)
        dx, dy = self.target[0] - self.px, self.target[1] - self.py
        herr = math.degrees(wrap(math.atan2(dy, dx) - self.pyaw))
        if kind == "face":
            w["face_t"] = round(now, 2)
            w["face_turn_deg"] = round(herr, 1)
        elif kind == "spray":
            w["spray_t"] = round(now, 2)
            w["spray_robot_x"] = round(self.px, 3)
            w["spray_robot_y"] = round(self.py, 3)
            w["spray_range"] = round(math.hypot(dx, dy), 3)
            w["spray_heading_err_deg"] = round(herr, 1)
            if self.face_before_spray:
                w["camera_hits_while_facing"] = self.face_hits
            w["status"] = "spraying"
        elif kind == "sprayed":
            w["spray_end_t"] = round(now, 2)
            w["status"] = "sprayed"
        elif kind == "skipped":
            w["status"] = "skipped"
        if kind in ("face", "spray") and self.events:
            # the state change just logged this; tag it with the weed
            self.events[-1]["weed_id"] = w["id"]
        else:
            self._event(now, kind.upper(), "", w)

    def summary(self) -> dict:
        """One-line numbers for the run: what the results slide needs."""
        done = [w for w in self.weeds if w["status"] == "sprayed"]
        herr = [abs(w["spray_heading_err_deg"]) for w in done
                if w["spray_heading_err_deg"] != ""]
        t0 = self.t_start if self.t_start is not None else 0.0
        t1 = self.t_end if self.t_end is not None else \
            (self.events[-1]["t"] if self.events else t0)
        return {
            "final_state": self.state,
            "duration_s": round(t1 - t0, 1),
            "path_length_m": round(self.path_len, 3),
            "weeds_found": len(self.weeds),
            "weeds_sprayed": len(done),
            "weeds_skipped": sum(1 for w in self.weeds if w["status"] == "skipped"),
            "weeds_not_reached": sum(1 for w in self.weeds
                                     if w["status"] in ("found", "spraying")),
            "mean_spray_heading_err_deg": (round(sum(herr) / len(herr), 2)
                                           if herr else ""),
            "max_spray_heading_err_deg": round(max(herr), 2) if herr else "",
            "safety_stops": sum(1 for e in self.events
                                if e["event"] == "SAFETY_STOP"),
        }

    def _is_sprayed(self, p) -> bool:
        return any(math.dist(p, s) < self.same_r for s in self.sprayed)

    def _start_search(self, now: float, msg: str) -> None:
        self.target = None
        self.cands = []
        self.sweep_i = 0
        self.turned = 0.0
        self.last_yaw = None
        self._set("SEARCH", now, msg)

    def _resume(self, now: float, msg: str) -> None:
        """
        Go back to covering the field after a stem is dealt with.

        Returns to PATROL when there is route left, because the route is what
        finds the next weed. Falls back to SEARCH only when there is no route
        at all, which keeps the old single-spot behaviour available.
        """
        self.target = None
        self.cands = []
        if self.waypoints and self.wp_i < len(self.waypoints):
            self._set("PATROL", now, msg)
        else:
            self._start_search(now, msg)

    def _rejoin_lane(self, x: float, y: float) -> None:
        """
        Put a waypoint straight out to the side before carrying on.

        After a spray the robot is standing off the lane, pointing at the
        plant it has just treated. Driving straight at the next waypoint from
        there cuts a diagonal that passes within about 0.25 m of that plant,
        which is inside the 0.339 m the body needs: it sprays the weed and
        then walks over it.

        Rejoining the lane first, at the robot's CURRENT x, moves it directly
        away from the plant and turns the rest of the leg into a straight run
        along the lane, where the clearance was worked out in the first place.
        One inserted waypoint, and the trampling stops.
        """
        if not self.waypoints or self.wp_i >= len(self.waypoints):
            return
        lane_y = self.waypoints[self.wp_i][1]
        if abs(y - lane_y) > self.waypoint_tol:
            self.waypoints.insert(self.wp_i, (x, lane_y))

    def _untreated(self):
        return [k for k in self.known if not self._is_sprayed((k[0], k[1]))]

    def _final_report(self) -> str:
        left = len(self._untreated())
        msg = (f"complete: {len(self.known)} weeds found, "
               f"{len(self.sprayed)} treated")
        return msg if left == 0 else msg + f", {left} NOT reached"

    def _sweep_up(self, now: float) -> bool:
        """
        Add a waypoint for a weed the route never brought within reach.

        Returns True if it queued one, in which case the mission carries on
        rather than declaring itself finished.
        """
        live = self._untreated()
        if not live or len(self.sprayed) >= self.max_stems:
            return False
        if self.sweeps >= self.max_sweeps:
            return False                    # something is unreachable; stop
        k = min(live, key=lambda k: math.dist((k[0], k[1]), (self.px, self.py)))
        # approach from the side the route was already using, so the offset is
        # a direction the clearance was worked out for
        side = 1.0 if (self.waypoints and self.waypoints[-1][1] >= 0) else -1.0
        self.waypoints.append((k[0], k[1] + side * self.sweep_offset))
        self.sweeps += 1
        self._set("PATROL", now,
                  f"route done but weed at ({k[0]:.2f}, {k[1]:.2f}) is "
                  f"untreated, going back for it")
        return True

    def _drive_to(self, goal, x, y, yaw):
        """
        Velocity that walks the body towards a world point.

        Shared by PATROL and APPROACH so the two cannot drift apart: a robot
        that approaches a weed differently from how it drives a route is two
        controllers to tune and two to explain.
        """
        dx, dy = goal[0] - x, goal[1] - y
        dist = math.hypot(dx, dy)
        herr = wrap(math.atan2(dy, dx) - yaw)
        wz = max(-self.max_ang, min(self.max_ang, 1.5 * herr))
        vx = 0.0
        if abs(herr) < math.radians(20):
            vx = self.max_lin * math.cos(herr)
        return vx, wz, dist, herr

    # -- input: one detection, already converted to WORLD frame --------------
    def on_detection(self, p: tuple[float, float], now: float) -> None:
        if self._is_sprayed(p):
            return                              # already treated, ignore

        # refine a known plant we are looking at again
        for k in self.known:
            if math.dist(p, (k[0], k[1])) < self.same_r:
                a = 0.3
                k[0] += a * (p[0] - k[0])
                k[1] += a * (p[1] - k[1])
                rec = self._record((k[0], k[1]))
                if rec is not None and rec["status"] == "found":
                    rec["x"], rec["y"] = round(k[0], 3), round(k[1], 3)
                if self.target is not None and \
                        math.dist((k[0], k[1]), self.target) < self.same_r:
                    self.target = (k[0], k[1])
                    if self.state == "FACE":
                        self.face_hits += 1
                return

        if self.state in ("SPRAY", "DONE"):
            return

        # confirmation, one counter per plant
        self.cands = [c for c in self.cands if now - c[3] <= self.cand_ttl]
        for c in self.cands:
            if math.dist(p, (c[0], c[1])) < self.same_r:
                a = 0.3
                c[0] += a * (p[0] - c[0])
                c[1] += a * (p[1] - c[1])
                c[2] += 1
                c[3] = now
                break
        else:
            self.cands.append([p[0], p[1], 1, now])

        # promote anything confirmed into the known list
        for c in list(self.cands):
            if c[2] < self.confirm_hits:
                continue
            q = (c[0], c[1])
            if self._is_sprayed(q):
                continue
            if any(math.dist(q, (k[0], k[1])) < self.same_r for k in self.known):
                continue
            self.known.append([c[0], c[1]])
            self._event(now, "WEED_FOUND",
                        f"at ({c[0]:.2f}, {c[1]:.2f})",
                        self._new_record((c[0], c[1]), now))
            self.log.append(
                f"[{now:7.1f}s] {self.state:8s} weed {len(self.known)} found at "
                f"({c[0]:.2f}, {c[1]:.2f})")

        # Without a route there is no "treat in passing", so the old
        # drive-at-the-nearest-one behaviour still applies.
        if not self.treat_from_lane and self.target is None:
            live = [k for k in self.known if not self._is_sprayed((k[0], k[1]))]
            if live:
                k = min(live, key=lambda k: math.dist((k[0], k[1]), (self.px, self.py)))
                self.target = (k[0], k[1])
                self._set("APPROACH", now,
                          f"target locked at world ({k[0]:.2f}, {k[1]:.2f})")

    # -- input: closest range in the forward arc, metres ---------------------
    def set_obstacle(self, distance: float, now: float) -> None:
        self.obstacle = distance
        if distance < self.safety_distance:
            if self.blocked_since is None:
                self.blocked_since = now
                self.log.append(
                    f"[{now:7.1f}s] SAFETY   obstacle at {distance:.2f} m, "
                    f"holding position")
                self._event(now, "SAFETY_STOP", f"obstacle at {distance:.2f} m")
        else:
            if self.blocked_since is not None:
                self.log.append(f"[{now:7.1f}s] SAFETY   way is clear again")
                self._event(now, "SAFETY_CLEAR")
            self.blocked_since = None

    # -- control step: robot pose in, (vx, wz, spray) out --------------------
    def step(self, x: float, y: float, yaw: float, now: float):
        if self.t_start is None:
            self.px, self.py, self.pyaw = x, y, yaw
            self.t_start = now
            self._event(now, "START", f"{len(self.waypoints)} waypoints")
        else:
            self.path_len += math.hypot(x - self.px, y - self.py)
        self.px, self.py, self.pyaw = x, y, yaw
        if self.state == "PATROL":
            if self.wp_i >= len(self.waypoints):
                if self._sweep_up(now):
                    return 0.0, 0.0, False
                self._set("DONE", now, self._final_report())
                return 0.0, 0.0, False
            goal = self.waypoints[self.wp_i]
            vx, wz, dist, _ = self._drive_to(goal, x, y, yaw)

            # Treat in passing: fire when the nozzle can reach, and give up on
            # a weed the robot has already driven past rather than turning
            # back for it. Coverage is the route's job; if a weed is missed
            # the next pass gets it, which is exactly how the real machines
            # behave.
            if self.treat_from_lane:
                live = [k for k in self.known
                        if not self._is_sprayed((k[0], k[1]))]
                if live:
                    k = min(live, key=lambda k: math.hypot(k[0] - x, k[1] - y))
                    td = math.hypot(k[0] - x, k[1] - y)
                    if td <= self.spray_reach:
                        self.target = (k[0], k[1])
                        if self.face_before_spray:
                            self.face_hits = 0
                            bearing = wrap(math.atan2(k[1] - y, k[0] - x) - yaw)
                            self._set("FACE", now,
                                      f"weed at ({k[0]:.2f}, {k[1]:.2f}) in reach, "
                                      f"{td:.2f} m away; turning "
                                      f"{math.degrees(bearing):+.0f} deg to point "
                                      f"camera and lidar at it")
                            return 0.0, 0.0, False
                        self._set("SPRAY", now,
                                  f"level with weed at ({k[0]:.2f}, {k[1]:.2f}), "
                                  f"{td:.2f} m to the side")
                        return 0.0, 0.0, True
            if dist <= self.waypoint_tol:
                self.wp_i += 1
                if self.wp_i >= len(self.waypoints):
                    if self._sweep_up(now):
                        return 0.0, 0.0, False
                    self._set("DONE", now, self._final_report())
                    return 0.0, 0.0, False
                self._set("PATROL", now,
                          f"waypoint {self.wp_i} of {len(self.waypoints)}: "
                          f"heading for ({self.waypoints[self.wp_i][0]:.2f}, "
                          f"{self.waypoints[self.wp_i][1]:.2f})")
                return 0.0, 0.0, False
            # Same safety rule as APPROACH: stop driving, keep turning, and
            # give up on THIS waypoint rather than the whole mission.
            if self.blocked_since is not None:
                vx = 0.0
                if now - self.blocked_since > self.blocked_timeout:
                    self.wp_i += 1
                    self._set("PATROL", now,
                              f"blocked for {self.blocked_timeout:.0f}s, "
                              f"skipping to waypoint {self.wp_i}")
                    return 0.0, 0.0, False
            return vx, wz, False

        if self.state == "FACE":
            dx, dy = self.target[0] - x, self.target[1] - y
            herr = wrap(math.atan2(dy, dx) - yaw)
            timed_out = now - self.t_state > self.face_timeout
            if abs(herr) <= self.face_tol or timed_out:
                ahead = ("lidar arc clear" if self.obstacle > math.hypot(dx, dy)
                         else f"lidar return at {self.obstacle:.2f} m in the way")
                self._set("SPRAY", now,
                          (f"facing weed ({math.degrees(herr):+.1f} deg off), "
                           if not timed_out else
                           f"could not settle heading in {self.face_timeout:.0f}s, "
                           f"spraying {math.degrees(herr):+.1f} deg off, ")
                          + f"{math.hypot(dx, dy):.2f} m away, camera saw it "
                          f"{self.face_hits}x while turning, {ahead}")
                return 0.0, 0.0, True
            # Proportional turn with a floor, so the last few degrees do not
            # take forever: a hexapod's gait barely turns below ~0.08 rad/s.
            wz = max(-self.max_ang, min(self.max_ang, 1.5 * herr))
            if abs(wz) < 0.10:
                wz = math.copysign(0.10, herr)
            return 0.0, wz, False

        if self.state == "SEARCH":
            if self.last_yaw is not None:
                self.turned += wrap(yaw - self.last_yaw)
            self.last_yaw = yaw
            goal = self.sweep[self.sweep_i]
            err = goal - self.turned
            if abs(err) < math.radians(3):
                self.sweep_i += 1
                if self.sweep_i >= len(self.sweep):
                    if self.waypoints and self.wp_i < len(self.waypoints):
                        self._resume(now, "nothing new here, back to the route")
                        return 0.0, 0.0, False
                    self._set("DONE", now, "full search turn, nothing new")
                    return 0.0, 0.0, False
            wz = math.copysign(self.max_ang * 0.8, err)
            return 0.0, wz, False

        if self.state == "APPROACH":
            dx, dy = self.target[0] - x, self.target[1] - y
            dist = math.hypot(dx, dy)
            herr = wrap(math.atan2(dy, dx) - yaw)
            if dist <= self.standoff:
                self._set("SPRAY", now, f"arrived, {dist:.2f} m from stem")
                return 0.0, 0.0, True
            if now - self.t_state > self.approach_timeout:
                self._mark(now, "skipped")
                self.sprayed.append(self.target)     # skip it, don't loop
                self._rejoin_lane(x, y)
                self._resume(now, "approach timed out, skipping stem")
                return 0.0, 0.0, False
            wz = max(-self.max_ang, min(self.max_ang, 1.5 * herr))
            # walk only when roughly facing it; slow down near the stop point
            vx = 0.0
            if abs(herr) < math.radians(20):
                vx = self.max_lin * math.cos(herr) * min(1.0, (dist - self.standoff) / 0.15 + 0.3)

            # SAFETY STOP. Turning stays allowed on purpose: rotating in place
            # cannot reduce the distance to something in front, and it is how
            # the robot gets itself out of the corner it walked into.
            if self.blocked_since is not None:
                vx = 0.0
                if now - self.blocked_since > self.blocked_timeout:
                    self._mark(now, "skipped")
                    self.sprayed.append(self.target)   # unreachable, skip it
                    self._rejoin_lane(x, y)
                    self._resume(
                        now, f"blocked for {self.blocked_timeout:.0f}s, "
                             f"abandoning this stem")
                    return 0.0, 0.0, False
            return vx, wz, False

        if self.state == "SPRAY":
            if now - self.t_state >= self.spray_time:
                self._mark(now, "sprayed")
                self.sprayed.append(self.target)
                n = len(self.sprayed)
                if n >= self.max_stems:
                    self._set("DONE", now, f"sprayed {n} stems, mission complete")
                    return 0.0, 0.0, False
                self._rejoin_lane(x, y)
                self._resume(now, f"sprayed stem {n}, back to the route")
                return 0.0, 0.0, False
            return 0.0, 0.0, True

        return 0.0, 0.0, False                  # DONE


# ----------------------------------------------------------------------------
# PART 1b: the run log on disk. No ROS either, so it is tested with the logic.
# ----------------------------------------------------------------------------
EVENT_FIELDS = ["t", "event", "state", "robot_x", "robot_y", "robot_yaw_deg",
                "weed_id", "detail"]
WEED_FIELDS = ["id", "status", "x", "y", "found_t", "found_range",
               "found_robot_x", "found_robot_y", "face_t", "face_turn_deg",
               "spray_t", "spray_end_t", "spray_range", "spray_robot_x",
               "spray_robot_y", "spray_heading_err_deg",
               "camera_hits_while_facing"]


def _yaml_scalar(v) -> str:
    if v is None or v == "":
        return "null"
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (int, float)):
        return repr(v)
    if hasattr(v, "__iter__") and not isinstance(v, (str, bytes, dict)):
        return "[" + ", ".join(_yaml_scalar(x) for x in v) + "]"
    t = str(v).replace('"', "'")
    return f'"{t}"'


class MissionRecorder:
    """
    One directory per run:

        events.csv    every state change, weed found, face, spray, safety stop
                      appended as it happens, so a crash loses nothing
        path.csv      the robot's believed pose once per flush (1 Hz)
        weeds.csv     one row per weed, rewritten whenever it changes
        summary.yaml  the run's numbers plus every parameter it ran with,
                      so a result can always be traced to its settings

    tools/mission_report.py reads the directory and adds ground truth.
    """

    def __init__(self, directory: str, meta: dict | None = None) -> None:
        import csv
        import os
        self._csv = csv
        self.dir = directory
        os.makedirs(directory, exist_ok=True)
        self.meta = dict(meta or {})
        self.n_written = 0
        self._ev = open(os.path.join(directory, "events.csv"), "w", newline="")
        self._evw = csv.DictWriter(self._ev, fieldnames=EVENT_FIELDS)
        self._evw.writeheader()
        self._ev.flush()
        self._path = open(os.path.join(directory, "path.csv"), "w", newline="")
        self._path.write("t,x,y,yaw_deg,state\n")

    def flush(self, logic: "MissionLogic", now: float | None = None) -> None:
        import os
        for e in logic.events[self.n_written:]:
            self._evw.writerow(e)
        self.n_written = len(logic.events)
        self._ev.flush()
        if logic.t_start is not None and now is not None:
            self._path.write(f"{now:.2f},{logic.px:.3f},{logic.py:.3f},"
                             f"{math.degrees(logic.pyaw):.1f},{logic.state}\n")
            self._path.flush()
        with open(os.path.join(self.dir, "weeds.csv"), "w", newline="") as f:
            w = self._csv.DictWriter(f, fieldnames=WEED_FIELDS,
                                     extrasaction="ignore")
            w.writeheader()
            for r in logic.weeds:
                w.writerow(r)
        lines = ["summary:"]
        lines += [f"  {k}: {_yaml_scalar(v)}" for k, v in logic.summary().items()]
        lines.append("parameters:")
        lines += [f"  {k}: {_yaml_scalar(v)}" for k, v in sorted(self.meta.items())]
        with open(os.path.join(self.dir, "summary.yaml"), "w") as f:
            f.write("\n".join(lines) + "\n")

    def close(self, logic: "MissionLogic") -> None:
        self.flush(logic)
        self._ev.close()
        self._path.close()


# ----------------------------------------------------------------------------
# PART 2: the ROS 2 node. Only plumbing: TF in, topics in and out.
# ----------------------------------------------------------------------------


def _pairs(flat):
    """[x1, y1, x2, y2, ...] -> [(x1, y1), (x2, y2), ...], tolerating None."""
    if not flat:
        return []
    if len(flat) % 2:
        raise ValueError(
            f"patrol_waypoints needs an even number of values, got {len(flat)}")
    return [(float(flat[i]), float(flat[i + 1])) for i in range(0, len(flat), 2)]


def main() -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from geometry_msgs.msg import PointStamped, Twist
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool, String
    from gazebo_msgs.srv import DeleteEntity, SpawnEntity
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker
    from tf2_ros import Buffer, TransformListener

    # Visual only, static, no collision and no inertia: this is a picture of
    # a sprayed plant, not a physical object. Anything with mass or contact
    # here would be six more candidates in every physics step for no gain.
    # A wet patch on the soil plus a few droplets, translucent, static and
    # visual-only. A sphere floating at the plant read as a beach ball; this
    # reads as "this plant has been treated", which is what the picture has
    # to say at the end of a run.
    MARKER_SDF = """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <visual name="patch">
        <pose>0 0 0.002 0 0 0</pose>
        <geometry><cylinder><radius>{r}</radius><length>0.004</length></cylinder></geometry>
        <material>
          <ambient>0.10 0.35 0.55 0.45</ambient>
          <diffuse>0.25 0.65 0.95 0.45</diffuse>
          <specular>0.3 0.3 0.3 1</specular>
        </material>
      </visual>
      <visual name="mist_a">
        <pose>0.02 0.01 0.070 0 0 0</pose>
        <geometry><sphere><radius>0.032</radius></sphere></geometry>
        <material>
          <ambient>0.20 0.45 0.65 0.30</ambient>
          <diffuse>0.35 0.75 1.00 0.30</diffuse>
        </material>
      </visual>
      <visual name="mist_b">
        <pose>-0.03 0.02 0.115 0 0 0</pose>
        <geometry><sphere><radius>0.024</radius></sphere></geometry>
        <material>
          <ambient>0.20 0.45 0.65 0.25</ambient>
          <diffuse>0.35 0.75 1.00 0.25</diffuse>
        </material>
      </visual>
      <visual name="mist_c">
        <pose>0.01 -0.03 0.155 0 0 0</pose>
        <geometry><sphere><radius>0.016</radius></sphere></geometry>
        <material>
          <ambient>0.20 0.45 0.65 0.20</ambient>
          <diffuse>0.35 0.75 1.00 0.20</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""

    # THE JET. A fan of four translucent cylinders widening from the tip to
    # the plant, plus a few droplets where it lands. Gazebo Classic has no
    # cone primitive, so the taper is built from stepped cylinders. Static and
    # visual-only for the same reasons as the patch above; it exists only for
    # the seconds SPRAY lasts and is deleted afterwards.
    def jet_sdf(name: str, length: float) -> str:
        segs = []
        n = 4
        for i in range(n):
            seg = length / n
            z = seg * (i + 0.5)
            r = 0.004 + 0.022 * (i + 0.5) / n
            a = 0.55 - 0.08 * i
            segs.append(f"""
      <visual name="fan_{i}">
        <pose>0 0 {z:.4f} 0 0 0</pose>
        <geometry><cylinder><radius>{r:.4f}</radius><length>{seg:.4f}</length></cylinder></geometry>
        <material>
          <ambient>0.20 0.50 0.80 {a:.2f}</ambient>
          <diffuse>0.40 0.80 1.00 {a:.2f}</diffuse>
        </material>
        <transparency>{1.0 - a:.2f}</transparency>
      </visual>""")
        for j, (ox, oy, rr) in enumerate(((0.02, 0.0, 0.014),
                                          (-0.015, 0.015, 0.011),
                                          (0.0, -0.02, 0.010))):
            segs.append(f"""
      <visual name="drop_{j}">
        <pose>{ox} {oy} {length - 0.01:.4f} 0 0 0</pose>
        <geometry><sphere><radius>{rr}</radius></sphere></geometry>
        <material>
          <ambient>0.20 0.50 0.80 0.5</ambient>
          <diffuse>0.40 0.80 1.00 0.5</diffuse>
        </material>
      </visual>""")
        return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">{''.join(segs)}
    </link>
  </model>
</sdf>"""

    class StemMission(Node):
        def __init__(self) -> None:
            super().__init__("stem_mission")
            d = self.declare_parameter
            self.logic = MissionLogic(
                max_lin=d("max_linear_speed", 0.08).value,
                max_ang=d("max_angular_speed", 0.30).value,
                standoff=d("standoff", 0.30).value,
                same_stem_radius=d("same_stem_radius", 0.25).value,
                confirm_hits=d("confirm_hits", 3).value,
                spray_time=d("spray_time", 3.0).value,
                max_stems=d("max_stems", 3).value,
                safety_distance=d("safety_distance", 0.35).value,
                blocked_timeout=d("blocked_timeout", 15.0).value,
                # The coverage route, as a flat [x1, y1, x2, y2, ...] list
                # because ROS 2 parameters have no list-of-pairs type. An
                # empty list means "stand and turn", the old behaviour.
                waypoints=_pairs(d(
                    "patrol_waypoints",
                    rclpy.Parameter.Type.DOUBLE_ARRAY).value),
                waypoint_tol=d("waypoint_tol", 0.25).value,
                # How far the nozzle throws sideways. 0.0 disables treating
                # in passing and restores the drive-at-the-weed behaviour.
                spray_reach=(d("spray_reach", 0.0).value or None),
                # Turn the body (and with it camera and lidar) to face the
                # weed before spraying. See MissionLogic.
                face_before_spray=d("face_before_spray", False).value,
                face_tol=math.radians(d("face_tol_deg", 5.0).value),
                face_timeout=d("face_timeout", 20.0).value,
            )
            # Half-angle of the arc the safety stop watches, each side of
            # straight ahead. Wide enough to cover the body, narrow enough
            # that a wall the robot is walking PAST does not stop it.
            self.safety_arc = float(d("safety_arc_deg", 35.0).value)
            self.marker_radius = d("marker_radius", 0.11).value
            self.spawn_markers = d("spawn_markers", True).value
            # "world" = ground truth from body_driver (the old demo).
            # "map"   = the SLAM estimate: map -> odom from slam_toolbox,
            #           odom -> base_link from leg odometry. Everything this
            #           node does, route, weed memory and spraying, then runs
            #           on what the robot believes, not on what Gazebo knows.
            self.world = d("world_frame", "world").value
            # Where the jet leaves the robot, and where on the plant it aims.
            self.nozzle_frame = d("nozzle_frame", "spray_nozzle_tip").value
            self.aim_height = float(d("spray_aim_height", 0.12).value)
            self.show_jet = bool(d("show_jet", True).value)
            # Run log. One directory per run under log_dir, named by start
            # time and run_label (farm.launch.py passes the target colour).
            log_dir = d("log_dir", "~/.ros/mission_logs").value
            label = d("run_label", "").value
            self.tf = Buffer()
            TransformListener(self.tf, self)

            self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
            self.pub_spray = self.create_publisher(Bool, "/spray", 10)
            self.pub_state = self.create_publisher(String, "/mission/state", 10)
            self.create_subscription(PointStamped, "/stem/position", self.on_stem, 10)
            # Sensor QoS: scans are best-effort by convention, and a reliable
            # subscriber silently receives nothing from a best-effort talker.
            self.create_subscription(LaserScan, "/scan", self.on_scan,
                                     qos_profile_sensor_data)
            self.spawn_cli = self.create_client(SpawnEntity, "/spawn_entity")
            self.delete_cli = self.create_client(DeleteEntity, "/delete_entity")
            self.pub_jet = self.create_publisher(Marker, "/spray/marker", 10)
            self.pub_target = self.create_publisher(
                PointStamped, "/spray/target", 10)
            self.jet_name: str | None = None

            import os
            import time as _time
            stamp = _time.strftime("%Y%m%d_%H%M%S")
            run_dir = os.path.join(os.path.expanduser(log_dir),
                                   stamp + (f"_{label}" if label else ""))
            meta = {name: p.value for name, p in self._parameters.items()}
            meta["run_started_wall"] = _time.strftime("%Y-%m-%d %H:%M:%S")
            try:
                self.rec = MissionRecorder(run_dir, meta)
                self.get_logger().info(f"mission log: {run_dir}")
            except Exception as e:
                self.rec = None
                self.get_logger().warn(f"mission log disabled: {e}")
            self.create_timer(1.0, self.flush_log)
            self.prev_state = self.logic.state
            self.n_marker = 0
            self.create_timer(0.1, self.on_timer)
            self.n_log = 0
            self.get_logger().info("stem_mission up, waiting for TF world -> base_link")

        def pose(self, stamp=None):
            """
            Robot pose in world_frame. With a stamp, the pose AT that time.

            A camera frame is rendered, detected and delivered some tens of
            milliseconds before this callback runs, and under SLAM the map
            frame itself is corrected in jumps. Converting a detection with
            the LATEST pose smears it along the path while the robot turns;
            converting it with the pose at the image's own timestamp does
            not. Falls back to the latest pose if TF has not got that time.
            """
            t = None
            if stamp is not None:
                try:
                    t = self.tf.lookup_transform(
                        self.world, "base_link", Time.from_msg(stamp))
                except Exception:
                    t = None
            if t is None:
                try:
                    t = self.tf.lookup_transform(self.world, "base_link", Time())
                except Exception:
                    return None
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return t.transform.translation.x, t.transform.translation.y, yaw

        def now_s(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def on_stem(self, msg: PointStamped) -> None:
            p = self.pose(msg.header.stamp)
            if p is None:
                return
            x, y, yaw = p
            bx, by = msg.point.x, msg.point.y
            # base_link -> world: rotate by yaw, then translate
            wx = x + bx * math.cos(yaw) - by * math.sin(yaw)
            wy = y + bx * math.sin(yaw) + by * math.cos(yaw)
            self.logic.on_detection((wx, wy), self.now_s())

        def spray_marker(self, x: float, y: float) -> None:
            """Spawn one blue sphere at (x, y). Never blocks the control loop."""
            if not self.spawn_markers:
                return
            if not self.spawn_cli.service_is_ready():
                self.get_logger().warn(
                    "/spawn_entity not available, no marker spawned "
                    "(the mission itself is unaffected)")
                return
            self.n_marker += 1
            name = f"spray_{self.n_marker}"
            req = SpawnEntity.Request()
            req.name = name
            req.xml = MARKER_SDF.format(name=name, r=self.marker_radius)
            req.initial_pose.position.x = float(x)
            req.initial_pose.position.y = float(y)
            req.initial_pose.position.z = 0.0     # the patch sits ON the soil
            req.reference_frame = "world"
            self.spawn_cli.call_async(req)      # fire and forget, on purpose

        def nozzle_world(self):
            """World position of the nozzle tip, or None if TF lacks it."""
            try:
                t = self.tf.lookup_transform(self.world, self.nozzle_frame, Time())
            except Exception:
                return None
            v = t.transform.translation
            return (v.x, v.y, v.z)

        def jet_on(self, tx: float, ty: float) -> None:
            """Draw the jet from the nozzle to the weed: Gazebo and RViz."""
            start = self.nozzle_world()
            if start is None:
                self.get_logger().warn(
                    f"no TF {self.world} -> {self.nozzle_frame}; is the "
                    f"nozzle in the URDF (enable_nozzle:=true)? spraying "
                    f"without drawing the jet")
                return
            end = (tx, ty, self.aim_height)
            length, q = jet_geometry(start, end)

            tgt = PointStamped()
            tgt.header.stamp = self.get_clock().now().to_msg()
            tgt.header.frame_id = self.world
            tgt.point.x, tgt.point.y, tgt.point.z = end
            self.pub_target.publish(tgt)

            # RViz: an arrow from nozzle to plant
            m = Marker()
            m.header = tgt.header
            m.ns, m.id = "spray_jet", 0
            m.type, m.action = Marker.ARROW, Marker.ADD
            m.points = [Point(x=start[0], y=start[1], z=start[2]),
                        Point(x=end[0], y=end[1], z=end[2])]
            m.scale.x, m.scale.y, m.scale.z = 0.02, 0.05, 0.06
            m.color.r, m.color.g, m.color.b, m.color.a = 0.3, 0.7, 1.0, 0.8
            self.pub_jet.publish(m)

            self.get_logger().info(
                f"SPRAY  nozzle ({start[0]:.2f}, {start[1]:.2f}, {start[2]:.3f}) "
                f"-> weed ({tx:.2f}, {ty:.2f}), throw {length:.2f} m")

            if not (self.show_jet and self.spawn_cli.service_is_ready()):
                return
            self.jet_name = f"spray_jet_{self.n_marker}"
            req = SpawnEntity.Request()
            req.name = self.jet_name
            req.xml = jet_sdf(self.jet_name, length)
            req.initial_pose.position.x = float(start[0])
            req.initial_pose.position.y = float(start[1])
            req.initial_pose.position.z = float(start[2])
            (req.initial_pose.orientation.x, req.initial_pose.orientation.y,
             req.initial_pose.orientation.z, req.initial_pose.orientation.w) = q
            req.reference_frame = "world"
            self.spawn_cli.call_async(req)

        def jet_off(self) -> None:
            m = Marker()
            m.header.frame_id = self.world
            m.ns, m.id, m.action = "spray_jet", 0, Marker.DELETE
            self.pub_jet.publish(m)
            if self.jet_name and self.delete_cli.service_is_ready():
                req = DeleteEntity.Request()
                req.name = self.jet_name
                self.delete_cli.call_async(req)
            self.jet_name = None

        def on_scan(self, msg: LaserScan) -> None:
            """Closest valid return inside the forward arc."""
            half = math.radians(self.safety_arc)
            closest = float("inf")
            for i, r in enumerate(msg.ranges):
                if not (msg.range_min < r < msg.range_max) or math.isinf(r):
                    continue                    # no return, or out of spec
                a = msg.angle_min + i * msg.angle_increment
                if abs(wrap(a)) <= half:
                    closest = min(closest, r)
            self.logic.set_obstacle(closest, self.now_s())

        def on_timer(self) -> None:
            p = self.pose()
            if p is None:
                return
            vx, wz, spray = self.logic.step(*p, self.now_s())

            # Spawn on the TRANSITION into SPRAY, not while spraying, or the
            # 3 second spray would spawn 30 spheres on top of each other.
            if self.logic.state == "SPRAY" and self.prev_state != "SPRAY" \
                    and self.logic.target is not None:
                self.spray_marker(*self.logic.target)
                self.jet_on(*self.logic.target)
            if self.prev_state == "SPRAY" and self.logic.state != "SPRAY":
                self.jet_off()
            self.prev_state = self.logic.state
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = float(vx), float(wz)
            self.pub_cmd.publish(cmd)
            self.pub_spray.publish(Bool(data=spray))
            self.pub_state.publish(String(data=self.logic.state))
            while self.n_log < len(self.logic.log):
                self.get_logger().info(self.logic.log[self.n_log])
                self.n_log += 1

        def flush_log(self) -> None:
            if self.rec is not None:
                try:
                    self.rec.flush(self.logic, self.now_s())
                except Exception as e:
                    self.get_logger().warn(f"mission log write failed: {e}",
                                           throttle_duration_sec=10.0)

        def stop(self) -> None:
            if self.rec is not None:
                try:
                    self.rec.close(self.logic)
                    print(f"stem_mission: log saved in {self.rec.dir}")
                except Exception:
                    pass
            self.jet_off()
            self.pub_cmd.publish(Twist())
            self.pub_spray.publish(Bool(data=False))

    rclpy.init()
    node = StemMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
