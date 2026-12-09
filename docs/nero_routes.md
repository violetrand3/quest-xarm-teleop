# Saved routes on the NERO arms: go to a spot by itself, do the fine work by hand

A **route** takes one arm by itself from its default position (`ready`) to a named spot on the bench (above rack A,
above the centrifuge, ...), along a path a person drove it once with teleop, and back the same way. Only the travel is
automatic: the delicate part at the spot (placing and holding tubes) stays with teleop.

- Each arm has its own routes: `left_rackA` and `right_rackA` are two different routes.
- A route always starts at `ready`. To go from one spot to another, the arm comes home first.
- The programs: `scripts/arm_routes.py` (recording, saving, playing), `yam_control.py` (the moves), `yam_live.py`
  (the session and `--go`), `scripts/teleop nero-go` / `nero-routes`. Tests: `tests/test_arm_routes.py`,
  `tests/test_nero_routes_sim.py`.

## In the headset (scripts/teleop nero-try / nero-record / nero-sim)

Each hand's **thumbstick** works its own arm's routes. The headset's status strip shows, per arm, the chosen spot and
what a click would do, e.g. `left arm: >rackA (click: go)` or `left arm: at rackA (click: back home)`.

| Thumbstick | What happens |
|---|---|
| flick left / right | choose the spot (from `NERO_SPOTS` in the settings) |
| click, the arm at ready | the arm goes along its saved route to the chosen spot |
| click, the arm at or near a spot | the arm goes back to ready along that spot's route |
| click during a move | the move stops; the arm holds where it is |
| side grip during a move | the move stops, and that hand has the arm from there (as after any grip press) |
| hold down 1.5 s, the arm at ready | recording a route to the chosen spot starts |
| hold down 1.5 s while recording | the route is saved |

Start a move with the side grip released. The gripper is never moved by a route: what the arm holds stays held.

### Recording a route

1. The arm is at `ready`. After the session starts, both arms are there.
2. Flick the stick to the spot's name, then **hold the stick down 1.5 s**. The strip shows `RECORDING rackA`.
3. Drive the arm there with teleop as usual: side grip, move, release. Take the way you want it to take: clear of
   the racks, the instruments and the other arm, and end **above** the spot, not in it.
4. **Hold the stick down 1.5 s** again: saved. The strip shows `route to rackA saved (N points, left_rackA.json)`.
5. Click to bring it back and check the route: click again and it goes there by itself.

Recording again under the same name replaces the route. The old one is kept as `left_rackA.prev.json`. The saved
path is the driven one simplified to a few points; it stays within 1 degree of it on every joint.

## Without the headset: scripts/teleop nero-go

```
scripts/teleop nero-go left rackA    # the left arm, from ready to rack A along its route; then it holds there
scripts/teleop nero-go left home     # back to ready along the route of the spot it stands at
```

It asks the go/no-go questions first. An arm that is switched off is then switched on and brought to ready, as at a
session's start. Ctrl-C stops the move where the arm is. Afterwards both arms stay on and hold. The next `nero-go` or
session takes them from there, and `tele.sh park left` / `right` parks them.

A session (nero-try / nero-record) refuses to start while an arm that is on stands at a spot: its start-up would walk
the arm straight to ready, not along the route. It says so; `scripts/teleop nero-go <arm> home` first.

## Where the routes are, and sharing them

- On the NERO PC, routes are saved in `~/nero-teleop/routes/nero/<arm>_<spot>.json` (the installed copy's folder).
  A sync never removes them.
- `scripts/teleop nero-routes` copies them into this checkout's `routes/nero/` and lists them. Then
  `git add routes/nero && git commit && git push` shares them through GitHub.
- `scripts/teleop nero-sync` installs routes from `routes/nero/` that the NERO PC does not have yet. A route the NERO
  PC already has is never replaced: the PC's own recordings stay.

## The route file

One JSON file per arm and spot. Other programs can use it as it is.

```json
{
 "format": "arm-route-1", "spot": "rackA", "arm": "left",
 "robot": "nero", "cell": "0c98e0c0e397edde", "speed_level": 7.5,
 "recorded": "2026-12-09 10:12:31", "driven_s": 11.0,
 "simplified": "4 of 552 points, within 1 deg of the driven path",
 "joints": "radians, joint 1 to joint 7 of the left arm (as the lab's helper and RoboCore number them)",
 "tool_frame": "the world frame of the teleop (NERO: RoboCore's bench frame of the lab's cell: ...)",
 "starts_at": "home (the NERO: its ready pose)",
 "points": [
  {"q": [0.015708, 0.429351, -0.022689, 1.520182, -0.144862, -0.37001, 1.162389],
   "tool": {"xyz_m": [0.38, 0.4474, 0.1601], "quat_xyzw": [-0.19431, 0.98094, 2e-05, 0.00035]}, "grip": 1.0},
  ...
 ]
}
```

- `points[i].q`: the arm's 7 joint angles, in radians. The arm goes from point to point in straight lines in joint
  space (all joints together). The first point is `ready`, the last is the spot.
- `points[i].tool`: where the gripper is at that point. `xyz_m` is in metres in the bench frame: origin on the desk
  top midway between the two arm bases, x toward the wall, y toward the left arm, z up. `quat_xyzw` is its angle.
  This is for reading and for other programs; the moves use `q`.
- `points[i].grip`: the gripper opening (0 closed, 1 open) as it was driven. It is never replayed.
- `cell`: RoboCore's compiled cell the tool positions were computed with.

## Safety: what is checked, and what is not

A route move is made by the same control step as teleop, under the same rules:

- **Checked:**
  - The arm keeps clear of the other arm, of itself and of the desk. A step that would come closer than allowed waits.
    Held 3 s, the move stops.
  - The command never runs more than 7 degrees ahead of where the joints are measured. A step that would waits for the
    arm.
  - The tracking check runs, and so do the lab helper's own watchdogs and box. Either one stops both arms.
  - Speed: every joint at most 20 deg/s (`NERO_ROUTE_SPEED`, rad/s), and the tool at most 10 cm/s.
- **Not checked:** the racks, the centrifuge, the mixer and anything else on the bench are **not** in the model. A
  route is clear of them only because a person drove it clear, and only while they stay where they were. If
  something is moved, record the route again.
- "Back home" from **near** a spot first goes straight to the route's end, up to 10 cm and 25 degrees away: lift
  clear of the rack before clicking.
- When a session ends (Ctrl-C, a lost connection, the time limit), an arm at a spot first goes home along its route.
  Then both are lowered and parked as always.
- As always: someone at the arms with the e-stop in reach.

## Settings (config/teleop_session.conf)

- `NERO_SPOTS=rackA,rackB,centrifuge,roller_mixer`: the spots the thumbstick chooses among. Use letters, digits, `_`
  and `-`. A spot with a saved route but no longer in the list can still be chosen.
- `NERO_ROUTE_SPEED=0.35`: rad/s, the fastest joint during a route move. It is never more than the speed level's.
