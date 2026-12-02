# Robot tool test campaign, 2026-11-27 (partial: paused after S8)

Every gpt-pet-mcp tool exercised on the real GPTPet, with the user in the room as operator: objects
and the person placed by tape measure, every move measured marker → bumper, an iPad on a tripod
recording (clips cut by wall clock), ROS pose from `scripts/pose_truth.py`, lidar from
`scripts/clearance.py`. Driver: `scripts/campaign.py`; logs and images under
`~/robot-rig/campaign/2026-11-27/<station>/` on the Mac. The user's guide:
`gptpet-plans/Robot Tool Test Setup 11_27_2026.html`. The plan: stations S1–S13.

The user paused the campaign at 14:45 after S8. S9–S13 (doorway drives, attention, the autonomous
brain run) did not run.

## Summary

- **Eight of thirteen stations ran** (S1–S8, S7 partly). Nine of the twelve contract tools were
  exercised; the three attention tools were not.
- **Perception distances are good, labels are not.** Every object the detector saw was within 4 cm
  of the tape (one 18 cm outlier); a flat box came out as "Bench" and a water bottle as
  "GarbageCan". Passages appear only from 2 m or closer.
- **Straight moves and navigation now pass**, after four fixes found on the day: side-steps by
  turning instead of strafing, a Kinect-depth check that stops drives for what the lidar misses, a
  SLAM threshold that stops passers-by becoming walls, and Nav2's controller set to drive instead
  of crab. The chair drive ends 85 cm from the chair by tape.
- **Three things are broken and not fixed:** the Kinect does not physically tilt (`do_look` is a
  no-op on this unit), `speed_mps` is not enforced, and spins overshoot by a constant 7–10° (a
  correction is deployed but not re-measured).

## Tool scorecard

| tool | verdict | evidence | open issue |
|---|---|---|---|
| `get_current_view` | pass, with label misses | S1: 9 objects, distance error ≤ 4 cm except one (+18 cm); S2: person at 2.0 and 1.0 m exact | labels for odd shapes; bearings read 5.5° left (camera yaw); passages only ≤ 2 m; a false passage in a box/sofa gap; a zero-width passage bbox |
| `view://rgb` | pass | PNG saved in S1 | — |
| `list_destinations` | pass | every id seen so far, 2-element targets | keeps stale and duplicate passages |
| `get_map` | pass | S4: palette, robot triangle, object and passage dots | — |
| `set_nav_goal` | pass after fixes | S8 full sequence 14:40: drive `succeeded` in 20 s, gap 85 cm by tape; unknown-id error verbatim; camera levelled for the drive | `speed_mps` accepted but not enforced (0.05 m/s covered 1.12 m in 10 s vs 1.18 m at default) |
| `get_nav_status` | pass | states, goal ids, progress, reasons all as the contract | `distance_traveled_m` sums controller dithering (10.99 m for a 2 m path before the controller fix) |
| `cancel_nav` | pass | `{"canceled": true, "state": "canceled"}` on a live drive, `false` on an idle one | — |
| `do_move` ahead/back | pass | 1.0 m → 100 cm by tape (three times); 0.5 m → 55–58 cm | short moves run 3–8 cm long |
| `do_move` left/right | pass after redesign | strafing failed (20 cm real for 30, 45–170° of yaw); turn-drive-turn: 33 and 38 cm for 30, heading back within 2–6° | ~15 s per side-step, needs room to turn |
| `do_move` blocked | partial | a bottle the lidar cannot see: refused at 0.40 m, "Moved 0.23 of 2.00 m ahead, then blocked by an obstacle" from 0.7 m | blocker unnamed at close range; the stop distance never verified with tape |
| `do_rotate` | fix deployed, not re-measured | S5: 8 spins, constant overshoot +7–10° (CV 5.6 %); now subtracts 7° | needs a re-run of S5 |
| `do_look` | **fixed 2026-12-01** (failed on 11-27) | 11-27: texts and `camera.tilt_deg` correct, nothing moved. 12-01: the scene shifts 206–210 px for a 27° look (209 predicted), level again within 2 px, three runs | see "Follow-up" below |
| `set_attention`, `cancel_attention`, `get_attention_status` | not run | S10–S12 not reached (11-26 covered framing and the manual-control ending only) | and with `do_look` dead, "tilt up when close" is cosmetic |

## What changed on the day

All deployed to pj-ubuntu and pushed.

**gpt-pet-mcp** (branch `feature/mcp-server`, PR #4):

| commit | change | why |
|---|---|---|
| e5d3700 | `MoveLeft`/`MoveRight` turn 90°, drive, turn back (`GPTPET_MCP_SIDESTEP_MODE=turn`, default); `do_rotate` subtracts `GPTPET_MCP_ROTATE_OVERSHOOT_DEG` (7) | the user's decision after the strafe tests: no strafing, treat the mecanum wheels like normal wheels |
| 8b3d10a | the strafe (kept behind `SIDESTEP_MODE=strafe`) holds its heading and squares up; `STRAFE_SLIP_RATIO` knob | a 0.3 m strafe yawed the robot 45–170° |
| 7e191b8, c3c500b | `Robot.obstacle_ahead_m()`: a Kinect-depth lane check; `do_move MoveAhead` refuses or stops under 0.6 m | the robot pushed a bottle 2 m reporting "Successfully moved" |
| 05e60eb, a77fe71, b15db03 | the lane check also runs inside Nav2 drives (0.3 m wide lane, 0.45 m, two consecutive checks); a stop near the target is the arrival, elsewhere "blocked by X"; `OBJECT_STANDOFF_M` 0.5 → 0.7 | a drive ended with the camera pressed into a chair seat the lidar cannot see |
| 61bbeab, 2e3428d, c7da534 | campaign driver: tape-measure protocol (`go`/`report` gates), the user's own objects, `drive` subcommand, `s6 --from` | the floor ticks were dropped mid-morning |

**gpt-pet-v2** (branch `feature/real-profile-tests`, PR #3; also patched in place on pj-ubuntu):

| commit | change | why |
|---|---|---|
| 4aa75bc | slam_toolbox `occupancy_threshold` 0.1 → 0.65 | after 2.5 days the map was full of specks (people, objects) inflated into lethal cells; Nav2 could not plan 1 m down the hallway |
| 235fa03 | MPPI `motion_model` Omni → DiffDrive, `vy_max`/`vy_std` 0 | every hallway drive turned the robot 90° and crabbed it sideways, the same slipping strafe as above |

## Open issues, in order of impact

1. ~~**The Kinect does not tilt.**~~ Fixed 2026-12-01, see "Follow-up" below.
2. **`speed_mps` is not enforced.** Nav2's MPPI ignores the `/speed_limit` the server publishes;
   either wire it (the controller's speed-limit topic and units) or document a fixed 0.1 m/s in the
   contract text.
3. **Detector labels.** Add prompts "cardboard box", "flat box" → Box, "water bottle" and "spray
   bottle" → Bottle. Apply the measured camera yaw (≈ −5.5°) to bearings and targets.
4. **Passages.** Seen only from ≤ 2 m; a false "doorway" in a 28 px gap; a zero-width bbox; the
   registry keeps stale ones. Sweep `GPTPET_MCP_FLOOR_TOL` and the gap constants offline on the
   saved `s3_far/near.npz`.
5. **The lane check's limits.** The Kinect reads ~0.52 m for anything closer than its minimum range
   and cannot see a low object inside ~0.25 m of the lens. The stop distance was never taped (the
   planned re-run with the bottle at 60 cm did not happen), and the blocker stays unnamed at that
   range (no near-range re-detect).
6. **Spin overshoot correction unverified.** Re-run S5 with the 7° correction.
7. **Odometry scale.** Spins read 6 % high by wheels vs SLAM; short drives run 3–8 cm long by tape.
   A wheel-radius/lever check in gpt-pet-v2's `controllers.yaml`.
8. **Mecanum lateral coupling.** The held strafe needed ~55° of wheel rotation per 0.3 m to keep the
   body straight: a wheel's roller orientation or one wheel not pulling sideways. A hardware look
   before strafing is ever turned back on.
9. **Drive quality.** Arrival beside the target rather than facing it; the progress counter sums
   dithering. Add a final "face the target" turn; measure progress along the path, not the trail.
10. **Rig.** `pose_truth.py` often missed the SLAM pose (wait longer for `map→base_link`). The iPad
    stream stopped at 12:42 (OctoStream suspended) and never came back, so S6's second half, S7 and
    S8 have no clips. The A1 doorway tape was never taken.

## Not done

- **Stations S9–S13**: doorway drives with the user and a box in the way, aim and approach, back-up
  and loss of a person, greet/standoff/follow, the autonomous brain run on GPT-5.6 Luna.
- **Re-measures**: S5 spins with the overshoot correction; S7 stop distance with a taped 60 cm.
- **Codification** (the plan's after-campaign step): `test_robot_nav_live.py`, detector and passage
  frame fixtures from the saved `.npz`, tolerances from today's numbers. Not written yet.

## Where things were left (11-27, 14:45)

The robot at HOME (stored 14:40), chair and box still placed. On pj-ubuntu: the server launch
restarted 14:33 in tmux `server`, window `launch` (fresh map, DiffDrive controller), gpt-pet-mcp
restarted in `server:mcp` with every fix above. The robot's client launch from 10:04 in tmux
`client` on the Jetson.

---

## Detailed log

### Pre-flight

| check | result |
|---|---|
| P1 iPad stream | OctoStream at rtsp://192.168.1.121:554/stream → mediamtx on the Mac; frames and clips cut fine until 12:42 |
| P2 clocks | Mac vs pj-ubuntu offset −0.01 s |
| P3 server/ROS | robot rebooted at 10:04 (no tmux): client launch started by ssh; "Kinect streaming" + "mecanum_drive_controller is active" at 10:05; server health ok; `pytest -m server` 7 passed |
| P4 clearance + HOME | lidar at HOME: ahead 1.19 m, left 0.74, behind 0.93, right 0.93 (the user and props nearby) |
| P5 camera geometry | floor-plane fit: height 0.287 m (config 0.30), pitch −1.8°: pass. Forward offset measured later at S3: 0.084 m (config 0.08) |
| P6 baseline | first view had Shoe, Person, Mirror; `get_map` ok; status idle |
| P7 stop switch | `bin/stop_robot.py` and `bin/nav/nav_goal.py` present on pj-ubuntu |
| P8 doorway | the user's tape never taken; map ray-cast: first occupied cell 2.95 m ahead, hallway ≈ 1.5 m wide |

Scene: the robot on the hard floor at the edge of a rug, nose toward a hallway (a mirror at its
end), a white sofa to its right.

### S1 detector recall and range

Protocol change at 10:30: the floor ticks were dropped; the user chooses the objects and tapes
them from the bumper to the nearest face; the readings are the truth.

**Round 1, first attempt** (10:11, "box 30 cm, backpack 60 cm, chair 90 cm"): not
bumper-to-nearest-face readings (the clip shows the box ≈ 0.75 m out). Not scored; kept as
`s1_r1_attempt1/`.

**Round 1** (10:49):

| object | tape | seen | `distance_m` | error | bbox bearing | note |
|---|---|---|---|---|---|---|
| Box (flat cardboard lid, ~12 cm tall) | 0.762 | 3/3 as **Bench** | 0.8 | +0.04 | — | label miss |
| Backpack (upright) | 1.524 | 3/3 | 1.7 | +0.18 (12 %) | −7.5° | just outside max(0.15 m, 10 %) |
| Chair | 2.286 | 3/3 | 2.3 | +0.01 | −5.3° | pass |

**Round 2** (11:10):

| object | tape | seen as | `distance_m` | error | bbox bearing | expected | note |
|---|---|---|---|---|---|---|---|
| Box (same flat lid) | 0.76 | **Bench** 3/3 | 0.8 | +0.04 | −8° | 0° | same miss |
| WaterBottle | 1.52 | **GarbageCan** 3/3 | 1.5 | −0.02 | −5.2° | 0° | no "water bottle" prompt |
| Chair | 2.50 | Chair 3/3 | 2.5 | 0.00 | −5.3° | 0° | pass; also boxed as Stool/SideTable |
| SprayBottle | 1.57 (1.52 ahead, 0.41 left) | Bottle 3/3 | 1.6 | +0.03 | −20.7° | −15.1° | pass |

Every object on the nose line reads 5–8° left of the image centre, and the spray bottle 5.6° left
of its tape bearing: a camera yaw of ≈ −5.5° relative to the base. Real extras per view (Rug, Sofa,
Pillow, a plant down the hall) inflate the "false labels" count; the true mislabels are Bench and
GarbageCan. A false passage (`psg:1`, "doorway, ~1.1 m wide" at 0.5 m) sat in the box/sofa gap in
both rounds. Frames saved: `regression/data/robot_frames/s1_r1.npz`, `s1_r2.npz`.

### S2 do_look with a person on the nose line (11:15, 11:19)

- Texts verbatim; `camera.tilt_deg` 0 → 27 → 0 twice at each spot: the contract side passes.
- Person `distance_m` 2.0 m at the 2 m spot and 1.0–1.1 m at the 1 m spot: pass.
- **No physical tilt**: the "up" frame is identical to the level one (same bbox, the tape on the
  floor at the same rows), the floor-plane pitch stayed −1.2 to −2.1°, `/kinect/tilt_state` stayed
  0.0, while the driver logged every command. The 11-26 "tilted up, framed" result was the
  commanded value.
- `do_rotate RotateLeft 10`: SLAM 17.4° (overshoot worst for small angles); tilt kept.

### S3 passages and a measured 1 m roll (11:21–11:25)

- From HOME (hallway end ≈ 3 m): no passage in 3/3 views.
- `MoveAhead 1.0`: tape **100 cm**, wheels 1.025 m, tool "Successfully moved 1.00 m ahead".
- From 1 m closer: "hallway, ~1.6 m wide" at 1.6 m in one view, "doorway, ~0.9 m wide" at 3.2 m in
  two (with a zero-width bbox): kinds flip between views.
- Wall view: no passage (pass); camera forward offset 0.084 m vs config 0.08 (pass).

### S4 map baseline (11:26)

`get_map`: unknown grey, free white, walls black, the robot triangle, object and passage dots.
Pass.

### S5 rotation (11:29–11:31, marker at the bumper)

| command | SLAM Δyaw | wheels | EKF |
|---|---|---|---|
| RotateLeft 90 | 100.1 | 105.9 | 98.5 |
| RotateRight 90 | 100.7 | 106.6 | 101.6 |
| RotateLeft 30 | 36.9 | 39.9 | 33.8 |
| RotateRight 30 | 38.3 | 40.0 | 38.1 |
| RotateLeft 90 ×4 | 100.6, 99.5, 99.7, 98.4 | 105.8, 105.8, 106.6, 109.4 | 99.7, 98.3, 99.6, 97.0 |

A constant +7–10° per spin (10 → 17, 30 → 37, 90 → 100), CV 5.6 %: the Nav2 Spin's stop, not a
scale. No translation. The user's closure after the four lefts: 0 cm, pointing left (direction
agrees; SLAM re-localised during the spins, so the per-spin deltas are the trustworthy figure).

### S6 manual moves (11:38–13:06, marker before each, tape after)

First pass, with strafes:

| move | tape | wheels | EKF | tool text | note |
|---|---|---|---|---|---|
| MoveAhead 0.5 | **58.4 cm** | +0.527 | +0.526 | "Successfully moved 0.50 m ahead" | 8 cm long |
| MoveBack 0.5 | **55.4 cm** | −0.529 | −0.528 | "Successfully moved 0.50 m back" | 5 cm long |
| MoveRight 0.3 (strafe) | **20.3 cm**, body turned | −0.409 right | +72° yaw | "Successfully moved 0.31 m to the right" | wheels slipped 2:1, the body swung ≈ 45° (clip and the user's photo); the tool noticed nothing |
| MoveLeft 0.3 (strafe) | not measured | +0.981 left | −151° yaw | "Moved 0.05 of 0.30 m to the left, then blocked by an obstacle" | the robot spun ≈ 170° and stopped at the rug edge |

Fix attempts (12:00–12:52, the campaign paused at the user's request "keep trying the left move
until it works"): a heading-held strafe moved the body straight by its own sensors (0.31 m, < 2°)
but a camera-parallax check showed ≈ 0.12–0.17 m of real motion for an odometry claim of 0.34 m,
and the user saw it barely move. **The user's decision (12:52): no strafing.** Turn-drive-turn,
first trial: SLAM 0.311 m left, wheels 0.308, EKF 0.309, yaw −2.2°: the first time all three agree.

Second pass, side-steps by turning (12:56–13:06, the robot reset to HOME):

| move | tape | wheels | EKF | tool | time |
|---|---|---|---|---|---|
| MoveRight 0.3 | **38.1 cm** | −0.321, +5.8° | −0.323, +1.7° | "Successfully moved 0.30 m to the right" | 7.5 s |
| MoveLeft 0.3 | **33.1 cm** | +0.311, −4.4° | +0.311, −5.6° | "Successfully moved 0.30 m to the left" | 8.4 s |
| MoveAhead 1.0 | **100 cm** | +1.027 | +1.027 | "Successfully moved 1.00 m ahead" | 10.4 s |
| MoveBack 1.0 | **100 cm** | −1.024 | −1.023 | "Successfully moved 1.00 m back" | 10.9 s |

The 1 m drives are exact by tape; the 0.3–0.5 m ones run 3–8 cm long.

### S7 blocked move (13:13–13:44, the user's blocker: a water bottle)

- **13:14, bottle at 50 cm, no depth check yet**: the detector never labelled it; `MoveAhead 2.0`
  returned "Successfully moved 2.00 m ahead" and pushed it the whole way (the user's report). The
  lidar plane never sees a thin, low object, so DriveOnHeading's costmap never held it.
- **Fix**: the Kinect lane check (see "What changed").
- **13:27**: `MoveAhead 2.0` refused at once: "Move blocked by an obstacle: did not move" (lane
  check 0.40 m).
- **13:37**: after `MoveBack 0.25`, `MoveAhead 2.0` from ≈ 0.7 m: "Moved 0.23 of 2.00 m ahead, then
  blocked by an obstacle"; SLAM 0.271 m, wheels 0.267, EKF 0.267.
- The user's tape of the gap afterwards: **0 cm**, and the robot's picture showed the bottle close.
  Causes found: the Kinect returns ≈ 0.52 m for anything nearer than its minimum range, a low
  object leaves the camera's view inside ≈ 0.25 m, and the camera-to-bumper offset was wrong
  (0.12 m in the code, ≈ 0.02 m on the body). Fixed (offset 0.105, saturation = contact, stop at
  0.6 m).
- 13:44 self-test of the fix: the robot rolled 0.97 m and stopped with something 0.58 m ahead,
  which suggests the bottle had moved; the planned taped re-run at 60 cm did not happen. **The stop
  distance is unverified.**

### S8 navigation (13:48–14:45)

| run | what happened | cause and fix |
|---|---|---|
| 13:48 | "Could not plan a path to 'obj:chair#1'" | the SLAM map full of inflated specks: slam_toolbox `occupancy_threshold` 0.1 → 0.65, server stack restarted (fresh map) |
| 14:00 | drive `succeeded`, but the camera ended pressed into the chair seat; progress summed 10.99 m for 2 m | the seat is above the lidar, standoff measured from the detected centre: standoff 0.7 m, lane check inside drives |
| 14:07 | `failed`, "seen by the camera 0.00 m ahead", nothing within 1 m | one saturated frame while turning past the sofa: saturation must persist two checks |
| 14:10 | `failed: blocked by Sofa ... 0.60 m ahead` | the controller passes mapped furniture close on purpose: in-drive threshold 0.45 m |
| 14:13 | preemption passes; the drive stopped 0.5 m before a can in the hallway and called it arrival | arrival only near the target; in-drive lane 0.3 m wide |
| 14:16, 14:21, 14:22, 14:28 | drives failed or crawled; the robot turned 90° within 5 s of every start and crabbed sideways | MPPI `motion_model: "Omni"` commanding strafes: DiffDrive, `vy` 0, a clean stack restart (a live parameter change left the optimizer resetting) |
| **14:37** | **`succeeded` in 16 s, 1.54 m, heading within 20° of travel** | — |
| **14:40, the user's re-set scene** (chair 200 cm, box 150 ahead / 60 right) | unknown-id error verbatim; camera levelled for the drive; goal B **preempted** goal A; `cancel_nav` → canceled; full drive **`succeeded` in 20 s**; **gap 85 cm by tape** | — |
| 14:45 speed check | `speed_mps=0.05` covered 1.12 m in 10 s, the default 1.18 m | not enforced; open issue 2 |

The robot ended beside the chair rather than square to it (open issue 9). The box at 1.07 m ahead /
0.6 m right sat at a 29° bearing, just outside the camera's 57° view; it was detected only from
the re-set position.

## Follow-up 2026-12-01: the tilt fixed end to end

**Cause.** The robot's Kinect is a **model 1473** (camera `bcdDevice` 2.05; its motor device
`045e:02c2` does nothing). That model tilts through its **audio device**, and only once the audio
device runs Microsoft's audio firmware. Three things stood in the way:

1. The driver linked Ubuntu's libfreenect **0.5.3**, which predates motor control through the audio
   device; a 0.7.5 build sat unused in /usr/local because `libfreenectConfig.cmake` names the
   library only and the linker found the distro copy first.
2. No `audios.bin` on the robot.
3. libfreenect's "keep-alive" step USB-resets the audio device before opening it; with the device
   still in its bootloader, the reset times out on the Jetson and drops it off the bus (`error -71`,
   `LIBUSB_ERROR_NO_DEVICE`).

**Fix.**

| repo | change |
|---|---|
| kinect_ros2 fork (PR #1, 194f594, 8854424) | CMake links the libfreenect next to its config (rpath, warning below 0.5.5); `patches/libfreenect-1473-keepalive.patch` (no reset while in the bootloader); `patches/install_libfreenect_tilt.sh` (patch, build, install, fetch `audios.bin` from Microsoft's Xbox 360 update with libfreenect's `fwfetcher.py`, SHA-256 check) |
| gpt-pet-v2 (PR #3, 854faf7, 9a9cc4d) | submodule bump; `bin/robot/update_and_relaunch.sh` runs the setup script |
| gpt-pet-mcp (PR #4) | `do_look` waits for two stable accelerometer readings within 4° of the target and then for a colour frame captured afterwards; a motor that does not arrive returns "Look failed: the tilt motor did not reach ..."; after a server restart the reported angle comes from the accelerometer, not an assumed 0; the attention loop retilts without blocking; the Kinect lane check projects depth with the real camera pitch |

**Measured.** Standalone, from a cold start (firmware uploaded by libfreenect itself): commands of
10 / 15 / 20 / 27 / −10° reached 10 / 16 / 19 / 26 / −9° within ~2 s and level again within ~1 s.
Through ROS: `tilt_deg` 27 → `/kinect/tilt_state` 26.0. Through MCP: `do_look up` returns in about
2 s; `test_look_up_and_straight` now compares the robot's raw frames before and after and finds
the scene 206–210 px lower (209 predicted for 27°) and back within 2 px; robot view tier 5/5,
server tier 7/7.

Still open for the tilt: the attention tools' "tilt up when close" now physically moves the camera
but S10–S12 have not been run.
