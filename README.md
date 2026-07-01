# GPS-Denied VIO Navigation — PX4 EKF2 + Optical Flow + Gazebo (gz sim)

GPS-denied position hold and waypoint navigation using PX4's native EKF2
optical-flow fusion path — the same estimator logic real ArduPilot/PX4
drones use for indoor/urban-canyon flight with a downward camera. Ported
from a Gazebo-Classic reference design to this machine's actual simulator
(Gazebo Harmonic / `gz sim`), since Gazebo Classic is not installed here.

## Pipeline

```
gz sim downward flow camera (x500_flow model, built into PX4)
  -> PX4 optical_flow_plugin -> OPTICAL_FLOW_RAD
LW20 rangefinder (built into x500_flow model) -> distance_sensor -> EKF2 height ref
EKF2 flow + height fusion -> local position estimate -> OFFBOARD position control
```

**Demo state machine — 4 phases:** GPS FLIGHT (normal takeoff, GPS-fused EKF2)
→ GPS KILL (`EKF2_GPS_CTRL` forced to 0 live over MAVLink) → VIO HOLD
(EKF2 falls back to flow + rangefinder only) → VIO NAV (waypoint flight,
no GPS).

## Current status (read this first)

- **Built and verified**: package builds clean, `vio_world.sdf` + `vio_ground`
  texture render correctly in gz sim, all EKF2/flow params apply and verify
  over MAVLink, the GPS kill/restore toggle works, `vio_mission.py` runs its
  full 4-phase sequence with no errors, and the vehicle **arms** successfully
  using the launch command below.
- **Not yet verified**: actual altitude gain / motor thrust in this
  environment. Across many test runs (including with a completely vanilla
  `x500` vehicle, no VIO code involved at all) the vehicle would arm but
  `SERVO_OUTPUT_RAW` stayed at zero and it never climbed off the ground, then
  auto-disarmed. Since this reproduces with zero customization, it looks
  like a pre-existing gz-sim/PX4 actuator or lockstep issue on this machine,
  not a defect in the VIO code here — but it means the flight itself hasn't
  been visually confirmed. **Run the mission yourself with the gz sim GUI
  and QGroundControl open and watch whether it actually lifts off** before
  trusting any drift numbers `analyze_vio_drift.py` reports.

## Known bugs found and fixed here (useful context if something looks broken)

- **MAVLink param encoding**: PX4 requires int/bool params to be sent as
  their raw int32 bits reinterpreted as a float32 (same convention
  QGroundControl uses) — NOT the numeric value cast to float. The original
  guide's `set_vio_params.py` always used `MAV_PARAM_TYPE_REAL32` with a
  plain numeric value, which silently no-ops for every int/bool param
  (`EKF2_OF_CTRL`, `EKF2_HGT_REF`, `EKF2_RNG_CTRL`, `EKF2_GPS_CTRL`, ...).
  Fixed in `set_vio_params.py` and `gps_kill_node.py`; both now verify via
  readback rather than trusting silence.
- **QGroundControl heartbeat race**: QGC is often running on this machine
  and shares MAVLink port 14540 with our scripts. PX4 SITL forwards every
  connected peer's heartbeat to every other peer, so a plain
  `mav.wait_heartbeat()` can grab QGC's own GCS-identity heartbeat (sysid
  255, autopilot=INVALID) instead of PX4's (sysid 1, autopilot=PX4) —
  silently breaking anything that depends on autopilot-type detection, like
  `mode_mapping()`/`set_mode_px4`. All three scripts now loop until they see
  an actual `autopilot == MAV_AUTOPILOT_PX4` heartbeat before proceeding.
- **PX4 mode names**: the original guide used ArduCopter's `GUIDED` mode and
  a single unstreamed position-target message. PX4 has no `GUIDED` mode and
  requires setpoints streamed at >2Hz before/during `OFFBOARD` or it
  rejects/exits the mode. Fixed in `vio_mission.py`.
- **`4021_gz_x500_flow` airframe arming bug**: this native PX4 airframe
  (`make px4_sitl gz_x500_flow`) was reliably arming-denied
  ("Resolve system health failures first") in this environment, reproduced
  even with zero customization on a fresh boot. Root cause not fully
  isolated after a long diagnostic session (checked `SYS_STATUS` sensor
  health bits, PX4's binary event protocol, interactive `pxh>` console).
  **Workaround**: don't use the `gz_x500_flow` target/airframe at all — use
  the plain `x500` airframe (4001, GPS on by default, arms immediately) and
  override which model gz sim spawns via `PX4_SIM_MODEL=x500_flow` so you
  still get the flow camera + rangefinder sensors. See the run command below.
  **Caveat**: `PX4_SIM_MODEL` set as a shell env var gets clobbered by the
  Makefile's own `cmake -E env PX4_SIM_MODEL=gz_x500` wrapper for the
  `gz_x500` target — confirmed via `gz model --list` showing plain `x500`
  spawned, not `x500_flow`, despite the export. If you need the flow model
  guaranteed, don't rely on the env var override; either fix the 4021
  airframe's health-check issue directly, or edit the `gz_x500` custom
  target's CMake invocation to pass through `PX4_SIM_MODEL=x500_flow`
  instead of hardcoding `gz_x500`.
- **Ground texture**: optical flow needs visual texture to compute motion.
  Neither PX4's `default` nor `lawn` gz worlds have one (flat solid-color
  planes); `forest` depends on an internet Fuel model. Built a custom
  `vio_ground` model with a generated 1920×1920 speckled checkerboard
  texture (0.25m cells, sized for the flow camera's ~2.3m footprint at 3m
  hover altitude) and a `vio_world.sdf` that includes it. **Critical
  constraint**: the world's `<world name="...">` must exactly match the
  `PX4_GZ_WORLD` env var / filename stem, or gz sim comes up but PX4 never
  finds the vehicle state (confirmed via `px4-rc.gzsim`).
- **GPS kill switch**: gz sim feeds PX4 SITL over Gazebo Transport, not a
  ROS2 topic, so there's nothing to intercept/republish the way the
  Gazebo-Classic guide did. `gps_kill_node.py` instead toggles
  `EKF2_GPS_CTRL` (7 ↔ 0) live via MAVLink `param_set` — same practical
  effect (EKF2 stops fusing GPS), same PX4 failsafe code path. Note: the
  simulated GPS *sensor* itself never loses its fix (`fix_type` stays 3
  throughout) since `SIM_GPS_USED` isn't touched — only EKF2's fusion of it
  is switched off. `analyze_vio_drift.py` detects the denied window from the
  `EKF2_GPS_CTRL` param-change log, not `fix_type`.

## Requirements

- ROS2 Humble
- PX4 SITL at `~/Documents/PX4-Autopilot` (this is the active checkout —
  do not confuse with the stale copy at `~/PX4-Autopilot`)
- Micro XRCE-DDS Agent (only needed if you use RViz/px4_msgs; the mission
  and GPS-kill nodes talk raw MAVLink over UDP 14540 and don't require it)
- Python: `pymavlink`, `pyulog`, `pandas`, `numpy`, `matplotlib`, `PIL`
  (if `matplotlib`/`numpy` import fails with an `_ARRAY_API`/ABI error,
  run `python3 -m pip install --user -U matplotlib` — this was broken and
  fixed on this machine already)

## One-time setup

```bash
python3 src/vio_nav/scripts/gen_vio_ground_texture.py
```

(Already generated — writes
`~/Documents/PX4-Autopilot/Tools/simulation/gz/models/vio_ground/checkerboard.png`.
Re-run only if you change the plane size or cell size constants.)

## Build

```bash
source /opt/ros/humble/setup.bash
cd ~/vio_nav_ws
colcon build --packages-select vio_nav --symlink-install
```

## Run

**T1 — PX4 SITL + gz sim** (see arming-bug workaround above for why this
isn't the `gz_x500_flow` target)
```bash
cd ~/Documents/PX4-Autopilot
PX4_GZ_WORLD=vio_world make px4_sitl gz_x500
```
Watch the gz sim GUI window — confirm the `vio_ground` checkerboard floor is
visible and the vehicle actually lifts off during T5, not just that commands
return success.

**T2 — Micro XRCE-DDS Agent** (optional, only for RViz/px4_msgs)
```bash
MicroXRCEAgent udp4 -p 8888
```

**T3 — ROS2 nodes**
```bash
source /opt/ros/humble/setup.bash
source ~/vio_nav_ws/install/setup.bash
ros2 launch vio_nav vio_sim.launch.py
```

**T4 — configure EKF2/flow params** (no reboot needed for this airframe —
GPS is already on by default; this only sets flow/rangefinder fusion)
```bash
python3 ~/vio_nav_ws/src/vio_nav/scripts/set_vio_params.py
```

**T5 — run the 4-phase demo**
```bash
source ~/vio_nav_ws/install/setup.bash
ros2 run vio_nav vio_mission
```

**T6 — analyze drift**
```bash
python3 ~/vio_nav_ws/src/vio_nav/scripts/analyze_vio_drift.py
# -> ~/vio_nav_ws/results/vio_logs/vio_drift_analysis.png
```

## Verified so far

- [x] `colcon build --packages-select vio_nav` — clean, no errors
- [x] `ros2 pkg executables vio_nav` — lists `gps_kill_node`, `vio_mission`
- [x] `ros2 launch vio_nav vio_sim.launch.py --show-args` — parses cleanly
- [x] Headless smoke test — `vio_world.sdf` parses, `Gazebo world is ready`,
      vehicle spawns, PX4 boots to `pxh>` with zero errors
- [x] All EKF2/flow params set and verified via MAVLink readback
- [x] GPS kill/restore toggle verified (`EKF2_GPS_CTRL` flips 7↔0 on service call)
- [x] `vio_mission.py` runs the full 4-phase sequence with no errors, vehicle **arms**
- [x] `analyze_vio_drift.py` runs end-to-end and produces a plot from a real log
- [ ] **Actual takeoff/flight not visually confirmed** — motors read zero
      thrust in every scripted run so far, including vanilla `x500`. Run T1-T5
      yourself with the GUI open before trusting a drift-analysis result.
- [ ] Original guide's done-criteria (screen recording, quoted drift rate,
      GPS re-acquisition) — blocked on the above
