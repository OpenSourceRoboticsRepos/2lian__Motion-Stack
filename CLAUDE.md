# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Motion Stack (IROS 2025, "Robust and Modular Multi-Limb Synchronization in Motion Stack for Space Robots
with Trajectory Clamping via Hypersphere"): a ROS 2 (Humble/Jazzy/Kilted) Python stack controlling
modular multi-limbed robots. Pure Python (rclpy), environment managed with **pixi** (RoboStack conda
channels, `pixi.toml` + `pixi.lock`); an older pip/venv path is driven by `doit` (`dodo.py`, `doit_config.py`).

## Architecture

```
src/motion_stack/motion_stack/
  core/            ROS-agnostic logic
    lvl1_joint.py    lvl1: joint layer (limits, offsets, command/sensor routing between lvl0 motors and lvl2)
    lvl2_ik.py       lvl2: per-limb IK (roboticstoolbox, URDF parsed at runtime)
    lvl4_mover.py    legacy gait/mover
    utils/hypersphere_clamp.py   paper's core: clamp the next trajectory point onto a (skewed) hypersphere
                                 centred on the *sensor* state -> all limbs slow down together
  api/             high level API
    joint_syncer.py  JointSyncer: lerp / asap / unsafe / speed_safe trajectories over many joints of many limbs
    ik_syncer.py     IkSyncer: same in end-effector space (XyzQuat deltas)
    ros2/            JointHandler/JointSyncerRos, IkHandler/IkSyncerRos (ROS 2 bindings)
    launch/builder.py  LevelBuilder: builds launch descriptions (lvl1+lvl2 per limb, namespaces leg<N>)
  ros2/            default nodes (lvl1, lvl2, mini_sim, lazy_joint_state_publisher), communication.py (topic names)
src/motion_stack_tuto/   moonbot_zero URDF (4 legs x 3 joints, joint<leg>_<i>), tutorial high-level node
src/ms_operator/          urwid TUI operator; src/keyboard_event*: keyboard input
src/sim/                  Isaac Sim integration (licensed, not used here)
```

Topics: per limb namespace `leg<N>`: `joint_set` (lvl2/API -> lvl1), `joint_read` (lvl1 -> up),
`set_ik_target`, `tip_pos`. With `MS_simu_mode:=true` lvl1 talks to the global `/joint_commands`
and `/joint_states` (normally served by `mini_sim`, which teleports joints instantly).

## Commands

```bash
pixi install -e jazzy               # or humble / kilted
pixi run -e jazzy build             # colcon build into build-jazzy/ install-jazzy/
pixi run -e jazzy test              # pytest ./src/motion_stack/test/ (CI)
pixi shell -e jazzy
ros2 launch motion_stack moonbot_zero.launch.py MS_simu_mode:=true   # lvl1+lvl2 for 4 legs
ros2 launch motion_stack rviz_simu.launch.py                         # mini_sim + RViz (GUI)
ros2 run motion_stack_tuto high_level                                # tutorial API node
```

## Docker (replication)

`docker/Dockerfile.demo` (base `ghcr.io/prefix-dev/pixi:0.59.0-noble`, pixi env `jazzy` from the lock file,
colcon build). Default command `docker/demo/run_demo.bash`:
1. bundled pytest suite;
2. headless `moonbot_zero.launch.py` (lvl1+lvl2, simu mode) + `docker/demo/rate_limited_sim.py`
   (velocity-limited joint simulator, one leg 3x slower) + `docker/demo/sync_demo.py`, which compares
   JointSyncer `unsafe`/`asap`/`lerp` (sync spread between limbs, command-vs-sensor tracking error)
   and runs an IkSyncer stance + circle. Ends with `[demo] RESULT: PASS|FAIL`.

```bash
docker build -f docker/Dockerfile.demo -t osrr/2lian__motion-stack:demo .
docker run --rm --name osrr_motionstack -e ROS_DOMAIN_ID=119 osrr/2lian__motion-stack:demo
```
Env knobs: `SLOW_LEG` (default 3), `SLOW_FACTOR` (0.3333), `INTERP_DELTA` (rad, default 5 deg).
`isaac.docker/` needs Isaac Sim and is not used.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/2lian__motion-stack:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/2lian__motion-stack:demo osrr/2lian__motion-stack:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
