# tiago_wbc_ros2 🤖

<p align="center">
  <img src="assets/logo.png" alt="tiago_wbc_ros2 logo" width="220">
</p>

A minimal ROS 2 whole-body control demo for the **TIAGo** and **TIAGo Pro** robots,
built on [OpenSoT](https://github.com/hucebot/OpenSoT). It runs a hierarchical QP
that tracks Cartesian goals for both grippers and a base velocity command while
respecting joint / velocity limits and self-collision avoidance. You drive it from
RViz interactive markers (or a joystick, or replay).

![Demo Video](assets/tiago_pro_rviz.gif)

> TIAGo Pro is the primary, most-tested target. Original-TIAGo (dual) support is
> maintained best-effort and shares the same code path.

---

## Two ways to run it

| | **Docker** (recommended) | **pixi** (native, no Docker) |
|---|---|---|
| you need | Docker + Compose plugin, `make`, an X server (RViz) | [pixi](https://pixi.sh), an X server |
| first setup | `make build-deploy` (a few minutes) | `pixi run build` (~1 minute + downloads) |
| TIAGo Pro demo | `make tiago-pro` | `pixi run pro` |
| TIAGo++ demo | `make tiago` | `pixi run dual` |
| real robot | `make tiago-pro-robot` | `pixi run pro-robot` |
| dev shell | `make build-dev` once, then `make dev` | `pixi run shell` |
| tests | `colcon test` in `make dev` | `pixi run test` |

Both install OpenSoT from PyPI (`pip install pyopensot`) and build the same robot
description packages, pinned in [deps.repos](deps.repos). Linux x86_64 only: the
OpenSoT wheels are built for that platform.

## 1. Get the code

```bash
git clone https://github.com/hucebot/tiago_wbc_ros2.git
cd tiago_wbc_ros2
```

No submodules are needed to build or run.

## 2a. Docker

```bash
make build-deploy   # builds tiago_wbc_ros2:latest from .ci/Dockerfile
make tiago-pro      # TIAGo Pro      (make tiago for TIAGo++)
```

The image contains ROS 2 Humble, the robot description packages from
[deps.repos](deps.repos) (RViz meshes + capsule URDFs), OpenSoT from PyPI and
`tiago_control_node`. It builds locally: nothing is pulled from a private registry.

`make tiago-pro` / `make tiago` start the same stack (`docker compose up
opensot_deploy`) with `robot_model:=pro` / `dual`. After a few seconds **RViz**
opens; drag the two interactive markers to move the grippers. They are always
**local** (DDS on loopback, nothing leaves this PC); see [Real robot](#real-robot)
for the `*-robot` variants.

Need a shell in the running container? `make shell`. It re-runs the entrypoint, so
you get the full ROS env (`docker exec … bash` alone skips it and misses
`CYCLONEDDS_URI` and the sourced workspaces). Stop everything with `make down`.

## 2b. pixi

```bash
pixi run pro        # builds on first use, then the TIAGo Pro demo (pixi run dual for TIAGo++)
```

[pixi.toml](pixi.toml) pulls ROS 2 Humble from [RoboStack](https://robostack.github.io)
and `pyopensot` from PyPI into `.pixi/`; `pixi run deps` clones
[deps.repos](deps.repos) into `deps/src`, and `pixi run build` colcon-builds
everything into `build/` `install/`. `pixi.lock` pins every package.

Notes:
- Python is pinned to 3.12 with numpy 1.26.4: the OpenSoT wheels need numpy ≤ 1.26.4,
  while current RoboStack Humble builds are Python 3.14 + numpy 2.
- The environment preloads its own `libstdc++` (`LD_PRELOAD` in pixi.toml). Without
  it, importing `pyopensot` before `rclpy` breaks `rclpy` (the wheel would load the
  older system `libstdc++` first).
- `pixi run shell` gives a shell with ROS and DDS set up; `pixi task list` shows all tasks.

---

## Using the demo

The app nodes run under a **namespace** (`tiago_pro` for `make tiago-pro`, `tiago`
for `make tiago`), so the examples below are prefixed accordingly. Override it with
`namespace:=…` on the launch.

- **Move an arm** — drag the `left` / `right` interactive marker in RViz. Use the
  marker's right-click menu to enable/disable or reset a task.
- **Home the robot** — call one of the `home_position/<name>` services
  (e.g. `ros2 service call /tiago_pro/home_position/home std_srvs/srv/Trigger`).
  Named configs live in
  [config/home_poses.yaml](src/tiago_control_node/config/home_poses.yaml); the
  solver interpolates to them collision-safely and publishes
  `/tiago_pro/opensot/home_done`.
- **Drive the base** — publish a `Twist` on
  `/tiago_pro/cartesian_interface/base/target_twist`, or use a joystick (`/joy`).

---

## Development

```bash
make build-dev  # once: the dependency layer only, tagged tiago_wbc_ros2:dev
make dev        # ./src bind-mounted into it, drops you in a shell
```

Then inside the container:

```bash
colcon build --packages-select tiago_control_node
source install/setup.bash
ros2 launch tiago_control_node bringup.launch.py robot_model:=$ROBOT_MODEL
```

`make dev` takes `DDS_ENV=…`, `ROBOT_MODEL=…` and `DEV_IMAGE=…` overrides.

### Tests

```bash
colcon test --packages-select tiago_control_node --event-handlers console_direct+
colcon test-result --verbose
```

`test/test_import.py` is a dependency-light smoke test (syntax + intra-package
import resolution + real import). CI ([.github/workflows/ci.yml](.github/workflows/ci.yml))
runs `colcon build` + `colcon test` on every push / PR.

---

## How it fits together

`bringup.launch.py` starts:

| node | namespace | role |
|------|-----------|------|
| `wbc_node` (named after the profile, e.g. `tiago_pro_opensot_control`) | `<namespace>` | the OpenSoT QP control loop for the selected `robot_model` |
| `cartesian_interface_node` | `<namespace>` | teleop **multiplexer** + homing coordinator (see below) |
| `robot_state_publisher` ×2 | global | real-robot TF and the `opensot/`-prefixed solver TF |
| `rviz2`, `static_transform_publisher` | global | visualization + `opensot/world` anchor |

```
  RViz markers / Vive / replay / joystick
                │
                ▼
      cartesian_interface_node          ── picks ONE source, pose-syncs, smooths
                │
                │  /<ns>/cartesian_interface/{left,right}/target_pose
                │  /<ns>/cartesian_interface/base/target_twist
                ▼
      wbc_node                          ── OpenSoT hierarchical QP @ 100 Hz
                │
                ├─► /opensot/joint_states            ─► robot bridge + opensot RSP
                ├─► /opensot/base_velocity_command   ─► robot base
                └─► /<ns>/opensot/home_done          ─► cartesian_interface_node

  home_position/<name>  ─►  /<ns>/opensot/home_cmd  ─►  both nodes (homing handshake)
```

### Robot side: `ros_control_bridge`

The solver only publishes a "ghost" robot: `/opensot/joint_states` and
`/opensot/base_velocity_command`. [`ros_control_bridge`](src/tiago_control_node/tiago_control_node/ros_control_bridge.py)
runs **on the robot** and turns the ghost into commands for the robot's
ros2_control controllers:

| from | to |
|---|---|
| `/opensot/joint_states` | `JointTrajectory` on `/{arm_left,arm_right,head,torso}_controller/joint_trajectory` |
| `/opensot/base_velocity_command` | the mobile base. The topic and type are auto-detected: `Twist` on `mobile_base_controller/cmd_vel_unstamped` on PAL Alum (Humble), `TwistStamped` on `.../cmd_vel` on Cadmium and later |

Safety:
- **Starts with sending off.** Enable it with
  `ros2 service call /ros_control_bridge/send_commands std_srvs/srv/SetBool "{data: true}"`
  after checking in RViz that the ghost matches the robot.
- **Jump guard.** After every enable it refuses to forward while any commanded joint
  is more than `max_jump` (0.3 rad) from `/joint_states`.
- **Emergency stop.** `ros_control_bridge/emergency` (`Bool`) or wrist F/T over the
  limits stops sending, deactivates the motion controllers and zeroes the base.
- **Restart.** `ros_control_bridge/restart` (`Bool`) re-activates the controllers,
  holds the real pose, resets the solver (`/streamdeck/reset_config`) and resumes
  only after the solver's `reset_complete`.
- **Base watchdog.** The base gets a zero twist if the solver stops sending base
  commands for 0.1 s.

**Without hardware:** `make sim-robot` / `pixi run sim-robot` runs the solver, RViz,
the bridge and a fake robot (`fake_robot`: fake controllers, `/joint_states`,
`switch_controller`). It exercises the whole chain, start-up sync included.

### `cartesian_interface_node` is a multiplexer

It is the single writer of the solver's Cartesian/base targets. At any moment it
forwards exactly **one** teleop source, chosen by `/streamdeck/teleop_mode`
(`rviz` | `vive` | `replay`) and `/streamdeck/base_teleop_mode`
(`joystick` | `navigation` | `vive`). On top of the raw forwarding it also:

- **pose-syncs** on a source switch — it won't command a jump; it waits until the
  incoming pose is within ~15 cm of the current end effector before it starts
  streaming;
- **smooths** base twists and scales joystick / Vive trackpad input;
- drives the **grippers** (`/gripper_{side}_controller/joint_trajectory`) from the
  Vive / replay gripper channels;
- owns the RViz **interactive markers** and coordinates **homing** — on a
  `home_position/<name>` call it stops commanding the arms, lets the solver
  interpolate, then snaps the markers back onto the end effectors once the
  `opensot/` TF has settled.

### Vive teleoperation

`vive` mode consumes the topics published by our
[`vive_controller`](https://github.com/hucebot/vive_controller) package (HTC Vive
trackers → `PoseStamped` / gripper / trackpad). Run `vive_controller` alongside
this stack, switch `teleop_mode` to `vive`, and the wands drive the grippers while
the right trackpad drives the base. Put `vive_controller` in the same `<namespace>`
(or remap) so its `/vive/*` topics line up — those are the only cross-package
contract.

### ROS interface

Names are shown for the default `tiago_pro` namespace. `opensot/*` and
`cartesian_interface/*` are **relative** and follow `namespace:=`. Absolute names
are deliberately outside it: **🔌 = hardware boundary** (one per physical robot,
consumed by the robot bridge + the global `opensot` RSP), and foreign namespaces
we only borrow (`/streamdeck/*`, `/joy`, `/vive/*`, `/motion_recorder/*`,
`/replay/*`, `/joint_states`, `/tf`).

<details>
<summary><b>Topics &amp; services (click to expand)</b></summary>

**Solver** (`<ns>/tiago_pro_opensot_control` | `<ns>/tiago_opensot_control`)

| name | dir | type | peer |
|------|-----|------|------|
| `/<ns>/cartesian_interface/{left,right}/target_pose` | sub | `geometry_msgs/PoseStamped` | ← cartesian_interface |
| `/<ns>/cartesian_interface/base/target_twist` | sub | `geometry_msgs/Twist` | ← cartesian_interface |
| `/<ns>/opensot/pause` | sub | `std_msgs/Bool` | ← cartesian_interface |
| `/<ns>/opensot/home_cmd` | sub | `std_msgs/String` | ← cartesian_interface / manual |
| `/<ns>/opensot/gaze_lock` | sub | `std_msgs/Bool` | ← external (Stream Deck) |
| `/<ns>/opensot/external_collisions` | sub | `visualization_msgs/MarkerArray` | ← `dummy_obstacles` / perception |
| `/streamdeck/reset_config` | sub | `std_msgs/Bool` | ← external |
| `/joint_states`, `/<ctrl>/controller_state` | sub | `sensor_msgs/JointState`, `control_msgs/…` | ← robot (startup sync only) |
| `/opensot/joint_states` 🔌 | pub | `sensor_msgs/JointState` | → robot bridge + `opensot` RSP |
| `/opensot/base_velocity_command` 🔌 | pub | `geometry_msgs/Twist` | → `ros_control_bridge` → mobile base. The solved base twist (base frame), every tick; zero once on pause / solver halt / shutdown. Off with `publish_base_velocity:=false` |
| `/<ns>/opensot/home_done` | pub | `std_msgs/Bool` | → cartesian_interface |
| `/<ns>/opensot/reset_complete` | pub | `std_msgs/Bool` | → cartesian_interface |
| `/<ns>/opensot/viz/{collision_distances,active_collisions}` | pub | `visualization_msgs/Marker(Array)` | → RViz |
| `/<ns>/opensot/enable_external_obstacle` | srv | `std_srvs/SetBool` | toggle perception obstacles |
| `/tf` | pub | `tf2_msgs/TFMessage` | `opensot/base_footprint` from the solver |

**`cartesian_interface_node`** (`<ns>/cartesian_interface_node`)

| name | dir | type | peer |
|------|-----|------|------|
| `/streamdeck/{teleop_mode,base_teleop_mode,reset_config}` | sub | `std_msgs/String`, `String`, `Bool` | ← Stream Deck |
| `/joy` | sub | `sensor_msgs/Joy` | ← joystick |
| `/vive/{left,right}/output_pose` | sub | `geometry_msgs/PoseStamped` | ← `vive_controller` |
| `/vive/{left,right}/gripper`, `/vive/{right,left}/trackpad_*` | sub | `geometry_msgs/PointStamped` | ← `vive_controller` |
| `/motion_recorder/pose_{left,right}`, `/replay/{left,right}/gripper` | sub | `geometry_msgs/PoseStamped`, `PointStamped` | ← replay |
| `/<ns>/opensot/home_done`, `/<ns>/opensot/home_cmd` | sub | `std_msgs/Bool`, `String` | ← solver / self |
| `/<ns>/cartesian_interface/{left,right}/target_pose` | pub | `geometry_msgs/PoseStamped` | → solver |
| `/<ns>/cartesian_interface/base/target_twist` | pub | `geometry_msgs/Twist` | → solver |
| `/<ns>/opensot/pause`, `/<ns>/opensot/home_cmd` | pub | `std_msgs/Bool`, `String` | → solver |
| `/gripper_{left,right}_controller/joint_trajectory` | pub | `trajectory_msgs/JointTrajectory` | → ros2_control |
| `/<ns>/home_position/<name>` | srv | `std_srvs/Trigger` | one per pose in `home_poses.yaml` |
| `/<ns>/six_dof_marker_server/*` | — | interactive markers | ↔ RViz |

</details>

---

## Configuration

Everything you'd normally touch lives in a few places.

### Robot connection and DDS: `.env` (optional) or the command line

The local demo needs no configuration. To reach a real robot, give its address;
both the Docker entrypoint and pixi generate the CycloneDDS config from it
([scripts/dds_env.sh](scripts/dds_env.sh)), so no XML needs editing.

| variable | default | meaning |
|---|---|---|
| `ROBOT_IP` | — | robot address. Used only by the `*-robot` targets/tasks; the local ones ignore it |
| `ROS_DOMAIN_ID` | `2` | must match the robot's domain |
| `ROBOT_USER` | `pal` | ssh user on the robot (deploy targets) |
| `DDS_IFACE` | auto | network interface towards the robot (default: the one routing to `ROBOT_IP`) |
| `DDS_PEERS` | — | extra unicast peers, comma separated (e.g. a second PC) |
| `CYCLONEDDS_URI` | — | use your own CycloneDDS file instead (e.g. `file:///home/configs/cyclonedds_robot.xml`) |

Set them once in `.env` (`cp .env.template .env`) or per command:

```bash
make tiago-pro-robot ROBOT_IP=10.68.0.1 ROS_DOMAIN_ID=2
ROBOT_IP=10.68.0.1 pixi run pro-robot
```

The generated profile uses unicast discovery (multicast off) with `localhost` plus
`ROBOT_IP` as peers, the same settings as the hand-written profiles in `configs/`.
The robot must list this PC as a peer too (its own CycloneDDS file;
`configs/tiago_cyclonedds.xml` is an example of the robot side).

Other knobs: `ROBOT_MODEL` (`pro`/`dual`, for `make deploy`), `TAG` (image tag) and
`DEV_IMAGE` (for `make dev`).

### Robot profiles — [`config/robots.yaml`](src/tiago_control_node/config/robots.yaml)

Everything robot-specific in one block per robot (`pro`, `dual`), read by the
solver, the cartesian interface and the launch file:
- the node name and default namespace;
- the capsule URDF and the collision setup (pairs JSON or fallback list,
  links checked against obstacles, detection threshold);
- the task frames;
- `holonomic` (TIAGo++ is a differential drive, so its base never moves sideways);
- gaze defaults, joint-limit padding, the start-up home pose, controller names
  and gripper joints.

`robot_model:=<key>` picks the block.

### Solver / interface tuning — [`config/params.yaml`](src/tiago_control_node/config/params.yaml)

One section per node, keyed `/**/<node_name>:` (the profile's `node_name`); the
`/**` is a namespace wildcard so the file matches whatever `namespace:=` the
launch uses.

| key | node | what it does |
|-----|------|--------------|
| `control_dt` | solver | control loop period, seconds (`0.01` = 100 Hz) |
| `lambdas.{gripper_left,gripper_right,postural,base,gaze}` | solver | task proportional gains — higher = stiffer/faster tracking |
| `enable_gaze` | solver | build the head gaze task (default from the profile: Pro on, TIAGo++ off) |
| `publish_base_velocity` | solver | publish the solved base twist (default `true`). With `false` the WBC never commands the base, so PAL's twist_mux / navigation keep it |
| `joy.scale_linear`, `joy.scale_angular` | `cartesian_interface_node` | joystick → base velocity scaling |

Applied automatically via `bringup.launch.py`. Live-tweak a running node with
`ros2 param set /<ns>/<node> <key> <value>`.

### Namespace — `namespace:=` launch arg

The solver + `cartesian_interface_node` run under a namespace (default `tiago_pro`
for `robot_model:=pro`, else `tiago`) so two stacks can coexist on one DDS graph.
The `robot_state_publisher`s, RViz, the `opensot/world` static TF and the two
hardware-boundary topics stay global. The shipped
[`tiago_dual.rviz`](src/tiago_control_node/rviz/tiago_dual.rviz) hardcodes the
`tiago_pro` namespace in three places (the two `opensot/viz/*` marker topics and
the interactive-marker namespace); for `robot_model:=dual` either pass
`namespace:=tiago_pro` or swap those to `/tiago/…`.

### Named home poses — [`config/home_poses.yaml`](src/tiago_control_node/config/home_poses.yaml)

One `pro:` and one `dual:` section, each mapping a name to a joint config:

```yaml
pro:
  table:
    torso: [0.34]
    arm_left:  [0.77, -1.81,  0.87, -2.18, -3.01, 1.98, 0.4618]
    arm_right: [-2.64, -1.84,  0.47, -1.95,  2.9,  1.28, -0.037]
    head: [0.0, -0.71]
```

Each entry becomes a `/<ns>/home_position/<name>` `Trigger` service; calling it
makes the solver interpolate there collision-safely and publish
`/<ns>/opensot/home_done`. Add a pose by adding a block (arms are 7 values,
head 2, torso 1) and rebuilding so the file lands in the package share dir.

### Collision model

The capsule URDF and the self-collision pair list come from the
`tiago_dual_cartesio_config` package
(`capsules/urdf/tiago_{pro,dual}_capsules.urdf` and `..._collision_pairs.json`),
as named in the robot profile. TIAGo++ has no pairs JSON there, so it uses the
`fallback_pairs` list in `robots.yaml`.

---

## Extending it

### Code map

| module | what's in it | ROS? |
|---|---|---|
| [`robots.py`](src/tiago_control_node/tiago_control_node/robots.py) | `RobotProfile` / `load_profile()` for `robots.yaml` | no |
| [`wbc_stack.py`](src/tiago_control_node/tiago_control_node/wbc_stack.py) | `build_stack()`: tasks, constraints, priorities, solver | no |
| [`wbc_controller.py`](src/tiago_control_node/tiago_control_node/wbc_controller.py) | `WbcController.step()`: one control tick (targets, homing, gaze, base twist, solve) | no |
| [`obstacles.py`](src/tiago_control_node/tiago_control_node/obstacles.py) | external obstacles: Marker → collision shape | no |
| [`wbc_node.py`](src/tiago_control_node/tiago_control_node/wbc_node.py) | the ROS node: topics ↔ controller | yes |
| [`cartesian_interface_node.py`](src/tiago_control_node/tiago_control_node/cartesian_interface_node.py) | teleop multiplexer, markers, homing services | yes |

Only `wbc_node` and `cartesian_interface_node` touch ROS. The rest runs in plain
Python (`pixi run python`), so the tests and the benchmark build exactly the
stack the robot runs.

### Add a robot

1. Copy a block in `config/robots.yaml` under a new key and adjust it: the
   config package and capsule URDF, the frames, `holonomic`, the collision setup,
   the controllers and grippers.
2. Add a section with the same key to `config/home_poses.yaml`, including the
   pose named by `home`.
3. Add a `/**/<node_name>:` section to `config/params.yaml` if the default gains
   don't fit.
4. `pixi run test` (or `colcon test`). `test_stack.py` checks the profile
   against the URDF: frames, collision-pair links, obstacle links, and home
   poses inside the padded joint limits. `test_controller.py` checks that the
   robot reaches targets, holds still, homes and gazes.
5. `ros2 launch tiago_control_node bringup.launch.py robot_model:=<key>`.

### Add a task

Create it in `build_stack()` ([wbc_stack.py](src/tiago_control_node/tiago_control_node/wbc_stack.py)),
put it in the stack expression at the priority you want (`+` adds to a level,
`/` starts a lower level, `<<` adds a constraint), and expose it in `tasks`. If
it needs a reference every tick, set it in `WbcController.step()` and give the
controller a setter (like `set_base_twist`) that `wbc_node` calls from a topic.
`benchmark/bench_qp.py --robot <key>` shows what it costs per tick.

### Known issue

TIAGo++'s `default` home pose has `arm_*_4_joint = 2.35`, beyond the padded
joint limit of 2.287 rad (the limit minus the 2.5 % margin). So homing on
TIAGo++ ends by its 2.5 s timeout, with about 0.07 rad of residual. The tests
mark it as an expected failure (strict), so they flag it once the pose or the
margin is fixed.

## Real robot

The solver, the cartesian interface and RViz run on **your PC** (Docker or pixi).
Only `ros_control_bridge` runs **on the robot**, next to its controllers, so the
F/T emergency stop stays local. PC and robot talk over CycloneDDS on
`ROS_DOMAIN_ID` (2 by default).

```
 PC: make tiago-pro-robot                              robot: ros_control_bridge
   cartesian_interface -> wbc_node --/opensot/joint_states----------> arm/head/torso controllers
                                   --/opensot/base_velocity_command-> mobile_base_controller
                          RViz <---/joint_states, /tf---------------- robot
```

Try the whole chain without hardware first: `make sim-robot`.

### One-time setup

1. `cp .env.template .env` and set `ROBOT_IP` (and `ROBOT_USER`, `ROS_DOMAIN_ID`
   if they differ from `pal` / `2`).
2. Passwordless ssh to the robot: `ssh-copy-id $ROBOT_USER@$ROBOT_IP`.
3. Make sure the robot knows this PC. With multicast off, the robot's CycloneDDS
   config must list the PC's address as a `<Peer>` (`configs/tiago_cyclonedds.xml`
   shows the robot side). `make robot-check` tells you if it's missing.

### Each session

```bash
make robot-deploy      # copy the bridge to the robot (again after you change it)
make robot-check       # preflight: ROS env, domain ID, controllers active, base topic, DDS peer
make tiago-pro-robot   # PC: solver + RViz connected to the robot (make tiago-robot for TIAGo++)
make robot-start       # robot: start the bridge in tmux, with sending OFF
```

Then, in order:
1. **Check RViz.** The solver's ghost (`opensot/` TF) should sit on the real robot.
   It synced to `/joint_states` at start-up.
2. **Enable sending:**
   `ros2 service call /ros_control_bridge/send_commands std_srvs/srv/SetBool "{data: true}"`.
   The bridge starts forwarding once every commanded joint is within 0.3 rad of
   the real one (jump guard); its log says so (`make robot-logs`).
3. **Small marker move.** Drag a gripper marker a few centimetres.
4. **Slow base twist.** Joystick or `cartesian_interface/base/target_twist`.
   The bridge picks the base topic and type itself; `make robot-check` shows which.
5. **Test the stops.**
   `ros2 topic pub --once /ros_control_bridge/emergency std_msgs/msg/Bool "{data: true}"`
   stops sending, deactivates the controllers and zeroes the base.
   `ros2 topic pub --once /ros_control_bridge/restart std_msgs/msg/Bool "{data: true}"`
   brings them back: the controllers are re-activated, the solver re-syncs, and
   then sending resumes.

`make robot-stop` stops the bridge (it zeroes the base on exit). To keep the
base out of it, start the solver with `publish_base_velocity:=false`.

Without the scripts: copy
`src/tiago_control_node/tiago_control_node/ros_control_bridge.py`, plus
`deploy/run_bridge.sh` and a `bridge.env` if you want them, to the robot, then
run `python3 ros_control_bridge.py --ros-args -p robot_model:=pro` in a shell
with the robot's ROS sourced (on PAL robots `/opt/pal/<distro>/setup.bash`). If
ssh isn't possible, the bridge can also run on the PC:
`ros2 run tiago_control_node ros_control_bridge`. That loses the local F/T stop
if the network drops.

---

## Repo layout

```
.ci/                     Dockerfile (targets ros_layer = deps, dep = deploy), entrypoint
configs/                 CycloneDDS profiles
deps.repos               pinned source deps (robot descriptions, capsule URDFs)
benchmark/               QP timing benchmark (pip vs source build), see benchmark/README.md
deploy/                  robot deployment: deploy_robot.sh (PC side), run_bridge.sh + robot_check.sh (robot side)
external/                submodule: mujoco_menagerie (optional, not needed to build)
src/tiago_control_node/  the ROS 2 package (nodes, launch, params, rviz, tests)
docker-compose.yaml      opensot_deploy service
pixi.toml, pixi.lock     native setup (RoboStack + PyPI), `pixi task list`
scripts/                 dds_env.sh (DDS config from ROBOT_IP), wbc_run.sh (pixi task wrapper)
Makefile                 tiago / tiago-pro / *-robot / dev / build-deploy / build-dev / down
```

---

## License

BSD 3-Clause — see [LICENSE](LICENSE).
