# smabo-brain-ros

*English / [日本語](./README.md)*

> **smabo** is a palm-sized smartphone robot: your phone becomes its face and sensors, and it snaps together like blocks without tools.
> This repository is the ROS 2 runtime (Nav2, MoveIt 2). How to use it: [build guide](https://smabo-smartphone-robot.github.io/en/guides/brainros/). Other repositories: [smabo-smartphone-robot](https://github.com/smabo-smartphone-robot).

A **ROS 2 wrapper** of smabo-brain and the **complete ROS 2 runtime** for smabo.
It **imports and reuses** smabo-brain's pure logic (`brain.odometry`, `brain.topics`, etc.)
and provides navigation and motion planning with the ROS 2 ecosystem (**rosbridge_suite / Nav2 / MoveIt 2**).

> Design: **ROS 2 messaging is used only inside this repository**. The outside world (smabo-web / smabo-app /
> smabo-esp32) connects through **rosbridge_suite's WebSocket ↔ ROS 2 translation**.
> Algorithms such as integration live in one place, smabo-brain; this repository only converts to ROS time, messages,
> tf and actions (the WebSocket version's relay is smabo-brain's `server.py`).

## Packages

| Package | Build type | Contents |
|---------|-----------|----------|
| `smabo_interfaces` | ament_cmake | Custom message (`WheelVel.msg` = left/right/dt) and service (`GetFile.srv` = fetch URDF / SRDF / meshes) |
| `smabo_brain_ros`  | ament_python | `odom_node` (`/wheel_vel` → `/odom` + tf), `servo_trajectory_bridge` (MoveIt's FollowJointTrajectory → `/servo/command`), `webrtc_camera_node` (terminates smabo-app's WebRTC video and publishes `sensor_msgs/Image` = `/camera/image_raw`, reusing `brain.webrtc_hub`), `image_processor_node` + `gaze`/`neck`/`drive`\_policy\_node (image processing, reusing `brain.vision`), `speech_recognizer_node` (`/speech/audio` → STT → `/speech/recognized`, reusing `brain.stt`), `robot_model_server` (serves URDF / SRDF / meshes to rosbridge clients on `/smabo/get_file`), `relays.launch.py` (strips source prefixes) |
| `smabo_description` | ament_cmake | URDF/xacro robot model. Meshes generated from smabo-hardware's STEP files (`scripts/split_smabo_meshes.py`). arm / hand / breadboard / tt_motor / neck attach to a shared `base_link` through xacro arguments |
| `smabo_moveit_config` | ament_cmake | MoveIt 2 config (SRDF via xacro. `arm` group = `arm_joint_1..3` (position-only IK), `gripper` = `arm_joint_4`, `head` = `head_pan` (with `mount:=neck`)) |
| `smabo_navigation` | ament_cmake | Nav2 config (costmaps from `/scan`, AMCL/SLAM, placeholder map). `nav_manager` (switching SLAM ↔ AMCL, saving maps) is in `smabo_brain_ros` |
| `smabo_bringup` | ament_cmake | Launch for everything (rosbridge + relays + odom + RSP + Nav2 + MoveIt + vision + speech) and Docker support |

> At present this is a **buildable scaffold**. It covers starting up in sim / standalone;
> mapping on the real robot and tuning Nav2/MoveIt gains are next steps.

## Topology

```
smabo-web / smabo-app / smabo-esp32
        │  WebSocket (rosbridge v2 JSON, :9090)
        ▼
  rosbridge_suite ───────────────── ROS 2 graph (inside this repository)
        │
        ├─ relays              /web, /esp32, /app prefixes → canonical names
        ├─ odom_node           /wheel_vel → /odom (+tf)   ← reuses brain.odometry
        ├─ speech_recognizer   /speech/audio → STT → /speech/recognized  ← reuses brain.stt
        └─ mode_manager        starts and stops one of these on smabo-web's request (also switches the URDF)
             ├─ nav   Nav2              /odom + /scan → /cmd_vel
             └─ plan  MoveIt 2          arm planning → servo_trajectory_bridge → /servo/command

  smabo-app ══[WebRTC video, P2P]══> webrtc_camera_node ──[/camera/image_raw]──> image_processor → /vision/detections
        (only the signaling, /webrtc/*, goes through rosbridge)
```

> **Camera video bypasses rosbridge.** rosbridge is JSON over WebSocket, so sending video as
> base64 JSON (`/camera/image/compressed`) hurts latency. `webrtc_camera_node`
> terminates the video as a WebRTC peer and puts the frames on DDS as native `sensor_msgs/Image` (`/camera/image_raw`),
> so it is fast inside the ROS graph. Only the signaling (`/webrtc/offer`/`answer`/ICE,
> `/webrtc/preview`, etc.) goes through rosbridge as small JSON. `brain.webrtc_hub` is shared with
> smabo-brain (the WS version); only the frame callback differs.

rosbridge's default port is **9090**, the same as the original smabo-brain relay (so they are interchangeable).

### Topic table

| From (with prefix) | Canonical | Handling |
|---|---|---|
| `/esp32/wheel_vel` | `/wheel_vel` | Integrated by `odom_node` → `/odom` |
| `/esp32/scan` | `/scan` | Input for Nav2 costmaps and SLAM (the LD06 is wired straight to the microcontroller) |
| `/esp32/joint_states` | `/joint_states` | Current state for RSP / MoveIt |
| `/web/cmd_vel` | `/cmd_vel` | Manual teleop (Nav2 also outputs `/cmd_vel`) |
| `/web/initialpose` | `/initialpose` | AMCL initial pose |
| `/web/goal_pose` | `/goal_pose` | (For reference. Actual navigation uses the `navigate_to_pose` action) |
| `/web/servo/command` | `/servo/command` | Direct servo command (trajectory_msgs/JointTrajectory) |

Output topics (`/odom`, `/scan`, `/map`, `/plan`, etc.) are subscribed under their canonical names
(no prefix). The prefix strings are imported from smabo-brain's `brain.topics.SOURCE_PREFIXES`
as the single source of truth.

## Running with Docker (recommended)

Docker provides an environment with ROS 2 Humble, Nav2, MoveIt 2 and rosbridge.
Put `smabo-brain` and `smabo-brain-ros` in **sibling directories**
(`smabo-brain` is volume-mounted at run time, not at build time, and the entrypoint adds it to
`PYTHONPATH`; see the `../smabo-brain` reference in `docker-compose.yml`).

```bash
cd ~/github/smabo-repos/smabo-brain-ros
docker compose build
docker compose up           # starts bringup.launch.py (base only) by default
```

`docker compose up` starts only the base (rosbridge, relays, robot_state_publisher, odom,
robot_model_server, vision, speech, mode_manager). Navigation (Nav2) and motion planning
(MoveIt 2) start from the "Start …" buttons in smabo-web's Navigation / Motion Plan tabs
(see "Modes (navigation / motion planning)" below).

To start with another setup:

```bash
# motion planning mode in sim (no real robot; servo_trajectory_bridge publishes fake /joint_states)
docker compose run --rm smabo-ros ros2 launch smabo_bringup bringup.launch.py mode:=plan sim:=true

# navigation mode with SLAM (mapping)
docker compose run --rm smabo-ros ros2 launch smabo_bringup bringup.launch.py mode:=nav slam:=true
```

Switching between SLAM and navigation needs no restart; do it from smabo-web's Navigation tab (see "From mapping to navigation" below).
After adding or updating nodes such as `mode_manager`, rebuild the image with `docker compose build`.

`:9090` is exposed on the host network, so smabo-web and the ESP32 can connect to
`ws://<this host>:9090`.

### bringup arguments

| Argument | Default | Description |
|---|---|---|
| `mode` | `none` | Mode to start right away (`none` / `nav` / `plan`). After startup, start, stop and switch from smabo-web |
| `sim` | `false` | Fake the arm in motion planning mode (`servo_trajectory_bridge` publishes `/joint_states`) |
| `slam` | `false` | State when navigation mode starts. `true`: SLAM (mapping with Cartographer); `false`: map_server + AMCL (navigate with the map in `map`; if `map` is empty, start with mapping). Switch in the Navigation tab after startup |
| `map` | (empty) | Map for navigation at startup (path to a yaml, or the name of a saved map). If empty, navigation mode starts with SLAM (mapping) |
| `maps_dir` | `$SMABO_MAPS_DIR` → `~/smabo-maps` | Where maps are saved (Docker mounts the host's `~/smabo-maps`) |
| `use_vision` / `use_speech` / `use_rosbridge` | `true` | Whether to start each subsystem |
| `rosbridge_port` | `9090` | rosbridge's port |
| `arm` / `hand` / `breadboard` | `true` / `false` / `false` | Robot setup (URDF xacro arguments) while no mode is running. Each mode switches to its own setup when it starts |
| `mount` | `none` | `none` / `tt_motor` (drive base) / `dg01d_e` (drive base with encoders + LD19) / `neck` (pan stand on the floor) |

## Robot model

`smabo_description/urdf/smabo.urdf.xacro` is configured with xacro arguments (`description.launch.py`,
`move_group.launch.py` and `bringup.launch.py` take the same arguments).

```bash
xacro smabo.urdf.xacro arm:=false hand:=true breadboard:=true mount:=neck
```

| Module | xacro | Main links / joints |
|---|---|---|
| base (shared) | `smabo_base.xacro` | `base_link` (center of the bottom of the base box, x = forward) |
| breadboard | `smabo_base.xacro` | `breadboard_link` (fixed) |
| arm | `smabo_arm.xacro` | `arm_base_link` → `arm_joint_1` to `3` → `arm_tool0`, gripper `arm_joint_4` (−90° closed to +90° open) |
| hand | `smabo_hand.xacro` | `hand_mount_link`, `left_hand` / `right_hand` (positive raises forward) |
| tt_motor | `smabo_tt_motor.xacro` | `chassis_link`, `left/right_wheel_joint` (radius 0.030 m, separation 0.130 m) |
| dg01d_e | `smabo_dg01d_e.xacro` | `chassis_link`, `left/right_wheel_joint` (radius 0.030 m, separation 0.128 m), `lidar_mount_link`, `laser` (the LD19's scan plane, 0.1333 m above `base_link`) |
| neck | `smabo_neck.xacro` | `pan_stand_link` (root) → `head_pan` → `pan_link` → `base_link` |

The SG90, MG996R, TT motor, DG01D-E, wheels, caster and LD19 are not in the STEP files, so they are included in the meshes as simple shapes.
Regenerate the meshes with `python3 smabo_description/scripts/split_smabo_meshes.py smabo_description/meshes`.

## Running locally (native ROS 2)

With ROS 2 Humble installed, the included script can start odom on its own
(as before). Docker above is recommended for the full stack.

```bash
./build.sh        # creates the workspace, links, colcon build (all packages)
source ~/smabo_ws/install/setup.bash
export PYTHONPATH="$HOME/github/smabo-repos/smabo-brain:$PYTHONPATH"  # make brain importable

ros2 launch smabo_bringup bringup.launch.py            # base (start nav / plan from smabo-web)
ros2 launch smabo_brain_ros odom.launch.py             # odom only (as before)
ros2 launch smabo_brain_ros vision.launch.py mode:=aruco   # image processing set
```

## Image processing (vision)

`brain.vision` (smabo-brain's pure logic) wrapped in ROS nodes. Detection is in
`image_processor_node`, and behaviors are split into gaze / neck / drive policy nodes;
all use the same functions of `brain.vision`. It differs from smabo-brain's WS relay
in these ways:

- The policy nodes do not look at `behaviors` (look_at / servo / drive) in `/vision/config`;
  each outputs every time it receives `/vision/detections`.
- Head and drive tracking have no PID state; they are proportional control with gains (`servo_gain`, `drive_k_ang`/`drive_k_lin`).

| Node | Input | Output |
|---|---|---|
| `webrtc_camera_node` | WebRTC video (smabo-app; signaling on `/webrtc/*`) | `sensor_msgs/Image` (`/camera/image_raw`, bgr8) |
| `image_processor_node` | `sensor_msgs/Image` (`/camera/image_raw`) | `vision_msgs/Detection2DArray` (`/vision/detections`) + `std_msgs/String` (`/vision/markers`) + `/speech/say` with `speak` |
| `speech_recognizer_node` | `audio_common_msgs/AudioData` (`/speech/audio`, WAV) | `std_msgs/String` (`/speech/recognized`, STT result) |
| `gaze_policy_node`  | `/vision/detections` | `geometry_msgs/PoseStamped` (`/look_at`) |
| `neck_policy_node`  | `/vision/detections` | `trajectory_msgs/JointTrajectory` (`/servo/command`, `head_pan` only by default) |
| `drive_policy_node` | `/vision/detections` | `geometry_msgs/Twist` (`/cmd_vel`, following the target) |

Settings are given as **ROS 2 parameters** of each node (`mode`/`color`/`hfov_deg`/`target_marker_id`/
`pan_joint`/`drive_*`, etc.). In addition, every node subscribes to `/vision/config`
(JSON in a `std_msgs/String`'s `data`), so the web/rosbridge can override parts of it while running
(the same `vision.merge_config` semantics as smabo-brain).
`Detection2DArray` has no image size, so the policy nodes normalize with the `image_width`/
`image_height` parameters (the WS path includes a non-standard hint).

`odom_node`'s parameters are as before (`wheel_separation`, `odom_frame`/`base_frame`,
`publish_tf`, `input_topic`/`output_topic`, covariance diagonals). The input is `smabo_interfaces/msg/WheelVel`.

## Modes (navigation / motion planning)

Navigation and motion planning use different robot setups, so `mode_manager` starts only one of them
as a child process (`ros2 launch`). When starting, it replaces robot_state_publisher's
`robot_description` while running (`/robot_description` is updated and smabo-web's 3D view is
rebuilt), then starts the stack. Starting another mode stops the running one before switching.

| Mode | launch | Starts | Robot setup (xacro arguments) |
|---|---|---|---|
| `nav` | `nav.launch.py` | Nav2 (`navigation_launch.py`) + `nav_manager` | `mount:=dg01d_e arm:=false breadboard:=true hand:=false` |
| `plan` | `plan.launch.py` | MoveIt 2 `move_group` + `servo_trajectory_bridge` | `arm:=true hand:=false breadboard:=false mount:=none` |

| Topic | Type | Contents |
|---|---|---|
| `/web/mode/command` → `/mode/command` | `std_msgs/String` (JSON) | `{"op": "start", "mode": "nav"}` / `{"op": "start", "mode": "plan"}` / `{"op": "stop"}` |
| `/mode/state` | `std_msgs/String` (JSON, transient local, every second) | `{mode, status, message, model}` (`status`: `stopped` / `starting` / `running` / `stopping` / `error`) |

smabo-web's Navigation / Motion Plan tabs show the running mode (Navigation / Motion Plan / none) and
"Start …" and "Stop" buttons.

## From mapping to navigation

In navigation mode, Nav2's navigation servers (planner / controller / bt_navigator) always run,
and the `nav_manager` node switches only the part that provides the `map` frame and `/map`, as child processes.

| Mode | Starts | `map → odom` / `/map` |
|---|---|---|
| `mapping` | Cartographer (`smabo_navigation`'s `cartographer.launch.py`; config in `config/cartographer_2d.lua`) | Made by SLAM |
| `navigation` | nav2_bringup `localization_launch.py` (map_server + AMCL) | Saved map and AMCL |
| `off` | Nothing | None (manual driving with `/odom` only) |

SLAM uses Cartographer. slam_toolbox (Humble) does not take in scans until the robot has moved a set distance (`minimum_travel_distance`),
so the heading during a turn in place is decided by wheel odometry alone.
If scan matching on the next move (about ±20°) cannot fix the heading that drifted during the turn, the map breaks.
Cartographer matches every scan (every 1° change in heading), so it follows turns in place with the LiDAR too.
To go back to slam_toolbox, use `slam_backend:=slam_toolbox` in `nav.launch.py`.

From "Map" in smabo-web's Navigation tab, do the following in order.

1. **Start SLAM** → drive the robot, e.g. from the Drive tab, to build the map (`/map` grows in the 3D view)
2. Give it a name and **Save** → `maps_dir/<name>.yaml` and `.pgm` (`nav2_map_server map_saver_cli`)
3. Pick a saved map and **Use** it → switches to map_server + AMCL. If it is the map SLAM was just building,
   the robot's position in SLAM is passed to AMCL as `/initialpose`, so you can set goals right away
   (otherwise, set the position with Initial Pose first)

Protocol (through rosbridge; smabo-brain does not forward these ROS-only topics):

| Topic | Type | Contents |
|---|---|---|
| `/web/nav/command` → `/nav/command` | `std_msgs/String` (JSON) | `{"op": "mapping"}` / `{"op": "save", "name": "room_1"}` / `{"op": "navigate", "name": "room_1"}` / `{"op": "stop"}` |
| `/nav/state` | `std_msgs/String` (JSON, transient local, every second) | `{mode, map, maps: [{name, saved, resolution}], busy, message, maps_dir}` |

Map names use letters, digits and `_ . -` (up to 64 characters). With Docker, `docker-compose.yml` mounts the host's `~/smabo-maps` at
`/opt/smabo_maps` (`SMABO_MAPS_DIR`), so maps survive rebuilding the container.

## Operating from smabo-web (3D viewer)

smabo-web has **Navigation** and **Motion Plan** tabs (roslibjs + three.js).

- **Navigation**: like Nav2's RViz display. A top-down 2D view (switchable to 3D) draws the map, global / local
  costmaps, `/plan`, `/local_plan`, the footprint, AMCL particles, `/scan` and the robot URDF on top of each other.
  "2D Pose Estimate" (`/initialpose`) and "Nav2 Goal" (the `navigate_to_pose` action) are set by click-and-drag on the map
  (numeric input also works). Switch SLAM → save map → navigate with a saved map.
- **Motion Plan**: like MoveIt's MotionPlanning panel. Fetches the URDF, SRDF and meshes from
  `robot_model_server` (`/smabo/get_file`) over rosbridge, draws them with three.js, and shows
  the current pose (`/joint_states`), the goal pose (translucent) and the planned trajectory (animated).
  The goal is set with joint sliders, poses registered in the SRDF, or by dragging the arm's tip (position-only IK with `/compute_ik`);
  `/plan_kinematic_path` plans and `/execute_trajectory` executes. If rosbridge does not
  support actions, the planned trajectory can be sent straight to `/servo/command`.

Enter the rosbridge address as the brain host in the header (default `smabo-brain.local:9090`) and
connect with "Connect ROS" in each tab.

> **TF**: the Navigation view places things by subscribing to `/tf` and `/tf_static` directly over rosbridge,
> so `tf2_web_republisher` is not needed.

## Checking it works

```bash
# 1) are the nodes and topics up?
ros2 node list      # rosbridge_websocket, odom, mode_manager (+ nav: the nav2 nodes / plan: move_group, servo_trajectory_bridge)
ros2 topic list     # /odom, /scan, /cmd_vel, /joint_states, /map ...

# 2) odom/costmap in sim (dummy input from another terminal)
ros2 launch smabo_bringup bringup.launch.py mode:=plan sim:=true
ros2 topic pub -r 20 /esp32/wheel_vel smabo_interfaces/msg/WheelVel \
  '{left: 0.1, right: 0.1, dt: 0.05}'      # → /odom moves
ros2 topic echo /odom

# 3) does MoveIt execution output /servo/command?
ros2 action list    # /smabo_arm_controller/follow_joint_trajectory, /smabo_gripper_controller/follow_joint_trajectory, /move_action, /execute_trajectory
ros2 service list | grep -E 'get_file|compute_ik|plan_kinematic_path'
ros2 topic echo /servo/command            # output by Execute in Motion Plan

# 4) web
cd ../smabo-web && npm install && npm run dev   # Navigation / Motion Plan tabs
```

## Design notes

- Integration uses **smabo-brain's `brain.odometry.Odometry`** as is (no duplicate implementation).
- The source prefix definitions live in **`brain.topics`**, and `relays.launch.py` here
  expands the same mapping on the ROS side with `topic_tools relay` (groundwork for moving to twist_mux/remap).
- `servo_trajectory_bridge` only forwards MoveIt's `FollowJointTrajectory` (two actions: arm and gripper) to
  `/servo/command` (`trajectory_msgs/JointTrajectory`). Timing is followed by the ESP32.
  Only with `simulate:=true` does it publish fake `/joint_states`.
- The robot model (`smabo_description`) matches smabo-esp32's joint names, angle ranges and wheel geometry
  (`arm_joint_1..4`, `head_pan`, `left/right_hand`, `wheel_separation=0.13`).
- The ESP32 side (smabo-esp32) connects to rosbridge with `brain.rosbridge:true`, and on connecting
  advertises the topics it sends and subscribes to the topics it receives. `/scan` comes from an LD06 wired straight to the UART,
  published with `modes.lidar` (`lidar_ld06.py`). See smabo-esp32's README for details.
- DDS in the container (Fast DDS) uses **UDP only**, not the shared memory (SHM) transport
  (`docker/fastdds_udp.xml` is applied to all nodes with `FASTRTPS_DEFAULT_PROFILES_FILE`). With SHM,
  after starting and stopping modes repeatedly, nodes could hang inside `publish()`
  (Fast DDS 2.6's send thread kept waiting for another process's SHM port, and rclpy waited holding the GIL,
  so the whole node stopped). When this happened in mode_manager, `/mode/state` stopped and smabo-web showed
  "no mode manager on this brain-ros".

## Versions and compatibility

Combine smabo repositories with the same minor number (`0.2.x`, etc.). The table is in
[smabo-brain's README](https://github.com/smabo-smartphone-robot/smabo-brain/blob/main/README_en.md#versions-and-compatibility).
