<a name="readme-top"></a>

[EN](README.md) | [JA](README_ja.md)

[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]
[![License][license-shield]][license-url]

# SOBITS TELEOP

<!-- TABLE OF CONTENTS -->
<details>
  <summary>Table of Contents</summary>
  <ol>
    <li><a href="#introduction">Introduction</a></li>
    <li><a href="#setup">Setup</a></li>
    <li>
      <a href="#launch-and-usage">Launch and Usage</a>
      <ul>
        <li><a href="#create-config-files">Create Config Files</a></li>
        <li><a href="#launch-arguments">Launch Arguments</a></li>
        <li><a href="#run-teleop-node">Run Teleop Node</a></li>
        <li><a href="#arm-tracking-backends-meta-quest">Arm-Tracking Backends (Meta Quest)</a></li>
        <li><a href="#porting-to-a-new-robot">Porting to a New Robot</a></li>
        <li><a href="#arm-scale-calibration-meta-quest">Arm Scale Calibration (Meta Quest)</a></li>
        <li><a href="#simulation-mode">Simulation Mode</a></li>
      </ul>
    </li>
    <li><a href="#milestone">Milestone</a></li>
  </ol>
</details>



<!-- INTRODUCTION -->
## Introduction

A package for teleoperating robots using a joystick (PS4, PS5), Meta Quest, or a keyboard.\
For Meta Quest setup instructions, please refer to [this repository](https://github.com/TeamSOBITS/meta_quest_teleoperation).

The package is **robot-agnostic**: everything robot-specific lives in one
config directory (`config/{robot_name}/`), selected at launch with
`robot_name:=<name>`. Ready-made configs are provided for the SOBITS robots
(`sobit_home`, `sobit_pro`, `sobit_edu`, `sobit_mini`, `sobit_light`), plus
ROBOTIS OpenMANIPULATOR `omx_f` (with
[our fork](https://github.com/TeamSOBITS/open_manipulator), which holds its robot descriptor); porting
to a new robot means writing that directory — no code or launch changes
(see [Porting to a New Robot](#porting-to-a-new-robot)).

Supported input devices: `ps4`, `ps5`, `quest`, `keyboard`

<p align="right">(<a href="#readme-top">back to top</a>)</p>


<!-- SETUP -->
## Setup

This section describes how to set up this repository.

<p align="right">(<a href="#readme-top">back to top</a>)</p>


### Prerequisites

First, please set up the following environment before proceeding to the next installation stage.

| System  | Version |
| --- | --- |
| Ubuntu | 24.04 (Noble Numbat) |
| ROS    | Jazzy Jalisco |
| Python | 3.12+ |

<p align="right">(<a href="#readme-top">back to top</a>)</p>


### Installation

1. Go to the `src` folder of your colcon workspace.
    ```sh
    cd ~/colcon_ws/src/
    ```

2. Clone this repository.
    ```sh
    git clone -b jazzy-devel https://github.com/TeamSOBITS/sobits_teleop
    ```

3. Navigate into the repository.
    ```sh
    cd sobits_teleop/
    ```

4. Install the dependent packages (ROS dependencies are declared in `package.xml` and installed with `rosdep`).
    ```sh
    bash install.sh
    ```

5. Build the workspace.
    ```sh
    cd ~/colcon_ws/
    colcon build --symlink-install
    source ~/colcon_ws/install/setup.bash
    ```

<p align="right">(<a href="#readme-top">back to top</a>)</p>


<!-- LAUNCH AND USAGE -->
## Launch and Usage

Basic workflow:

1. Create or verify config files for your robot and input device.
2. Connect the input device to your PC.
3. Launch the teleop node with the appropriate arguments.

<p align="right">(<a href="#readme-top">back to top</a>)</p>

---

### Create Config Files

Each robot has its own directory under `config/{robot_name}/` — this directory
is the only robot-specific part of the package:

| File | Purpose |
|---|---|
| `common.yaml` | Topic names, loop rate and base speed limits |
| `{device}.yaml` | Button/axis mappings for the selected input device (`ps5` and `keyboard` use `ps4.yaml` when the robot has no file of their own) |
| `ps4_servo.yaml`, `keyboard_servo.yaml` | The stick arm, loaded over `{device}.yaml` with `use_moveit:=true use_servo:=true` |
| `arm_backend_plan.yaml` | Plan-and-replace arm-tracking backend tuning (Quest only) |
| `arm_backend_servo.yaml` | MoveIt Servo arm-tracking backend tuning (Quest / PS4 / keyboard) |
| `arm_scale_calibrator.yaml` | Arm reach calibration parameters (Quest only) |

The **arm identity** — which arms exist, their planning groups, target/EE
frames and controller topics — is declared once, in `quest.yaml`
(the `controller_cartesian` groups, named after the planning groups) and
`common.yaml` or the robot descriptor (the trajectory-topic map).
The launchers inject it into whichever arm-tracking backend runs, so the
two `arm_backend_*.yaml` files contain tuning only and are largely
robot-independent.

<details>
<summary>common.yaml (example)</summary>

```yaml
/**:
  ros__parameters:
    robot_topic_name:   # omitted when the robot has a descriptor
      base_frame: base_footprint
      joint_states_topic: joint_states
      # robot_description_node: /robot_state_publisher   # only if it runs outside /<robot_name>
      joint_trajectory_topic:
        head:      head_position_controller/joint_trajectory
        body:      body_position_controller/joint_trajectory
        arm_left:  arm_left_position_controller/joint_trajectory
        arm_right: arm_right_position_controller/joint_trajectory
      cmd_vel_topic: cmd_vel
      # Optional, for robots whose stack runs outside the <robot_name> namespace
      # (e.g. omx_f). Defaults: base_footprint / robot_state_publisher / /<robot_name>/move_group
      # base_frame: link0
      # robot_description_node: /robot_state_publisher
      # move_group_node: /move_group

    # Base limits [m/s, rad/s]; controller_velocity scales are fractions of these.
    base_max_speed:
      linear:  1.0
      angular: 1.0
```

</details>

<details>
<summary>{device}.yaml (example)</summary>

```yaml
/**:
  ros__parameters:

    # Only the controllers listed here load; comment one out to disable it.
    # Omit the whole list to enable every block defined below.
    controllers_name:
      - controller_joints
      - controller_poses
      - controller_velocity

    controller_joints:       # Joint trajectory groups to control
      groups_name:
        - head
        - arm_left
      head:
        joints_name:
          - head_tilt_joint
          - head_pan_joint
        head_tilt_joint:
          button:      2    # Enable button
          fast_button: -1   # Optional: hold to move at fast_speed; -1 = off
          axis:        1    # Joystick axis
          axis_sign:   1    # Invert direction if needed
          dominant_over: -1 # Only drive while |axis| exceeds this axis; -1 = off
          speed:       0.4  # rad/s (m/s for a prismatic joint) when button pressed
          fast_speed:  1.5  # Same, while fast_button is held
          max_lead:    0.15 # How far the command may run ahead of the joint [rad or m], required

    controller_poses:        # Move to predefined poses
      trigger: 8            # Optional modifier button; omit for none
      time_from_start: 3.0  # Default seconds to reach a pose
      poses:                # Poses, blends and cycles each have a block
        poses_name:
        - initial_pose
        - pre_manipulation_pose
        initial_pose:
          button: 2
          # Listing `groups_name` defines the pose HERE and publishes joint
          # trajectories; omit it to resolve pose_name via the MoveToPose action.
          groups_name:
            - head
            - arm_left
          head:
            joints_name:    [ head_pan_joint, head_tilt_joint ]
            positions: [ 0.0,            0.0             ]
          arm_left:
            joints_name:    [ arm_left_elbow_joint ]
            positions: [ 2.5 ]
        pre_manipulation_pose:
          button: 3         # No `groups_name` -> MoveToPose action backend

    controller_velocity:     # Mobile base control
      enable_button: 5      # Enable; arms both linear and angular
      fast_enable_button: -1 # optional: hold for fast_scale; enable_axis / fast_enable_axis also work
      axis_sign:   1
      linear:
        x_axis:     1
        y_axis:     0
        scale:      0.2      # fraction of base_max_speed.linear
        fast_scale: 0.6
      angular:
        axis:       3
        scale:      0.2      # fraction of base_max_speed.angular
        fast_scale: 0.6
```

</details>

Jogging adds each step to the last command, not to the measured position: a joint
that rests below its command (gravity, friction) would otherwise never climb. On
release nothing is sent and the controller holds the last command. The next jog
continues from it, or from the measured position if something else moved the
joint in between.

`max_lead` keeps the command within this distance of the measured position, so a
blocked joint does not collect command and jump when it comes free. It must be
larger than the distance the joint rests below its command, and it also sets how
hard a blocked joint pushes. A joint without `max_lead` is skipped with an error.

If no joy message arrives for 0.5 s (controller unplugged), everything counts as
released: the base stops and the joints hold their last command.

#### Pose cycles

A `controller_poses` entry listed in `cycles_name` steps through an ordered list
of poses, one per button press, wrapping at the end.

```yaml
controller_poses:
  poses:
    poses_name: [grip_open, grip_two, grip_three]
  cycles:
    cycles_name: [hand_right_grip]
    hand_right_grip:
      button: 6
      exclude_groups: []  # groups of each pose to leave alone
      poses: [grip_open, grip_two, grip_three]
```

Each press sends every group of the pose except those in `exclude_groups`. A
cycle with fewer than two poses, or naming a pose that is not defined, is
reported at startup and skipped.

#### Pose blends

A `controller_poses` entry listed in `blends_name` sweeps one group between two
poses. The input's sign picks which pose it heads for and its size sets the
speed, so releasing leaves the joints where they are — that is what lets a
gripper hold an object.

```yaml
controller_poses:
  poses:
    poses_name: [hand_open, hand_close]
  blends:
    blends_name: [hand_right_grip]
    hand_right_grip:
      exclude_groups: []  # groups of the two poses to leave alone
      from:  hand_open
      to:    hand_close
      enable_axis: 6      # -1 with no enable_button = always live
      axis: 4             # sign picks the pose, size the speed
      axis_sign: -1
      dominant_over: -1   # only drive while |axis| exceeds this axis; -1 = off
      to_button: -1       # button alternative for devices with no axis
      from_button: -1
      speed: 12.0         # rad/s at full deflection
```

The endpoints come from the poses, so the joint values live in one place. The
blend drives every group the two poses share, minus `exclude_groups`, and
within each group every joint they share. An undefined pose, or two poses
sharing no joints, is reported at startup and the blend is skipped.

#### Pose backends

`controller_poses` entries resolve one of two ways, chosen per pose:

| Pose defines `groups_name` | Backend | Behaviour |
|---|---|---|
| Yes | Joint trajectory topics | Joints/positions come straight from the YAML and are published to each group's controller. No action server needed. |
| No | `MoveToPose` action | Only `pose_name` is sent; the pose is resolved server-side. |

Each name under `groups_name` must be a joint group declared in `common.yaml`, which
supplies the trajectory topic (override per group with `joint_trajectory_topic`).
`joints_name` and `positions` must be the same length — a mismatched group is skipped
with an error at startup instead of moving the robot. Joints not listed are not
commanded, so they hold whatever the controller last had. For a single-group
pose you may put `joints_name`/`positions` directly under the pose and drop `groups_name`.

<p align="right">(<a href="#readme-top">back to top</a>)</p>

---

### Robot Descriptor

When the robot ships a `<robot_name>.robot.yaml` (see `sobits_robot_descriptor`;
currently `sobit_home`, `sobit_light`, `sobit_pro` and the floating rigs `en02_op_floating` / `yubi_floating`), the launch reads it and overrides these node parameters,
so the robot description package stays the single source of truth:

| Parameter | Descriptor field |
|---|---|
| `robot_topic_name.base_frame` | `base_frame` |
| `robot_topic_name.joint_states_topic` | `joint_states_topic` |
| `robot_topic_name.cmd_vel_topic` | `mobile_base.command_topic` |
| `robot_topic_name.joint_trajectory_topic.<group>` | `groups[].command_topic` |

Precedence: descriptor, then `config/{robot_name}/common.yaml`, then the node
defaults. If `common.yaml` still sets a key the descriptor provides, the
descriptor wins and the launch prints a warning naming the key. The Quest arm
backends take `joint_trajectory_topic` and `base_frame` the same way.

At launch every group and joint named in `controller_joints`, `controller_poses`
and `controller_tracking` must exist in the descriptor (`uncommanded_joints`
count), otherwise the launch stops with the list of known names. The device YAML
keeps its joint lists because they carry the per-joint bindings. The
`controller_cartesian.<arm>` `end_effector_frame_name` / `target_frame_name` in
`quest.yaml` must match the descriptor `ee` entry whose `control.group` is that arm.
The `controller_cartesian` group name is also the MoveIt planning group (SRDF). Where it differs from the
descriptor group, `common.yaml` keeps its `joint_trajectory_topic` entry: SOBIT LIGHT jogs `manipulator` /
`end_effector` (descriptor) and tracks with `arm` (SRDF).

The descriptor is optional. For robots without one (`sobit_mini`, `sobit_edu`, ...)
the launch prints one info line and uses `common.yaml` as before, so those
`common.yaml` files must keep the `robot_topic_name` block.

### Launch Arguments

All options are passed as CLI arguments — no need to edit the launch file.

| Argument | Default | Description |
|---|---|---|
| `robot_name` | `sobit_home` | Robot name — selects the config directory |
| `device` | `ps4` | Input device: `ps4`, `ps5`, `quest`, `keyboard` (`ps5` = DualSense; `ps5` and `keyboard` load `config/{robot_name}/{device}.yaml` if present, else `ps4.yaml`, see [PS4 / PS5](#ps4--ps5)) |
| `joystick_device` | `/dev/input/js0` | Joystick device path (PS4/PS5 only) |
| `ros_ip` | `127.0.0.1` | `ROS_IP` of the Quest TCP endpoint (`ros_tcp_endpoint`); the default suits USB (the launch runs `adb reverse tcp:10000 tcp:10000`), pass the PC's IP for Wi-Fi |
| `use_ds4drv` | `false` | Launch `ds4drv` alongside (PS4 only; ds4drv does not support the DualSense, so `ps5` ignores it) |
| `keyboard_config` | `config/keyboard_joy.yaml` | Key map of the keyboard, e.g. the one of [sobits_vla_tools](https://github.com/TeamSOBITS/sobits_vla_tools), which adds the recording keys |
| `use_moveit` | `false` | Launch an arm-tracking backend (plan: Quest only; Servo: Quest / PS4 / PS5 / keyboard) |
| `use_servo` | `false` | Pick the MoveIt Servo backend instead of plan-and-replace (requires `use_moveit:=true`) |
| `use_wbc` | `false` | Track with the whole-body controller (`sobits_wbc`) instead; needs no `move_group` (Quest / PS4 / PS5 / keyboard) |
| `wbc_mode` | `arm_only` | `arm_only` keeps the lift where it is, `arm_lift` lets it help |
| `use_sim_time` | `false` | Use simulation clock (any simulator) |
| `hand_left_type` / `hand_right_type` | `en02_op` | End effector per arm (`en02_op`, `yubi`, `none`), the same values as the robot launch. On a robot whose descriptor declares them (SOBIT HOME) the controller presets come from `config/hands/<hand>.yaml` (`poses`), jog mappings of joints the hand lacks are dropped, and `none` removes the side's hand mappings |
| `yubi_model` | `lab` | YUBI build (`lab`, `official`) of a `yubi` hand (`variants` in `config/hands/yubi.yaml`) |
| `hand_retarget` | `none` | Quest hand tracking drives these hands: `none`, `left`, `right`, `both` (`hand_retarget.py`) |
| `hand_retarget_backend` | `rules` | Retargeting: `rules` (angle / pinch maps) or `dex` (dex-retargeting DexPilot, EN02-OP only) |
| `hand_retarget_mode` | (empty) | EN02-OP start mode: `3finger` / `2finger` (empty = config default) |
| `arm_from_hand` | `false` | Arms of the `hand_retarget` sides track the tracked wrist (`<side>_hand_odom`) instead of the controller |

The floating rigs add `floating_input`, `hand_roll`, `record`, `record_directory` and `task`
(see [Floating end effectors in simulation](#floating-end-effectors-in-simulation-en02_op_floating-yubi_floating)).

<p align="right">(<a href="#readme-top">back to top</a>)</p>

---

### Run Teleop Node

#### PS4 / PS5 / keyboard layout

All SOBITS robots use the same layout. Each has its own `ps4.yaml` and `keyboard.yaml` in `config/{robot_name}/`, and
`test/test_shared_layout.py` checks that they agree: change both files, and every robot, together. Hold the
button, then move the stick; releasing it stops. A robot without the part ignores the button.

| Action | PS4 / PS5 | Key |
| --- | --- | --- |
| Head | △ + left stick | q |
| Shoulder | ○ + left stick | w |
| Elbow | × + left stick (`sobit_pro`: lower elbow on the right stick) | e |
| Wrist | □ + left stick | r |
| Body (`sobit_home` lift, `sobit_mini` roll) | R2 + left stick | a |
| Base | R1 + left stick to drive, right stick to turn | f |
| Hand in a straight line (Servo) | L2 + left stick, right stick for up / down | d |
| Turn the hand (Servo; `sobit_home`, `sobit_light`) | L2 + R2 + left stick to tip and roll, right stick to turn | d + a |
| Gripper, step by step | L1 + stick up (open) / down (close) | s |
| Gripper open <-> close | L3; R3 for a right gripper | c, v |
| Stored poses | SHARE + △ initial, ○ detecting, □ carrying, × robot-specific | z + q, w, r, e |
| Next arm (Servo, `sobit_home`) | OPTIONS | x |

- Robots with two arms: the left stick drives the left arm and gripper, the right stick the right ones.
- Stick up lifts the hand and stick down lowers it, with the shoulder, elbow and wrist alike; stick left moves or rolls to
  the left.
- On the keyboard, the left hand holds the key of the part and the right hand gives the direction: i / k / j / l are the
  left stick up / down / left / right, p / ; / u / o the right stick (the arrow keys too). `config/keyboard_joy.yaml` gives
  the keys the PS4 button numbers, so `keyboard.yaml` has the same values as `ps4.yaml`.
- While L2 moves the hand, joints, gripper steps and base wait. A button still held when L2 is released works again
  after it is pressed again.

#### PS4 / PS5

1. Pair the controller with your PC via Bluetooth.
2. Verify the connection with `jstest-gtk`.
3. Launch:
    ```sh
    ros2 launch sobits_teleop sobits_teleop.launch.py \
      robot_name:=sobit_home \
      device:=ps4
    ```
   A DualSense (PS5) uses `device:=ps5`. On Linux ≥ 5.12 its kernel driver (`hid-playstation`) gives the same
   joy button/axis layout as the DualShock 4 (`hid-sony`), so a robot without its own `ps5.yaml` loads `ps4.yaml`
   (the launch prints one line saying so).

> [!Note]
> The `ps4.yaml` mappings follow the kernel layout (buttons 0–3 = ×, ○, △, □; axes 0/1 left stick, 3/4 right stick,
> 2/5 L2/R2). `ds4drv`'s virtual joystick orders buttons and axes differently (□ = 0, × = 1, right stick on axes 2/5),
> so with `use_ds4drv:=true` point `joystick_device` at the kernel device and check it in `jstest-gtk`.
> When using `ds4drv` inside a Docker container, mount `/dev/input/` and `/run/udev` into the container.

#### Meta Quest

1. Connect the Quest by USB (the launch runs `adb reverse tcp:10000 tcp:10000`; keep the default `ros_ip`
   and set the app's ROS IP to `127.0.0.1`), or put the Quest and your PC on the same Wi-Fi network and find
   your PC's IP address:
    ```sh
    hostname -I
    ```
2. Launch the teleop node (Wi-Fi: pass your PC's IP):
    ```sh
    ros2 launch sobits_teleop sobits_teleop.launch.py \
      robot_name:=sobit_home \
      device:=quest \
      ros_ip:=<YOUR_PC_IP>
    ```
3. Start the app on the Quest, set the same ROS IP with the **Edit** button (robot selection screen or HUD bar)
   and pick the robot.

For Quest setup, refer to [meta_quest_teleoperation](https://github.com/TeamSOBITS/meta_quest_teleoperation).

#### Keyboard

```sh
ros2 launch sobits_teleop sobits_teleop.launch.py \
  robot_name:=sobit_home \
  device:=keyboard
```

Click the "KeyboardJoy Control Window" first: keys only count while it has the focus, and losing it stops the robot.

#### Floating end effectors in simulation (`en02_op_floating`, `yubi_floating`)

Data collection without a robot: EN02-OP or YUBI hands and a head camera that follow the Quest. Each hand package has
its rig (`<hand>_floating`, the namespace and the Quest app's hands-only profile "<HAND>"), started like any
robot by its own `sim_minimal.launch.py` (world and rig together, any simulator); teleop then drives it.

```sh
# 1. world and rig (gz | mujoco | isaac; isaac: start urdf2usd_ros/scripts/isaac_sim.sh on the host first)
ros2 launch en02_op_description sim_minimal.launch.py simulator:=mujoco world_model:=rcw2026_arena \
  robot_coords_x:=1.986 robot_coords_y:=-3.659 robot_coords_Y:=0.7854
# 2. the Quest endpoint, retargeting, head follow and the recorder
ros2 launch sobits_teleop sobits_teleop.launch.py robot_name:=en02_op_floating use_sim_time:=true \
  hand_left_type:=en02_op hand_right_type:=en02_op hand_retarget:=both floating_input:=hand record:=true
```

YUBI: `yubi_description` and `robot_name:=yubi_floating` with `hand_*_type:=yubi` (and `yubi_model`). `robot_name:=<hand>_floating`
sets `device:=quest`; the hands follow the controllers or the tracked hands through `hand_retarget` and the head
camera follows the headset. With the controllers the fingers use SOBIT HOME's buttons (the `sobits_teleop` node with
`config/floating/quest.yaml`, the hand part of `config/sobit_home/quest.yaml`); tracked hands are retargeted. Give the rig and teleop the same hands (`hand_left_type` /
`hand_right_type`, one may be `none`). The rig's options are listed by its `--show-args`, teleop's (`floating_input`,
`hand_roll`, `record`, `task`) in `launch/include/floating_teleop.launch.py`. Without a simulator: the hand package's
`robot.launch.py simulator:=mock` (mock hardware, hands fixed to the world, no head camera).

Every robot with `device:=quest` (not only the floating rigs) also gets:
- `quest_record_bridge`: the app's Record / Save / Discard (shown while a recorder runs) reach
  `/<robot_name>/vla_rosbag_collection`, the same recorder the gamepad buttons drive.
- the app's Input switch (shown while `hand_retarget` runs): `controller` leaves the fingers to the Joy buttons,
  `hand` retargets the tracked hand. Retargeted sides keep their Joy hand mappings for this.

#### One hand without a robot (`hand_standalone.launch.py`)

A single EN02-OP or YUBI hand, fixed or floating, on mock hardware, Gazebo or its servos, for testing
retargeting (`retarget:=true`; `fake_hand:=true` replaces the Quest with `fake_quest_hand.py`):

```sh
ros2 launch sobits_teleop hand_standalone.launch.py hand:=en02_op side:=right mount:=floating hardware:=mock
```

Arguments: `hand` (`en02_op` | `yubi`), `side`, `mount` (`fixed` | `floating`), `hardware` (`mock` | `gz` | `dynamixel`),
`variant` (YUBI build), `port`, `rviz`, `gz_gui`, `world`, `retarget`, `backend` (`rules` | `dex`), `fake_hand`,
`fake_palm`, `hand_roll`.

<p align="right">(<a href="#readme-top">back to top</a>)</p>

---

### Arm-Tracking Backends (Meta Quest)

Three interchangeable backends follow the hand-controller TF pose in real time.
Both consume the same interface — the `{side}_target_link` TF plus the
`/{robot_name}/{arm_name}/moveit_track_enabled` (`std_msgs/Bool`) topic, which
the grip button toggles automatically — so they can be swapped with one launch
argument.

| Backend | Selected by | How it tracks |
|---|---|---|
| Plan-and-replace (`moveit_arm_controller`) | `use_moveit:=true` | Streams short Cartesian plans via MoveIt2; falls back to OMPL near singularities |
| MoveIt Servo (`servo_node` + `servo_target_bridge`) | `use_moveit:=true use_servo:=true` | One `moveit_servo` instance per arm does differential IK at 50 Hz |
| Whole-body controller (`sobits_wbc`) | `use_wbc:=true` | One solver for both arms and, with `wbc_mode:=arm_lift`, the lift at 100 Hz; keeps the arms off the body and each other (robots with a `sobits_wbc/config/<robot>.yaml`) |

```sh
ros2 launch sobits_teleop sobits_teleop.launch.py \
  robot_name:=<robot_name> \
  device:=quest \
  ros_ip:=<YOUR_PC_IP> \
  use_moveit:=true \
  use_servo:=true        # omit for the plan-and-replace backend
```

The two MoveIt launchers live in `launch/include/` and inject the arm identity from
the device yaml (`quest.yaml` or `{device}_servo.yaml`) / `common.yaml`, so the backend configs are tuning-only.

#### Plan-and-replace tuning — `config/{robot_name}/arm_backend_plan.yaml`

```yaml
arm_teleop:
  update_rate_hz:          50.0   # tracking loop frequency
  max_cartesian_step_m:    0.10   # max step per cycle
  eef_step_m:              0.02   # Cartesian interpolation resolution
  min_cartesian_fraction:   0.2   # fall back to OMPL below this fraction
  replan_threshold_m:      0.03   # replan when target drifts this far
  preempt_threshold_m:     0.30   # cancel in-flight trajectory beyond this
  arrival_threshold_m:     0.03   # skip planning when EE is this close
  velocity_scaling:        0.90
  acceleration_scaling:    0.80
  publish_mode: topic             # stream trajectories (best for teleop)
```

#### Servo tuning — `config/{robot_name}/arm_backend_servo.yaml`

One file for all servo-stack nodes; the shared `/**:` section holds the tuning.
Robot-dependent points worth checking when porting:

```yaml
moveit_servo:
  scale: {linear: 1.5, rotational: 3.0}  # EE speed caps [m/s, rad/s]
  publish_joint_velocities: false  # keep false if the arm JTC rejects
                                   # trajectories ending with nonzero velocity
  lower_singularity_threshold: 50.0       # with KDL keep a hard stop (joint
  hard_stop_singularity_threshold: 200.0  # windup); with the DLS solver below
  joint_limit_margins: [0.02]             # set both to ~1e17 (gate off)

servo_bridge:
  pose_rate_hz: 100.0
  max_reach: 1.10   # reach-clamp sphere radius around each arm's shoulder [m]
                    # — set to ~90-95% of YOUR robot's shoulder→EE chain length
```

The bridge clamps targets to the `max_reach` sphere so an out-of-reach hand
cannot drag the arm into its full-extension singularity.

A launch that includes `launch/include/arm_backend_servo.launch.py` directly (e.g. `sobits_vla_deploy`)
can pass `servo_params_file:=<yaml>`: an extra params file loaded after `arm_backend_servo.yaml` for the
servo nodes (per-caller tuning; empty = none).

##### IK solver (DLS)

Servo does no Jacobian math of its own for pose commands: every 20 ms tick it
asks the planning group's MoveIt IK plugin to solve "current pose + one step"
with `return_approximate_solution`. KDL's Newton-Raphson stalls, jumps IK
branch (~2 rad roll flips that turn into joint windup) or returns its "wiggle"
random step wherever a singular surface or a joint limit crosses the working
volume: on sobit_light (wrist pitch 0, elbow max reach, wrist centre on the
shoulder-roll axis) and on sobit_home (table-height reach freezes at 0.56 m,
joint-bound stalls through most of a large hand motion, one arm halting where
the other tracks). The package ships a damped-least-squares plugin for both,
`sobits_teleop/DLSKinematicsPlugin`: deterministic, local, bounded joint
steps, damping that grows as the smallest singular value shrinks, joint
clamping (a joint that reaches its bound is held there and the others re-solve
for the remaining error), and for redundant arms a nullspace posture bias.

Select it **for servo only** in the servo yaml — `move_group`, the plan
backend and RViz keep the solver from `kinematics.yaml` (the launcher orders
parameters so this block wins):

```yaml
robot_description_kinematics:
  <arm_group>:
    kinematics_solver: sobits_teleop/DLSKinematicsPlugin
    kinematics_solver_timeout: 0.005
    length_scale: 0.3            # m; ~0.7 x reach; makes the Jacobian rows dimensionless
    orientation_weight: 0.3      # teleop: keep the hand position, let orientation slip first
    damping_min: 0.01            # always-on damping
    damping_max: 0.1             # added as sigma_min -> 0
    singular_value_threshold: 0.05
    max_step: 0.2                # rad per iteration
    joint_limit_margin: 0.03     # keep > servo joint_limit_margins
    min_singular_value: 0.005    # returned state never deeper into a singularity
    joint_clamping: true         # hold a saturated joint at its bound, re-solve the rest
    # 7-DOF arms only: nullspace bias toward a joint vector (default: range midpoints)
    posture_gain: 0.5
    posture_step: 0.005          # rad per solve
    posture_target: [-0.75, -1.22, -0.2, 2.5, 0.0, 0.0, 0.0]
    # position_priority (false): task-priority mode, unstable on sobit_home, leave off
```

Servo's own condition-number gate uses the raw Jacobian (metres vs radians)
and reads 5-10x worse on a 0.4 m arm than on a 1 m one, so pair the solver
with very high `*_singularity_threshold` values (1e17/1e18 on both robots);
the DLS damping already bounds the step. Validation on sobit_light in Gazebo
(paths crossing all three surfaces): KDL 250/900 gave 2-11 halts per path,
0.5-0.8 rad single-tick jumps and 9 cm median error on the radial push; DLS
with the gate off gave 0 halts, per-tick steps under the joint velocity limit
and sub-centimetre p95 error on the axis crossing and floor descent. On
sobit_home (13 probes incl. a six-step dual-arm fold at table height): 0 halts,
0 flips, 0 joint-bound ticks; a 15 cm / 30 deg lissajous went from 32 cm and
56 deg p95 error (KDL) to 15 cm and 15 deg; a 60 deg yaw sweep from a 0.9 rad
flip and 90 deg to 1.3 cm and 29 deg. Max reach is unchanged (the physical
limit), and a target the arm cannot reach with the requested orientation now
costs a few cm of position plus ~12 deg of tilt instead of a stall
(`ros2 run sobits_wbc tracking_test.py --robot <robot> --path <p>`; a 7-DOF arm needs
`--reference-frame` for the absolute paths). Near the wrist singularity the
hand yaw still lags by design — a 6-DOF arm has no way to yaw a horizontal
hand there without re-rolling the forearm.

##### Singularity halt recovery

`hard_stop_singularity_threshold` latches a servo e-stop
(`HALT_FOR_SINGULARITY`) and servo then ignores pose commands, so retargeting
alone cannot recover — without help the operator must release the grip and
re-latch. The bridge watches each servo's `~/status` and recovers automatically:

```yaml
servo_bridge:
  reset_on_halt: true           # run the recovery below on a latched halt
  reset_cooldown_s: 2.0         # min gap between attempts
  halt_debounce_s: 0.0          # ignore halts shorter than this (0.1 with DLS)
  joint_escape_time_s: 1.0      # escape trajectory duration; 0 disables
  joint_escape_lookback_s: 1.0  # escape to where the arm was this far back
  escape_step: 0.005            # Cartesian nudge per tick [m]; 0 disables
  escape_timeout_s: 2.0         # then give up and ask for a re-latch
```

Recovery pauses servo, drives the arm out **in jointspace** — no Jacobian is
involved, so the singularity cannot block it — then resumes servo once the
escape trajectory has had time to run. The escape target is the arm's joint
configuration `joint_escape_lookback_s` ago, not the newest one: the last
command before a halt sits right next to the singularity and would land back
in it. `escape_step` additionally walks the Cartesian command back toward the
last healthy EE pose, which only helps before the arm parks *on* the singular
pose. If a halt outlives `escape_timeout_s` the override is released and the
operator is told to re-latch, so a persistent halt cannot pin the arm forever.

##### Per-arm naming

Per-arm frames and topics are derived from the arm name using templates, so an
arm that follows the convention needs no per-arm config. `{arm}` expands to the
full name (`arm_right`) and `{side}` to the name without the `arm_` prefix
(`right`):

```yaml
servo_bridge:
  naming:
    reach_origin_frame:      "{arm}_shoulder_tilt_link"
    servo_node:              "servo_{arm}"
    enable_topic:            "{arm}/moveit_track_enabled"
    joint_traj_topic:        "{arm}_position_controller/joint_trajectory"
    status_topic:            "{servo_node}/status"
```

If your robot names its links differently, edit the templates — no rebuild is
needed. `status_topic` expands `{servo_node}` from the resolved node name, so
it follows a `servo_node` override. A single arm can still be handled by
setting the key directly under `servo_bridge.{arm_name}.*`, which wins over
the template.

The target and end-effector frames are **not** listed here: the device yaml owns
them and the servo launcher forwards them to the bridge, so they are defined
once. The C++ defaults still cover them when the bridge runs standalone.

The servo backend requires `moveit_servo` (declared in `package.xml` and installed by
`rosdep` via `install.sh`) and a running `move_group` under `/{robot_name}` — the launcher
fetches the robot model from it at startup.

#### Gripper controls (Quest, both backends)

| Input | Action |
|---|---|
| Grip button (`enable_axis`) | Hold to track the arm (`controller_cartesian`) |
| Pose button | Step the grip poses (a `controller_poses` cycle) |
| Trigger + stick left/right | Sweep between the grip poses (a `controller_poses` blend) |
| Trigger + stick up/down | Rotate the grip-type joint (a `controller_joints` entry) |

#### Tracked joint groups (Quest)

A `controller_tracking` group follows a TF frame: each
joint takes one component of that frame's movement since the latch. The group
name is free — `head`, `neck`, `torso` — and any number of groups may exist,
each with its own latch.

```yaml
controller_tracking:
  groups_name: [head, body]
  head:
    enable_axis: 2                  # hold to latch
    target_frame_name: "hmd_odom"   # frame whose motion is followed
    motion_scale: 1.0
    joints_name: [head_pan_joint, head_tilt_joint]
    head_pan_joint:  { type: rotation, axis: yaw,   sign:  1 }
    head_tilt_joint: { type: rotation, axis: pitch, sign: -1 }
  body:
    enable_axis: 2                  # same trigger as head; latches separately
    target_frame_name: "hmd_odom"
    motion_scale: 1.0
    pivot_offset: [-0.10, 0.0, -0.08] # HMD origin -> neck pivot, HMD axes (m)
    joints_name: [body_lift_joint]
    body_lift_joint: { type: prismatic, axis: z, sign: 1 }
```

| Key | Meaning |
|---|---|
| `type` | `rotation` (roll/pitch/yaw) or `prismatic` (x/y/z) |
| `axis` | which component of the frame delta drives the joint |
| `sign` | `-1` to invert; defaults to `1` |
| `pivot_offset` | group-level; translation is measured at this point of the frame, in `base_frame` axes. A nod about the neck then moves the headset but not the pivot, so it no longer drives prismatic joints. Default `[0, 0, 0]` = frame origin |

Rotation joints take the frame's rotation since the latch in the latched frame;
prismatic joints take the pivot point's translation in `base_frame`.
One group may mix rotation and prismatic joints. All of a group's joints are
published together on `robot_topic_name.joint_trajectory_topic.<group>`.

The latch is driven by the trigger state from `/joy`, not by the TF, so
releasing always stops tracking even while the Quest TF is stale. When the TF
recovers after a dropout the latch re-anchors on the current pose rather than
replaying the whole gap as one jump. An unknown `type`, an `axis` that does not
belong to its type, or a group left with no usable joints is reported at
startup and skipped.

#### Cartesian groups (Quest)

A `controller_cartesian` group drives an end effector from a controller's pose,
handed to the arm-tracking backend rather than published as joint positions.

```yaml
controller_cartesian:
  groups_name: [arm_right, arm_left]
  arm_right:
    enable_axis: 7                  # grip; hold to track
    controller_frame_name: "right_controller_odom"
    controller_echo_frame_name: "right_controller_link"
    end_effector_frame_name: "hand_right_end_effector_link"
    target_frame_name: "right_target_link"
    motion_scale: 2.0
    proximity_threshold: 0.0        # m; 0 = latch immediately
    proximity_angle_threshold: 0.0  # rad
```

The two blocks are independent: `controller_tracking` maps a frame's motion onto
named joints, while `controller_cartesian` gives an arm a pose to solve for. Both
arm-backend launchers read `controller_cartesian.groups_name` to pick the arms
they drive.

#### Cartesian groups (PS4 / keyboard + Servo)

With `use_moveit:=true use_servo:=true device:=ps4|ps5|keyboard` the node loads
`{device}_servo.yaml` over `{device}.yaml`. A group with `axes` and no
`controller_frame_name` drives the same target TF from the sticks: holding the
enable latches the target onto the end effector, and the sticks move it as a
velocity in `robot_topic_name.base_frame` (default `base_footprint`). `servo_target_bridge` then streams it to Servo as
a pose, exactly as with Quest. The rest of the layout stays available; joints and base wait while the enable is held.

```yaml
controller_cartesian:
  select_button: 9                # optional: next arm (enable released)
  groups_name: [arm_right, arm_left]
  arm_right:
    end_effector_frame_name: hand_right_end_effector_link
    target_frame_name: right_target_link
    enable_button: 6              # hold to move
    rotate_button: 7              # optional: hold as well to turn the hand instead
    axes: [1, 0, 4]               # base-frame x, y, z
    rotate_axes: [0, 1, 3]        # roll, pitch, yaw: stick left rolls left, up tips up, left turns left
    linear_speed: 0.06            # m/s at full deflection
    angular_speed: 0.25           # rad/s at full deflection
```

The target never leads the measured end effector by more than 5 cm / 0.3 rad,
so an arm stuck at a limit does not lunge when the enable is released.

<p align="right">(<a href="#readme-top">back to top</a>)</p>

---

### Porting to a New Robot

1. Create `config/{robot_name}/` with `common.yaml` (controller topics) and one
   `{device}.yaml` per input device you use.
2. For Quest arm teleop, add `arm_<side>` groups to `controller_cartesian` in `quest.yaml`
   (`target_frame_name:`, `end_effector_frame_name:`, gripper mapping) — this is
   the single source of arm identity for both backends.
3. Copy `arm_backend_plan.yaml` / `arm_backend_servo.yaml` from an existing
   robot and adjust the tuning (`max_reach` to your arm length; speed caps;
   thresholds).
4. Launch with `robot_name:={robot_name}` — nothing else changes.

Assumptions: arms driven by `joint_trajectory_controller` topic interfaces
(see `common.yaml`), a MoveIt config with one planning group per arm whose last
SRDF link is the end-effector, and `move_group` running under
`/{robot_name}`.

<p align="right">(<a href="#readme-top">back to top</a>)</p>

---

### Arm Scale Calibration (Meta Quest)

The `motion_scale` parameter in `quest.yaml` maps the human arm reach to the robot arm reach. It is named apart from `moveit_servo.scale`, which is servo's own EE velocity cap and unrelated. Run `arm_scale_calibrator` once per operator to compute the correct value automatically.

#### When to run

Run once per operator, or whenever the robot URDF arm reach changes. The result is pasted into `config/{robot_name}/quest.yaml` under `controller_cartesian.arm_right.motion_scale` and `controller_cartesian.arm_left.motion_scale`.

#### Configuration

`config/{robot_name}/arm_scale_calibrator.yaml`:

```yaml
robot_arm_reach_m: 1.2926      # full shoulder→EE chain length from URDF

right_frame:  "right_controller_odom"
left_frame:   "left_controller_odom"
parent_frame: "base_footprint"

grip_axis: 7                   # right grip axis index in Joy message
```

For a **single-arm robot**, set the unused frame to `""`:

```yaml
right_frame: "right_controller_odom"
left_frame:  ""   # disabled — only right arm measured
```

#### How to run

```sh
ros2 run sobits_teleop arm_scale_calibrator --ros-args \
  --params-file install/sobits_teleop/share/sobits_teleop/config/{robot_name}/arm_scale_calibrator.yaml \
  -p joy_topic:=/{robot_name}/joy
```

> [!Note]
> Replace `{robot_name}` with your robot's name (e.g. `sobit_home`).

#### Procedure

**Step 1 — Set start position**
1. Hold both controllers in a natural standing position.
2. Extend **both arms straight forward** toward the robot.
3. Press and release the **right grip button** to capture the start positions.

**Step 2 — Sweep to T-pose**
1. Slowly sweep both arms **out to your sides** (elbows straight) to a full T-pose.
2. Press and release the **right grip button** again when fully extended.

> [!Note]
> The sweep must take at least 2 seconds. If too fast, the calibrator will warn you and allow a retry.

#### Reading the result

```
=== RESULTS ===
  Human arm reach used   : 0.9150 m
  Robot arm reach        : 1.2926 m

  Recommended motion_scale = 1.2926 / 0.9150 = 1.4126

Update config/sobit_home/quest.yaml:
    motion_scale: 1.4126   # (both right and left)
```

Paste the value into `quest.yaml`:

```yaml
controller_cartesian:
  arm_right:
    motion_scale: 1.4126
  arm_left:
    motion_scale: 1.4126
```

<p align="right">(<a href="#readme-top">back to top</a>)</p>

---

### Simulation Mode

When running with a simulation (Gazebo, MuJoCo or Isaac Sim), pass `use_sim_time:=true` so all nodes use the simulation clock:

```sh
ros2 launch sobits_teleop sobits_teleop.launch.py \
  robot_name:=sobit_home \
  device:=keyboard \
  use_sim_time:=true
```

<p align="right">(<a href="#readme-top">back to top</a>)</p>


<!-- MILESTONE -->
## Milestone

- [ ] Add pseudo inverse kinematics
- [ ] Migrate parameter loading to `generate_parameter_library` (config typos become startup errors)
- [ ] Restore `check_collisions: true` once left-arm hardware is back (exclude pairs via ACM if needed)

See the [open issues][issues-url] for a full list of proposed features and known issues.

<p align="right">(<a href="#readme-top">back to top</a>)</p>

<!-- MARKDOWN LINKS & IMAGES -->
[contributors-shield]: https://img.shields.io/github/contributors/TeamSOBITS/sobits_teleop.svg?style=for-the-badge
[contributors-url]: https://github.com/TeamSOBITS/sobits_teleop/graphs/contributors
[forks-shield]: https://img.shields.io/github/forks/TeamSOBITS/sobits_teleop.svg?style=for-the-badge
[forks-url]: https://github.com/TeamSOBITS/sobits_teleop/network/members
[stars-shield]: https://img.shields.io/github/stars/TeamSOBITS/sobits_teleop.svg?style=for-the-badge
[stars-url]: https://github.com/TeamSOBITS/sobits_teleop/stargazers
[issues-shield]: https://img.shields.io/github/issues/TeamSOBITS/sobits_teleop.svg?style=for-the-badge
[issues-url]: https://github.com/TeamSOBITS/sobits_teleop/issues
[license-shield]: https://img.shields.io/github/license/TeamSOBITS/sobits_teleop.svg?style=for-the-badge
[license-url]: LICENSE
