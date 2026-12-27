# Revo3 Driver

[English](README.md) | [简体中文](README_CN.md)

## Overview

`revo3_driver` provides a ROS 2 `ros2_control` hardware interface for BrainCo Revo3 21-DoF dexterous hands.

Key features:

- Modbus (RS-485), CAN FD, and automatic transport discovery through SDK v2
- Layout-aware tactile frames, scalar touch state interfaces, and a touch summary broadcaster
- Optional ViTai acquisition and visualization, plus a left-hand tactile image publisher
- Serialized SDK I/O, startup health validation, and configurable runtime fault handling
- Single-hand and dual-hand launch files
- MIT command interfaces: `position`, `velocity`, `effort`, `kp`, `kd`
- State feedback: `position`, `velocity`, `current`, `motor_state`
- `mock_components/GenericSystem` simulation mode
- udev helper scripts for stable `/dev/revo3_hand_left` and `/dev/revo3_hand_right` aliases

## Build

`revo3_driver` uses BC Revo3 SDK `v2.3.7`, which is downloaded by `scripts/download_sdk.sh` and verified against pinned SHA-256 checksums (binaries are no longer tracked in Git). The required version is pinned in `scripts/sdk-version.txt` and checked against `vendor/VERSION` during configuration. ViTai Python SDK and model downloads are separate optional steps; see `scripts/download_vitai_sdk.sh`, `config/vitai_sensor.yaml`, and [ViTai documentation](VITAI_VIEWER_CN.md).

```bash
cd <workspace>/src/brainco_revo3_ros2/revo3_driver
bash scripts/download_sdk.sh

cd <workspace>
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --packages-up-to revo3_driver --symlink-install
source install/setup.bash
```

## Launch

Simulation:

```bash
ros2 launch revo3_driver revo3_system.launch.py hand_side:=right if_sim:=true
```

Right hand hardware:

```bash
ros2 launch revo3_driver revo3_system.launch.py hand_side:=right
```

Left hand hardware:

```bash
ros2 launch revo3_driver revo3_system.launch.py hand_side:=left
```

Dual hand:

```bash
ros2 launch revo3_driver dual_revo3_system.launch.py
```

### ViTai acquisition

Single-hand hardware launch defaults to `launch_vision_node:=true`. Acquisition
starts only when the hardware reports an active hand with vision-touch capability.
Simulation does not start the ViTai node. To run a single hand without it:

```bash
ros2 launch revo3_driver revo3_system.launch.py hand_side:=right launch_vision_node:=false
```

Dual-hand hardware launch starts one shared ViTai node and disables the copies
in the single-hand child launches. The dual-hand entry point currently has no
`launch_vision_node` argument to disable that shared node.

Before acquisition, install the optional Python SDK with
`scripts/download_vitai_sdk.sh`, configure the actual sensor serial numbers and
model paths in `config/vitai_sensor.yaml`, and rebuild. To display an existing
stream in a separate terminal:

```bash
ros2 launch revo3_driver vitai_viewer.launch.py hand_side:=right
```

See [the ViTai guide](VITAI_VIEWER_CN.md) for model setup and viewer details.

## Transport and Serial Setup

The bundled `config/protocol_left.yaml` and `config/protocol_right.yaml` default to
`protocol: modbus` and `auto_detect: false`. Configure the serial aliases below,
set `port` to the actual device path, or explicitly enable discovery. Set
`auto_detect: true` and `auto_detect_quick: false` to scan all ports. Protocol
selection (`auto | modbus | canfd`) and port discovery are separate settings.
Both files currently use `mpr_joint_sign: 1` and `max_command_velocity_rpm: 1000.0`.

```bash
cd <workspace>/src/brainco_revo3_ros2/revo3_driver/setup
bash bootstrap_revo3.sh
bash check_revo3_setup.sh
```

Default Modbus slave IDs:

- Left hand: `126`
- Right hand: `127`

Default configured port aliases:

- Left hand: `/dev/revo3_hand_left`
- Right hand: `/dev/revo3_hand_right`

## Controllers

Launch activates:

- `revo3_joint_state`
- `joint_forward_mit_controller`

It also loads these controllers inactive:

- `joint_forward_pos_controller`
- `joint_traj_pos_controller`

Switch from MIT control to trajectory control:

```bash
ros2 control switch_controllers \
  --controller-manager /revo3_right/controller_manager \
  --deactivate joint_forward_mit_controller \
  --activate joint_traj_pos_controller
```

If `allow_partial_joints_goal` is enabled in `config/revo3_controllers.yaml`, a partial goal can be sent like this:

```bash
ros2 action send_goal \
  /revo3_right/joint_traj_pos_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "
trajectory:
  joint_names:
    - right_index_MCP_joint
    - right_index_PIP_joint
    - right_index_DIP_joint
  points:
    - positions: [0.6, 0.6, 0.4]
      time_from_start: {sec: 2, nanosec: 0}
"
```

The default configuration requires full joint goals for `joint_traj_pos_controller`. Keep `allow_partial_joints_goal: false` for stricter application-level checks, or enable it before sending partial joint goals.

## State Topics

With the default namespace:

```bash
ros2 topic echo /revo3_right/revo3_joint_state/joint_states
ros2 topic echo /revo3_right/revo3_joint_state/dynamic_joint_states
```

`dynamic_joint_states` includes `current` and `motor_state`. Touch output is configured with `touch_mode: disable | summary | raw | both` in `config/protocol_left.yaml` or `config/protocol_right.yaml`. The default protocol configurations use raw touch frames with `touch_required: false`.
Set `hardware.touch_regions` to `all` (default) or a comma-separated selection of `fingertip`, `finger_pad`, and `palm`. The SDK reads only selected module IDs. Decode partial frames by module ID. Motor and touch snapshots have independent target rates on one driver-owned I/O thread. The supplied left-hand configuration requests fingertips at 60 Hz and the right-hand configuration requests all modules at 20 Hz. Set `touch_publish_rate_hz` to control touch acquisition. When both are due, motor I/O runs first. A synchronous call can delay the next task. Enable `log_io_stats` to check SDK rates and maximum motor feedback gaps.

The `revo3_touch_summary` broadcaster starts only in hardware mode with
`touch_mode: summary` or `both`. The frame includes its layout metadata. See [the interface reference](README_INTERFACES_CN.md) for message definitions, touch services, fault handling, and controller interfaces.

To publish the left-hand tactile image from `/revo3_left/touch/frame`:

```bash
ros2 run revo3_driver left_touch_image_node
```

Start this node separately; the system launch files do not start it. It requires
left-hand raw touch frames (`touch_mode: raw` or `both`).

The node uses the packaged background and pixel map in `config/tactile_image` and publishes `/revo3_left/touch/image/compressed`.

The single-hand launch also accepts `initial_positions_file` (empty selects the
per-hand default) and `update_rate` (default `200` Hz for controller_manager).
The SDK worker rate is configured separately as `motor_io_rate_hz` in the protocol
YAML. See the [Chinese launch reference](README_CN.md#单手-launch-参数参考) for all arguments.

Migration details are recorded in [CHANGELOG.rst](CHANGELOG.rst).

## License

Apache License 2.0. See [LICENSE](LICENSE).
