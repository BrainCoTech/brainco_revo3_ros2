# revo3_driver

[English](README.md) | [简体中文](README_CN.md)

## 概述

`revo3_driver` 是面向 BrainCo Revo3 21-DoF 灵巧手的 ROS 2 `ros2_control` 硬件接口包。

- 通过新版 SDK 统一支持 Modbus（RS-485）与 CAN FD，并可按 `protocol: auto` 自动匹配协议
- 支持 position、trajectory 与 MIT controller 通过终端命令切换；硬件层分别调用 SDK `send_position()` 或 `send_mit()`
- 关节状态反馈：`position / velocity / current / motor_state`
- 支持单手与双手启动
- 支持 `mock_components/GenericSystem` 仿真模式
- 触觉采用混合接口：控制所需的低维力/力矩/状态走 ros2_control state interface，完整点阵及布局元数据通过 `TouchFrame` 话题发布

### 21 个受控关节（以右手为例，左手替换前缀 `right` → `left`）

| SDK 索引 | 关节名 | 说明 |
|--------|--------|------|
| 0 | `right_little_MPR_joint` | 小指外展（abduction） |
| 1 | `right_little_MCP_joint` | 小指掌指关节 |
| 2 | `right_little_PIP_joint` | 小指近端指间关节 |
| 3 | `right_little_DIP_joint` | 小指远端指间关节 |
| 4 | `right_ring_MPR_joint` | 无名指外展 |
| 5 | `right_ring_MCP_joint` | 无名指掌指关节 |
| 6 | `right_ring_PIP_joint` | 无名指近端指间关节 |
| 7 | `right_ring_DIP_joint` | 无名指远端指间关节 |
| 8 | `right_middle_MPR_joint` | 中指外展 |
| 9 | `right_middle_MCP_joint` | 中指掌指关节 |
| 10 | `right_middle_PIP_joint` | 中指近端指间关节 |
| 11 | `right_middle_DIP_joint` | 中指远端指间关节 |
| 12 | `right_index_MPR_joint` | 食指外展 |
| 13 | `right_index_MCP_joint` | 食指掌指关节 |
| 14 | `right_index_PIP_joint` | 食指近端指间关节 |
| 15 | `right_index_DIP_joint` | 食指远端指间关节 |
| 16 | `right_thumb_MCP_joint` | 拇指掌指关节 |
| 17 | `right_thumb_PIP_joint` | 拇指近端指间关节 |
| 18 | `right_thumb_DIP_joint` | 拇指远端指间关节 |
| 19 | `right_thumb_CMP_joint` | 拇指 CMC 外展 |
| 20 | `right_thumb_CMR_joint` | 拇指腕掌旋转 |

---

## 环境依赖

- Ubuntu 22.04 + ROS 2 Humble
- `ros2_control`, `controller_manager`
- `joint_state_broadcaster`, `forward_command_controller`
- `robot_state_publisher`, `xacro`
- `revo3_description`（URDF / mesh 资源包）

---

## 构建

在 ROS 2 工作空间根目录构建和 source，不要在 `src` 下生成第二套 build/install/log。

```bash
cd <workspace>
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --packages-up-to revo3_driver --symlink-install
source install/setup.bash
```

### BC Revo3 SDK

仓库不再直接提交 C++ SDK 的 `.so` 等二进制文件。首次构建或切换版本前，在工作空间根目录运行脚本下载并校验固定 SHA-256 的 SDK `v2.3.7` 包：

```bash
bash src/brainco_revo3_ros2/revo3_driver/scripts/download_sdk.sh
```

脚本默认按 `scripts/sdk-version.txt` 下载 `v2.3.7` 的 SDK 二进制包，校验 SHA-256 后解压到
`src/brainco_revo3_ros2/revo3_driver/vendor/dist`。构建时 driver 直接链接该目录下的
`libbc_revo3_sdk.so`，并检查 `vendor/VERSION` 与要求的版本一致；CMake 不会自动下载。

默认版本无需设置环境变量。若临时测试其他已发布版本，可同时设置
`BRAINCO_REVO3_SDK_VERSION` 和 `BRAINCO_REVO3_SDK_SHA256`；下载和构建时使用同一个版本号。

ViTai Python SDK 和各传感器模型需另行准备，不包含在上述 C++ SDK 中。
需要视触觉采集时，在构建前运行
`bash src/brainco_revo3_ros2/revo3_driver/scripts/download_vitai_sdk.sh`，
并按实际传感器 SN 配置 `config/vitai_sensor.yaml` 的模型路径；新增 SDK 或模型后重新构建。

---

## 配置文件

| 文件 | 说明 |
|------|------|
| `config/protocol_right.yaml` | 右手协议与传输参数（Modbus / CAN FD / Auto） |
| `config/protocol_left.yaml` | 左手协议与传输参数（Modbus / CAN FD / Auto） |
| `config/revo3_controllers.yaml` | 控制器模板（含 `HAND_PREFIX` / `UPDATE_RATE` 占位符） |
| `config/revo3.ros2_control.xacro` | ros2_control 系统 xacro（由 `revo3_description` 调用） |

### 通信协议关键参数

默认使用 Modbus，`auto_detect: false` 将连接约束到配置的端口。
请配置 `/dev/revo3_hand_left/right` 别名、修改 `port` 为实际设备路径，
或按需显式启用自动发现。以下以右手配置为例：

```yaml
hardware:
  protocol: modbus        # 默认 modbus；可选 auto | modbus | canfd
  slave_id: 127           # 设备地址；0 表示接受发现到的第一个匹配设备
  port: /dev/revo3_hand_right
  # CAN FD nominal/arbitration bitrate；当前 SDK discover 尚无对应独立入参
  baudrate: 5000000
  # RS-485 Modbus RTU 波特率，或 CAN FD data-phase bitrate；0 表示由 SDK 探测默认值
  data_baudrate: 5000000
  auto_detect: false      # false：约束到 port；true：按下一项选择发现范围
  auto_detect_quick: true # true：按端口提示快速发现；false：扫描全部端口
  auto_detect_port: ""    # 自动发现端口提示；留空回退到 port
  log_level: info         # error | warn | info | debug | trace
  mpr_joint_sign: 1      # 本手四个非拇指 MPR 的 ROS/SDK 方向，取 +1 或 -1
  require_command_limits: true
  max_command_velocity_rpm: 1000.0 # 当前配置值；MIT 命令唯一的驱动速度上限，单位 rpm
  clamp_velocity_commands: true  # 超限时钳制并告警；false 时拒绝命令并进入硬件错误状态
  fail_on_runtime_health_fault: false # 运行中健康状态异常只记录告警，不因此进入 on_error
  motor_io_rate_hz: 200.0
```

`expected_hand_side` 不在 YAML 中重复配置；xacro 会把启动参数 `hand_side`
同时作为 ROS 关节前缀和实体左右手期望值传给硬件插件。实体启动时，驱动会
动态识别设备型号，并核对左右手、编译时支持的 `Revo3Ultra21` layout ID 和
21 关节数。型号白名单和布局 ID 不再作为用户参数配置。

左右手分别在 `protocol_left.yaml` 和 `protocol_right.yaml` 中配置
`mpr_joint_sign`。当前两侧均为 `1`，作用于小指、无名指、中指、食指的
MPR（SDK 索引 0、4、8、12），不作用于拇指或其他关节。状态位置和速度
由 SDK 方向乘以该符号转换到 ROS；ROS 位置、速度和 MIT 前馈电流命令
乘以同一符号后送往 SDK。设备位置限位在 SDK 坐标系下检查。改变符号后需
重新启动硬件，并核对单关节小幅运动方向。该参数与 retarget 的逐关节
scale/offset 分属不同层级。

每次硬件激活和创建 `ServoSession` 之前强制读取 `HealthSnapshot`，最多尝试
三次，失败尝试间隔 50 ms；任一次正常即通过，三次均未通过则拒绝激活。
该检查不再提供关闭开关。这只是普通
通信链路上的软件诊断门禁，不等同于急停或 STO。`require_command_limits=true`
要求成功读取设备 `DeviceConfig`，并在 position/MIT 命令下发前校验有限值、
设备位置和电流范围。MIT 速度只按 YAML 中的值检查。

`require_command_limits=false` 仅允许限制读取失败时继续配置；成功读取的限制
仍然生效。没有限制缓存时，不做基于设备的位置限幅和电流范围校验；
YAML 中的 `max_command_velocity_rpm` 仍然生效。驱动始终拒绝
NaN/Inf 和负 kp/kd。建议保持 true。
`max_command_velocity_rpm` 是必填的所有关节共用的驱动 MIT 速度上限（正数，
单位 rpm）；驱动不会再用 `DeviceConfig` 的速度值与其取最小值。
SDK 和固件可能独立限制速度，调高 YAML 值无法修改这些限制。
`clamp_velocity_commands=true` 时，超限速度钳制到 YAML 上限并
逐关节告警；设为 `false` 则维持超限立即拒绝并触发硬件生命周期错误的行为。
这只限制 MIT 速度前馈字段，不会改变位置目标的变化速度；遥操作插值仍应
单独按设备速度上限规划。
`fail_on_runtime_health_fault=false` 仅关闭运行期间 HealthSnapshot 异常触发的
生命周期错误；驱动仍每秒读取健康状态，并在首次及之后每 10 次连续异常时
记录告警和真正的电机故障位。电机状态的 bit 11（`0x0800`）只表示运行中，
不会单独触发故障。当前使用 SDK 2.3.7；bit 8（`0x0100`）堵转位只作为状态记录，
`0x0900`（运行中且堵转）不再被驱动额外计入阻断故障；bit 0～5 及 SDK 上报的
系统错误、故障数量和故障安全状态仍参与保护判定。`SafetyState::Unknown`
单独出现时只告警，不能据此判定故障；配置/激活预检仍要求 `Operational`。
设为 `true` 时，运行中确认设备故障会立即进入 `on_error`。
该开关不影响配置/激活时的健康预检、SDK 报错、命令校验或设备固件保护。
驱动 I/O worker 按当前控制模式持续发送最新缓存命令，不按命令年龄执行 100 ms 过期判断。
SDK 会话状态和固件保护属于独立机制，不能据此推断上游停止发布后会自动停机。
硬件配置阶段会清除电机故障；若固件的自动清故障未启用，驱动会将其启用并确认。


## 启动方式

### 单手

```bash
# 右手（实体）
ros2 launch revo3_driver revo3_system.launch.py hand_side:=right

# 左手（实体）
ros2 launch revo3_driver revo3_system.launch.py hand_side:=left

# 仿真模式（不连接硬件）
ros2 launch revo3_driver revo3_system.launch.py hand_side:=right if_sim:=true

# 开启 RViz 可视化
ros2 launch revo3_driver revo3_system.launch.py hand_side:=right if_sim:=true launch_rviz:=true

# 指定自定义协议配置（绝对路径或相对于 revo3_driver/config 的文件名）
ros2 launch revo3_driver revo3_system.launch.py \
  hand_side:=right \
  protocol_config_file:=/path/to/my_protocol.yaml
```

### 双手

```bash
# 默认配置同时启动左右手
ros2 launch revo3_driver dual_revo3_system.launch.py

# 仿真模式 + RViz
ros2 launch revo3_driver dual_revo3_system.launch.py if_sim:=true launch_rviz:=true

# 指定左右手各自的协议配置
ros2 launch revo3_driver dual_revo3_system.launch.py \
  left_protocol_config_file:=protocol_left.yaml \
  right_protocol_config_file:=protocol_right.yaml
```

### 视触觉（ViTai）启动与关闭

单手实体启动默认 `launch_vision_node:=true`，会同时启动独立的
`vitai_sensor_node`。节点启动后，根据硬件发布的激活状态和视触觉能力决定是否采集；
节点启动或打印采集频率配置，不代表已发现视触觉传感器。`if_sim:=true` 时不启动该节点。

```bash
# 带视触觉的左手：显式开启 ViTai（右手改为 hand_side:=right）
ros2 launch revo3_driver revo3_system.launch.py \
  hand_side:=left \
  launch_vision_node:=true

# 基础无触觉款或仅带普通触觉的左手：关闭独立 ViTai 节点
ros2 launch revo3_driver revo3_system.launch.py \
  hand_side:=left \
  launch_vision_node:=false

# 在另一终端启动左手视触觉查看器（仅订阅显示，不负责采集）
ros2 launch revo3_driver vitai_viewer.launch.py hand_side:=left
```

使用前按实际传感器 SN 和模型路径检查 [config/vitai_sensor.yaml](config/vitai_sensor.yaml)。
查看器详细用法见 [VITAI_VIEWER_CN.md](VITAI_VIEWER_CN.md)。

`launch_vision_node` 与 `protocol_*.yaml` 中的 `touch_mode` 是两个独立开关：

- `launch_vision_node` 控制独立 ViTai 视触觉节点是否启动。
- `touch_mode` 控制手驱动内部的触觉配置、采集和发布；`disable` 不会关闭 ViTai 节点。
  基础无触觉款可设置 `disable`；普通触觉款按需设置 `summary`、`raw` 或 `both`。
  驱动还会根据实机型号跳过不支持的触觉采集。

双手实体入口 `dual_revo3_system.launch.py` 默认统一启动一个共享 ViTai 节点，
左右子 launch 中的 `launch_vision_node` 均设为 `false`，用于避免重复启动。
该双手入口目前没有提供统一关闭 ViTai 的 launch 参数；不要把单手入口的
`launch_vision_node:=false` 当作双手入口的全局开关。系统启动已包含 ViTai 时，
无需再单独启动 `vitai_sensor.launch.py`。

### 压阻触觉分区采集

在对应的 `config/protocol_left.yaml` 或 `config/protocol_right.yaml` 的现有 `hardware` 下设置，例如只读指尖并测量通信频率。

```yaml
  touch_mode: raw
  touch_regions: "fingertip"
  touch_publish_rate_hz: 60.0
  log_io_stats: true
```

未指定 `touch_regions` 时按 `all` 读取完整布局。当前左手 YAML 配置为指尖 60 Hz，右手为全手 20 Hz，均默认关闭统计。可用英文逗号组合 `fingertip,finger_pad,palm`。驱动在配置时根据布局解析模块 ID，随后调用 SDK 的分模块快照。显式指定的区域缺失时，按 `touch_required` 决定配置失败或关闭触觉。原始帧只含所选模块，请按 `module_id` 解码。摘要中布局内未选模块标记为 `NotSampled`。

### 电机与触觉调度及频率统计

驱动在激活时创建 [I/O 线程](src/revo3_hand_hardware.cpp)。线程在 `IoRuntime::run()` 中用 [IoSchedule](src/io_schedule.hpp) 分别管理电机、健康检查和触觉的执行时间，串行调用 SDK。线程在最早的任务到期时唤醒，同时到期时先处理电机。触觉配置为 30 Hz 时，驱动目标为每秒调用 30 次触觉快照，触觉单独到期不会触发电机读写。触觉读取超时后可在下轮继续读取。电机允许最多一个周期的调度滞后用于恢复节拍，每次取最新指令。失败后该任务等待一个周期再试。

SDK 同步读取一旦开始就不能被其他任务打断。两项频率均为目标值，受总线负载和调用耗时限制。用 `log_io_stats: true` 查看每约 5 秒的统计。`motor`、`write`、`touch` 分别统计电机反馈、指令和触觉快照的成功调用频率。没有控制指令时 `write` 可为零。结合 `max_feedback_gap` 检查反馈间隔，ros2_control 的 `read()` 会复用最新反馈，因此 `joint_states` 的发布频率可能高于电机反馈频率。

### 左手触觉图片

实体左手以 `touch_mode: raw`（默认）或 `both` 发布 `/revo3_left/touch/frame` 后，
在另一个已 source 工作空间的终端运行：

```bash
ros2 run revo3_driver left_touch_image_node
```

节点使用 `config/tactile_image` 中的底图和像素映射，将压力叠加后发布到
`/revo3_left/touch/image/compressed`。该节点需要单独启动，当前只提供左手资源。

### 单手 Launch 参数参考

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `hand_side` | `right` | 手型：`left` \| `right` |
| `if_sim` | `false` | 使用 mock 硬件 |
| `use_namespace` | `true` | 节点命名空间（`revo3_left` / `revo3_right`） |
| `launch_rsp` | `true` | 启动 robot_state_publisher |
| `launch_rviz` | `false` | 启动 RViz2 可视化 |
| `launch_vision_node` | `true` | 单手实体入口是否启动独立 ViTai 视触觉节点；仿真时不启动 |
| `vitai_config_file` | `""` | 单手入口的 ViTai 配置覆盖；留空使用安装包内 `config/vitai_sensor.yaml` |
| `rviz_config_file` | `""` | RViz 配置文件，留空使用默认 `revo3_hand.rviz` |
| `protocol_config_file` | `""` | 协议配置覆盖，留空自动按 `hand_side` 选择 |
| `controllers_file` | `""` | 控制器模板覆盖，留空使用 `revo3_controllers.yaml` |
| `initial_positions_file` | `""` | 初始位置配置路径或包内配置文件名；留空按 `hand_side` 选择 `initial_positions_<side>.yaml` |
| `update_rate` | `200` | controller_manager 更新频率（Hz）；SDK I/O 频率另由 `motor_io_rate_hz` 配置 |
| `description_package` | `revo3_description` | 提供 `revo3.single.system.xacro` 的包 |

---

## 控制器切换

启动后默认激活 `joint_forward_mit_controller`，`joint_forward_pos_controller` 和 `joint_traj_pos_controller` 已加载但未激活。
MIT 与位置控制器共享 position command interface，**不能同时激活**。

### 切换到 JointTrajectoryController

```bash
ros2 control switch_controllers \
  --controller-manager /revo3_right/controller_manager \
  --deactivate joint_forward_mit_controller \
  --activate joint_traj_pos_controller
```

### 从 MIT 切换到 ForwardCommandController

```bash
ros2 control switch_controllers \
  --controller-manager /revo3_right/controller_manager \
  --deactivate joint_forward_mit_controller \
  --activate joint_forward_pos_controller
```

position/trajectory 控制器只占用 position 接口，硬件层会调用 SDK `send_position()`；MIT 控制器占用五类命令接口，硬件层会调用 `send_mit()`。

### 切换回 MIT Controller

```bash
ros2 control switch_controllers \
  --controller-manager /revo3_right/controller_manager \
  --deactivate joint_forward_pos_controller \
  --activate joint_forward_mit_controller
```

---

## 测试

### 前置步骤

启动后先确认控制器已就绪：

```bash
# 默认应看到 revo3_joint_state 和 joint_forward_mit_controller 为 active。
# 实体模式仅在 touch_mode 为 summary/both 时启动 revo3_touch_summary；
# 默认 raw 模式和仿真模式均不启动触觉摘要 broadcaster。
ros2 control list_controllers --controller-manager /revo3_right/controller_manager

# 查看硬件接口（以右手命名空间为例）
ros2 control list_hardware_interfaces --controller-manager /revo3_right/controller_manager
```

### ViTai 可视化

硬件采集运行后，ViTai 可视化需要单独启动。具体启动方式、依赖安装、参数、
数据语义和窗口操作说明统一见 [VITAI_VIEWER_CN.md](VITAI_VIEWER_CN.md)。

### 查看关节状态

```bash
# 实时打印关节位置/速度
# 注意：当前不提供状态 effort；若 echo 中 effort 为 NaN，表示不可用。
ros2 topic echo /revo3_right/revo3_joint_state/joint_states

# 查看 current(A)/motor_state 关节诊断接口
ros2 topic echo /revo3_right/revo3_joint_state/dynamic_joint_states

# 实体模式且 touch_mode 为 summary/both：查看低维触觉摘要（仅发布 dynamic_joint_states）
ros2 topic echo /revo3_right/revo3_touch_summary/dynamic_joint_states
```

### 测试 forward_command_controller（位置控制）

默认启动后先从 MIT 切换到位置控制器，再执行下面的位置命令：

```bash
ros2 control switch_controllers \
  --controller-manager /revo3_right/controller_manager \
  --deactivate joint_forward_mit_controller \
  --activate joint_forward_pos_controller
```

左手测试将命名空间改为 `/revo3_left`。

`joint_forward_pos_controller` 订阅 `Float64MultiArray`，顺序严格对应 21 个关节（SDK 索引 0→20）。

**发布话题**（以右手命名空间为例）：

```
/revo3_right/joint_forward_pos_controller/commands
```

**全手展开（所有关节归零）：**

```bash
ros2 topic pub --once \
  /revo3_right/joint_forward_pos_controller/commands \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 0.0, 0.0, 0.0,
           0.0, 0.0, 0.0, 0.0,
           0.0, 0.0, 0.0, 0.0,
           0.0, 0.0, 0.0, 0.0,
           0.0, 0.0, 0.0, 0.0,
           0.0]}"
```

**全手握拳（MCP/PIP/DIP 约 1.2 rad，外展归零）：**

```bash
ros2 topic pub --once \
  /revo3_right/joint_forward_pos_controller/commands \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 1.2, 1.2, 1.2,
           0.0, 1.2, 1.2, 1.2,
           0.0, 1.2, 1.2, 1.2,
           0.0, 1.2, 1.2, 1.2,
           0.8, 0.8, 0.5, 0.3,
           0.0]}"
```

> 关节顺序：`little_MPR, little_MCP, little_PIP, little_DIP,`
> `ring_MPR, ring_MCP, ring_PIP, ring_DIP,`
> `middle_MPR, middle_MCP, middle_PIP, middle_DIP,`
> `index_MPR, index_MCP, index_PIP, index_DIP,`
> `thumb_MCP, thumb_PIP, thumb_DIP, thumb_CMP, thumb_CMR`

**只弯曲食指（其余归零）：**

```bash
ros2 topic pub --once \
  /revo3_right/joint_forward_pos_controller/commands \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 0.0, 0.0, 0.0,
           0.0, 0.0, 0.0, 0.0,
           0.0, 0.0, 0.0, 0.0,
           0.0, 1.2, 1.2, 1.2,
           0.0, 0.0, 0.0, 0.0,
           0.0]}"
```

**只弯曲拇指：**

```bash
ros2 topic pub --once \
  /revo3_right/joint_forward_pos_controller/commands \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 0.0, 0.0, 0.0,
           0.0, 0.0, 0.0, 0.0,
           0.0, 0.0, 0.0, 0.0,
           0.0, 0.0, 0.0, 0.0,
           0.8, 0.8, 0.5, 0.3,
           0.0]}"
```

**持续周期性发布（验证实时响应，10 Hz）：**

```bash
ros2 topic pub --rate 10 \
  /revo3_right/joint_forward_pos_controller/commands \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 0.5, 0.5, 0.5,
           0.0, 0.5, 0.5, 0.5,
           0.0, 0.5, 0.5, 0.5,
           0.0, 0.5, 0.5, 0.5,
           0.3, 0.3, 0.2, 0.1,
           0.0]}"
```

**左手测试**（命名空间 `/revo3_left`）：

```bash
ros2 topic pub --once \
  /revo3_left/joint_forward_pos_controller/commands \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 1.2, 1.2, 1.2,
           0.0, 1.2, 1.2, 1.2,
           0.0, 1.2, 1.2, 1.2,
           0.0, 1.2, 1.2, 1.2,
           0.8, 0.8, 0.5, 0.3,
           0.0]}"
```

### 运行仿真模式完整测试

```bash
# 1. 启动（仿真 + RViz）
ros2 launch revo3_driver revo3_system.launch.py hand_side:=right if_sim:=true launch_rviz:=true

# 2. 确认控制器就绪
ros2 control list_controllers --controller-manager /revo3_right/controller_manager

# 3. 从默认 MIT 控制切换到位置控制
ros2 control switch_controllers \
  --controller-manager /revo3_right/controller_manager \
  --deactivate joint_forward_mit_controller \
  --activate joint_forward_pos_controller

# 4. 发指令
ros2 topic pub --once \
  /revo3_right/joint_forward_pos_controller/commands \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 1.2, 1.2, 1.2,
           0.0, 1.2, 1.2, 1.2,
           0.0, 1.2, 1.2, 1.2,
           0.0, 1.2, 1.2, 1.2,
           0.8, 0.8, 0.5, 0.3, 0.0]}"

# 5. 验证状态反馈
ros2 topic echo /revo3_right/revo3_joint_state/joint_states --once
ros2 topic echo /revo3_right/revo3_joint_state/dynamic_joint_states --once
```

---

### 测试 JointTrajectoryController（实例名：joint_traj_pos_controller）

`joint_traj_pos_controller` 暴露一个 Action Server：

```
/revo3_right/joint_traj_pos_controller/follow_joint_trajectory
```

Action 类型：`control_msgs/action/FollowJointTrajectory`

#### 前置：切换控制器

以下假设上一节的位置控制器仍处于 active；若刚启动系统，
将 `--deactivate` 的值改为 `joint_forward_mit_controller`。

```bash
ros2 control switch_controllers \
  --controller-manager /revo3_right/controller_manager \
  --deactivate joint_forward_pos_controller \
  --activate joint_traj_pos_controller
```

#### 发送全关节目标（右手与左手示例）

```bash
ros2 action send_goal \
  /revo3_right/joint_traj_pos_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "
trajectory:
  joint_names:
    - right_little_MPR_joint
    - right_little_MCP_joint
    - right_little_PIP_joint
    - right_little_DIP_joint
    - right_ring_MPR_joint
    - right_ring_MCP_joint
    - right_ring_PIP_joint
    - right_ring_DIP_joint
    - right_middle_MPR_joint
    - right_middle_MCP_joint
    - right_middle_PIP_joint
    - right_middle_DIP_joint
    - right_index_MPR_joint
    - right_index_MCP_joint
    - right_index_PIP_joint
    - right_index_DIP_joint
    - right_thumb_MCP_joint
    - right_thumb_PIP_joint
    - right_thumb_DIP_joint
    - right_thumb_CMP_joint
    - right_thumb_CMR_joint
  points:
    - positions: [0.31 , 1.0  , 0.60 , 0.10 ,
     0.20 , 0.95 , 0.30 , 0.25 , 0.12 ,
     0.90 , 0.30 , 0.25 , -0.05, 1.20 ,
    0.25 , -0.00, 0.00 , 0.00 , 1.78 ,
    0.15, 0.30]
      time_from_start: {sec: 1, nanosec: 0}
"

ros2 action send_goal \
  /revo3_right/joint_traj_pos_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "
trajectory:
  joint_names:
    - right_little_MPR_joint
    - right_little_MCP_joint
    - right_little_PIP_joint
    - right_little_DIP_joint
    - right_ring_MPR_joint
    - right_ring_MCP_joint
    - right_ring_PIP_joint
    - right_ring_DIP_joint
    - right_middle_MPR_joint
    - right_middle_MCP_joint
    - right_middle_PIP_joint
    - right_middle_DIP_joint
    - right_index_MPR_joint
    - right_index_MCP_joint
    - right_index_PIP_joint
    - right_index_DIP_joint
    - right_thumb_MCP_joint
    - right_thumb_PIP_joint
    - right_thumb_DIP_joint
    - right_thumb_CMP_joint
    - right_thumb_CMR_joint
  points:
    - positions: [0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0]
      time_from_start: {sec: 3, nanosec: 0}
"

ros2 action send_goal \
  /revo3_left/joint_traj_pos_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "
trajectory:
  joint_names:
    - left_little_MPR_joint
    - left_little_MCP_joint
    - left_little_PIP_joint
    - left_little_DIP_joint
    - left_ring_MPR_joint
    - left_ring_MCP_joint
    - left_ring_PIP_joint
    - left_ring_DIP_joint
    - left_middle_MPR_joint
    - left_middle_MCP_joint
    - left_middle_PIP_joint
    - left_middle_DIP_joint
    - left_index_MPR_joint
    - left_index_MCP_joint
    - left_index_PIP_joint
    - left_index_DIP_joint
    - left_thumb_MCP_joint
    - left_thumb_PIP_joint
    - left_thumb_DIP_joint
    - left_thumb_CMP_joint
    - left_thumb_CMR_joint
  points:
    - positions: [0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0]
      time_from_start: {sec: 3, nanosec: 0}
"

ros2 action send_goal \
  /revo3_left/joint_traj_pos_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "
trajectory:
  joint_names:
    - left_little_MPR_joint
    - left_little_MCP_joint
    - left_little_PIP_joint
    - left_little_DIP_joint
    - left_ring_MPR_joint
    - left_ring_MCP_joint
    - left_ring_PIP_joint
    - left_ring_DIP_joint
    - left_middle_MPR_joint
    - left_middle_MCP_joint
    - left_middle_PIP_joint
    - left_middle_DIP_joint
    - left_index_MPR_joint
    - left_index_MCP_joint
    - left_index_PIP_joint
    - left_index_DIP_joint
    - left_thumb_MCP_joint
    - left_thumb_PIP_joint
    - left_thumb_DIP_joint
    - left_thumb_CMP_joint
    - left_thumb_CMR_joint
  points:
    - positions: [0.0, 1.4, 1.4, 1.4,
                  0.0, 1.4, 1.4, 1.4,
                  0.0, 1.4, 1.4, 1.4,
                  0.0, 1.4, 1.4, 1.4,
                  0.0, 0.0, 0.0, 0.0,
                  0.0]
      time_from_start: {sec: 3, nanosec: 0}
"
```

#### 发送目标：右手姿态（1 秒内到达）

```bash
ros2 action send_goal \
  /revo3_right/joint_traj_pos_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "
trajectory:
  joint_names:
    - right_little_MPR_joint
    - right_little_MCP_joint
    - right_little_PIP_joint
    - right_little_DIP_joint
    - right_ring_MPR_joint
    - right_ring_MCP_joint
    - right_ring_PIP_joint
    - right_ring_DIP_joint
    - right_middle_MPR_joint
    - right_middle_MCP_joint
    - right_middle_PIP_joint
    - right_middle_DIP_joint
    - right_index_MPR_joint
    - right_index_MCP_joint
    - right_index_PIP_joint
    - right_index_DIP_joint
    - right_thumb_MCP_joint
    - right_thumb_PIP_joint
    - right_thumb_DIP_joint
    - right_thumb_CMP_joint
    - right_thumb_CMR_joint
  points:
    - positions: [0.18,0.80,0.50,0.05,
                  0.25,0.50,0.55,0.20,
                  0.00,0.50,0.45,0.15,
                  -0.2,0.85,0.50,0.10,
                  0.40,0.40,0.15,1.55,1.35]
      time_from_start: {sec: 1, nanosec: 0}
"
```

#### 发送目标：多段轨迹（展开 → 握拳 → 展开）

```bash
ros2 action send_goal \
  /revo3_right/joint_traj_pos_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "
trajectory:
  joint_names:
    - right_little_MPR_joint
    - right_little_MCP_joint
    - right_little_PIP_joint
    - right_little_DIP_joint
    - right_ring_MPR_joint
    - right_ring_MCP_joint
    - right_ring_PIP_joint
    - right_ring_DIP_joint
    - right_middle_MPR_joint
    - right_middle_MCP_joint
    - right_middle_PIP_joint
    - right_middle_DIP_joint
    - right_index_MPR_joint
    - right_index_MCP_joint
    - right_index_PIP_joint
    - right_index_DIP_joint
    - right_thumb_MCP_joint
    - right_thumb_PIP_joint
    - right_thumb_DIP_joint
    - right_thumb_CMP_joint
    - right_thumb_CMR_joint
  points:
    - positions: [0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0]
      time_from_start: {sec: 2, nanosec: 0}
    - positions: [0.0, 1.2, 1.2, 1.2,
                  0.0, 1.2, 1.2, 1.2,
                  0.0, 1.2, 1.2, 1.2,
                  0.0, 1.2, 1.2, 1.2,
                  0.8, 0.8, 0.5, 0.3,
                  0.0]
      time_from_start: {sec: 6, nanosec: 0}
    - positions: [0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0,
                  0.0]
      time_from_start: {sec: 12, nanosec: 0}
"
```

#### 只控制食指（partial goal，需 `allow_partial_joints_goal: true` ）

> 当前配置 `allow_partial_joints_goal: false`，以下命令需先修改 yaml 重启后方可使用。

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
    - positions: [1.2, 1.2, 1.2]
      time_from_start: {sec: 2, nanosec: 0}
"
```

#### 查看 Action 状态

```bash
# 列出 Action Server
ros2 action list

# 查看 Action 类型
ros2 action info /revo3_right/joint_traj_pos_controller/follow_joint_trajectory
```

---

## 常见问题

**Q: 控制器激活失败，提示 "Not existing" 接口**

确认 `revo3_controllers.yaml` 中的关节名与 `revo3.ros2_control.xacro` 一致。
固定关节（`fixed` 类型，如 `*_tip_Link`）不会生成 ros2_control 接口，不能作为控制关节。

**Q: Modbus 连接超时**

- 检查串口权限：`sudo usermod -aG dialout $USER`（重新登录生效）
- 检查波特率是否为 `5000000`（5 Mbps）
- 按需设置 `auto_detect: true`；若要扫描全部端口，同时设置 `auto_detect_quick: false`

**Q: `could not enable FIFO RT scheduling` 警告**

非致命警告，不影响功能。如需实时调度，参考：
https://control.ros.org/master/doc/ros2_control/controller_manager/doc/userdoc.html
