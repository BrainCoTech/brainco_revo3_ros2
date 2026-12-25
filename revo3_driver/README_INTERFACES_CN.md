# revo3_driver 接口说明

本文整理 `revo3_driver` 的关节状态、触觉遥测和 `Revo3Api` 接口。`<side>` 取 `left` 或 `right`。

## 状态 Topic

| Topic | 消息类型 | 发布者 | 数据内容 | 备注 |
| --- | --- | --- | --- | --- |
| `/revo3_<side>/revo3_joint_state/joint_states` | `sensor_msgs/msg/JointState` | `joint_state_broadcaster` | 有效数据为 `name` / `position` / `velocity` | ROS 消息类型自带 `effort` 字段；当前无 state `effort`，Humble broadcaster 实测填 `NaN`，不要使用 |
| `/revo3_<side>/revo3_joint_state/dynamic_joint_states` | `control_msgs/msg/DynamicJointState` | `revo3_joint_state` | 每个 joint 的 `position` / `velocity` / `current` / `motor_state` | 关节诊断和 monitor 优先使用 |
| `/revo3_<side>/revo3_touch_summary/dynamic_joint_states` | `control_msgs/msg/DynamicJointState` | `revo3_touch_summary` | 11 个公开模组 ID 对应的低维法向合力和状态 | 仅实体硬件启动；算法 controller 可直接申请同一批 state interface |

## State Interface

| Interface | ROS 侧单位/含义 | SDK 2.0 来源 | 转换 | `joint_states` | `dynamic_joint_states` |
| --- | --- | --- | --- | --- | --- |
| `position` | rad | `hand.state().snapshot().motors.positions_deg` | degree -> rad | 有 | 有 |
| `velocity` | rad/s | `hand.state().snapshot().motors.velocities_rpm` | rpm -> rad/s | 有 | 有 |
| `current` | A | `hand.state().snapshot().motors.currents_ma` | mA -> A | 无 | 有 |
| `motor_state` | 固件原始运行状态 | `motors.operating_states`，`uint16_t` | 原值转成 double 承载 | 无 | 有 |

读取策略：

- 单一 I/O worker 以 200 Hz 目标频率读取完整 `State.snapshot()`；`read()` 只复制最新完整缓存。连续 20 个采集周期没有成功刷新时返回 error。
- 本插件连接后严格验证设备型号、物理左右手、`JointLayout.layout_id == Revo3Ultra21`
  和 `joint_count == 21`，不再把 13/16/其他布局截断为 21 个槽位。
- 当前硬件 state interface 不导出机械 `effort`；`joint_states.effort` 若为 `NaN`，表示没有 Nm 力矩反馈。
- `motor_state` 是固件原始整数值，含义需结合固件文档解释。

## Motor State 与 Fault Code

SDK 2.0 当前不公开 `MotorOperatingState` 或 `MotorFaultCode` 枚举。驱动原样保留两个 `uint16_t` 数值，不再沿用旧版 `statuses[]` bitmask 表，也不在驱动中猜测某一 bit 的含义。诊断程序应结合对应固件版本和厂商文档解释原始值。

## ROS Controller Joint 顺序

所有 controller 的 `joints` 列表、硬件 state buffer、空 `joint_names` 命令数组，都使用下面顺序：

| ROS index | Joint name pattern | 说明 |
| --- | --- | --- |
| 0 | `<side>_little_MPR_joint` | 小指外展 |
| 1 | `<side>_little_MCP_joint` | 小指 MCP |
| 2 | `<side>_little_PIP_joint` | 小指 PIP |
| 3 | `<side>_little_DIP_joint` | 小指 DIP |
| 4 | `<side>_ring_MPR_joint` | 无名指外展 |
| 5 | `<side>_ring_MCP_joint` | 无名指 MCP |
| 6 | `<side>_ring_PIP_joint` | 无名指 PIP |
| 7 | `<side>_ring_DIP_joint` | 无名指 DIP |
| 8 | `<side>_middle_MPR_joint` | 中指外展 |
| 9 | `<side>_middle_MCP_joint` | 中指 MCP |
| 10 | `<side>_middle_PIP_joint` | 中指 PIP |
| 11 | `<side>_middle_DIP_joint` | 中指 DIP |
| 12 | `<side>_index_MPR_joint` | 食指外展 |
| 13 | `<side>_index_MCP_joint` | 食指 MCP |
| 14 | `<side>_index_PIP_joint` | 食指 PIP |
| 15 | `<side>_index_DIP_joint` | 食指 DIP |
| 16 | `<side>_thumb_MCP_joint` | 当前 ROS slot 名 |
| 17 | `<side>_thumb_PIP_joint` | 当前 ROS slot 名 |
| 18 | `<side>_thumb_DIP_joint` | 当前 ROS slot 名 |
| 19 | `<side>_thumb_CMP_joint` | 当前 ROS slot 名 |
| 20 | `<side>_thumb_CMR_joint` | 当前 ROS slot 名 |

## SDK Motor 顺序

当前驱动只接受 SDK 2.0 报告 `joint_count == 21` 的布局。Ultra 21 的电机数组按 `M0..M20` 排列，驱动按同一个下标写入 ROS state slot，不再读取或截断旧版的 23 电机数组。

| SDK motor id | SDK 文档定义 |
| --- | --- |
| M0 | Pinky Abd |
| M1 | Pinky MCP |
| M2 | Pinky PIP |
| M3 | Pinky DIP |
| M4 | Ring Abd |
| M5 | Ring MCP |
| M6 | Ring PIP |
| M7 | Ring DIP |
| M8 | Middle Abd |
| M9 | Middle MCP |
| M10 | Middle PIP |
| M11 | Middle DIP |
| M12 | Index Abd |
| M13 | Index MCP |
| M14 | Index PIP |
| M15 | Index DIP |
| M16 | Thumb CMC Rotation |
| M17 | Thumb MCP |
| M18 | Thumb IP |
| M19 | Thumb CMC Abd (diff) |
| M20 | Thumb CMC Flex (diff) |


## 顺序差异和风险点

| 范围 | 关系 | 说明 |
| --- | --- | --- |
| 0-15 | 基本一致 | ROS 的 `MPR` 可视作 SDK 的 `Abd`，四指按 motor id 升序排列。 |
| 16-20 | 拇指语义不一致 | SDK 文档是 `CMC Rotation / MCP / IP / CMC Abd / CMC Flex`；当前 ROS slot 名是 `thumb_MCP / thumb_PIP / thumb_DIP / thumb_CMP / thumb_CMR`。 |

工程使用建议：

- 读取 `dynamic_joint_states` 时，以 `joint_names` 和 `interface_values.interface_names` 对齐数据，不要只靠数组下标。
- 发 `Revo3MITCommand` 时优先填写 `joint_names`，controller 会按名字重排；空 `joint_names` 时数组必须严格匹配 ROS controller 顺序。
- 做拇指诊断时同时标注 ROS joint name 和 SDK motor id，避免把 `M16..M20` 的物理含义混淆。

## 触觉接口

触觉采用“低维控制量走 state interface，完整原始数据走自定义 Topic”的混合架构。Humble 的 `StateInterface` 只能承载单个 `double`，无法把含数组、字符串和嵌套结构的 `TouchFrame` 原样交给 broadcaster；强行经过 Resource Manager 只能展开成数千个标量接口。代码上由 `Revo3TouchPipeline` 负责布局发现、低维投影、帧移交和完整消息发布；唯一 I/O worker 串行执行电机、Health 与触觉 SDK 调用。管线在 `on_configure()` 根据 `DeviceInfo.device_type` 自动识别触觉型号并读取布局，`on_activate()` 后由 I/O worker 以 20 Hz 目标频率读取整帧触觉；发布线程只组装和发布最新的原始消息。每个 ros2_control `read()` 只复制低维缓存，不调用 SDK，也不执行 ROS 发布。

### 低维 ros2_control State Interface

驱动固定导出 11 个 sensor 资源，名称为 `<side>_touch_module_0` 到 `<side>_touch_module_10`；资源名末尾的数字就是 SDK 2.0 的公开 `module_id`，不是 `TouchLayout.modules` 的数组下标。驱动按 `module_id` 将布局和帧样本写入对应资源，因此组合拓扑即使采用紧凑数组和稀疏 ID，`touch_module_N` 仍始终表示 `module_id == N`。未安装的模组 ID 对应状态保持 `NaN`。

公开映射固定为：`0` 是手掌；`1/3/5/7/9` 是拇指到小指的指尖；`2/4/6/8/10` 是拇指到小指的指腹。当前 Ultra VisionTouch 主链路只提供 MT 手掌和指腹，因此实际有效资源为 `0/2/4/6/8/10`，其余资源保持 `NaN`。读取 `DynamicJointState` 时必须用同一下标的 `joint_names[i]` 与 `interface_values[i]` 配对；消息内数组的排列顺序本身不承载模组含义。

| Interface | 单位/含义 |
| --- | --- |
| `sample_state` | `TouchSampleState` 原始枚举值；仅等于 `1`（`kValid`）时使用本帧测量值 |
| `force_z` | 驱动对 `mt_*` / `mx_*` 模组本帧全部校准力 `points` 求和得到的法向力，mN |
| `sensor_fault_code` | SDK 返回的传感器原始故障码；驱动不屏蔽故障 |
| `frame_sequence` | 最近触觉帧序号；以 `double` 承载，仅用于新旧帧判断 |

某个通道未被布局/当前帧提供、样本无效或触觉尚未产生数据时，对应测量值为 `NaN`，不会伪装成零。驱动在配置阶段内部固定 MT 为点阵输出、MT/MX 为校准力输出，不向算法暴露 Legacy 或 ADC 模式选择。`force_z` 只从 MT/MX 点阵生成，也不会套用到 HP/Vitai 通道。controller 可在 `state_interface_configuration()` 中直接申请诸如 `right_touch_module_0/force_z` 的接口，由 Resource Manager 统一提供；无需订阅 ROS Topic。state interface 是只读状态资源，不会与命令接口一样形成独占控制权。

实体模式自动启动 `revo3_driver/TouchSummaryBroadcaster`：`revo3_touch_summary` 显式申请 11 个 sensor 资源和上述接口，并发布独立的 `revo3_touch_summary/dynamic_joint_states`。该广播器只创建 `dynamic_joint_states`，不再产生空的 `joint_states`。这里 `joints` 参数只是资源名前缀，不要求资源必须是 URDF 运动关节。现有 `revo3_joint_state` 也改为显式申请 21 个关节资源，避免默认 `ALL` 把触觉摘要混入关节诊断 Topic。

### 原始触觉 Topic

完整点阵及其解码元数据是变长高维数据，不适合为了 broadcaster 展开成大量固定 `double` state interface。当前由 `Revo3TouchPipeline` 内部的独立发布线程发布自定义消息；采集与发布之间采用有界 SPSC 队列，队列满时丢弃原始发布帧但仍更新低维状态，避免积压造成延迟；发布不发生在 ros2_control 的 `read()` 控制路径内。若改成自定义 broadcaster，就必须额外引入绕过 Resource Manager 的进程内共享通道，复杂度和生命周期风险更高，并没有比当前实现更干净。

合并后的 `TouchFrame` 中，`modules`、`points` 和 `signals` 保留可变长数组：实际长度由 SDK 布局和帧解析校验，可变长表达也能兼容不同 MT/MX 布局。设备身份以及每个模组的 `layout_id`、`signals`、`point_count` 随帧重复，使单独录制的一帧也能解码；区域分组可从各模组的 `region` 和 `module_id` 推导，因此不重复发送。当前实现仍在 `on_configure()` 缓存拓扑；若运行中的帧与缓存布局不一致，该帧会被丢弃并要求重新配置硬件。逐帧携带布局元数据只是为今后支持运行时切换拓扑保留安全的数据契约，目前不代表驱动会自动刷新拓扑。当前 ROS 消息的 `signals` 只发布 `TouchPoint`。Legacy 区域合力以及 HP 的三轴力、二维力矩、标量合力、模组状态和传感器状态不进入驱动自有消息。

### Topic 与 QoS

| Topic | 消息类型 | QoS | 说明 |
| --- | --- | --- | --- |
| `/revo3_<side>/touch/frame` | `revo3_driver/msg/TouchFrame` | sensor-data，depth 2 | 自描述触觉快照，包含设备身份、SDK 时间戳、序号、模组布局元数据和点阵数据 |

Humble 仿真模式使用 `mock_components/GenericSystem`；实测它不会导出这里定义的 `<sensor>` state interface，也不会创建原始触觉 Topic。因此当前 mock 仅用于关节控制验证，不能用于触觉算法验证。

读取数据时应遵循以下约束：

- 从 `TouchFrame.modules[].module_id` 获取公开模组 ID。该 ID 可能稀疏，不等于 `modules` 数组下标。
- SDK 的 `TouchTopology` 是私有实现；驱动使用公开的 `layout_id` 前缀和 `signals` 判断模组类型，只接受带点阵的 `mt_*` / `mx_*`。
- Ultra VisionTouch 主链路必须是手掌 `0` 和指腹 `2/4/6/8/10`；独立视触觉指尖不进入该 Topic。
- `Revo3Api` 适配层仍完整保留 SDK 定义的 Legacy 区域合力以及 HP 的三维力、二维力矩和标量合力；筛选发生在 ROS pipeline 的消息转换边界，当前 Topic 不发布这些字段。
- 先检查 `TouchModuleData.sample_state == SAMPLE_VALID`，再读取对应通道。
- `sample_state == SAMPLE_VALID` 时，`points.size()` 必须等于 `point_count`；驱动会拒绝发布长度不一致的帧。
- `points` 已由驱动固定为校准力值，单位 mN；非有效样本使用空数组，同一模组全部点值之和即对应的 `force_z`。
- SDK 时间戳是 SDK 接收/完成时间，不代表固件采样时钟，也不能据此声称左右手硬件同步。

`Manager::discover()` 始终负责设备发现；`protocol` 只决定候选协议，`auto_detect` / `auto_detect_quick` 决定发现范围。`protocol: auto` 会在指定端口上同时匹配 Modbus 或 CAN FD，但不等同于扫描所有端口。生产部署也可显式固定协议以减少歧义。

### 控制与反馈生命周期

1. `on_configure()` 创建 `Manager`，发现并连接 `Hand`，读取设备信息、`JointLayout` 和触觉布局；此时不创建高频控制会话。
2. 驱动动态识别型号，核对左右手、`Revo3Ultra21` layout ID 和 21 关节数，并读取设备命令限制。
3. `on_activate()` 强制进行最多三次 `HealthSnapshot` 预检，失败尝试之间间隔 50 ms。
   任一次 Operational 且系统状态、系统错误码、SDK 故障电机数量和逐电机已定义故障位均为零即通过；
   当前默认 SDK 为 2.3.5。逐电机阻断故障只检查 bit 0～5，bit 8 堵转状态不额外阻断，原始状态仍保留；
   SDK 2.0.1 仅因电机 `0x0800` 运行位报告 Unknown 时，在上述字段均无故障且所有状态码仅为 `0` 或 `0x0800` 的条件下也允许通过并告警；
   三次均未通过则拒绝激活，没有跳过健康检查的配置。
   通过后才读取全手状态、以当前姿态初始化 position command，并启动共享 I/O worker；
   触觉发布线程只消费已经采集完成的帧，不调用 SDK。
4. `on_activate()` 创建一次 `ServoSession`；controller_manager 负责 position、trajectory
   和 MIT controller 的接口 claim/release，硬件插件不介入 controller 切换。
5. `write()` 始终组装完整 MIT 命令，在进入异步缓存前拒绝 NaN/Inf，按设备
   `DeviceConfig` 对位置按角度限位饱和、校验前馈电流，并按 YAML 限制 MIT 速度字段。
6. `on_deactivate()` 停止 I/O worker 并关闭 `ServoSession`。

这里的 MIT `effort` 只是为兼容现有 controller 保留的 ROS 接口名，传给 SDK 的实际量是前馈电流（mA），不是机械力矩（N·m）。`motor_state` 是原始运行状态。配置阶段会清除电机故障，并在固件自动清故障未开启时将其开启。

Health 预检是软件层的“允许运动门禁”，用于避免设备已报告故障时仍激活控制器；
它依赖普通 Modbus/CAN FD 通信，不属于功能安全，不能替代急停、STO 或独立安全回路。
运行期间每秒读取一次 HealthSnapshot。逐电机状态是位掩码：
`0x0800` 仅表示运行中，`0x0900` 含有 bit 8 堵转故障。驱动只统计 bit 0–5 和 bit 8，
并与 SDK 的 `faulted_motor_count` 交叉记录。`SafetyState::Unknown` 单独出现仅告警；
明确的 SafetyState 故障、非零系统状态/错误码或电机故障位才进入故障策略。
`fail_on_runtime_health_fault=false` 时只记录这些故障，不因此触发 `on_error`；
SDK 通信错误、非法命令等其他错误路径仍可能触发 `on_error`。

### 配置参数

型号通过设备元数据动态识别，不再配置型号白名单。关节布局兼容性属于驱动
内部约束：当前编译的关节映射只接受 `Revo3Ultra21` 和 21 关节，不能通过
修改 YAML 把其他关节排列解释为相同硬件。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `expected_hand_side` | 无；xacro 必传 | `left` 或 `right`，必须与设备元数据一致 |
| `mpr_joint_sign` | `-1` | `+1` 或 `-1`；本手四个非拇指 MPR 共用的 ROS/SDK 方向，左右手在各自 protocol YAML 中配置 |
| `require_command_limits` | `true` | 限制不可用或非法时禁止配置；false 仅放宽读取失败，成功读取的限制仍生效 |
| `max_command_velocity_rpm` | 必填 | MIT 速度字段的 YAML 上限，所有关节共用；不限制位置目标变化速度 |
| `clamp_velocity_commands` | `false` | true 时超出 YAML 速度上限的命令被钳制；false 时拒绝命令 |
| `fail_on_runtime_health_fault` | `true` | false 时运行期间确认的设备健康故障只告警；左右手 YAML 当前设置为 false |
| `motor_io_rate_hz` | `200.0` | 单一 SDK I/O worker 的电机基准频率；每周期先发送最新有效命令，再读取一帧完整 motor snapshot |
| `touch_mode` | `summary` | `disable` 停止触觉配置/采集/处理/发布；`summary` 仅汇总；`raw` 仅完整帧；`both` 两者均启用 |
| `touch_required` | `false` | `true` 表示触觉是必需能力，触觉初始化失败会使硬件配置失败；`false` 表示允许降级为仅电机控制 |
| `touch_publish_rate_hz` | `20.0` | 共享 I/O worker 中触觉任务的目标频率；它在 motor command 和 motor snapshot 之后执行，不允许高于 `motor_io_rate_hz` |
| `touch_module_ids` | 空 | 逗号分隔的公开模组 ID，留空时读取整手。按配置顺序向 SDK 请求点阵，ID 必须唯一且在当前布局中存在 |
| `touch_frame_topic` | 按系统名生成 | 自描述触觉帧 Topic；左右手配置可分别覆盖 |

> `touch_required=false` 会在触觉布局无效（包括点数为 0）或触觉输出配置失败时关闭触觉并继续电机配置；不会忽略电机状态读取、连接或关节布局错误。

ros2_control state interface 必须在连接设备前静态声明，因此实体 URDF 始终声明 11 个触觉槽位。`on_configure()` 根据 SDK `DeviceInfo.device_type` 自动识别 Touch 型号：非触觉型号不调用触觉布局/帧 API，槽位保持 `NaN`；Touch 型号才发现完整布局并开启 20 Hz 采集。`touch_required` 决定触觉初始化失败时是否拒绝配置；允许降级时，触觉状态接口保持 `NaN`。

驱动不提供触觉读取模式或数值模式参数：内部固定使用点阵和校准力输出。驱动不会在启动时自动执行触觉校零；`tare` 必须由业务在确认传感器无接触后显式调用并查询结果。

Active 状态下只有一个 I/O worker 可以调用 `Revo3Api`。`write()` 将完整命令写入容量为一的最新值邮箱，尚未发送的旧命令会被覆盖；`read()` 复制最近一次成功的完整 motor snapshot。两条 ros2_control 路径都不会等待 ModuTech 或 motor SDK 事务。SDK touch `sequence` 仅作为帧元数据透传，不用于判断设备是否产生了新数据；每次成功的 `get_touch_frame()` 返回值都会进入最新触觉缓存。
controller_manager 切换命令接口时，完整 position 接口组选择 SDK position 模式，完整 `position/velocity/effort/kp/kd` 接口组选择 MIT 模式；不完整或混合的接口组合会被拒绝。

## Revo3Api

ServoSession 使用 SDK 的无参数 `open_servo()` 创建，I/O worker 按电机基准频率持续发送最新命令，
不再设置 ServoSession 超时或检查最新命令有效期。`on_configure()` 在连接和身份校验后、启动 ServoSession 及 I/O worker 前，
固定执行清除电机故障、等待 200 ms、读取自动清故障状态，以及健康状态检查。
自动清故障已开启时不重复写入；关闭时设置开启并读回确认。首次读取失败、设置后读回失败或仍关闭时，
读取最多尝试三次，间隔 50 ms；设置失败直接拒绝配置，不自动重试写入。
任一步骤失败都拒绝配置并关闭连接；已写入的设备策略不会自动回滚。
此启动恢复流程不提供额外 YAML 开关，每次 configure 都会执行；`on_activate()` 仍独立检查健康状态。
运行期间不自动调用清故障 API。

公开声明位于 `include/revo3_driver/revo3_hand_api.hpp`，实现位于 `src/revo3_hand_api.cpp`。
调用仍用 `false` 或 `std::nullopt` 表示失败，同时用 `last_sdk_error()` 保留最近一次
`SdkError` 的 code、operation effect、recovery requirement、retryable、message 和底层 cause。

### 连接、状态与控制

| 能力 | 接口 | 说明 |
| --- | --- | --- |
| 配置与连接 | `configure`、`open`、`close`、`is_open` | `open()` 通过 SDK `Manager::discover()` 发现并连接设备，不创建高频控制会话 |
| 设备信息 | `fetch_device_info`、`get_joint_layout` | 提供型号、左右手和 layout；硬件插件严格核对 |
| 健康预检 | `get_health` | 读取全局状态、错误码、SafetyState、故障电机数量 |
| 命令限制 | `get_command_limits` | 读取设备位置、转速和电流保护范围；驱动用位置和电流值校验命令，MIT 速度由 YAML 管理 |
| 结构化错误 | `last_sdk_error` | 返回最近一次 SDK 错误的分类、作用结果和恢复要求 |
| 状态快照 | `get_motor_status` | 一次读取位置、速度、电流和原始运行状态 |
| Servo 会话 | `start_servo`、`stop_servo`、`servo_state` | 在硬件 active 生命周期内保持；controller 切换不重建会话 |
| 位置控制 | `send_position_command` | 输入 21 个 degree 值 |
| MIT 控制 | `send_mit_command` | 输入 degree、rpm、kp、kd 和前馈电流 mA |
| 故障策略 | `clear_motor_errors`、`get/set_auto_clear_motor_error` | get 只读；set 修改策略；clear 清故障，配置阶段固定执行启动恢复 |

Modbus 下寄存器映射和拆包完全由供应商 SDK 实现。若底层日志出现 `read_input_registers(... count > 125)` 和 `IllegalDataValue`，表示 SDK 发出了超过 FC04 标准上限的请求；修改 ROS 更新率、重试次数或 `touch_required` 均不能解决，需要更换为会分段读取的 SDK。

ROS 命令接口名 `effort` 仅为兼容现有 controller；传给 SDK 的实际值是前馈电流 mA，不是 N·m 力矩。

### 触觉 API

| 能力 | 接口 | 说明 |
| --- | --- | --- |
| 布局 | `get_touch_layout`、`set_touch_layout` | 查询布局；驱动只接受带点阵的 MT/MX 布局，覆盖布局只影响当前 SDK 连接的帧解析 |
| 快照 | `get_touch_frame` | 读取所有当前启用模组的一帧数据 |
| 输出配置 | `configure_touch_force_output` | 初始化时设置 MT 点阵读取及 MT/MX 校准力输出，并读回验证 |
| 校零 | `tare_touch` | 外部通过 `std_srvs/srv/Trigger` service 触发，成功仅表示 SDK 调用成功 |

对外 API 始终使用布局中的公开 `module_id`。SDK 2.0 的单模组接口虽然把参数命名为 `module_index`，其参数值仍是公开 `module_id`；适配层会先在当前布局中校验，再原样传入，绝不转换成数组下标。接受 `std::optional<uint16_t>` 的接口中，`std::nullopt` 表示 SDK 支持范围内的全部模组。

### 外部触觉校零

仅有可用触觉的真实硬件在 active 期间提供 `/revo3_left/touch/tare`、`/revo3_right/touch/tare`，
`touch_mode=disable` 时不提供；其余模式不受 launch 的 `use_namespace` 开关影响。
调用前须卸除传感器载荷。服务使用标准 `std_srvs/srv/Trigger`，请求为空，每次校零当前手的全部模组。

```bash
ros2 service call /revo3_right/touch/tare std_srvs/srv/Trigger "{}"
```

服务回调在唯一 SDK I/O worker 内执行，每个电机周期最多处理一个回调，避免并发访问传输。
SDK 校零调用可能延迟该周期；服务不轮询校零完成状态，也不绕过 servo 超时机制。
`success=true` 仅表示 SDK 调用成功，不保证异步校零已完成。
停止硬件时销毁服务；重新激活会创建新服务。SDK 失败或需要生命周期恢复时返回失败。
驱动不再封装仅 MX 支持且当前未使用的取消校零、查询校零状态和重启接口。

### 触觉模式

在左右手 `protocol_*.yaml` 的 `hardware` 下设置 `touch_mode`，可选字符串 `disable`、`summary`、`raw`、`both`。

关闭时写 `touch_mode: disable`，无需引号。
未设置时默认为 `summary`，随包配置使用 `raw`。修改后重新启动 launch；不支持运行中动态切换。
该配置替代旧的 `touch_publish_raw_topics`，自定义 YAML 也应迁移。

在同一段配置中加入 `touch_module_ids: "1,3,5,7,9"`，可在具备这些模组的 UT2 上只读五个指尖。驱动只向 SDK 请求选中的模组，原始话题按配置顺序发布这些模组，其他已安装模组的状态为 `NotSampled`。省略该参数即可恢复整手采集。指尖的实际点数由设备布局决定。
`disable` 不执行触觉布局发现、输出模式设置、帧读取、标量计算或发布，也不提供 tare 服务；
它优先于 `touch_required`，但不影响电机工作或独立 ViTai 节点。
`summary` 不建立原始帧发布线程和队列数据；`raw` 不计算/复制汇总标量，也不自动加载汇总控制器。
`raw` 与 `disable` 中静态触觉状态接口保留为 NaN；依赖这些接口的自定义控制器需使用 `summary` 或 `both`。
这里的 raw 指完整的校准力帧，不是 ADC 模式。关闭触觉表示停止主机侧触觉访问，不会关闭板端传感器。

### 位置边界容差

激活首帧和 `write()` 共用设备位置限幅逻辑，发送位置始终限制在设备上下限内。
边界外偏差不超过 0.2° 时静默限幅；超过 0.2° 时首次告警，持续越界不重复告警。
回到容差内后再次超出会重新告警。0.2° 是驱动告警策略初值，不是设备精度保证，也不扩大机械范围。
激活时保留原始反馈位置作为状态，只限幅命令位置；非有限初始位置拒绝激活。

### ViTai 运行状态 Topic

ViTai 节点以 1 Hz 持续发布左右手状态：

| Topic | 消息类型 | QoS |
| --- | --- | --- |
| `/revo3_<side>/vitai/status` | `diagnostic_msgs/msg/DiagnosticArray` | reliable、transient-local、depth 1 |

每条消息第一项是整手 overall 状态，后续每项对应一个已配置指尖。状态覆盖
`hand_inactive`、`not_discovered`、`opening`、`calibrating`、
`waiting_for_data`、`running`、`data_stale`、`stopping`、`failed` 和
`failed_waiting_reconnect`。每指状态同时携带序列号、初始化状态、worker
存活状态、最新数据年龄和最后错误文本。

overall 项的 `status_code` 是供应用层稳定判断的驱动状态码：

| 值 | 含义 |
| ---: | --- |
| `0` | 全部已配置传感器正常运行 |
| `1` | 手未激活或不具备 ViTai 能力 |
| `2` | 初始化/等待数据中 |
| `3` | 所有 ViTai 产品均已关闭 |
| `4` | 未配置指尖传感器 |
| `10` | 设备发现失败 |
| `11` | 设备归属分配失败 |
| `12` | 一个或多个指尖 worker 失败或数据超时 |

`level` 仍采用 ROS `DiagnosticStatus` 标准等级；`ros2 topic echo` 将数值 `0`
显示为 `"\\0"`，含义是 `OK`。发生错误时，overall 的 `message` 会汇总具体手指及原因。

即使设备未发现、初始化失败或进入等待重连状态，该 Topic 仍由 ViTai 主节点持续发送。
应用层也应设置接收超时，以识别 ViTai 节点自身退出或进程卡死。

```bash
ros2 topic echo /revo3_right/vitai/status
```

### ViTai 采集与发布调度

`vitai_sensor.yaml` 的 `collect_rate_hz` 默认 `0.0`：各指独立连续 collect，便于与独立 benchmark 对照。
正数限制每指 collect 调用频率；不修改任何产品发布目标，不保证 SDK 产生同频率的独立新帧。
连续采集可能增加 CPU 负载，可在相同条件下与 `collect_rate_hz: 50.0` 等限频值比较。
发布线程只等待下一个发布期限，不按 1 ms 轮询，也不被每次 collect 唤醒；每个产品缓存只有最新值，不重复发布同一缓存序号。
图像拷贝最多按图像发布目标的 1.25 倍节拍进行，编码仍按图像发布目标进行。
发布到期时读取最新缓存，没有新序号则跳过该次发布；迟到数据等下一个发布时刻，不补发历史帧。编码超过周期时跳过错过的期限，不突发追赶。
合并 markers 仅发布具有相同采集时间戳的各已启用分量。

`debug_timing: true` 开启实际采集/成功发布调用频率，以及 `collect_p95`、`snapshot_p95`、
`publish_p95`（转换/编码/发布总耗时）、`age_p95`（采集返回至发布完成的数据年龄）。
这些统计基于最多 600 个样本，不是 DDS 接收频率，也不是相机曝光帧率。
统计计算在缓存锁外执行。该调度优化不保证操作系统、USB 或 SDK 层没有停顿。
修改 Python 安装副本和 YAML 后需重新构建并重启节点；运行进程不会自动载入源码变化。

最新缓存由采集线程在锁外构造，锁内仅替换字典引用；数据数组在采集线程中复制后不再修改。
发布线程取得引用后在锁外编码和发送，旧帧在使用结束后释放。这里字典是浅拷贝，SDK 数组仍做独立复制，
避免下一次 collect 复用缓冲区导致数据损坏；不设置深度 10 的历史队列。
`debug_timing=false` 时不追加耗时样本、不获取统计锁，也不计算发布数据年龄；保留限频所需时钟和消息采集时间戳。
SDK 停顿时，尚未发布的缓存可以再发布一次；之后没有新帧就跳过，实际频率仍可能下降。
