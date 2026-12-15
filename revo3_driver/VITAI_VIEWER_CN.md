# ViTai ROS 可视化窗口

## 启动关系

- `revo3_system.launch.py`（单手）直接创建 `vitai_sensor_node`，不包含 `vitai_sensor.launch.py`。
- `dual_revo3_system.launch.py` 禁用两份单手 launch 的 ViTai 节点，再包含一次 `vitai_sensor.launch.py`。
- `vitai_sensor.launch.py` 可独立启动共享采集节点；已有采集节点时不要重复运行。
- 新增 `vitai_viewer.launch.py` 只启动可视化订阅节点，不启动采集或电机节点。

## 使用

保持原来的硬件/采集 launch 运行，在**另一个有桌面显示的终端**执行：

```bash
cd <workspace>
source install/setup.bash
ros2 launch revo3_driver vitai_viewer.launch.py hand_side:=right
```

左手使用 `hand_side:=left`。一次显示一只手；双手可各开一个窗口。
也可以直接运行：

```bash
ros2 run revo3_driver vitai_viewer --ros-args -p hand_side:=right
```

GUI 依赖 `python3-pyqt5`、`python3-matplotlib`、ROS `cv_bridge`，已声明在 package.xml。
中文状态需要系统字体（缺失时会显示方框）：

```bash
sudo apt-get update
sudo apt-get install fonts-noto-cjk
```

窗口优先使用 Noto Sans CJK SC；字体安装后重新启动查看器即可。
需要可用的 DISPLAY 或 WAYLAND_DISPLAY；纯 SSH 无图形会话时，在能访问同一 ROS 图的桌面运行。
独立 viewer 不导入 ViTai SDK、不使用 VideoCapture；不会再次占用摄像头。
关闭数据产品、未配置指尖、采集尚未启动或断开时，订阅可能没有数据；窗口不能仅据此区分原因。

## 窗口内容与操作

| 区域/操作 | 行为 |
|---|---|
| 上方五指预览 | 点击图像选择指尖，蓝框显示当前选择 |
| Raw image | 查看选中指尖大图，按比例缩放；BGR 转为 RGB 正确显示 |
| Depth image | 将无损 `32FC1` 触觉深度按当前帧范围显示为灰度图；数值越大越亮，无效像素为黑色 |
| Markers / offsets | 蓝色空心圆为参考点、橙红叉号为当前点、深灰箭头为位移；倍率只影响箭头长度 |
| XYZ cloud | 三维散点，可拖动调整观察角；颜色只对应 Z，紫低黄高，数值见右侧色条 |
| 右侧曲线 | Fx/Fy/Fz 和 Mx/My/Mz 分图，显示当前数值与最近 20 秒接收历史 |
| 下方状态 | 选中指尖的图像更新、滑动状态、数据转换错误、标定请求反馈 |
| `r` / Recalibrate selected | 请求选中指尖的 recalibrate 服务，无需回车 |
| Recalibrate all | 分别请求当前这只手的五个指尖服务；不可用服务明确报告 |
| `ESC` / 关闭窗口 | 退出 viewer，不关闭采集节点、电机或整个 launch |

窗口拥有焦点时快捷键有效。标定前让目标指尖无接触。
服务返回 success 只说明采集节点已经将请求排队，窗口显示 **Queued (completion not reported)**；
不把它当成标定完成。5 秒未收到响应显示“结果未知”，不能据此断言没有执行。
请求尚未收到响应时不重复提交同一指尖；自动重复按键关闭。
采集节点原有终端 r/ESC 仍是独立功能，其 ESC 会退出采集节点，含义与 viewer 不同。

## 数据语义

- **LIVE**：最近收到数据；**STALE**：超时仍显示最后数据；**NO DATA**：尚未收到有效消息。
- 频率和年龄由本地单调时钟记录 ROS 消息接收计算，不是相机曝光时间、SDK FPS 或固件健康证明。
- 频率按最近 5 秒接收间隔估计（启动不足 5 秒用已有样本），最多保留 512 个时间点；至少两条消息才有估计值。断流超过 stale_after_s 时显示 STALE / 0 Hz。该窗口只降低统计抖动，不修改实际消息。
- `refresh_hz` 默认 5 Hz，仅控制绘图；订阅在独立线程中运行。
- `stale_after_s` 默认 2 秒。图像低频发布时可增大，例如：

```bash
ros2 launch revo3_driver vitai_viewer.launch.py hand_side:=right refresh_hz:=10.0 stale_after_s:=3.0
```

- 数据缓存有长度限制，力历史最多 2000 条/20 秒；断流超过阈值时曲线断开，不跨空白连线。
- 队列使用 best-effort，与发布端 sensor-data QoS 兼容。图像 depth=1；力/滑移 depth=50；点阵 depth=10，吸收短时调度抖动且限制积压。持续处理不过来仍会丢消息，不是无损记录器。
- Marker 可能属于 SDK 校正后的图像坐标系，因此独立绘图，不强行叠加到 raw_image。
- 位移箭头只在参考点和 offsets 的 Header 时间戳、frame_id 和点数一致时绘制；否则提示等待匹配。
- 参考点、当前点各自显示最新数据及更新状态，不宣称跨话题/五指严格同步。
- 位移箭头最多绘制约 400 个，XYZ 最多约 2000 个点，仅为绘图抽样；原 ROS 消息不变。
- 力和力矩显示 SDK 原值，纵轴分别标注 N 和 N·m；查看器不做数值换算。
- 校准错误细节仍以采集节点日志为准；viewer 不读取 SDK 私有健康字段。

## 文件与验证

- `vitai_node/vitai_viewer.py`：ROS 订阅、数据转换、异步标定请求和 Qt/Matplotlib 窗口。
- `vitai_node/vitai_viewer_data.py`：线程安全缓存、接收频率/年龄、历史及 marker 配对规则。
- `launch/vitai_viewer.launch.py`：独立可视化启动入口与参数。
- `test/test_vitai_viewer.py`：模拟数据转换、缓存/断流、服务响应与超时、离屏窗口绘制。

测试使用模拟图像/点阵/力数据和假的标定服务响应，不会触发真实标定。

## 滑移和单位说明

滑移保留 SDK 枚举和 SN，并在括号中增加中文；未知的新枚举保留原文并标“未知状态”。

| 枚举 | 中文 |
|---|---|
| NO_OBJ | 未接触物体 |
| CONTACT | 初始接触 |
| STEADY_HOLD | 稳定保持 |
| INCIPIENT_SLIP | 初始滑移 |
| PARTIAL_SLIP | 局部滑移 |
| COMPLETE_SLIP | 完全滑移 |

- 两幅力/力矩图的横轴均是**秒（s）**，以查看器接收消息的单调时钟为基准，0 为现在，−20 为 20 秒前；不是 SDK 毫秒时间戳。
- `force6d` 的前三项为 Fx/Fy/Fz，后三项为 Mx/My/Mz。当前使用的数据约定为力 N、力矩 N·m；查看器默认按这两个单位标注，且不对数值做缩放。
- 力和力矩单位固定显示为 `N`、`N·m`；`xyz_z_unit` 参数仍保持 `unverified`。这些标签不触发数值换算。
- Marker 坐标/位移为像素；XYZ 的 X/Y 是 marker 的图像坐标，Z 为 SDK 深度结果。不能把三轴均当成米制坐标，也不能把点云颜色理解为 Fx/Fy/Fz。
- XYZ 色条显示 Z 范围，关闭深度明暗修饰，使点的颜色准确对应色条。观察同一指尖时色域只扩展、不逐帧收缩，切换指尖后重置；色域扩展时颜色与数值映射会随色条更新。

## 频率诊断与优化

每个指尖使用独立线程连续采集，每轮请求全部已开启产品。
YAML 的 `image_rate_hz`、`force_rate_hz`、`marker_rate_hz` 和 `slip_rate_hz` 仅控制发布频率；`refresh_hz=5` 只控制 GUI 绘图。

采集后按单调时钟判断各产品是否到达发布周期，使用本轮数据发布。不依赖订阅者数量。SDK 或消息转换耗时会限制实际采集频率；发布频率受实际采集频率限制，错过的发布周期跳过，不补发旧数据。

查看器优化了三个环节：

1. 力/滑移和点阵使用有界短队列，图像保持只收最新帧；接收时间在转换前记录。
2. 不再每轮清空 marker/XYZ 坐标轴或执行 tight_layout；复用 marker 点和图例，只更新变化数据，保留 XYZ 观察角度和单个色条；未变化的缩略图不重新缩放。
3. 只复制选中指尖的力历史；六条力曲线复用一次时间/数据矩阵。刷新频率估计使用 5 秒窗口，保留真实数据而不是补齐到 50 Hz。

底部新增选中指尖力消息 Header 间隔的中位数/P95（毫秒）。50 Hz 对应 20 ms：

- Header 间隔是**已收到消息**的采集端时间戳差，可辅助识别接收回调挤在一起的抖动；不是 SDK 曝光时钟。
- Header 和 rx 都明显低于目标时，既可能是采集慢，也可能是传输/接收丢消息；单靠查看器不能区分，更不能反推出真实相机帧率。
- SDK 推理、五指 CPU 竞争、相机帧率及 USB 传输仍可能限制吞吐。不要通过补发旧值或关闭有效性检查来“达到 50 Hz”。只需要部分产品时，可在 vitai_sensor.yaml 关闭不需要的 publish_*，减少请求和转换；是否减少 SDK 内部计算取决于产品依赖，力估计可能仍需 marker/深度。

本次同机、同一组模拟五指数据的离屏基准：单次刷新中位耗时（原图/marker/XYZ）约 35/79/67 ms → 24/39/50 ms。它只衡量界面开销，不是实机 50 Hz 验收；字体和机器负载也影响结果。调度测试覆盖零耗时、21 ms 和 35 ms SDK 延迟，以及图像/非图像频率互换。标定功能使用假服务验证，没有自动标定或重启实机。
