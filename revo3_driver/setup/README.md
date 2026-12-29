# Revo3 串口 setup（Modbus）

与 `revo2_driver/setup/` 对齐：发现 → bootstrap → udev → 检查。

**包级文档**：[../doc/revo3_bimanual_modbus_serial_setup.md](../doc/revo3_bimanual_modbus_serial_setup.md)

---

## 快速开始

```bash
cd <workspace>/src/brainco_revo3_ros2/revo3_driver

cd setup
bash bootstrap_revo3.sh               # 默认 auto（SDK-free，pyserial 探测，无需编译）
bash check_revo3_setup.sh
```

日常 launch 跑手仍需 `colcon build revo3_driver` + Stark SDK（`scripts/download_sdk.sh`）；**串口 bootstrap 与 colcon / SDK 无关**（探测由纯 Python `detect_revo3_ports.py` 直发 Modbus 完成）。

---

## 脚本一览

| 脚本 | 用途 |
|------|------|
| `discover_revo3_serial.sh` | 列 tty + USB 拓扑 |
| `bootstrap_revo3.sh` | 一键 udev 绑定（默认 auto；`--manual` 交互） |
| `detect_revo3_ports_auto.sh` | 调 Python 探测器扫 126/127（bootstrap 默认内部调用） |
| `detect_revo3_ports.py` | SDK-free 探测器（pyserial 直发 Modbus RTU；5 Mbps；依赖 `python3-serial`） |
| `setup_revo3_udev_rules.sh` | 写 udev（sudo） |
| `check_revo3_setup.sh` | 检查 `/dev/revo3_hand_*` 和 protocol config |

---

## 与 Revo2 setup 的区别

| 项 | Revo2 | Revo3 |
|----|-------|-------|
| 探测方式 | 纯 Python（pyserial Modbus） | 纯 Python（pyserial Modbus） |
| 波特率 | 460800 | 5000000（5 Mbps） |
| 扫描端口 | `ttyCH34*` / `ttyACM*` / `ttyUSB*` | `ttyCH34*` / `ttyACM*` / `ttyUSB*`（CH34 优先） |
| Symlink | `/dev/revo2_hand_left/right` | `/dev/revo3_hand_left/right` |
| Udev 规则文件 | `99-revo2-hands.rules` | `99-revo3-hands.rules` |
| Slave ID | 126=left, 127=right | 126=left, 127=right（相同） |
| Protocol 版本 | V2 | V3 New |

---

## 注意

- 默认 auto 调用 SDK-free 的 `detect_revo3_ports.py`（需 `python3-serial`）；失败可用 `--manual`
- bootstrap 只写 udev，**不会**改 yaml；日常 launch 请确认 yaml 中：
  - `port: /dev/revo3_hand_left` / `/dev/revo3_hand_right`
  - `auto_detect: false`
- 若 `ls -l /dev/revo3_hand_*` 两个别名指向同一 tty，重跑 `bash bootstrap_revo3.sh`（udev 脚本会自动 fallback 到 exact 模式）
- 仅 Modbus
- `bootstrap` **不会**启动 ROS；启动双手请用 `dual_revo3_system.launch.py`
