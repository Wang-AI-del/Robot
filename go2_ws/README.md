# go2_ws — B3 Go2 运动控制与带载移动

B3 运动控制方向附加题的独立工作空间：Go2 仿真、ROS 2 控制、低速 Trot、0.5 kg 带载、简易后置货架与释放。

> 当前状态：B3.1 与 B3.2 的技术主体已完成；B3.3 面试/答辩待准备；最终仿真演示视频已提交，见仓库根目录 README。

---

## 1. 环境

- Ubuntu 24.04（WSL2）
- ROS 2 Jazzy
- Gazebo Harmonic（`gz-sim8 8.15.0`）
- 本机无 NVIDIA GPU；数据测试建议用 headless，GUI 仅用于展示
- 独立工作空间：`~/go2_ws`（不与 A1–A4 的 `training_ws` 混用）

### 依赖

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-ros-gz-image \
  python3-colcon-common-extensions \
  python3-rosdep
```

`ros-jazzy-ros-gz-image` 主要给上游 GUI/RViz 启动脚本使用；本仓库自己的 `gui:=true` 启动路径不需要图像桥。

---

## 2. 构建

```bash
cd ~/go2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select \
  go2_description \
  control_input_msgs \
  controller_common \
  keyboard_input \
  gz_quadruped_hardware \
  unitree_guide_controller \
  gz_quadruped_playground \
  b3_bringup
source install/setup.bash
```

C++ 改动（例如 `StateTrotting.cpp` 的 `gait_height_`）需要重编 `unitree_guide_controller`：

```bash
colcon build --symlink-install --packages-select unitree_guide_controller
```

---

## 3. 启动与操作

### 3.1 Headless（建议用于测试和录 bag）

终端 A：

```bash
~/go2_ws/scripts/clean_go2.sh
cd ~/go2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch b3_bringup go2_headless.launch.py
```

终端 B：

```bash
source /opt/ros/jazzy/setup.bash
source ~/go2_ws/install/setup.bash
ros2 run keyboard_input keyboard_input
```

FSM 操作：

```text
初始 PASSIVE
  按 2 → FIXEDDOWN
  等待 passive → fixed down
  再按 2 → FIXEDSTAND
  等待 fixed down → fixed stand
  按 4 → TROTTING
```

移动：

- `W/S`：前进/后退（`ly`）
- `A/D`：左右平移（`lx`）
- `J/L`：转向（`rx`）
- `Space`：速度清零
- 一次 `W` 只把 `ly` 增加 0.05；按两次 `ly=0.10` 才会真正触发 Trot 迈步
- 推荐演示速度：`ly=0.3`（按 6 次 `W`）；`ly=0.1` 理论步长仅约 1 cm，会像原地踏
- `ly=0.05` 约 0.02 m/s，低于 `StateTrotting::checkStepOrNot()` 的约 0.03 m/s 阈值

### 3.2 Gazebo GUI（可选）

```bash
~/go2_ws/scripts/clean_go2.sh
cd ~/go2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch b3_bringup go2_headless.launch.py gui:=true payload:=true cargo:=true
```

`gui:=true` 只启动 Gazebo GUI，不启动 RViz；WSL 上会较吃 CPU。

### 3.3 带载 / 释放

```bash
# 空载夹具基线（夹具存在，无 cargo）
ros2 launch b3_bringup go2_headless.launch.py payload:=true cargo:=false

# 带载（夹具 + 0.5 kg cargo）
ros2 launch b3_bringup go2_headless.launch.py payload:=true cargo:=true
```

停稳后释放：

```bash
ros2 topic pub --once /cargo/detach std_msgs/msg/Empty "{}"
```

### 3.5 B3.2 指定目标区域

`b3_bringup/models/target_area.sdf` 定义一个 0.9 m × 0.9 m、中心在 `(x=0.4, y=0)` 的绿色目标区域（visual-only，无碰撞）。可在启动仿真后单独 spawn：

```bash
source /opt/ros/jazzy/setup.bash
source ~/go2_ws/install/setup.bash
ros2 run ros_gz_sim create   -name target_area   -file ~/go2_ws/install/b3_bringup/share/b3_bringup/models/target_area.sdf   -x 0.4 -y 0 -z 0.005
```

演示时让 cargo 停在目标区域内再释放；目标区域只是可视化，不会挡住机器人。

### 3.4 清理

```bash
~/go2_ws/scripts/clean_go2.sh
```

脚本会清理 Go2 的 launch、bridge、`gz sim server/gui` 和键盘节点；同时匹配 GUI 进程名，避免旧仿真实例残留。

---

## 4. 功能包与文件职责

| 包/目录 | 职责 |
|---|---|
| `src/quadruped_ros2_control` | 社区栈源码（Apache-2.0）：Go2 模型、控制器、硬件接口、消息、键盘、world |
| `go2_description` | Go2 URDF/xacro、网格、`config/gazebo.yaml`、Gazebo/controller 配置 |
| `control_input_msgs` | 自定义 `/control_input` 消息（`command/lx/ly/rx/ry`） |
| `keyboard_input` | 把键盘输入变成 `/control_input` |
| `controller_common` | 控制器公共 FSM/工具 |
| `unitree_guide_controller` | FSM、Trot 步态、平衡、IK、PD 控制 |
| `gz_quadruped_hardware` | ROS 2 control 到 Gazebo 的硬件插件 |
| `gz_quadruped_playground` | Gazebo world 和上游 launch/config |
| `b3_bringup` | 自己的启动包装：headless/GUI、bridge、spawner、载荷/夹具 xacro 入口 |
| `scripts/clean_go2.sh` | 清理 Go2 进程 |
| `docs/` | B3 设计、调试、测试和对比文档 |

关键文件：

```text
src/b3_bringup/launch/go2_headless.launch.py   # 启动参数：gui/payload/cargo
src/b3_bringup/xacro/go2_with_payload.xacro    # 后置货架、夹具、DetachableJoint
src/b3_bringup/models/cargo.sdf                # 0.5 kg 轻型货物
src/quadruped_ros2_control/controllers/unitree_guide_controller/src/FSM/StateTrotting.cpp
src/quadruped_ros2_control/descriptions/unitree/go2_description/config/gazebo.yaml
```

---

## 5. 数据链路

```text
keyboard_input
  → /control_input (control_input_msgs/msg/Inputs)
  → unitree_guide_controller
      FSM: Passive → FixedDown → FixedStand → Trotting
      步态/平衡/IK/PD
  → 12 个关节 command interfaces
  → gz_quadruped_hardware
  → Gazebo Harmonic Go2
  → joint_state_broadcaster → /joint_states
  → imu_sensor_broadcaster  → /imu_sensor_broadcaster/imu
  → robot_state_publisher   → /tf
  → gz-sim OdometryPublisher → /odom
```

载荷链路：

```text
go2_description/robot.xacro + b3_bringup/go2_with_payload.xacro
  → payload_tray（后置货架）
  → DetachableJoint 插件（parent: payload_tray, child_model: cargo）
  → /cargo/detach 释放
```

---

## 6. 当前调试结果

- `gait_height_` 扫描（带载低速 Trot，`ly=0.1`）：
  - 0.04：稳定，最大 roll 约 5.9°
  - 0.05：稳定
  - 0.06：稳定
  - 0.08：复测空载/带载/GUI 均未倒地；当前源码为 0.08，最终值待按最终演示方式再确认
  - 0.07：未测试
  - 早期 0.08 曾在较重的 Gazebo/RViz 启动链路中失稳；当前链路复测未复现
- 载荷：夹具约 0.12 kg，cargo 0.5 kg；后置货架 + DetachableJoint；释放后 cargo 掉落，机器人保持站立
- 空载速度扫描（0.08）：`ly=0.1/0.2/0.3/0.5` 实际平均速度约 `0.021/0.040/0.074/0.136 m/s`；`ly=0.1` 步长仅约 1 cm，看起来像原地踏，需用更高速度演示
- 带载 0.5 kg 速度扫描（0.08）：`ly=0.3` 稳定，实际约 `0.059 m/s`，roll `-2.46°~+1.34°`；`ly=0.5` 稳定但姿态波动更大
- 带载 `ly=0.3` 的实际足端抬升约 `5.5~7.1 cm`（由 TF 中 base→foot 的 z 范围估算）
- 空载/带载对比（0.04 条件下）：
  - 空载最大 roll 约 1.5°
  - 带载最大 roll 约 5.9°
  - 最大 roll 主要出现在进入 Trot 的过渡瞬态
  - 释放时在约 69.5 s 观察到 IMU pitch 阶跃（间接证据）
- 数据 bag 保留在 `~/go2_ws/` 的 `go2_*` 目录，不在 Git 仓库中。

---

## 7. 演示步骤

1. 清理旧仿真；
2. 启动带载（或空载夹具）headless/GUI；
3. 另开键盘终端；
4. 按 `2`、`2`、`4` 进入 Trot；
5. 按 `W` 两次，低速前进；
6. 按 `Space` 停稳；
7. 执行 `/cargo/detach` 释放 cargo；
8. 观察 cargo 掉落、机器人保持站立。

---

## 8. 资源与许可

- 仿真器：Gazebo Harmonic
- 官方 Unitree 参考：`unitree_ros`（Go2 模型）、`unitree_guide`（FSM/步态参考）、`unitree_mujoco`（MuJoCo 官方仿真参考）
- 实际使用的 ROS 2/Gazebo Harmonic 社区栈：[`legubiao/quadruped_ros2_control`](https://github.com/legubiao/quadruped_ros2_control)（Apache-2.0），源码已放入 `src/quadruped_ros2_control`
- 上游 README 也提示：KDL 实现与原版有差异，控制器有时不稳定

---

## 9. 已知限制

- 本机是 WSL2 4 vCPU / 无 NVIDIA GPU；GUI + RViz + Gazebo 同时开会明显降低仿真实时因子
- 空载/带载 bag 仍是 `gait_height=0.04` 条件下录制；当前源码是 `0.08`
- B3.3 面试/答辩还需要准备；最终仿真演示视频已提交，见仓库根目录 README
- `/cargo/state` 当前没有可靠输出；释放以 `/cargo/detach` 和 Gazebo 日志/模型位姿为准
- 训练侧 A1–A4 是独立工作空间，见上级目录的工程文档

---

## 10. 文档

- [文件关系与工程梳理](docs/06_文件关系与工程梳理.md)
- [B3 运动控制附加题框架](docs/07_B3_运动控制附加题框架.md)
- [Go2 P0 技术路线](docs/08_Go2_P0_技术路线与决策.md)
- [P1 手动调试指南](docs/09_Go2_P1_手动调试指南.md)
- [P1 启动验证记录](docs/10_Go2_P1_启动验证记录.md)
- [Trot 稳定性排查](docs/11_Go2_P1_Trot稳定性排查.md)
- [B3.2 带载知识](docs/13_B3.2_带载运动知识.md)
- [B3.2 载荷夹具实现](docs/14_B3.2_载荷夹具实现说明.md)
- [B3.2 完整测试指引](docs/15_B3.2_完整测试指引.md)
- [B3.2 空载/带载对比](docs/16_B3.2_空载带载对比记录.md)
- [Gait Height 扫描](docs/17_Gait高度扫描_005_006.md)
- [提交与答辩检查清单](docs/18_B3_提交与答辩检查清单.md)
- [运动质量与自由度改进计划](docs/19_运动质量与自由度改进计划.md)
- [0.08 复测记录](docs/20_gait_height_008复测记录.md)
- [速度扫描与实际位移](docs/21_速度扫描与实际位移.md)
- [FreeStand 与 SwingTest 操作指南](docs/22_FreeStand与SwingTest操作指南.md)
- [前进左右晃动分析与下一步](docs/23_前进左右晃动分析与下一步.md)
- [FreeStand/SwingTest 测试记录](docs/24_FreeStand_SwingTest测试记录.md)
- [B3.3 答辩速查](docs/25_B3.3_答辩速查.md)
- [最终提交路线](docs/26_20261227_最终提交路线.md)
