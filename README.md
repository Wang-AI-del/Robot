# Robot — 算法组招新考核（A 公共考核 + B3 运动控制）

本仓库包含两部分：

- `training_ws/`：A 公共考核的 `training_control` 工程；
- `go2_ws/`：B3 运动控制方向（Go2）工程。

## 环境

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- 两个工作空间分开构建、分开启动

---

## A. 公共考核（training_ws）

### 构建与启动

```bash
cd training_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/local_setup.bash
```

启动底盘控制：

```bash
ros2 launch training_control control.launch.py gui:=true
```

启动 A4 吸盘吸取流程：

```bash
ros2 launch training_control pickup.launch.py gui:=true
```

A2 键盘控制：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true \
  -p frame_id:=base_footprint \
  -p use_sim_time:=true \
  -r cmd_vel:=/diff_drive_controller/cmd_vel
```

### 功能包职责

| 包 | 职责 |
|---|---|
| `training_bringup` | 启动 Gazebo 场地和机器人模型 |
| `training_control` | 接入 ros2_control、四轮差速控制、机械臂控制、吸盘吸取状态机 |
| `training_description` | 四轮底盘、机械臂和吸盘模型 |
| `training_sim` | 场地、栅格地图、物资块与放置区 |

A1–A4 的更详细说明见：

- `training_ws/README.md`
- `training_ws/src/training_control/README.md`

### A 部分实现内容

- A1：`training_control` 功能包、`ros2_control` wrapper xacro、控制配置和启动入口；
- A2：四轮差速 `diff_drive_controller`，使用 `TwistStamped`，提供轮组状态与里程计；
- A3：机械臂关节轨迹控制；
- A4：吸盘吸取物资块状态机：`APPROACH → PICK → SUCTION_ON → WAIT_SEALED → LIFT`；
- 具体参数和验证见 `training_ws/src/training_control/README.md`。

---

## B3. Go2 运动控制（go2_ws）

### 构建

```bash
cd go2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select \
  go2_description control_input_msgs controller_common keyboard_input \
  gz_quadruped_hardware unitree_guide_controller gz_quadruped_playground b3_bringup
source install/setup.bash
```

### 启动

空载：

```bash
ros2 launch b3_bringup go2_headless.launch.py \
  gui:=false payload:=false cargo:=false
```

带载：

```bash
ros2 launch b3_bringup go2_headless.launch.py \
  gui:=false payload:=true cargo:=true
```

键盘：

```bash
ros2 run keyboard_input keyboard_input
```

FSM：

```text
初始 Passive
2 → FixedDown
2 → FixedStand
4 → Trotting
```

移动：

- `W/S`：前进/后退；
- `A/D`：左右；
- `J/L`：转向；
- `Space`：速度清零。

### 功能包职责

| 包 | 职责 |
|---|---|
| `b3_bringup` | 自己的启动包装、载荷夹具、cargo、目标区域 |
| `quadruped_ros2_control` | 社区 ROS 2/Gazebo 四足栈：Go2 模型、FSM、步态、硬件接口 |
| `unitree_guide_controller` | FSM、Trot、平衡、IK、PD |
| `control_input_msgs` | `/control_input` 自定义消息 |
| `keyboard_input` | 键盘输入到 `/control_input` |
| `gz_quadruped_hardware` | ROS 2 control 到 Gazebo 的硬件插件 |

### B3.2 带载和释放

- 后置简易货架式夹具，质量约 0.12 kg；
- cargo：0.5 kg；
- cargo 通过 Gazebo `DetachableJoint` 挂到夹具上；
- 停稳后释放：

```bash
ros2 topic pub --once /cargo/detach std_msgs/msg/Empty "{}"
```

目标区域：

```bash
ros2 run ros_gz_sim create \
  -name target_area \
  -file ~/go2_ws/install/b3_bringup/share/b3_bringup/models/target_area.sdf \
  -x 0.4 -y 0 -z 0.005
```

目标区域是 0.9 m × 0.9 m 的绿色可视区域，中心在 `(0.4, 0)`，无碰撞。

### B3 当前结果与局限

- `gait_height=0.08`；
- 空载/带载低速 Trot、前进、停止、释放均已验证；
- 0.04 条件下空载/带载最大 roll 约 1.5°/5.9°，最大 roll 出现在进入 Trot 的过渡段；
- 0.08、带载、ly=0.35 时实测 roll 峰峰值约 1.7°；
- 左右晃问题没有可靠改善，最终保留稳定基线；
- B3.2 空载/带载对比数据是 0.04 条件下录制的，最终代码为 0.08；
- SwingTest 试过，但在大幅度单腿运动下翻倒，未作为最终演示动作；
- FreeStand 单轴测试稳定：height +3.2 cm、pitch +4.72°、roll -5.90°、yaw -6.61°。

更多设计、测试和调试记录见 `go2_ws/docs/`。

---

## 演示步骤

> A 公共考核和 B3 Go2 是独立工作空间，分别构建、分别启动，不要同时运行两套仿真。

### A2：底盘控制

1. 按上面的命令构建 `training_ws`，启动：

```bash
ros2 launch training_control control.launch.py gui:=true
```

2. 另开终端，运行上面的官方 `teleop_twist_keyboard` 命令。
3. 按键演示：
   - `i` 多次：前进；
   - `,` 多次：后退；
   - `j` / `l`：左转 / 右转；
   - `k`：停车。
4. 另开终端查看轮组关节状态和里程计：

```bash
ros2 topic echo /joint_states --once
ros2 topic echo /diff_drive_controller/odom --once
```

5. 停止发布速度指令，等待超过 `cmd_vel_timeout = 0.5 s`，确认 `/diff_drive_controller/odom` 的 twist 归零。

### A3：机械臂轨迹

在 `control.launch.py` 运行的情况下，另开终端发送接近和抬升轨迹：

```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [arm_1_joint, arm_2_joint, arm_3_joint, arm_4_joint], points: [{positions: [0.0, 0.626, -0.714, 1.659], time_from_start: {sec: 2, nanosec: 0}}]}}"

ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [arm_1_joint, arm_2_joint, arm_3_joint, arm_4_joint], points: [{positions: [0.0, 0.684, -0.982, 1.869], time_from_start: {sec: 2, nanosec: 0}}]}}"
```

确认两个 action 都返回 `SUCCEEDED`，并查看 `/joint_states` 中的四个臂关节。

### A4：吸盘吸取

停掉 A2/A3 的 `control.launch.py`，启动固定抓取工位和自写 `pickup_node`：

```bash
ros2 launch training_control pickup.launch.py gui:=true
```

观察日志：

```text
state -> APPROACH
state -> PICK
state -> SUCTION_ON
state -> WAIT_SEALED
suction sealed: true
state -> LIFT
state -> DONE
pickup sequence complete
```

同时观察 Gazebo 中物资块被吸住并离开地面。`/suction/set` 的服务返回只表示开关请求已收到，吸附状态以 `/suction/sealed` 为准。

### B3.1：Go2 站立、前进、转向、停止

按上面的 B3 命令构建并启动 Go2，另开终端运行 `keyboard_input`：

```text
2 → FixedDown
2 → FixedStand
4 → Trotting
```

然后按 `W/S` 前进/后退、`A/D` 左右、`J/L` 转向、`Space` 清零。另开终端查看关节和 IMU：

```bash
ros2 topic echo /joint_states --once
ros2 topic echo /imu_sensor_broadcaster/imu --once
```

### B3.2：Go2 带载移动与释放

使用带载启动参数（或先按上文创建 `target_area`）：

```bash
ros2 launch b3_bringup go2_headless.launch.py \
  gui:=false payload:=true cargo:=true
```

进入 Trot 后低速移动到目标区域，先停稳，再释放：

```bash
ros2 topic pub --once /cargo/detach std_msgs/msg/Empty "{}"
```

观察 cargo 掉落，机器人保持站立。

---

## 仿真演示视频

视频作为 GitHub Release 附件提交（未放入 Git 树，避免大文件限制）。

### A2–A4 基础题视频

- Release 页面：https://github.com/Wang-AI-del/Robot/releases/tag/v1.1
- A2 底盘控制（teleop、轮组关节状态）：https://github.com/Wang-AI-del/Robot/releases/download/v1.1/a2_control.mp4
- A2 里程计补充：https://github.com/Wang-AI-del/Robot/releases/download/v1.1/a2_odom.mp4
- A3 机械臂（approach / lift）：https://github.com/Wang-AI-del/Robot/releases/download/v1.1/a3_arm.mp4
- A4 吸取流程（状态机 / 密封反馈 / LIFT）：https://github.com/Wang-AI-del/Robot/releases/download/v1.1/a4_pickup.mp4
- A4 最终悬空保持补充：https://github.com/Wang-AI-del/Robot/releases/download/v1.1/a4_held.mp4

### B3 Go2 视频

- Release 页面：https://github.com/Wang-AI-del/Robot/releases/tag/v1.0
- 带载视频：https://github.com/Wang-AI-del/Robot/releases/download/v1.0/go2_loaded_demo.mp4
- 空载视频：https://github.com/Wang-AI-del/Robot/releases/download/v1.0/go2_empty_demo.mp4

## 资源与第三方代码

- A 公共考核：考核方发放的 `training_ws`、机器人/场地/物资块资源；
- B3：使用社区栈 [`legubiao/quadruped_ros2_control`](https://github.com/legubiao/quadruped_ros2_control)（Apache-2.0）；
- 官方 Unitree 参考：`unitree_ros`、`unitree_guide`、`unitree_mujoco`；
- Gazebo Harmonic、ROS 2 Jazzy、ros2_control；
- `training_control`、`b3_bringup`、载荷夹具、目标区域、步态调试和测试文档为项目自己的实现/整理。
