# training_control

`training_control` 负责把 `training_ws` 的机器人模型接入 `ros2_control`，包含 A2 底盘控制、A3 机械臂轨迹控制和 A4 吸盘吸取状态机，并提供启动入口。

## 构建

```bash
cd training_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/local_setup.bash
```

## 启动仿真与控制

```bash
ros2 launch training_control control.launch.py gui:=true
```

无图形界面：

```bash
ros2 launch training_control control.launch.py gui:=false
```

## 键盘控制底盘

另开一个终端：

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/local_setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true \
  -p frame_id:=base_footprint \
  -p use_sim_time:=true \
  -r cmd_vel:=/diff_drive_controller/cmd_vel
```

按键：

- `i` 前进
- `,` 后退
- `j` 左转
- `l` 右转
- `k` 停车
- `q/z` 调整最大速度

## 为什么需要这些参数

Jazzy 的 `diff_drive_controller` 订阅的是：

- 话题：`/diff_drive_controller/cmd_vel`
- 类型：`geometry_msgs/msg/TwistStamped`

而 `teleop_twist_keyboard` 默认发布：

- 话题：`/cmd_vel`
- 类型：`geometry_msgs/msg/Twist`

所以必须：

1. `stamped:=true`：让 teleop 发 `TwistStamped`；
2. `-r cmd_vel:=/diff_drive_controller/cmd_vel`：把话题重映射到控制器；
3. `use_sim_time:=true`：时间戳跟随 Gazebo 的 `/clock`。

## 参数

`config/controllers.yaml`：

- `wheel_radius: 0.07`，来自 `platform.xacro` 的 `wheel_radius`；
- `wheel_separation: 0.30`，等于左右轮 `wheel_y=0.15` 的两倍；
- `cmd_vel_timeout: 0.5`：0.5 秒没有新指令自动停车；
- `enable_odom_tf: true`：发布 `odom -> base_footprint`。

## 检查

```bash
ros2 control list_controllers
ros2 topic info /diff_drive_controller/cmd_vel -v
ros2 topic echo /diff_drive_controller/odom --once
ros2 topic echo /joint_states --once
```

正常状态：

- `joint_state_broadcaster` active
- `diff_drive_controller` active
- `/diff_drive_controller/cmd_vel` 是 `TwistStamped`
- `/diff_drive_controller/odom` 有位置/速度
- `/joint_states` 有四个轮子的位置/速度

## 不用键盘时的测试

```bash
ros2 topic pub -r 10 /diff_drive_controller/cmd_vel \
  geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_footprint}, twist: {linear: {x: 0.2}, angular: {z: 0.0}}}"
```

观察 `/diff_drive_controller/odom` 的 `x` 是否增加。

## A4 吸盘吸取

启动完整 A4 流程（自动接近 -> 吸取 -> 等待密封 -> 抬升）：

```bash
ros2 launch training_control pickup.launch.py gui:=true
```

无图形界面：

```bash
ros2 launch training_control pickup.launch.py gui:=false
```

状态机：

```text
WAIT_READY -> APPROACH -> PICK -> SUCTION_ON -> WAIT_SEALED -> LIFT -> DONE
                              timeout/failure -> FAILED -> release suction
```

参数在 `config/pickup_poses.yaml`，三组关节角由 FK 验证：

- `approach_joints`: 末端在物资块上方约 10 cm；
- `pick_joints`: 末端在物资块顶面上方约 5 mm；
- `lift_joints`: 抬升到块底面离地约 2 cm；
- `release_at_end`: 默认 false，只吸起并保持；设为 true 时抬升后释放。

校验 FK：

```bash
python3 src/training_control/tools/fk_check.py
```

正常日志应出现：

```text
state -> APPROACH
state -> PICK
state -> SUCTION_ON
state -> WAIT_SEALED
suction sealed: true
state -> LIFT
state -> DONE
```

> 目前只做 A4 的成功路径与基础失败处理；不包含自动寻路、视觉定位、放下后的回撤。
