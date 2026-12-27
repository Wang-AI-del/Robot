# Go2 P1 Trot 稳定性排查：左后腿塌陷

> 现象：进入 Trotting 后容易失去平衡，左后腿“陷下去”。  
> 背景：当前机器为 WSL 2、4 vCPU、7.8 GB 内存、无 NVIDIA GPU；Gazebo GUI + RViz 同时运行时，RTF 约 0.2，CPU 负载约 11.8。  
> 已确认：`2/2/4` 能从键盘收到，`/control_input` 有值；FixedStand 可以站起；问题主要出现在 Trotting。

---

## 0. 先给判断

**这不只是“硬件配置问题”。**

可能的因素有三类：

1. **步态控制器/参数本身的问题**（最可疑）；
2. **仿真模型/关节顺序/接触模型问题**；
3. **低 RTF/高 CPU 负载放大操作延迟和时序问题**。

证据：

- FixedStand 能稳定站起，说明 12 个关节、控制器和基本模型能工作；
- 上游 `unitree_guide_controller` README 明确提醒：KDL 实现与原版有差异，“sometimes very unstable”；
- 左后腿是**单侧特定腿**塌陷，不像是单纯 CPU 慢导致的随机抖动；更像 Trot 步态/IK/接触/关节参数问题；
- 但 GUI+RViz 把 RTF 压到约 0.2，确实会影响观察和命令时序，所以应先在 **headless** 下复现。

---

## 1. 先问清楚“陷下去”是什么现象

排查前先区分三种：

| 现象 | 可能方向 |
|---|---|
| `RL_foot` 穿过地板/陷入地面 | 接触模型、摩擦、碰撞参数、solver |
| `RL_thigh`/`RL_calf` 关节角度塌掉，脚没有正确支撑 | 控制器/IK/步态/PD 增益 |
| 整条左后腿明显折叠，机器人向一侧倒 | 步态相位、支撑腿分配、平衡控制 |

记录时注明：**是脚穿地，还是腿关节折叠，还是整个机身侧倒。**

---

## 2. 先做最小隔离实验（不要再直接高速跑）

### 2.1 清理并 headless 启动

```bash
~/go2_ws/scripts/clean_go2.sh
cd ~/go2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch b3_bringup go2_headless.launch.py
```

### 2.2 站立

另开终端跑 `keyboard_input`，按：

```text
2 → FIXEDDOWN
2 → FIXEDSTAND
```

等待日志：

```text
Switched from passive to fixed down
Switched from fixed down to fixed stand
```

记录 FixedStand 下 5 秒的关节状态/IMU。

### 2.3 只进入 Trotting，不发运动指令

按一次：

```text
4 → TROTTING
```

**不要按 W/S/A/D/J/L，不要转向。**  
观察 10 秒：

- 左后腿是否仍然塌？
- 是否在零速度原地 Trot 时就倒？
- 倒之前哪个关节先变？

### 2.4 如果原地 Trot 稳定，再低速前进

用 ROS topic 发低速指令（比键盘一次 0.05 好控制）：

```bash
ros2 topic pub -r 10 /control_input control_input_msgs/msg/Inputs \
  "{command: 4, lx: 0.0, ly: 0.1, rx: 0.0, ry: 0.0}"
```

观察 3 秒，停止：

```bash
ros2 topic pub --once /control_input control_input_msgs/msg/Inputs \
  "{command: 4, lx: 0.0, ly: 0.0, rx: 0.0, ry: 0.0}"
```

注意：**不要一开始就用 0.5 或 1.0**。先 `ly=0.1`，再 `0.2`。

---

## 3. 要收集的数据

### 3.1 关节状态

```bash
ros2 topic echo /joint_states --once
```

重点看：

- `FL_hip_joint` / `FL_thigh_joint` / `FL_calf_joint`
- `FR_...`、`RL_...`、`RR_...`
- 左后腿三个关节是否和其他腿差异很大；
- 是否有关节接近极限/速度突变。

更好的是录 bag：

```bash
ros2 bag record /joint_states /imu_sensor_broadcaster/imu /control_input
```

### 3.2 IMU/机身姿态

```bash
ros2 topic echo /imu_sensor_broadcaster/imu --once
```

看：

- roll/pitch 是否突然增大；
- 角速度是否振荡；
- 机身是否先倾斜再倒。

### 3.3 脚力（如果话题已桥接）

```bash
ros2 topic list | grep foot
```

如果能拿到 `FL_foot_force`/`RL_foot_force` 等，记录哪条腿先失去支撑。

### 3.4 日志

在启动终端看：

```text
Switched from ...
```

有没有另外的 error/warn，或关节接口报错。

---

## 4. 可能原因按优先级

### P0：这是控制器的已知风险

`unitree_guide_controller` 的 README 自己写：

> I used KDL for the kinematic and dynamic calculation, so the controller performance has difference with the original one (sometimes very unstable).

所以 Trot 不稳不是意外。先不要急着修改 `gazebo.yaml` 的一堆参数。

### P1：Trot 目标速度/步态参数不合适

`StateTrotting` 中：

- `gait_height_ = 0.08`
- `v_x_limit_ = [-0.4, 0.4]`
- `v_y_limit_ = [-0.3, 0.3]`
- `w_yaw_limit_ = [-0.5, 0.5]`
- 支撑/摆动 PD 参数是固定值

如果一进 Trot 就不稳，可能是步态高度、PD、KDL 动力学和仿真模型不匹配；如果只有 `ly=0.5` 时倒，才是速度过大。

### P2：左后腿的顺序/符号问题

检查：

- `joints` 顺序是否 `FR, FL, RR, RL`；
- `feet_names` 顺序是否一致；
- 左后腿三个关节在 `joint_states` 中是否正常；
- 是否是某一条腿的 IK/符号/相位不一致。

这类问题会表现为“某一条腿单独塌”，比单纯 CPU 慢更可疑。

### P3：CPU/RTF 放大了问题

当前 GUI+RViz 同时开时：

- WSL 4 vCPU；
- Gazebo server ~99%；
- Gazebo GUI ~98%；
- RViz ~55%；
- load average ~11.8；
- `/clock` 约 5 秒才推进 1.1 秒仿真时间（RTF≈0.2）。

这会让：

- 操作反馈慢；
- 观察到的运动不流畅；
- 时序/控制周期和真实时间脱节。

但**低 RTF 本身不会让一条特定腿更容易塌**；它更可能放大/暴露控制器问题。先用 headless 复现，再判断。

---

## 5. 下一步建议

1. **先 headless**，不带 GUI/RViz，重复：
   `FixedStand → Trot 零速度 → Trot ly=0.1`；
2. 记录左后腿是否在**零速度原地 Trot** 就塌；
3. 如果在零速度就塌：优先查 Trot 步态/IK/参数；
4. 如果零速度稳定、只有移动才塌：优先查速度/PD/平衡；
5. 暂时不要改 `gazebo.yaml` 的大量参数；一次只改一个变量；
6. 如果确认是 KDL 控制器本身不稳定，再考虑：
   - 调参（步态高度、PD、速度限制）；
   - 换更稳定的步态控制器/RL 策略；
   - 或切到官方 `unitree_mujoco` 做对比验证。

---

## 6. 结论

**左后腿塌陷大概率不是“电脑配置太差”这么简单。**  
CPU 低 RTF 主要影响操作时延和观察；单侧特定腿塌陷更像 Trot 控制器/IK/接触/参数问题。先在 headless 下做“零速度 Trot”隔离实验，再决定是调参还是换控制器。

---

## 7. 视频观察（2026-12-26）

视频：`手搓/微信视频2026-12-26_113741_286.mp4`（30 秒）。

帧序列观察：

- 0–6 秒：Go2 大体能站立，姿态基本正；
- 12 秒左右：进入 Trot 后机身开始向一侧倾斜；
- 18 秒左右：四肢支撑已经不均衡，身体明显倾斜；
- 24 秒左右：机器人已经侧倒；
- 29 秒：倒地状态。

这说明：

- 不是单纯“看不到运动”，而是 **Trot 阶段真的失衡并倒地**；
- 仿真卡顿是存在的（GUI + RViz 负载高），但倒地是控制/步态/接触问题，不能只归因于性能；
- 下一步仍然应该用 headless + 零速度 Trot 录 bag，确认倒地前哪个关节/哪条腿先异常。

---

## 8. C 终端 bag 初步分析（2026-12-26）

bag：`/home/wsn/go2_ws/go2_zero_trot`，录制时还在继续写。

检查结果：

- `/joint_states` 持续写入，说明控制器在发布，但关节位置在很长一段时间基本保持不变；
- IMU 的 roll 约 `-1.96° ~ +1.07°`，pitch 约 `-0.22° ~ +1.77°`，机身基本水平；
- 四腿站立时存在小幅不对称：`FL/RR thigh≈0.71/0.72`，`FR/RL thigh≈0.63/0.66`，但差异只有几度，不足以证明“按4前已经要倒”；
- 从 joint/IMU 数据里看不到进入 Trot 后应有的明显关节运动；
- `/control_input` 没录进去，原因是 C 终端没有 `source ~/go2_ws/install/setup.bash`，rosbag2 不认识 `control_input_msgs/msg/Inputs`。

结论：

- 这个 bag 基本是 **FixedStand 站立段**，不是 Trot 段；
- 从这份数据不能判定“按4之前就已失衡”；
- 它也没有证明左后腿在站立阶段就无力；
- 需要在正确 source 的新 bag 里，明确录到按 `4` 后的 Trot 段，再做判断。

录制命令要改成：

```bash
source /opt/ros/jazzy/setup.bash
source ~/go2_ws/install/setup.bash
ros2 bag record -o ~/go2_ws/go2_trot_test \
  --topics /control_input /joint_states /imu_sensor_broadcaster/imu
```

并且按完 `4`、观察 10 秒后，再按 `Ctrl+C` 正常结束，生成 metadata。

---

## 9. 新 bag `go2_trot_test` 分析（2026-12-26）

bag：`/home/wsn/go2_ws/go2_trot_test`，时长约 64 秒，已包含 `/control_input`、`/joint_states`、IMU。

### 9.1 控制输入时间线

| bag 内时间 | command | 说明 |
|---|---|---|
| 17.12 s | 4 | 第一次发 4 |
| 19.14 s | 4 | 第二次发 4 |
| 20.28 s | 2 | 发 2，回 FixedStand |
| 30.65 s | 4 | 第三次发 4 |

这些 `4` 和 `2` 的 `lx/ly/rx/ry` 都是 0。

### 9.2 关键发现

- 按 4 之前（0–17 秒）机器人是 FixedStand：roll≈-0.49°，pitch≈0.53°，机身基本水平；
- 进入 Trot 后，因为 `ly/lx/rx=0`，`StateTrotting::checkStepOrNot()` 返回 false，控制器保持 `STANCE_ALL`，**不会真正迈步**；
- 所以 30 秒之后的关节值只是略微调整后保持不变，不是真正的 Trot 步态；
- 这份 bag 仍然没有测到“有速度的 Trot”。

### 9.3 需要更正之前的实验建议

“零速度进入 Trotting”只能检查 Trot 状态下的站姿/保持，**不能检查 Trot 步态本身**。  
要真正触发步态，需要：

- `ly=0.1` 或更大（`invNormalize(0.1)` ≈ 0.04 m/s，超过 `checkStepOrNot` 的 0.03 阈值）；
- 或者键盘按 W 两次以上，让 `ly ≥ 0.1`；
- 不要用 `ly=0.05`，它对应约 0.02 m/s，可能仍不迈步。

### 9.4 下一步

1. 重新录一个 bag；
2. 先录 5 秒 FixedStand；
3. 按 4 进入 Trot；
4. 用键盘按 W 两次以上，或命令行发 `ly=0.1`；
5. 录 10 秒，观察左后腿和机身 roll/pitch；
6. 再按 Space 停止并录 5 秒。

---

## 10. 真正触发 Trot 的 bag：`go2_trot_001`（2026-12-26）

bag：`/home/wsn/go2_ws/go2_trot_001`，时长约 53.6 秒，已包含 `/control_input`、`/joint_states`、IMU。

### 10.1 控制输入时间线

| bag 内时间 | command | ly | 说明 |
|---|---|---|---|
| 7.45 s | 2 | 0 | 回 FixedStand |
| 21.27 s | 4 | 0 | 进入 Trot，但零速度，不迈步 |
| 35.41 s | 0 | 0.05 | 第一次 W，vx≈0.02，仍低于阈值 |
| 36.84 s | 0 | 0.10 | 第二次 W，vx≈0.04，真正开始迈步 |
| 47.11 s | 0 | 0 | Space 清零 |

### 10.2 结果

- 36.84 秒之前：roll 大约在 `-0.35° ~ +0.6°`，机身水平；没有倒；
- 36.84 秒开始真正迈步后：
  - 38 秒：roll 开始跳到约 `+3.5°`；
  - 40 秒：roll 约 `+32.5°`；
  - 42 秒：roll 约 `+31.8°`，随后继续恶化；
  - 48 秒：已经倒地，IMU 接近 ±180°。
- 所以这次终于录到了真正的 Trot 段，结论是：

> **按 `4` 之前和“零速度 Trot”阶段都没有明显问题；真正的问题是给 `ly=0.1`、开始迈步后，机器人在约 2 秒内出现快速 roll 失稳并倒地。**

### 10.3 左后腿能确认吗

- 从关节数据看，38–40 秒左后腿与对角腿的相位确实不同；
- 但在 40 秒左右整机 roll 已经 32°，所有腿都在补偿，无法仅凭关节位置判断“左后腿单独无力”；
- 要确认左后腿是否是起点，最好补录四个 foot force；目前 `/clock`、`/imu` 之外没有把 foot force 桥到 ROS。

### 10.4 下一步方向

1. 这是真实 Trot 步态失稳，不是按 4 之前的问题；
2. 先不要改大量参数；
3. 最值得试的单变量：
   - 先把 `gait_height_` 从 `0.08` 降到 `0.05` 或 `0.04`，重新测 `ly=0.1`；
   - 或把 Trot 的支撑/摆动 PD 增益逐项调整；
4. 如果要确认左后腿问题，把 `/FL_foot_force` 等桥接到 ROS 后再录一次；
5. 若调参仍然无法稳定，说明 `unitree_guide_controller` 的 KDL 移植版对 Go2 不合适，需要考虑更稳定的控制器（如 `ocs2_quadruped_controller` 或 RL 策略）。

---

## 11. 改 `gait_height_=0.04` 后的测试：`go2_trot_002`（2026-12-26）

bag：`/home/wsn/go2_ws/go2_trot_002`，时长约 84.8 秒。

### 11.1 控制输入时间线

| bag 内时间 | command / 输入 | 说明 |
|---|---|---|
| 13.54 s | 2 | Passive → FixedDown |
| 20.42 s | 2 | FixedDown → FixedStand |
| 36.86 s | 3 | FreeStand |
| 46.66 s | 2 | FreeStand → FixedStand |
| 56.50 s | 4 | FixedStand → Trotting，零速度 |
| 69.52 s | W，`ly=0.05` | 约 0.02 m/s，未充分迈步 |
| 71.10 s | W，`ly=0.10` | 约 0.04 m/s，真正 Trot |
| 72.86 s | W，`ly=0.15` | 继续加速 |

### 11.2 结果

- 实际非零速度 Trot 段（约 71–85 秒）：
  - roll 范围约 `-1.03° ~ +0.52°`；
  - pitch 约 `0.10° ~ 0.70°`；
  - 没有出现之前的 30° roll 发散，也没有倒地；
- 四条腿的关节在 Trot 段有周期性摆动，幅度相近；
- 说明之前把 `gait_height_` 从 `0.08` 降到 `0.04`，在这个测试里显著改善了稳定性。

### 11.3 当前结论

- **真正 Trot 已经开始能走**；
- 但这只验证了直行低速（约 `ly=0.15`）；
- 还需要继续测：
  - 更长时间直行；
  - 后退；
  - 转向；
  - 停止；
  - 重新启动复现；
  - 之后才是 B3.2 带载。
- 暂时保持 `gait_height_=0.04`，不要同时改其他参数；先确认可重复性。

---

## 12. 前进/后退/转向/停止测试：`go2_trot_003`（2026-12-26）

bag：`/home/wsn/go2_ws/go2_trot_003`，时长约 61.5 秒。

### 12.1 输入序列

| bag 内时间 | 输入 | 测试内容 |
|---|---|---|
| 8.39–10.54 s | `ly=0.20 → 0.25` | 前进 |
| 25.77–28.76 s | `ly=0.20 → 0.05 → 0` | 减速 |
| 29.46–41.22 s | `ly=-0.05` | 后退 |
| 41.80–42.91 s | `ly=0.05 → 0.15` | 再前进 |
| 45.09–48.13 s | `ly=0.15`，`rx=-0.05/-0.10` | 转向 |
| 55.57 s 后 | `ly=0`，`rx=0` | 停止 |

### 12.2 结果

- 全程没有倒地；
- 姿态范围：
  - roll：`-4.62° ~ +10.56°`；
  - pitch：`-1.33° ~ +1.45°`；
- 最大 roll `10.56°` 出现在约 43 秒的再加速阶段，随后收敛；
- 转向段 yaw 从约 `0.86°` 上升到 `5.03°` 以上，最后约 `4.79°`，说明转向指令生效；
- 停止后最终 roll≈`0.21°`、pitch≈`0.47°`，基本水平。
- 关节数据表明 Trot 段有周期性摆动，不是保持站姿。

### 12.3 结论

- 在 `gait_height_=0.04` 下，前进、后退、转向、停止都完成了测试；
- 没有出现 `gait_height_=0.08` 时的快速 roll 发散/倒地；
- 43 秒处仍有约 10° 的瞬时 roll，属于需要留意的瞬态，但目前能收敛；
- 仅凭这份 bag 没有 `/odom`/位移数据，不能精确给出前进/后退距离；转向可以由 yaw 证明。

P1 的基础运动测试基本通过，下一步可以进入 B3.2 带载；B3.3 答辩材料也要开始准备。

---

## 13. 重复测试：`go2_trot_004`（2026-12-26）

bag：`/home/wsn/go2_ws/go2_trot_004`，时长约 85.8 秒。

### 13.1 输入序列

| bag 内时间 | 输入 | 测试 |
|---|---|---|
| 13.77 s | 2 | 进入/回到低姿态相关状态 |
| 20.23 s | 4 | FixedStand → Trotting |
| 39.54–44.58 s | `ly=0.05 → 0.10 → 0.15 → 0.20` | 前进加速 |
| 48.20–52.13 s | `ly` 从 0.15 降到 0 | 减速 |
| 56.57–58.20 s | `ly=0.05 → 0.10` | 再前进 |
| 61.25–64.14 s | `ly=0.10`，`rx=-0.05/-0.10` | 转向 |
| 80.62 s 后 | 四轴清零 | 停止 |

### 13.2 结果

- roll 范围：`-3.99° ~ +1.73°`；
- pitch 范围：`-0.49° ~ +0.99°`；
- 最大 |roll| 约 `3.99°`，出现在约 47.8 秒加速阶段；
- 全程未倒地；
- yaw 从约 `3.97°` 变到约 `12.51°`，最终约 `10.54°`，说明转向生效；
- 最终 roll≈`0.26°`、pitch≈`0.57°`，基本水平。

### 13.3 结论

- 与 `go2_trot_003` 相比，姿态更稳；
- 重复测试没有复现早期 `gait_height_=0.08` 的 roll 发散；
- 可以认为 `gait_height_=0.04` 的修复是可重复的；
- 前进、转向、停止已重复验证；后退在 `003` 中已验证；
- P1 基础运动阶段可以关闭，进入 B3.2 带载与 B3.3 答辩材料。

---

## 14. `gait_height` 到底是什么

### 14.1 定义

`gait_height` 是 Trot 摆动相**抬脚高度**，单位是米（m）。

`GaitGenerator.cpp` 里摆动脚的 Z 方向目标：

```cpp
z = start_z + height * (1 - cos(2π * phase)) / 2
```

其中 `phase` 是摆动相进度：

```text
phase = 0     → z = start_z        （脚在地面）
phase = 0.5   → z = start_z + height （最高点）
phase = 1     → z = start_z        （脚落回地面）
```

所以：

- `gait_height_ = 0.08`：摆动脚最高抬起约 8 cm；
- `gait_height_ = 0.04`：摆动脚最高抬起约 4 cm。

它**不是机身高度**，也**不是腿长**；它只决定摆动脚离地多高。  
机身的站立高度主要由 `StateTrotting::enter()` 里的 `pcd_(2)` 和站立/下落姿态决定。

### 14.2 它会影响什么

1. **抬脚高度和离地间隙**；
2. **脚的 Z 方向速度和加速度**；
3. **落地冲击**；
4. **膝关节/髋关节的力矩需求**；
5. **对机身 roll/pitch 的扰动**；
6. **平衡控制器需要补偿的误差**。

在 GaitGenerator 里，垂直速度和加速度与 `gait_height` 成正比。按当前参数（周期 0.45 s、支撑比例 0.5，摆动时间约 0.225 s）估算：

```text
h=0.08：峰值脚速约 1.1 m/s，峰值加速度约 31 m/s²
h=0.04：峰值脚速约 0.56 m/s，峰值加速度约 15.6 m/s²
```

这些是**末端轨迹目标**，不是关节力矩本身，但可以说明：

> 抬得越高，摆动脚的速度/加速度越大，落地冲击和所需关节力矩越大。

### 14.3 为什么 0.04 可能就稳了

当前 `unitree_guide_controller` 的步态和 PD/KDL 参数并不是专门为本机 Go2 + 当前仿真调好的；上游 README 也提示 KDL 移植版“sometimes very unstable”。

`0.08` 时：

- 摆动脚抬得高；
- 落地时冲击大；
- 关节需要更大力矩/更快的响应；
- 低速度 Trot 时支撑腿少，机身更容易被摆动腿的反作用力矩带偏；
- 原来的 roll 会迅速放大到 30° 以上。

`0.04` 时：

- 抬脚高度减半；
- 脚速/加速度大约减半；
- 落地冲击更小；
- PD/IK 更容易跟上目标；
- 机身受到的扰动更小；
- 在 `go2_trot_003/004` 中，roll 不再发散，前进/后退/转向/停止都能保持直立。

所以 0.04 起作用的本质不是“把机身变矮”，而是：

> **降低摆动腿的垂直运动幅度，从而降低力矩需求、落地冲击和机身扰动，让当前这套控制器的动态平衡落在它能稳定的范围内。**

### 14.4 注意

- 0.04 是**实验验证有效的值**，不代表所有情况下都是最优；
- 0.05 没测过，也可以作为后续单变量对比；
- 再低虽然更稳，但脚可能擦地、离地间隙不足，爬坡/越障/带载时会碰到东西；
- 带载后惯性变大，0.04 是否仍够稳，要重新测试；
- 不要同时改 `gait_height` 和 PD 增益，否则无法判断是谁起的作用。







