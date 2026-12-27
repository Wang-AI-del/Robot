# 24 FreeStand 与 SwingTest 测试记录

> 日期：2026-12-26  
> 平台：WSL2 Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic  
> 工作空间：`/home/wsn/go2_ws`  
> 仿真条件：空载 `payload:=false cargo:=false`，无图像 `gui:=false`  
> 源码状态：**本轮只做测试，没有修改任何控制器源码，`src/quadruped_ros2_control` 未改动；没有改 README，没有 Git 提交。**  
> 参数背景：`gait_height=0.08`；`gait period=0.55` 是主 agent 的临时实验值，FreeStand/SwingTest 不依赖它，本轮保持不动。  
> 协调：主 agent 同期在跑左右晃动实验；本轮只在仿真空闲时启动，每次 launch 前后都执行了 `~/go2_ws/scripts/clean_go2.sh`。

---

## 0. 结论摘要

| 测试项 | 结果 | 数据 |
|---|---|---|
| FreeStand headless | **完成**，4 个单轴全部稳定、无翻倒 | `go2_freestand_20261226_2220` |
| SwingTest headless | **部分完成/失败**：进入后先测 z 轴 `ry=0.2`，机身翻倒；x、y 轴未执行 | `go2_swingtest_20261226_2222` |
| 带图像/GUI 采集 | **未完成**（原因见第 7 节） | 无 |

FreeStand 实测幅度（单轴，以小幅度 0.3 输入）：

- 高度 `ry=+0.3`：机身 z **+3.21 cm**；
- pitch `ly=+0.3`：pitch **+4.72°**；
- roll `lx=-0.3`：roll **-5.90°**；
- yaw `rx=+0.3`：yaw **-6.61°**（注意：rx 正输入对应 odom 负 yaw，见第 6 节）。

SwingTest 进入后、执行任何轴之前就已经有 `roll=2.29°, pitch=1.41°, yaw=-2.82°` 的初始倾斜；再给 z 轴 `ry=0.2`（理论抬脚约 +4 cm）后约 2 s（仿真时间）内快速翻倒，最终 `roll≈92°, z≈0.162 m`，**未自行恢复**。未继续尝试 x/y 轴。

---

## 1. 测试条件、命令与采集方法

### 1.1 启动

终端 A（实际由自动化后台启动）：

```bash
~/go2_ws/scripts/clean_go2.sh
cd ~/go2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch b3_bringup go2_headless.launch.py payload:=false cargo:=false
```

- 每段测试都是一次全新的 headless launch；上一段的 bag 用 `kill -TERM <bagpid>` 结束，然后 `clean_go2.sh`。
- 没有同时运行两个 Go2 仿真；SwingTest 启动前确认 FreeStand 的进程已清理完。
- 实测仿真 RTF：FreeStand 约 **0.462**，SwingTest 约 **0.470**。模式切换等待均以日志和仿真时间为主，不使用固定 wall-clock 秒数硬等。

### 1.2 模式命令

通过 `/control_input`（`control_input_msgs/msg/Inputs`）发送：

```bash
ros2 topic pub --once /control_input control_input_msgs/msg/Inputs \
  "{command: 2, lx: 0.0, ly: 0.0, rx: 0.0, ry: 0.0}"
```

- Passive → FixedDown：发一次 `command=2`，等日志 `Switched from passive to fixed down`。
- FixedDown → FixedStand：再发一次 `command=2`，等日志 `Switched from fixed down to fixed stand`。
- FixedStand 只有在 `percent_ >= 1.5`（控制器 200 Hz 下约 1.8 s 仿真时间）之后才接受 `3`/`5`；本测试在进入 FixedStand 后额外等了 2.6 s 仿真时间。
- FreeStand：从 FixedStand 发 `command=3`，等 `Switched from fixed stand to free stand`。
- SwingTest：从 FixedStand 发 `command=5`，等 `Switched from fixed stand to swing test`。
- 退出：先清零，再发 `command=2`；如果翻倒/失败，最后再发 `command=1` 回 Passive。
- 所有命令都是 **`--once` 单次发布**，没有使用 `--times 3`。只有 FSM 切换在等不到日志时才重发同一条 `--once`；轴命令带有效果校验，必要时重发同一条（轴命令的 `command` 保持 0，重发同一条不会多切状态）。

### 1.3 数据采集

Rosbag 主题（与任务要求一致）：

```text
/control_input
/joint_states
/imu_sensor_broadcaster/imu
/odom
/tf
/tf_static
```

- bag 在 launch **之前**启动，并加 `--include-unpublished-topics`，保证启动前就订阅全部六个主题；`/tf_static` 通过 QoS override 使用 `reliability: reliable`、`durability: transient_local`、`history: keep_last`、`depth: 100`，因此能收到 latched 静态 TF。
- 除 bag 外，测试驱动还实时采样：
  - `/odom`：位置 z、四元数、roll/pitch/yaw；
  - `/imu_sensor_broadcaster/imu`：姿态、角速度、线加速度；
  - `/tf`：用 `tf2_ros` Buffer 查询 `base → FR_foot/FL_foot/RR_foot/RL_foot`，写入 CSV 与各轴前后快照。
- 数值分析使用实时 CSV/快照（与 bag 同源），bag 用于回放和留档。
- roll/pitch/yaw 由四元数按 ZYX 顺序计算，弧度换算为度。下文的“窗口”定义为：**轴命令发出的时刻 → 清零命令发出的时刻**；翻倒中止时窗口延伸到数据结束。
- 测试脚本、原始 CSV/快照/日志保存在 `/home/wsn/go2_ws/freestand_swingtest_data/`。

### 1.4 安全阈值

- 每个快照判定“稳定”的条件：`|roll| < 20°` 且 `|pitch| < 20°` 且 `z > 0.12 m`。
- 轴命令后如判定不稳定，立即清零并退出到 FixedStand，再发 Passive。
- 轴命令还会核对“是否真的产生了预期方向的变化”（例如 height 的 Δz、pitch 的 Δpitch、SwingTest 的 FR 足端位移），以避免 DDS 丢命令但脚本无感知。

---

## 2. FreeStand 无图像采集

### 2.1 模式切换日志

`go2_freestand_20261226_2220` 的 launch 日志关键行（控制台时间，CST）：

```text
22:19:16.573  [unitree_guide_controller]: Switched from passive to fixed down
22:19:20.763  [unitree_guide_controller]: Switched from fixed down to fixed stand
22:19:27.292  [unitree_guide_controller]: Switched from fixed stand to free stand
22:21:44.736  [unitree_guide_controller]: Switched from free stand to fixed stand
```

进入/退出都出现了预期日志。最后退出到 FixedStand 后，最终快照为 `z=0.3430 m`、`roll=-0.00°, pitch=-0.05°, yaw=-0.01°`，没有翻倒。

### 2.2 每个轴的前后 /odom 结果

FreeStand 进入时（所有轴为 0）姿态：`z=0.3370 m`，`roll=0.00°, pitch=-0.30°, yaw=0.03°`。FixedStand 参考快照：`z=0.3418 m`，`roll=0.00°, pitch=-0.10°, yaw=0.03°`。

**位置与 RPY：**

| 轴（单轴输入） | z 前 → 后 (m) | Δz (m) | RPY 前 (°) | RPY 后 (°) | 判定 |
|---|---|---:|---|---|---|
| 高度 `ry=+0.3` | 0.3370 → 0.3691 | **+0.0321** | (0.00, -0.30, 0.03) | (0.00, -0.23, 0.03) | 稳定、无倒 |
| pitch `ly=+0.3` | 0.3370 → 0.3373 | +0.0003 | (0.00, -0.37, 0.03) | (0.00, **+4.35**, 0.03) | 稳定、无倒 |
| roll `lx=-0.3` | 0.3369 → 0.3369 | -0.0000 | (0.00, -0.14, 0.03) | (**-5.90**, -0.19, 0.09) | 稳定、无倒 |
| yaw `rx=+0.3` | 0.3368 → 0.3369 | +0.0001 | (-0.20, -0.20, 0.01) | (0.38, -0.13, **-6.60**) | 稳定、无倒 |

**四元数（x, y, z, w）：**

| 轴 | 前四元数 | 后四元数 |
|---|---|---|
| 高度 `ry=+0.3` | (0.00002, -0.00262, 0.00028, 1.00000) | (0.00002, -0.00201, 0.00028, 0.99999) |
| pitch `ly=+0.3` | (0.00002, -0.00321, 0.00029, 0.99999) | (0.00001, 0.03792, 0.00028, 0.99928) |
| roll `lx=-0.3` | (0.00002, -0.00122, 0.00028, 1.00000) | (-0.05149, -0.00167, 0.00071, 0.99867) |
| yaw `rx=+0.3` | (-0.00173, -0.00171, 0.00005, 1.00000) | (0.00325, -0.00132, -0.05760, 0.99833) |

说明：

- pitch/roll/yaw 的实际变化方向与命令符号一致（yaw 采用控制器内部 `RPY(row, pitch, -yaw)`，所以 rx 正输入表现为 odom yaw 负向，详见第 6 节）。
- 四元数分量没有归一化到打印精度以上，变化与 RPY 一致。

### 2.3 稳定性窗口与清零恢复

“窗口”指 apply → zero 之间。对应 IMU 数据的最大角速度模长也在该窗口内统计。

| 轴 | 窗口 z 范围 (m) | 窗口 roll 范围 (°) | 窗口 pitch 范围 (°) | max |ω| (rad/s) | 清零后 z / RPY (°) |
|---|---|---|---|---:|---|
| 高度 | 0.3390–0.3691 | 0.00–0.00 | -0.64–0.03 | 0.415 | 0.3370 / (0.00, -0.37, 0.03) |
| pitch | 0.3370–0.3374 | 0.00–0.00 | 0.80–4.35 | 1.090 | 0.3369 / (0.00, -0.14, 0.03) |
| roll | 0.3367–0.3369 | -5.90–-0.59 | -0.19–-0.18 | 1.317 | 0.3368 / (-0.20, -0.20, 0.01) |
| yaw | 0.3368–0.3373 | -0.04–0.51 | -0.13–-0.07 | 1.255 | 0.3373 / (-0.07, -0.10, 0.10) |

- 四个轴清零后都回到接近起点的姿态和高度；下一轴开始前没有再出现持续倾斜。
- FreeStand 全过程中 roll 最大仅约 **-5.9°**，pitch 最大约 **+4.35°**，z 最小约 **0.3367 m**；没有倒地。
- IMU 姿态与 odom 姿态在快照点上一致（差异通常 < 0.01°）；IMU 角速度最大 1.32 rad/s 出现在 roll 阶跃/清零过程中，随后衰减。
- 注意：整个 bag 的 `/odom z` 最小值为 **0.0678 m**，那是启动阶段机器人尚未站立时的姿态，不是 FreeStand 测试中的翻倒。FreeStand 测试窗口内 z 始终 > 0.33 m。

### 2.4 bag 信息

`/home/wsn/go2_ws/go2_freestand_20261226_2220/`

- 文件：`go2_freestand_20261226_2220_0.mcap`
- 大小：**144.3 MiB**（151,298,197 bytes）
- 时长：**176.39 s**（bag 从 launch 前开始录，包含启动/待机）
- 消息总数：**208,479**
- 主题计数：

| 主题 | 条数 |
|---|---:|
| `/control_input` | 13 |
| `/joint_states` | 68,375 |
| `/imu_sensor_broadcaster/imu` | 67,735 |
| `/odom` | 3,687 |
| `/tf` | 68,667 |
| `/tf_static` | 2 |

- `/control_input` 的 13 条正好对应本轮 13 次实际命令：2（FixedDown）、2（FixedStand）、3（FreeStand）、4 组轴命令的 apply+zero（8 条）、all-zero、2（回 FixedStand）。
- rosbag2 在停止时提示 `Number of messages lost on the transport layer: 100`（占 208,479 条的约 0.05%）。实时 CSV/快照连续可用，报告中的数值均来自实时采样，不依赖这 100 条；bag 中六个主题仍然齐全。
- 驱动退出码：**0**。

---

## 3. SwingTest 无图像采集

### 3.1 进入与翻倒日志

`go2_swingtest_20261226_2222` 的 launch 日志关键行：

```text
22:22:38.365  [unitree_guide_controller]: Switched from passive to fixed down
22:22:42.467  [unitree_guide_controller]: Switched from fixed down to fixed stand
22:22:50.863  [unitree_guide_controller]: Switched from fixed stand to swing test
22:23:32.536  [unitree_guide_controller]: Switched from swing test to fixed stand
22:23:38.702  [unitree_guide_controller]: Switched from fixed stand to passive
```

最后两条是安全退出：翻倒后先回 FixedStand，再发 `command=1` 回 Passive。

### 3.2 进入 SwingTest 但尚未施加轴命令时的状态

| 快照 | z (m) | RPY (°) | 四元数 (x, y, z, w) |
|---|---:|---|---|
| FixedStand | 0.3406 | (0.00, -0.15, 0.03) | (0.00001, -0.00133, 0.00028, 1.00000) |
| 进入 SwingTest 后（轴尚未动） | 0.3339 | (**2.29, 1.41, -2.82**) | (0.02028, 0.01178, -0.02486, 0.99942) |

仅仅是进入 SwingTest、所有轴为 0，机身就已经出现约 2.3° roll、1.4° pitch、-2.8° yaw；z 下降约 6.7 mm。这个姿态在施加 z 轴命令前已持续约 2 s 仿真时间。

### 3.3 z 轴 `ry=0.2` 的结果

控制器代码中 SwingTest 的 z 范围是 `_zMin=-0.05, _zMax=0.20`，`ry=0.2` 的理论目标约为 `fr_init.z + 4 cm`。

**前/后 /odom：**

| 时刻 | z (m) | RPY (°) | 四元数 (x, y, z, w) |
|---|---:|---|---|
| 命令前（即进入 SwingTest 后） | 0.3339 | (2.29, 1.41, -2.82) | (0.02028, 0.01178, -0.02486, 0.99942) |
| apply 后约 5 s 仿真时间 | **0.1620** | (**92.29**, 0.00, **30.75**) | (0.69531, 0.19120, 0.18370, 0.66802) |

**判定：不稳定，翻倒（侧翻约 92°）。** z 从 0.3339 m 跌到 0.1620 m；roll 从 2.29° 迅速增大到 92.29°。

**翻倒过程关键点（仿真时间，来自实时 TF/odom 采样）：**

| 仿真时间 (s) | odom z (m) | roll (°) | pitch (°) | yaw (°) | FR_foot z (相对 base, m) | 说明 |
|---:|---:|---:|---:|---:|---:|---|
| 17.514 | 0.3331 | 2.66 | 1.64 | -2.91 | -0.3006 | z 轴命令刚发出 |
| 18.000 | 0.3327 | 4.26 | 3.09 | -2.83 | -0.2913 | 开始抬脚，机身开始倾 |
| 18.505 | 0.3279 | **10.66** | 8.77 | -1.76 | **-0.2571** | 抬脚约 4–4.6 cm，但 roll 已 >10° |
| 19.013 | 0.2351 | **42.70** | 26.78 | 11.37 | -0.1519 | z 明显下降，快速侧翻 |
| 19.521 | 0.1659 | **95.98** | -0.65 | 29.18 | -0.2114 | 翻倒，z≈0.166 |
| 20.027 | 0.1620 | 92.14 | 0.00 | 30.75 | -0.2489 | 侧躺稳定 |

- 抬脚指令是生效的：FR 足端相对 base 的 z 从约 **-0.303 m** 抬到约 **-0.257 m**（约 **+4.6 cm**），与 `ry=0.2` 理论 +4 cm 接近。
- 但机身没有保持水平：从 apply 到 roll>10° 只用了约 **1.05 s 仿真时间**；到 z<0.25 m 约 **1.5 s**；roll>45° 约 **1.6 s**；约 2 s 内已翻倒。
- IMU 翻倒后快照：`roll=92.29°, pitch=0.15°, yaw=30.76°`，角速度 `(0, 0, -2.677) rad/s`，线加速度 `(-0.17, 9.70, -0.31) m/s²`；z 方向重力分量转移到 y 轴，符合侧翻。窗口内 IMU 最大角速度模长约 **3.891 rad/s**。
- 翻倒后最终快照（退回 FixedStand 之后）：`z=0.1620 m`，`roll≈89.74°`，仍躺在地上；随后发 `command=1` 回 Passive。没有恢复站立。

### 3.4 足端范围

**FR_foot 相对 base（tf2_ros，`base → FR_foot`）：**

翻倒中止后，z 轴窗口（apply → 数据结束，包含整个翻倒过程）内：

| 方向 | 最小值 (m) | 最大值 (m) | 范围 (m) |
|---|---:|---:|---:|
| x | 0.1332 | 0.2216 | 0.0884 |
| y | -0.1549 | 0.1835 | 0.3384 |
| z | -0.3510 | -0.1448 | 0.2062 |

**重要说明：** 这些是整个失败窗口（含翻倒）的范围，不是一段平稳的单轴摆腿范围。翻倒前，FR 足端 z 只上升到约 -0.257 m（+4.6 cm）机身就已失稳；之后脚随身体翻滚，x/y/z 的大范围主要来自翻倒。由于 z 轴翻倒，**x、y 两个轴没有执行，无法给出它们的 FR 足端范围**。

**其他三只脚 z（相对 base）：**

- 翻倒前（约到 sim 18.5 s、roll≈10.7° 时），三只支撑脚 z 变化均在约 2 mm 内；例如 FL ≈ -0.3159 → -0.3169 m、RR ≈ -0.3118 → -0.3134 m、RL ≈ -0.3251 → -0.3253 m，**在翻倒前基本不变**。
- 整个失败窗口（含翻倒）的 z 极差：FL **0.0795 m**、RR **0.0862 m**、RL **0.0793 m**。这些大范围是机身翻转时相对 base 的脚位置变化，不代表正常站立支撑时的漂移。
- 因 x/y 轴未执行，无法评价 SwingTest 在 x/y 单轴下其他三足 z 是否稳定。

### 3.5 bag 信息

`/home/wsn/go2_ws/go2_swingtest_20261226_2222/`

- 文件：`go2_swingtest_20261226_2222_0.mcap`
- 大小：**63.5 MiB**（66,532,257 bytes）
- 时长：**94.49 s**
- 消息总数：**91,483**
- 主题计数：

| 主题 | 条数 |
|---|---:|
| `/control_input` | 8 |
| `/joint_states` | 30,181 |
| `/imu_sensor_broadcaster/imu` | 29,437 |
| `/odom` | 1,629 |
| `/tf` | 30,226 |
| `/tf_static` | 2 |

- `/control_input` 的 8 条对应：2（FixedDown）、2（FixedStand）、5（SwingTest）、`z=0.2`（apply）、safety zero、all-zero、2（回 FixedStand）、1（Passive）。
- 驱动退出码：**2**（自动化检测到不稳定并中止；这不是测试脚本崩溃，bag 正常用 SIGTERM 收尾）。
- 安全动作：`safety_zero_after_unstable` → `back_to_fixed_stand` → `safety_passive_final`。

---

## 4. 稳定性汇总

| 动作 | 指令 | 实测峰值/结果 | 结论 |
|---|---|---|---|
| FreeStand 高度 | `ry=+0.3` | Δz=+3.21 cm，roll=pitch≈0 | **稳定** |
| FreeStand pitch | `ly=+0.3` | pitch 0.9°→4.35°，z 变化 0.3 mm | **稳定** |
| FreeStand roll | `lx=-0.3` | roll 0°→-5.90°，z 变化 ≈0 | **稳定** |
| FreeStand yaw | `rx=+0.3` | yaw 0°→-6.60°，z 变化 0.1 mm | **稳定** |
| SwingTest 进入（零轴） | `command=5` | roll=2.29°, pitch=1.41°, yaw=-2.82° | 进入即有小倾斜；未长时间验证零轴稳定性 |
| SwingTest FR z 抬脚 | `ry=+0.2` | FR 足端约 +4.6 cm，但约 2 s 内 roll→92°，z→0.162 m | **不稳定，翻倒** |
| SwingTest FR x / y | `ly=0.2` / `lx=0.2` | 未执行（z 轴翻倒后安全中止） | **未测试/未完成** |

FreeStand 的四个单轴动作在本轮参数下可以稳定完成；SwingTest 在本轮配置下对 z 轴 4 cm 的抬脚已经不稳定。没有强行继续 x/y 轴测试。

---

## 5. 推荐的最终演示操作序列与小幅度值

### 5.1 推荐主演示：只做 FreeStand（已验证稳定）

```text
clean_go2.sh
ros2 launch b3_bringup go2_headless.launch.py gui:=<true/false> payload:=false cargo:=false
# 1) Passive -> FixedDown
pub --once "{command: 2, lx: 0, ly: 0, rx: 0, ry: 0}"
#    等日志：Switched from passive to fixed down
# 2) FixedDown -> FixedStand
pub --once "{command: 2, lx: 0, ly: 0, rx: 0, ry: 0}"
#    等日志：Switched from fixed down to fixed stand
#    再等 >= 2.5 s 仿真时间（percent_ >= 1.5）
# 3) 进 FreeStand（先零轴）
pub --once "{command: 3, lx: 0, ly: 0, rx: 0, ry: 0}"
#    等日志：Switched from fixed stand to free stand
# 4) 每个轴单独给，保持约 4–6 s 仿真时间，然后清零并等 3–4 s 再换下一个：
pub --once "{command: 0, lx: 0,    ly: 0,   rx: 0,   ry: 0.3}"   # 高 +3 cm
pub --once "{command: 0, lx: 0,    ly: 0,   rx: 0,   ry: 0}"     # 清零
pub --once "{command: 0, lx: 0,    ly: 0.3, rx: 0,   ry: 0}"     # pitch +4.7°
pub --once "{command: 0, lx: 0,    ly: 0,   rx: 0,   ry: 0}"     # 清零
pub --once "{command: 0, lx: -0.3, ly: 0,   rx: 0,   ry: 0}"     # roll -5.9°
pub --once "{command: 0, lx: 0,    ly: 0,   rx: 0,   ry: 0}"     # 清零
pub --once "{command: 0, lx: 0,    ly: 0,   rx: 0.3, ry: 0}"     # yaw -6.6°
pub --once "{command: 0, lx: 0,    ly: 0,   rx: 0,   ry: 0}"     # 清零
# 5) 回 FixedStand
pub --once "{command: 2, lx: 0, ly: 0, rx: 0, ry: 0}"
#    等日志：Switched from free stand to fixed stand
```

- **永远一次只给一个轴**，轴之间一定清零；不要把 roll/pitch/yaw/height 组合成大幅度。
- 如果演示要更保守，可以先把 0.3 降到 0.1–0.2 逐级试；本轮 0.3 是已验证稳定的幅度。
- 注意方向：`lx=-0.3` 是负 roll（约 -5.9°）；`rx=+0.3` 得到的是 odom yaw 约 -6.6°（负 yaw）。如果演示需要“正 yaw”，符号要反过来，但本轮没有专门验证 `rx=-0.3`。
- 高度 `ry=+0.3` 约 +3 cm；如果 GUI 里看起来动作太小，可按指南在 0.3 附近微调，仍要保持单轴。

### 5.2 SwingTest 的建议

**本轮不建议在最终演示里使用 SwingTest 的 `ry=0.2`。** 进入 SwingTest 后零轴已经出现约 2.3° roll、-2.8° yaw，然后 z 轴 4 cm 抬脚在约 2 s 内翻倒。

在必须展示 SwingTest 的场合，建议：

1. 不是直接上 `ry=0.2`，而是另起一轮验证更小的 z：先试 `ry=0.05`（理论约 1 cm）甚至更小，确认稳定后再决定是否展示；**本轮没有验证这些小值，不能保证可用**。
2. 进入后保持零轴观察不超过几秒，出现 roll 增大立即清零并 `command=2` 回 FixedStand。
3. x/y 轴本轮完全未验证，不要假设 `ly=0.2`、`lx=0.2` 安全。
4. 如果演示时间有限，建议只演示 FreeStand，把 SwingTest 作为“已知受限、需更小幅度”的说明，不作为连续动作展示。

---

## 6. 遇到的坑与原因

1. **`/control_input` 有 controller + rosbag 两个订阅者，单条 `--once` 可能只到 bag、没到 controller。**  
   本轮首次预跑（时间戳 2215，未用于最终数据）中，FixedDown → FixedStand 的前两次 `command=2` 没有生效，第三次才切换；日志里可见两次超时后才出现 `Switched from fixed down to fixed stand`。原因是 `ros2 topic pub --once` 默认只等 1 个匹配订阅者，而 rosbag 先被匹配到，发布时 controller 的 DDS 订阅关系还没被该临时节点发现，单条消息就丢了。  
   **处理：** 发布时显式 `--wait-matching-subscriptions 2 --max-wait-time-secs 20`（controller + bag 两个订阅者），并对轴命令增加“实测是否产生预期变化”的校验。修正后正式 FreeStand 和 SwingTest 的所有切换都一次成功。  
   这也是为什么 FSM 命令“等不到日志时先确认再重发一次”的规则很重要；**不要用 `--times 3` 或连续快速重发来绕过**，否则残余消息可能让状态多切一次。

2. **FixedStand 的 `percent_ >= 1.5` 等待。**  
   刚刚 `Switched from fixed down to fixed stand` 后立即发 3/5 是不被接受的。本测试在进入 FixedStand 后等 2.6 s 仿真时间再发 3/5；低 RTF 下需要等更久的 wall-clock 时间。不能只凭“等 2 秒”或键盘节奏判断，必须看日志和仿真时间。

3. **`/tf_static` 是 latched/transient_local。**  
   bag 必须在 launch 之前启动，并用 QoS override 把 `/tf_static` 设成 `transient_local`；否则 bag 启动晚时可能拿不到静态 TF，离线回放会缺 base/leg 静态链。本测试两个 bag 的 `/tf_static` 都记录到了 2 条，实时 `base → 四足` 查询也都正常。

4. **仿真 RTF 只有约 0.46–0.47。**  
   固定 wall-clock 睡眠会导致动作还没走完就采样/切状态。本轮 driver 用 `/clock` 等待仿真时间（保持 5–6 s 仿真时间再采样），启动/切换全部等日志。四次 FreeStand 轴的窗口采样点数约 254–357 点（约 20 Hz wall 采样），没有出现采样空窗。

5. **组合轴确实会失稳，历史数据也有证据。**  
   工作空间里 21:23 的旧 bag `go2_dof_test` 中，大约 t=27.96 s 同时发过 `lx=-0.3, ly=+0.3, rx=+0.3, ry=+0.3`；yaw 从约 -4.2° 漂到 -35.65°，t≈40 s 清零后仍继续翻滚，t≈44.29 s 首次 `z<0.12 m`，最终 z=0.057 m、roll=180° 翻倒。  
   **结论：** 即使是 FreeStand，也不能把四个轴叠到 0.3 同时用；演示只能用单轴。这份旧 bag 不是本轮采集，只作为“坑”的旁证。

6. **SwingTest 与 FreeStand 的实现差异导致更容易翻。**  
   `StateSwingTest` 只让 FR 腿做 3-DOF 摆动：FR 三关节用位置接口设低 kp（进入时 kp=3、kd=2）再由 `torqueCtrl()` 以力矩 Kp=(20,20,50)、Kd=(5,5,20) 跟踪足端目标；另外三条腿用位置控制（kp=180、kd=5）。这相当于支撑由 3 条位置控制腿 + 1 条力矩腿完成，支撑和阻尼都更“软”，抬 4 cm 就会让机身快速 roll/pitch。  
   本轮数据：进入 SwingTest 零轴已有 2.29° roll，z 轴抬脚后 roll 在约 1 s 内 >10°，约 2 s 内 >90°。这不是脚本或 bag 的问题，而是当前参数/幅度下 SwingTest 的真实响应。  
   由于任务要求不改控制器源码，本轮没有调整 kp/kd，只如实记录并建议更小幅度/不演示。

7. **yaw 方向与输入符号相反。**  
   FreeStand 的 `calc_body_target` 使用 `KDL::Rotation::RPY(row, pitch, -yaw)`，所以 `rx=+0.3` 实际得到 odom yaw 约 **-6.6°**，不是 +6.6°。其它轴：`ly=+0.3` 得到 +4.7° pitch，`lx=-0.3` 得到 -5.9° roll，`ry=+0.3` 得到 +3.2 cm 高度，与输入方向一致。

8. **FreeStand bag 结束时 rosbag2 报告了 100 条 transport 层丢包。**  
   这不影响报告数值：数值来自实时 CSV/快照；bag 的六个主题计数完整（见 2.4）。后续如果要做“完全离线回放复现”，应先看这 100 条丢包的分布；本轮没有依赖它们。

9. **“odom z 最小值”不等于翻倒。**  
   bag 从 Passive 启动阶段开始录，启动瞬间 odom z 可以低到 0.0678 m。FreeStand 测试进入后 z 一直在 0.336–0.369 m；SwingTest 翻倒后是 0.141–0.162 m。分析时必须按时间窗口区分，不能只看整段 bag 的 min/max。

---

## 7. 是否完成 GUI / 带图像采集

**未完成带图像采集。**

- 本轮按主 agent 协调与约束优先完成无图像 headless 数据，没有启动 `gui:=true`，也没有操作 Windows 桌面。
- 环境检查：WSLg 的 `DISPLAY=:0`、`WAYLAND_DISPLAY=wayland-0` 存在；但 `ffmpeg`、`xwd`、`import`、`gnome-screenshot`、`wf-recorder` 等录屏/抓屏工具均未安装。
- 因此本轮没有录屏、没有图片/视频产物；FreeStand 与 SwingTest 的结论均来自 headless ROS 数据。
- 如果下一轮要做带图像演示：需要允许操作 WSLg 窗口并安装/使用录屏工具；演示内容建议按第 5.1 节只做 FreeStand，SwingTest 因本轮翻倒不应直接使用 `ry=0.2`。

---

## 8. 交付物与复现信息

### 8.1 报告

- 本文件：`/mnt/d/学习/小平团队运动算法组/24_FreeStand_SwingTest测试记录.md`
- 同一份副本：`/home/wsn/go2_ws/docs/24_FreeStand_SwingTest测试记录.md`

### 8.2 bag

- FreeStand（完整、稳定、驱动 RC=0）：  
  `/home/wsn/go2_ws/go2_freestand_20261226_2220/`  
  - `metadata.yaml`、`go2_freestand_20261226_2220_0.mcap`
- SwingTest（部分完成、z 轴翻倒中止、驱动 RC=2）：  
  `/home/wsn/go2_ws/go2_swingtest_20261226_2222/`  
  - `metadata.yaml`、`go2_swingtest_20261226_2222_0.mcap`

### 8.3 日志与分析文件

目录：`/home/wsn/go2_ws/freestand_swingtest_data/`

- FreeStand 正式 run（前缀 `freestand_20261226_2220`）：
  - `.launch.log`：FSM/控制器关键日志；
  - `.driver.log`：命令时间线、快照、中止/完成记录；
  - `.timeline.jsonl`、`.snapshots.jsonl`：原始时间线与每轴前后 `/odom`/IMU/TF 快照；
  - `.tf_odom_imu.csv`：约 20 Hz 的 odom/IMU/四足 TF 连续采样（2,723 行）；
  - `.bag.log`、`.clean_before.log`、`.clean_after.log`；
  - `analysis_freestand_20261226_2220.json/.txt`：分析输出。
- SwingTest run（前缀 `swingtest_20261226_2222`）：
  - 同名 `.launch.log`、`.driver.log`、`.timeline.jsonl`、`.snapshots.jsonl`、`.tf_odom_imu.csv`（1,174 行）、`.bag.log`、`.clean_*.log`；
  - `analysis_swingtest_20261226_2222.json/.txt`：分析输出（`aborted=True`）。
- 首次预跑（前缀 `freestand_20261226_2215`）的 driver/launch 日志仍保留在该目录，用于记录第 6.1 节的命令投递问题；其部分 bag 已移除，未用于任何正式数值。

### 8.4 本轮没有改动的东西

- 未修改 `src/quadruped_ros2_control` 下任何文件；未修改 README；未做 Git 提交。
- 未动 A1–A4 / `training_ws`；未操作 Windows 桌面。
- 每段测试结束后都执行了 `clean_go2.sh`；本轮启动的仿真进程均已清理。主 agent 之后若重新启动自己的实验仿真，不属于本轮。

### 8.5 复现要点

- 不要同时开多个 Go2 仿真；launch 前先 `clean_go2.sh`。
- 若用 bag 录制，先启动 bag 再 launch，并加 `/tf_static` 的 transient_local QoS override。
- `/control_input` 发布时注意 bag 带来的额外订阅者；自动脚本要等 2 个匹配订阅者，FSM 切换要等日志，不要 `--times`。
- 模式命令用 `--once`；轴命令一次只给一个；中间清零；等待用仿真时间/日志。
