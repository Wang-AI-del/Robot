# FreeStand 与 SwingTest 操作指南

> 日期：2026-12-26  
> 目的：用现有控制器展示 Go2 的机身姿态/高度调节和单腿 3-DOF 运动。  
> 适用：空载、固定站立稳定后使用；不建议一开始就带 cargo。

---

## 0. 先看结论：它们分别做什么

| 模式 | 按键 | 作用 | 高层指令轴 |
|---|---:|---|---|
| FreeStand | `3` | 用四条腿支撑，调整机身的 roll / pitch / yaw / height | `A/D` roll，`W/S` pitch，`J/L` yaw，`I/K` height |
| SwingTest | `5` | 只摆动 FR（右前）一条腿，另外三条腿支撑 | `W/S` 前后，`A/D` 左右，`I/K` 上下；`J/L` 不使用 |
| Trot | `4` | 正常对角 Trot 步态 | `W/S` 前进后退，`A/D` 横移，`J/L` 转向 |

通用模式：

```text
1 = Passive（趴下/危险时尽量回被动）
2 = FixedDown / FixedStand（切换/支撑）
3 = FreeStand
4 = Trotting
5 = SwingTest
6 = BalanceTest
```

---

## 1. 启动（空载）

终端 A：

```bash
~/go2_ws/scripts/clean_go2.sh
cd ~/go2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch b3_bringup go2_headless.launch.py \
  gui:=true \
  payload:=false \
  cargo:=false
```

终端 B：

```bash
source /opt/ros/jazzy/setup.bash
source ~/go2_ws/install/setup.bash
ros2 run keyboard_input keyboard_input
```

> 键盘终端必须保持在前台/有键盘焦点。  
> 仿真 RTF 低时，模式切换会慢，必须等日志确认，不能只听“等待 2 秒”。

---

## 2. 进入 FixedStand

按键盘：

```text
2
```

等待日志：

```text
Switched from passive to fixed down
```

再按：

```text
2
```

等待日志：

```text
Switched from fixed down to fixed stand
```

注意：`FixedStand` 要等 `percent_ >= 1.5` 才接受 3/5 模式切换；不要刚看到 fixed stand 就立刻按 3 或 5。

---

## 3. FreeStand 操作

### 3.1 进入

从 FixedStand，先按：

```text
Space
```

清零所有轴，然后按：

```text
3
```

等待日志：

```text
Switched from fixed stand to free stand
```

### 3.2 四个轴

每次按键变化 `0.05`；输入范围 `-1 ~ +1`，对应限制：

| 按键 | 轴 | 作用 | 理论范围 | 小幅度示例 |
|---|---|---|---:|---|
| `A/D` | `lx` | 机身 roll | ±20° | 2–4 次约 2°–6° |
| `W/S` | `ly` | 机身 pitch | ±15° | 2–4 次约 1.5°–4.5° |
| `J/L` | `rx` | 机身 yaw | ±20° | 2–4 次约 2°–6° |
| `I/K` | `ry` | 机身高度 | ±0.1 m | 2–4 次约 2–4 cm |

### 3.3 推荐演示顺序

每次只做一个轴，先小后大：

1. 按 `I` 2–4 次，观察机身升高；
2. 按 `Space` 清零；
3. 按 `K` 2–4 次，观察机身降低；
4. 按 `Space` 清零；
5. 按 `W` 2–3 次，观察 pitch；
6. 按 `Space` 清零；
7. 按 `D` 2–3 次，观察 roll；
8. 按 `Space` 清零。

不要一次把 roll、pitch、yaw、height 全部叠到较大值。  
之前测试里，大组合指令会让 FreeStand 出现明显姿态异常。

### 3.4 退出

先按：

```text
Space
```

清零所有轴，再按：

```text
2
```

等待：

```text
Switched from free stand to fixed stand
```

之后才能按 `4` 进入 Trot，或再次使用其他模式。

---

## 4. SwingTest 操作

### 4.1 进入

必须从 FixedStand 进入，先：

```text
Space
5
```

等待日志：

```text
Switched from fixed stand to swing test
```

### 4.2 运动的是哪条腿

当前代码只控制 **FR（右前）脚**的足端目标：

```cpp
target_foot_pos_[0] = fr_goal_pos_;
```

另外三条腿保持站立。它不是四条腿一起摆。

### 4.3 三个轴

| 按键 | 轴 | 作用 | 每按一次理论变化 |
|---|---|---|---:|
| `W/S` | `ly` | FR 脚前后（x） | 约 0.5 cm |
| `A/D` | `lx` | FR 脚左右（y） | 约 0.75 cm |
| `I/K` | `ry` | FR 脚上下（z） | 约 1 cm |
| `J/L` | `rx` | 未使用 | — |

范围大致：

```text
x: -0.15 ~ +0.10 m
y: -0.15 ~ +0.15 m
z: -0.05 ~ +0.20 m
```

### 4.4 推荐顺序

先只做上下：

```text
I 两次 → 观察脚抬起
```

或只做前后：

```text
W 两次 → 观察脚向前
```

每次只做一个轴，等机身稳定后再换另一个轴。  
不要一次同时给 `W/A/I` 的大幅组合；之前测试出现过失稳。

### 4.5 退出

```text
Space
2
```

等待：

```text
Switched from swing test to fixed stand
```

---

## 5. 安全与异常处理

- 先用**空载**，不要在 cargo 挂在机身上时做 FreeStand/SwingTest；
- 每次只增加一个轴的小量；观察 roll/pitch 是否明显变大；
- 如果机器人开始明显倾斜、旋转或抖动：
  - 立即 `Space`；
  - 必要时按 `1` 回 Passive；
  - 如果已经翻倒，直接清理仿真重新启动；
- 不要连续快速按 `2/2/3/5`，模式切换有等待时间；
- 在 VVV/低 RTF 的 GUI 场里，Trot 切换和 FreeStand 都需要更长的等待时间；
- FreeStand 和 SwingTest 主要是**展示自由度**，不是 B3.2 带载的主流程；
- SwingTest 的 FR 腿使用力矩控制，另外三条腿用位置控制，因此比 FreeStand 更容易受参数/时序影响。

---

## 6. 一句话操作卡

```text
启动空载
→ 2 等待 FixedDown
→ 2 等待 FixedStand
→ Space
→ 3 进入 FreeStand
   I/K 高度，W/S pitch，A/D roll，J/L yaw
   一次只动一个轴，Space 清零
→ Space，2 回 FixedStand
→ 5 进入 SwingTest
   W/S 前后，A/D 左右，I/K 上下
   只动 FR 腿，小幅度
→ Space，2 回 FixedStand
→ Space，4 进入 Trot
```
