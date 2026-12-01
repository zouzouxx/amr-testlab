# 缺陷报告：两个被测试捕获的真实问题

这两个问题不是“为了写文档编出来的案例”，而是本项目在开发过程中真实出现过的失败：先有红灯，再定位、修复、回归。

复现方式：

```bash
python -m amr_testlab run --scenario wheel_slip
python -m amr_testlab run --scenario dynamic_pedestrian
```

---

## BUG-001：单轮打滑未被识别，里程计与真实运动“一起错”

### 现象

`wheel_slip` 场景首次运行结果：

```text
status              failed
slip_detected       False
safety_interventions 0
odom_drift_m        1.1662
max_cross_track_m   1.2198
collisions          0
```

机器人确实因为左轮附着下降而跑偏，但安全监控没有报 `WHEEL_SLIP`，也没有停车。测试断言 `require_slip_detected: true` 失败。

### 复现

```bash
python -m amr_testlab run --scenario wheel_slip
```

固定 seed 23，左轮 traction 0.45，故障窗口 3.0–6.0 s。

### 根因

不是安全监控阈值太松，而是**被控对象模型把故障“洗掉”了**：

1. `DifferentialDriveRobot.step()` 先根据指令计算左右轮速；
2. 用 `traction_left/right` 得到实际轮速和实际车体速度；
3. 旧实现把实际速度写回 `self.linear/self.angular`；
4. 下一步的编码器里程计又用这两个“实际值”积分。

结果是：里程计跟着真实运动一起转弯，`odom` 的角速度与 IMU 角速度完全一致，打滑检测器看不到任何偏差。

这是一个典型的**测试替身缺陷**：仿真器“太诚实”，导致被测的安全逻辑失去了可观测的故障信号。

### 修复

把“指令/编码器观测”和“实际底盘运动”拆成两组状态：

```python
self.linear, self.angular          # 指令限幅后的车体速度，编码器观测
self.actual_linear, self.actual_angular  # 经 traction 后的真实运动
```

- 位姿积分使用 `actual_*`；
- 编码器里程计使用 `wheel_left/right`（指令轮速）；
- IMU 使用 `actual_angular`；
- 安全监控比较 `odom` 角速度与 `gyro_z`。

### 修复后

```text
status              passed
slip_detected       True
safety_interventions 1
odom_drift_m        0.3353
max_cross_track_m   0.2056
collisions          0
checks              5/5 passed
```

机器人打滑后约 0.4 s 被识别并锁存停车，漂移从 1.166 m 降到 0.335 m。

### 测试得到的教训

- 故障注入必须注入到**物理量**上，而不是只改一个配置；
- 测试替身也要有“感知盲区”，否则会掩盖被测逻辑的缺陷；
- 一个失败的测试不一定是产品错，也可能是仿真器/测试代码错。定位时要同时看 `trajectory`、`events` 和 `metrics`。

---

## BUG-002：行人横穿时发生碰撞，最小间隙 −0.035 m

### 现象

`dynamic_pedestrian` 场景首次运行结果：

```text
status          failed
collisions      1
min_clearance   -0.0352 m
collision @     (5.66, 1.99), t = 5.0 s
```

机器人已经减速并停住，但行人继续横穿，最终与机器人外接圆重叠 3.5 cm。

### 复现

```bash
python -m amr_testlab run --scenario dynamic_pedestrian
```

行人在 x=6.2 处从 y=0.5 走向 y=4.2，速度 0.65 m/s，3.0 s 开始；机器人从 x=1.0 沿 y=2.0 直行，目标 x=10.5。

### 根因

旧控制器使用固定的前向停车距离：

```python
if front < 0.48:
    speed = 0.0
```

问题在于：

1. `0.48 m` 是雷达测距到障碍物表面的距离，机器人中心到行人中心约 `0.48 + 0.30 + 0.28 = 1.06 m` 时才触发；
2. 1.2 m/s 下制动距离约 0.18 m，控制周期 100 ms 还会再走 0.12 m；
3. 行人本身在向机器人移动，固定距离没有为“动态障碍物继续靠近”留余量；
4. 机器人停住时中心距行人仅 0.545 m，而两者半径和为 0.58 m，已经重叠。

### 修复

把固定阈值改为**速度相关的保护场**：

```python
stop_distance = 0.55 + 0.30 * max(0.0, current_speed)
slow_distance = stop_distance + 0.60
```

- 静止时保留 0.55 m 自由距离；
- 1.2 m/s 时约 0.91 m 开始停车；
- 前方锥角保持 30°，避免把走廊两侧 45° 的墙误判为前向障碍；
- 慢速区按距离线性降速，避免急刹。

### 修复后

```text
status          passed
collisions      0
min_clearance   0.1947 m
mission_time    11.3 s
checks          5/5 passed
```

机器人在 t≈4.9–5.8 s 停车让行，行人通过后恢复任务并到达终点。

### 测试得到的教训

- 安全距离不是常数，而是 `速度 + 制动能力 + 感知/执行延迟 + 障碍物运动` 的函数；
- 只测静态障碍物会漏掉“自己停住了，但对方撞上来”的场景；
- 安全测试要看**过程指标**（最小间隙、停车时刻），不能只看“最后有没有到达”。

---

## 非缺陷：一次场景布置问题

`square_patrol` 首次运行时最小间隙只有 0.017 m，看起来像控制问题。检查后发现是测试场景把柱子放在了距离路径仅 0.70 m 的位置，而机器人半径 0.30 m + 柱子半径 0.32 m，理论余量本来就只有 0.08 m，转弯内切后几乎贴住。

处理方式：把柱子从 x=8.8 移到 x=8.4，保持场景意图不变。这个问题没有修改被测代码，属于**测试数据/场景设计缺陷**，也应记录，避免以后误判为产品回归。
