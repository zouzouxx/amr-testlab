# AMR TestLab

面向 AGV / AMR 的**场景化自动化测试平台**：用固定种子仿真一个差速移动机器人，把「任务是否完成、有没有撞、离障碍物多近、急停多快、故障能不能被检出」变成可重复、可归档、可进 CI 的测试结果。

> 这不是一个“让机器人跑起来”的 Demo，而是一个**测试工程师视角**的项目：场景设计、故障注入、量化 Oracle、失败证据、回归门禁和缺陷分析。

```
11 个场景 · 59 项断言 · 3 类故障注入 · 1 条命令生成 HTML 报告
本机实测：11/11 场景通过，59/59 断言通过，203 s 仿真时长约 5.5 s 跑完
```

![测试报告概览](docs/report-preview.png)

> 预览图对应本次 11/11 的完整报告；运行 `python -m amr_testlab run --profile all` 可在本地复现。

---

## 1. 快速开始

要求 Python 3.10+，不依赖 ROS、Gazebo、Webots 或任何图形界面。

```bash
python -m venv .venv
# Windows
.venv\Scripts\activate
# Linux / macOS
source .venv/bin/activate

pip install -e ".[dev]"

# 一条命令跑完 11 个场景并生成报告
python -m amr_testlab run --profile all

# 或者用 pytest 跑单元测试 + 场景回归
pytest -q
```

打开 `artifacts/report.html`。

```bash
# 只跑冒烟场景
python -m amr_testlab run --profile smoke

# 只跑故障注入场景
python -m amr_testlab run --profile fault

# 只跑指定场景（可重复传 --scenario）
python -m amr_testlab run --scenario emergency_stop --scenario wheel_slip

# 从已有 result.json 重新生成报告
python -m amr_testlab report --artifacts artifacts
```

`pytest` 还可以按标签筛选：

```bash
pytest -m smoke -q
pytest -m "fault or safety" -q
pytest -m soak -q
```

---

## 2. 为什么这个项目适合机器人测试岗

| 岗位关注点 | 项目中的对应实现 |
|---|---|
| 会不会设计测试场景 | 11 个 YAML 场景，覆盖正常路径、边界通过性、动态障碍、安全停车、传感器/执行器/定位故障、长时运行 |
| 会不会做故障注入 | 雷达断流、指令链路延迟、单轮打滑；另有急停和定位跳变两类时间触发事件 |
| 会不会定义“通过/失败” | 每个场景声明阈值，运行后逐项生成 `CheckResult`，不是只看程序有没有报错 |
| 会不会看数据 | 最小安全间隙、横向误差 RMSE、终点误差、里程计漂移、急停响应/停稳时间/制动距离、任务进度 |
| 能不能复现问题 | 固定随机种子、固定控制周期、JSON 原始结果、轨迹 SVG、事件时间线 |
| 能不能进 CI | pytest 标记 + JUnit XML + 自包含 HTML 报告 + GitHub Actions 矩阵 |
| 有没有缺陷意识 | 开发过程中测试真实捕获并修复了“打滑漏检”和“行人横穿碰撞”两个问题，见 [BUG_REPORT](docs/BUG_REPORT.md) |

---

## 3. 十一条场景

| # | 场景 | 类型 | 验证点 | 关键判定 |
|---|---|---|---|---|
| 01 | `smoke_startup` | 冒烟 | 启动、航点、直行、停车 | 完成；终点误差 ≤ 0.25 m；横向 RMSE ≤ 0.08 m |
| 02 | `square_patrol` | 回归 | 四段巡逻、连续转向、终点精度 | 完成；RMSE ≤ 0.18 m；最小间隙 ≥ 0.20 m |
| 03 | `narrow_corridor` | 通过性 / 安全 | 1.2 m 宽走廊 | 完成；最小间隙 ≥ 0.15 m；RMSE ≤ 0.08 m |
| 04 | `obstacle_stop` | 安全 | 货架完全挡住航点 | 不碰撞；最小间隙 ≥ 0.12 m；不依赖安全监控误触发 |
| 05 | `emergency_stop` | 安全 | 1.2 m/s 满速急停 | 响应 ≤ 50 ms；停稳 ≤ 600 ms；制动距离 ≤ 0.35 m |
| 06 | `lidar_dropout` | 故障 | 雷达断流 0.8 s | 检出超时；受控停车；恢复后继续完成任务 |
| 07 | `command_latency` | 故障 | 指令固定延迟 150 ms | 完成；RMSE ≤ 0.30 m；最大横向误差 ≤ 0.60 m |
| 08 | `localization_jump` | 故障 | 0.95 m 定位跳变 | 检出并锁存停车；不碰撞 |
| 09 | `wheel_slip` | 故障 | 左轮附着系数降至 0.45 | 检出打滑；安全停车；漂移 ≤ 1.20 m |
| 10 | `dynamic_pedestrian` | 动态安全 | 行人横穿路径 | 停车让行；恢复任务；最小间隙 ≥ 0.08 m |
| 11 | `soak_patrol` | 长时 | 70 s 双圈连续运行 | 完成 ≤ 65 s；无安全介入；无碰撞 |

场景文件在 [`scenarios/`](scenarios/)，每个文件只描述“世界、任务、故障、阈值”，执行逻辑在框架里复用。新增一个回归场景通常只需要改 YAML。

---

## 4. 本次运行的真实结果

| 指标 | 实测值 | 对应场景 |
|---|---|---|
| 场景通过率 | **11/11** | 全部 |
| 断言通过率 | **59/59** | 全部 |
| 急停响应时间 | **20 ms** | `emergency_stop` |
| 急停停稳时间 | **300 ms** | `emergency_stop` |
| 急停制动距离 | **0.192 m** | `emergency_stop` |
| 窄走廊最小间隙 | **0.274 m** | `narrow_corridor` |
| 行人横穿最小间隙 | **0.195 m** | `dynamic_pedestrian` |
| 150 ms 延迟下横向 RMSE | **0.057 m** | `command_latency` |
| 矩形巡逻终点误差 | **0.132 m** | `square_patrol` |
| 打滑时里程计漂移 | **0.335 m**（成功检出） | `wheel_slip` |
| 70 s 长时巡逻 | **50.6 m / 58.4 s，0 次安全介入** | `soak_patrol` |

这些数字不是写死在报告里的，而是每次运行从 `result.json` 计算出来；阈值在 YAML 中可审查、可调整。

---

## 5. 架构

```text
scenarios/*.yaml
      │
      ▼
 loader.py ── 校验字段 / 阈值 / 故障参数
      │
      ▼
 simulator.py ──────────────────────────────────────────────┐
      │                                                     │
      ├── world.py        地图、动态行人、2D 激光雷达          │
      ├── robot.py        差速运动学、轮速/IMU、里程计         │
      │       ├─ 指令限幅与加速度约束                         │
      │       ├─ traction_left/right = 故障注入点              │
      │       └─ encoder 观测 ≠ 实际运动（打滑可测）           │
      ├── controller.py   航点任务 + 速度相关安全距离           │
      ├── safety.py       独立安全监控（雷达超时/跳变/打滑/急停）│
      ├── faults.py       故障窗口 + 时间触发动作               │
      └── metrics.py      真值轨迹、间隙、误差、安全事件        │
      │
      ▼
 oracle.py ── 每条阈值 → 一条可解释的 CheckResult
      │
      ├── result.json      原始证据（指标、断言、事件、轨迹）
      └── reporting.py     自包含 HTML + SVG + summary.json
```

关键设计取舍：

- **控制用里程计，判定用真值。** 导航控制器只能看到 `odom`，而指标用仿真真值计算。这样定位跳变、打滑导致的偏差不会被“上帝视角”掩盖。
- **安全监控和导航控制器分离。** 导航指令可以延迟、可以错，安全通道仍能独立触发；急停指标单独测量。
- **Oracle 显式化。** 每个阈值都有 metric、比较符、期望值、实际值和中文说明，失败时能直接贴进缺陷单。
- **确定性。** 固定种子 + 固定物理步长（20 ms）+ 固定控制周期（100 ms），同一版本同一场景结果可复现。

---

## 6. 故障注入

在 YAML 中声明时间窗口：

```yaml
faults:
  - type: lidar_dropout
    start_s: 3.5
    duration_s: 0.8

  - type: command_latency
    start_s: 0.0
    duration_s: 60.0
    latency_ms: 150

  - type: wheel_slip
    start_s: 3.0
    duration_s: 3.0
    wheel: left       # left | right | both
    factor: 0.45      # 实际轮速 = 指令轮速 × factor
```

时间触发动作用于安全场景：

```yaml
actions:
  - at_s: 5.0
    type: emergency_stop
  - at_s: 4.0
    type: odom_jump
    dx: 0.95
    dy: 0.20
```

急停走独立安全通道：仿真中制动指令有 20 ms 的安全链路延迟，但不经过导航指令队列，因此 150 ms 的命令延迟不会拖慢急停。这个边界本身也由指标约束。

---

## 7. 指标与判定

| 指标 | 定义 |
|---|---|
| `min_clearance_m` | 机器人外接圆到最近障碍物/墙体的自由距离；负值代表重叠 |
| `collisions` | 由“未重叠 → 重叠”的跳变计数，避免同一段重叠重复计数 |
| `cross_track_rmse_m` | 每个仿真步的位置到规划折线的距离，取 RMSE |
| `goal_error_m` | 最终真值位置到最后一个航点的距离 |
| `odom_drift_m` | 最终真值位置与里程计位置的距离 |
| `estop_response_ms` | 急停请求 → 制动器开始作用 |
| `estop_stop_time_ms` | 急停请求 → 实际线速度/角速度低于停稳阈值 |
| `stopping_distance_m` | 急停请求位置 → 停稳位置的累计行驶距离 |
| `mission_progress` | 已完成航点比例与地理进度中的较大值，用于“故意不完成”的安全场景 |

所有场景都强制检查“无碰撞”，即使 YAML 没有写 `max_collisions`。安全是默认约束，不是可选配置。

---

## 8. CI 与报告

GitHub Actions 在 Python 3.10 / 3.12 上运行：

```text
pytest -q --junitxml=artifacts/junit.xml
python -m amr_testlab report --artifacts artifacts
upload-artifact: report.html / summary.json / junit.xml / runs/
```

报告是单文件 HTML，无 CDN、无 JavaScript、无外部字体；轨迹图是内联 SVG，适合内网、CI artifact 和面试现场离线演示。

---

## 9. 项目结构

```text
amr-testlab/
├── src/amr_testlab/
│   ├── geometry.py      2D 几何、射线求交
│   ├── model.py         领域模型与结果 schema
│   ├── loader.py        YAML 场景加载与校验
│   ├── world.py         地图、动态障碍、激光雷达
│   ├── robot.py         差速底盘、打滑、编码器、IMU
│   ├── controller.py    航点控制
│   ├── safety.py        独立安全监控
│   ├── faults.py        故障窗口与动作调度
│   ├── metrics.py       指标采集
│   ├── oracle.py        阈值 → 断言
│   ├── simulator.py     闭环仿真主循环
│   ├── reporting.py     HTML 报告
│   ├── svg.py           轨迹图 / 速度图
│   └── cli.py           命令行入口
├── scenarios/           11 个 YAML 场景
├── tests/               46 个 pytest 用例（单元 + 场景集成）
├── docs/
│   ├── TEST_DESIGN.md   测试策略与风险矩阵
│   ├── BUG_REPORT.md    测试捕获的两个真实问题
│   ├── RESUME.md        简历写法、2 分钟讲法、面试追问
│   └── report-preview.png
└── .github/workflows/test.yml
```

---

## 10. 边界与下一步

**这是一个测试框架项目，不是完整的 ROS 2 导航栈，也不是实车安全认证。**

已经做到：

- 差速运动学、2D 激光、动态障碍、打滑/延迟/断流故障、独立安全监控；
- 场景级 Oracle、失败证据、确定性复现、CI 报告。

没有做（面试时不要夸大为“实车验证”）：

- 没有接真实机器人、ROS 2 / Nav2、传感器驱动或 HIL；
- 没有真实感知、定位、规划算法，控制器是轻量航点控制器；
- 没有功能安全认证（ISO 13849 / IEC 61508）或 SOTIF 分析。

下一步最有价值的扩展：

1. 实现 `Ros2RobotAdapter`，用 `/cmd_vel`、`/scan`、`/odom`、`/tf` 替换仿真对象，保留同一套场景和 Oracle；
2. 用 `rosbag2` / MCAP 录制真机数据，增加离线回放断言；
3. 接 HIL：把底盘/安全 PLC 放进回路，测量真实急停链路；
4. 增加随机化场景生成（fuzz），从固定用例升级为参数扫描。

---

## 11. 简历与面试材料

- [简历项目描述（可直接改）](docs/RESUME.md)
- [测试设计说明](docs/TEST_DESIGN.md)
- [缺陷报告：打滑漏检 / 行人碰撞](docs/BUG_REPORT.md)

## License

MIT
