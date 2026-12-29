# Climbot Wall Sim

<p align="center">
  <strong>简体中文</strong> | <a href="README.en.md">English</a>
</p>

<p align="center">
  <a href="https://github.com/chubbyk-uu/climbot-wall-sim/actions/workflows/ci.yml"><img src="https://github.com/chubbyk-uu/climbot-wall-sim/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPLv3-blue.svg" alt="License: GPL v3"></a>
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E.svg" alt="ROS 2 Jazzy"></a>
  <a href="https://gazebosim.org/docs/harmonic/"><img src="https://img.shields.io/badge/Gazebo-Harmonic-F58113.svg" alt="Gazebo Harmonic"></a>
  <a href="docs/INSTALLATION.md"><img src="https://img.shields.io/badge/Ubuntu-24.04%20%7C%20WSL2-E95420.svg" alt="Ubuntu 24.04 | WSL2"></a>
</p>

基于 **ROS 2 Jazzy** 与 **Gazebo Harmonic** 的垂直壁面爬壁巡检机器人端到端仿真平台。系统保留真实重力，由三个固定档位风机对同一底部腔体持续抽气，结合外翻柔性密封圈形成负压贴墙，在同一仓库内完整闭环**负压物理仿真、多源融合定位、弓字覆盖规划、闭环直线控制、位置触发成像归档、离线图像校正与全局墙面拼接**。

> 控制链路**不依赖 Nav2**；离线拼接算法**严格禁止读取 Gazebo 真值或墙面贴图源**，确保仿真与算法验证边界清晰。

---

## 效果展示

### 仿真采集与任务监控

| Gazebo 垂直壁面负压巡检 | RViz 覆盖任务面板与实时相机 |
| :---: | :---: |
| ![三风机负压底盘在真实纹理墙面上采集](docs/images/gazebo_pressure_chassis.png) | ![RViz 覆盖任务执行、扫描路径与实时相机](docs/images/rviz_pressure_capture.png) |

### 底盘结构近照

底盘外观近照（M1 阶段 Gazebo 截图，点击可查看大图）：

| 风扇出风口与上部结构 | 底部密封圈与吸气通道 |
| :---: | :---: |
| [![三风机出风口护网、双圆管提手与乳白色主动轮](docs/images/robot_fan_closeup.png)](docs/images/robot_fan_closeup.png) | [![外翻密封圈、三个吸气通道及圈内万向球轮](docs/images/robot_skirt_closeup.png)](docs/images/robot_skirt_closeup.png) |

主动轮采用偏暖乳白色（透明度 4%），轮毂与轮轴为金属灰；右图为移除墙面遮挡后的静态外观展示，可清晰观察外翻密封裙边、三个吸气口与圈内万向球轮布局。

### 离线墙面拼接对照

[![pose-only、optimized 与两者绝对差值的三联对照](docs/images/mosaic_comparison.jpg)](docs/images/mosaic_comparison_full.jpg)

左起分别为直接按曝光位姿拼接（`pose-only`）、经全局位姿图优化后拼接（`optimized`）及两者绝对差值图（点击可查看 7887 × 4096 原尺寸图）。

---

## 核心能力

- **真实重力与三风机负压贴墙物理**：保留墙面重力与侧滑效应，采用三风机单腔抽气、外翻裙边压缩／漏气与三点接触模型；默认启用 **M2 起伏墙（±2 mm、板缝与裂缝）＋预压柔顺轮**，同时支持一键切换 M1 平墙刚性轮对照。
- **独立覆盖规划与直线闭环控制**：支持在 RViz 中点选矩形或等腰梯形安全作业区，生成横向／纵向弓字扫描路径；采用时间参数化直线跟踪与重力蠕滑补偿里程计，配备自定义 RViz **Coverage Task** 操作面板（支持暂停／恢复／受控停止）。
- **位置触发采集与不可变归档**：仅在正式扫描线上按沿轨进度异步触发灰度相机曝光，将原始图像与曝光时刻的 EKF 融合位姿、标定信息及 SHA-256 溯源元数据原子归档，原始数据一经落盘不可改写。
- **离线预处理与全局硬切墙面拼接**：支持 30 帧均匀靶平场标定、平场校正与 Brown–Conrady 去畸变；通过重叠候选、局部匹配、SE(2) 全局位姿图优化与 0.25 mm/px 硬切融合输出 BigTIFF 墙面母版（支持 CPU 与可选 CUDA 加速），并提供诊断墙真值后验评估工具。

---

## 系统架构与功能包

在线 ROS 2 仿真控制图与离线图像拼接流水线严格解耦：离线包仅读取已封存任务目录，不反向介入在线控制闭环。

```mermaid
flowchart LR
  subgraph Online["在线 ROS 2 仿真与巡检链路"]
    direction TB
    Desc["climbot_description & climbot_interfaces"]
    Gazebo["climbot_gazebo<br/>物理 / 负压 / 传感器 / EKF"]
    Coverage["climbot_coverage & rviz_plugins<br/>覆盖规划 / RViz 面板"]
    Control["climbot_control<br/>直线跟踪 / 任务管理 / 速度看门狗"]
    Inspect["climbot_inspection<br/>位置触发采集 / 原子归档"]
    Bringup["climbot_bringup<br/>系统组合 Launch"]

    Desc --> Gazebo & Coverage & Control & Inspect
    Bringup -.编排.-> Gazebo & Coverage & Control & Inspect
    Coverage --> Control
    Gazebo --> Control & Inspect
    Control --> Inspect
  end

  subgraph Offline["离线图像处理与拼接流水线（无 ROS 图依赖）"]
    direction LR
    Archive[("不可变原始归档<br/>image_raw + manifest")]
    Preproc["climbot_image_processing<br/>校验 / 平场校正 / 去畸变"]
    Mosaic["climbot_mosaic<br/>匹配 / 位姿图优化 / 硬切融合 (CPU/CUDA)"]
    Output[("BigTIFF 墙面拼接图<br/>与质量评价报告")]

    Archive --> Preproc --> Mosaic --> Output
  end

  Inspect --> Archive
```

### 工作区功能包一览

| 功能包 | 职责 | 文档 |
| :--- | :--- | :--- |
| `climbot_bringup` | 系统级组合启动入口（规划预览、完整采集任务） | [README](src/climbot_bringup/README.md) |
| `climbot_description` | 共享机器人与墙面物理描述、坐标变换（C++ / pybind11） | [README](src/climbot_description/README.md) |
| `climbot_interfaces` | 跨包 ROS 2 消息、服务与 Action 接口定义 | [README](src/climbot_interfaces/README.md) |
| `climbot_common` | 无 ROS 运行时依赖的公共工具（SHA-256、溯源、原子写入、DDS 配置） | [README](src/climbot_common/README.md) |
| `climbot_gazebo` | Gazebo 墙面／负压／传感器仿真、畸变适配、EKF 与评估工具 | [README](src/climbot_gazebo/README.md) |
| `climbot_coverage` | C++ 矩形／等腰梯形弓字覆盖规划器与 RViz 可视化配置 | [README](src/climbot_coverage/README.md) |
| `climbot_rviz_plugins` | RViz `CoveragePanel` 任务规划、采集控制与状态面板插件 | [README](src/climbot_rviz_plugins/README.md) |
| `climbot_control` | 时间参数化直线跟踪、覆盖任务管理与 `/cmd_vel` 速度看门狗 | [README](src/climbot_control/README.md) |
| `climbot_inspection` | 位置触发采集、30 帧平场标定与不可变任务归档记录器 | [README](src/climbot_inspection/README.md) |
| `climbot_image_processing` | 离线归档校验、平场校正与镜头去畸变 CLI | [README](src/climbot_image_processing/README.md) |
| `climbot_mosaic` | 重叠候选、特征匹配、位姿图优化、CPU/CUDA 硬切融合与真值评价 | [README](src/climbot_mosaic/README.md) |

---

## 当前默认配置与状态

| 配置项 | 当前默认 | 说明与入口 |
| :--- | :--- | :--- |
| 运行基线 | Ubuntu 24.04（原生或 WSL2）、ROS 2 Jazzy、Gazebo Harmonic、Python 3.12 | 可选 CUDA 12.8 融合加速，见 [INSTALLATION](docs/INSTALLATION.md) |
| 墙面与底盘模型 | **M2**：三风机单腔负压、起伏墙（±2 mm、板缝、裂缝）、预压柔顺轮 | 显式 `wall_surface:=flat wheel_compliance:=false` 切换 M1 平墙刚性轮 |
| 运动与摩擦参数 | 巡航 `0.30 m/s`、1 ms 物理步、有效轮胎—墙面摩擦系数 `μ = 0.8` | 里程计含重力蠕滑补偿；摩擦复核见[摩擦报告](results/m2_friction_2026-10-22/REPORT.md) |
| 离线拼接基线 | SE(2) 全局位姿图 + 0.25 mm/px 硬切融合（默认 CPU，可选 `--backend cuda`） | 逐帧尺度候选显式可选；设计见 [MOSAIC_PLAN](docs/MOSAIC_PLAN.md) |
| 项目验收与边界 | 仿真闭环与并行回归测试完成；实机参数与硬件急停在范围之外 | 逐项证据与限制见 [STATUS](docs/STATUS.md) 与 [ACCEPTANCE](docs/ACCEPTANCE.md) |

---

## 快速开始

首次使用请依次阅读 **[安装与资产准备](docs/INSTALLATION.md)** 与 **[快速启动指南](docs/QUICKSTART.md)**（涵盖原生 Ubuntu 与 WSL2 图形配置、局部 ODE 编译、墙面纹理烘焙、本机平场标定与五步离线拼接）。

完成依赖安装与资产准备后的常用入口命令：

```bash
# 1. 构建并加载工作区
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# 2. 仅启动仿真环境（默认 M2 起伏墙 + 柔顺轮；无图形界面可加 headless:=true）
ros2 launch climbot_gazebo climbot_wall.launch.py

# 3. 启动覆盖规划预览（RViz 点选任务区，不驱动底盘运动）
ros2 launch climbot_bringup coverage_sim.launch.py

# 4. 启动完整覆盖控制与自动采集任务（纵向扫描可加 sweep_direction:=vertical）
ros2 launch climbot_bringup coverage_mission.launch.py

# 5. 运行完整并行测试套件（与 CI 一致）
colcon test --executor parallel --parallel-workers 8
colcon test-result --verbose
```

> 代码与数据默认放在 Linux 文件系统；原始照片、录包与拼接大图写入 `$CLIMBOT_DATA_ROOT`（默认 `$HOME/climbot_data`），不进入 Git 仓库。

---

## 文档导航

| 主题 | 入口 |
| :--- | :--- |
| 文档职责、归档与写作边界 | [docs/README.md](docs/README.md) |
| 安装、依赖、资产生成、CUDA 与测试 | [INSTALLATION.md](docs/INSTALLATION.md) |
| 仿真、标定、采集到离线拼接完整流程 | [QUICKSTART.md](docs/QUICKSTART.md) |
| WSL2 D3D12 修复版 Mesa 构建与验证 | [MESA_SETUP.md](docs/MESA_SETUP.md) |
| 批处理、参数变体与故障处置 | [OPERATION.md](docs/OPERATION.md) |
| 产品目标、范围与不可违背的工程约束 | [PROJECT_GUIDE.md](PROJECT_GUIDE.md) |
| 系统架构、包职责与运行数据流 | [ARCHITECTURE.md](docs/ARCHITECTURE.md) |
| ROS 话题、服务、Action、参数与文件格式 | [INTERFACES.md](docs/INTERFACES.md) |
| 当前验收矩阵与正式证据 | [ACCEPTANCE.md](docs/ACCEPTANCE.md) |
| 当前项目状态、风险与停止边界 | [STATUS.md](docs/STATUS.md) |
| M2 起伏墙、真实缝隙与柔顺轮说明 | [SUCTION_M2_PLAN.md](docs/SUCTION_M2_PLAN.md) |
| 离线拼接设计与验收门禁 | [MOSAIC_PLAN.md](docs/MOSAIC_PLAN.md) |
| 隐蔽故障、偶发竞态与排查案例索引 | [INCIDENTS.md](docs/INCIDENTS.md) |
| 实验结果索引、基线与重生成入口 | [results/README.md](results/README.md) |
| 本地大数据保留与清理规则 | [DATA_RETENTION.md](docs/DATA_RETENTION.md) |

---

## 安全边界

> [!WARNING]
> Gazebo `DiffDrive` 会持续执行最后收到的速度命令。本系统以速度看门狗作为 `/cmd_vel` 的**唯一发布者**；键盘、自动控制和脚本统一向 `/control/cmd_vel` 发布，运行时仅允许启用一个上游控制源。
>
> **ROS 的受控停车（`/control/hold`）不等同于实机硬件急停。** 硬件级失效关闭回路、实机吸附／摩擦标定及实机安全门限均在本项目仿真范围之外，切勿将仿真结论直接等同于实机安全认证。

---

## 开源许可

本项目代码采用 **GNU General Public License v3.0 or later (GPL-3.0-or-later)** 许可协议发布，详见 [LICENSE](LICENSE)。

> 说明：可选的混凝土墙面纹理源素材（ambientCG `Concrete044D`）采用 [CC0](https://docs.ambientcg.com/license/) 许可，仅在用户本地按安装文档下载和烘焙，不随本仓库分发。
