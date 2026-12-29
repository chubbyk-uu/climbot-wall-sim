# Climbot Wall Sim

<p align="center">
  <a href="README.md">简体中文</a> | <strong>English</strong>
</p>

<p align="center">
  <a href="https://github.com/chubbyk-uu/climbot-wall-sim/actions/workflows/ci.yml"><img src="https://github.com/chubbyk-uu/climbot-wall-sim/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPLv3-blue.svg" alt="License: GPL v3"></a>
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E.svg" alt="ROS 2 Jazzy"></a>
  <a href="https://gazebosim.org/docs/harmonic/"><img src="https://img.shields.io/badge/Gazebo-Harmonic-F58113.svg" alt="Gazebo Harmonic"></a>
  <a href="docs/INSTALLATION.md"><img src="https://img.shields.io/badge/Ubuntu-24.04%20%7C%20WSL2-E95420.svg" alt="Ubuntu 24.04 | WSL2"></a>
</p>

An end-to-end **ROS 2 Jazzy** and **Gazebo Harmonic** simulation platform for a differential-drive vertical wall-climbing inspection robot. The simulation retains real gravity and models three fixed-speed fans evacuating a shared bottom suction chamber sealed by a compliant flared skirt. Coverage planning, closed-loop straight-line tracking, position-triggered imaging with immutable archiving, offline preprocessing, and global wall mosaicking are all implemented in this repository.

> Motion control has **no Nav2 dependency**, and the offline mosaicking pipeline **never reads Gazebo ground truth or source wall textures**, keeping simulation and algorithm verification boundaries strictly separated.

---

## Visual Overview

### Simulation Capture & Mission Monitoring

| Gazebo Vertical Wall Suction Inspection | RViz Coverage Task Panel & Live Camera |
| :---: | :---: |
| ![Three-fan negative-pressure chassis inspecting a textured vertical wall](docs/images/gazebo_pressure_chassis.png) | ![RViz coverage mission execution, scan paths, and live camera feed](docs/images/rviz_pressure_capture.png) |

### Chassis Close-Ups

Close-up Gazebo renders of the negative-pressure chassis (M1 stage, click to enlarge):

| Fan Exhaust Guards & Upper Frame | Bottom Sealing Skirt & Suction Ports |
| :---: | :---: |
| [![Three-fan exhaust grilles, twin tubular handles, and warm cream drive wheels](docs/images/robot_fan_closeup.png)](docs/images/robot_fan_closeup.png) | [![Flared sealing skirt, three suction ports, and internal omnidirectional ball caster](docs/images/robot_skirt_closeup.png)](docs/images/robot_skirt_closeup.png) |

The drive wheels use a warm cream finish (4% transparency) with metallic-gray hubs and axles. The right view removes wall occlusion to clearly expose the flared perimeter sealing skirt, three suction intakes, and internal ball caster.

### Offline Wall Mosaic Comparison

[![Side-by-side comparison of pose-only mosaic, optimized mosaic, and absolute difference](docs/images/mosaic_comparison.jpg)](docs/images/mosaic_comparison_full.jpg)

From left to right: direct pose-only mosaic (`pose-only`), pose-graph-optimized mosaic (`optimized`), and their absolute difference map (click to open the full 7887 × 4096 image).

---

## Key Features

- **Gravity-Aware Three-Fan Negative-Pressure Physics**: Models vertical-wall gravity, lateral slip, three-fan single-chamber suction, skirt lip reaction/leakage, and three-point contact. Defaults to **M2: undulating wall (±2 mm, panel joints, and cracks) with preloaded compliant tyres**, with an explicit toggle to compare against the M1 flat-wall rigid-wheel baseline.
- **Standalone Coverage Planning & Closed-Loop Control**: Interactively select rectangular or isosceles-trapezoid regions inside the RViz safety boundary for horizontal or vertical boustrophedon sweeps. Uses time-parameterized straight-line tracking, gravity-creep-compensated wheel odometry, multi-sensor EKF fusion, and a custom RViz **Coverage Task** panel (Start / Pause / Resume / Stop).
- **Position-Triggered Inspection & Immutable Archiving**: Asynchronously triggers raw grayscale frames along active scan segments and binds each image to its interpolated EKF exposure pose, camera calibration, and SHA-256 provenance metadata inside immutable run directories.
- **Offline Preprocessing & Hard-Cut Wall Mosaicking**: Includes 30-frame uniform-target flat-field calibration, flat-field correction, Brown–Conrady undistortion, overlap candidate generation, local matching, SE(2) global pose-graph optimization, and 0.25 mm/px hard-cut BigTIFF fusion (CPU default with optional CUDA acceleration), plus diagnostic-wall ground-truth post-evaluation.

---

## System Architecture

The online ROS 2 simulation/control graph is strictly decoupled from the offline image processing and mosaicking pipeline: offline tools only read finalized run directories and never feed back into real-time control.

```mermaid
flowchart LR
  subgraph Online["Online ROS 2 Simulation & Inspection Graph"]
    direction TB
    Desc["climbot_description & climbot_interfaces"]
    Gazebo["climbot_gazebo<br/>Physics / Suction / Sensors / EKF"]
    Coverage["climbot_coverage & rviz_plugins<br/>Coverage Planner / RViz Panel"]
    Control["climbot_control<br/>Line Tracker / Manager / Cmd Watchdog"]
    Inspect["climbot_inspection<br/>Triggered Capture / Immutable Archive"]
    Bringup["climbot_bringup<br/>System Launch Orchestration"]

    Desc --> Gazebo & Coverage & Control & Inspect
    Bringup -.orchestrates.-> Gazebo & Coverage & Control & Inspect
    Coverage --> Control
    Gazebo --> Control & Inspect
    Control --> Inspect
  end

  subgraph Offline["Offline Image & Mosaic Pipeline (No ROS Graph Dependency)"]
    direction LR
    Archive[("Immutable Raw Archive<br/>image_raw + manifest")]
    Preproc["climbot_image_processing<br/>Verify / Flat-Field / Undistort"]
    Mosaic["climbot_mosaic<br/>Match / Pose Graph / Hard-Cut Fusion (CPU/CUDA)"]
    Output[("BigTIFF Wall Mosaics<br/>& Evaluation Reports")]

    Archive --> Preproc --> Mosaic --> Output
  end

  Inspect --> Archive
```

### Workspace Packages

| Package | Responsibility | Docs |
| :--- | :--- | :--- |
| `climbot_bringup` | System-level launch entry points (planning preview and full inspection missions) | [README](src/climbot_bringup/README.md) |
| `climbot_description` | Shared robot/wall physical descriptions and wall-frame transforms (C++ / pybind11) | [README](src/climbot_description/README.md) |
| `climbot_interfaces` | Cross-package ROS 2 messages, services, and action definitions | [README](src/climbot_interfaces/README.md) |
| `climbot_common` | ROS-runtime-free shared utilities (SHA-256, provenance, atomic JSON, DDS profiles) | [README](src/climbot_common/README.md) |
| `climbot_gazebo` | Gazebo wall/suction/sensor simulation, distortion adapter, EKF, and evaluation scripts | [README](src/climbot_gazebo/README.md) |
| `climbot_coverage` | C++ rectangular & isosceles-trapezoid boustrophedon planner and RViz configs | [README](src/climbot_coverage/README.md) |
| `climbot_rviz_plugins` | Custom RViz `CoveragePanel` dock for planning, capture configuration, and mission control | [README](src/climbot_rviz_plugins/README.md) |
| `climbot_control` | Time-parameterized straight-line tracker, coverage manager, and `/cmd_vel` watchdog | [README](src/climbot_control/README.md) |
| `climbot_inspection` | Position-triggered capture, 30-frame flat-field calibration, and atomic archive recorder | [README](src/climbot_inspection/README.md) |
| `climbot_image_processing` | Offline archive verification, flat-field correction, and lens undistortion CLI | [README](src/climbot_image_processing/README.md) |
| `climbot_mosaic` | Overlap candidates, feature matching, pose-graph optimization, CPU/CUDA fusion & truth eval | [README](src/climbot_mosaic/README.md) |

---

## Default Configuration & Status

| Item | Current Default | Notes & Reference |
| :--- | :--- | :--- |
| Baseline Platform | Ubuntu 24.04 (native or WSL2), ROS 2 Jazzy, Gazebo Harmonic, Python 3.12 | Optional CUDA 12.8 fusion backend; see [INSTALLATION](docs/INSTALLATION.md) |
| Wall & Chassis Model | **M2**: 3-fan single-chamber suction, undulating wall (±2 mm, joints, cracks), preloaded compliant tyres | Pass `wall_surface:=flat wheel_compliance:=false` for M1 flat-wall rigid-wheel comparison |
| Motion & Friction | `0.30 m/s` cruise, 1 ms physics step, effective tyre–wall friction `μ = 0.8` | Includes gravity-creep odometry compensation; see [friction report](results/m2_friction_2026-10-22/REPORT.md) |
| Offline Mosaicking | SE(2) pose graph + 0.25 mm/px hard-cut fusion (CPU default, optional `--backend cuda`) | Per-frame scale candidate available as explicit option; see [MOSAIC_PLAN](docs/MOSAIC_PLAN.md) |
| Verification Scope | End-to-end simulation & parallel regression tests complete; hardware limits out of scope | Full evidence matrix and boundaries in [STATUS](docs/STATUS.md) & [ACCEPTANCE](docs/ACCEPTANCE.md) |

---

## Quick Start

For first-time setup, follow **[Installation & Asset Preparation](docs/INSTALLATION.md)** and **[Quickstart Guide](docs/QUICKSTART.md)** in order (covering native Ubuntu vs. WSL2 Mesa D3D12 setup, patched local ODE build, wall texture baking, local flat-field calibration, and the 5-stage offline mosaic pipeline).

Once dependencies and wall assets are ready, the main workspace commands are:

```bash
# 1. Build and source the workspace
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# 2. Launch simulation only (defaults to M2 undulating wall + compliant tyres; add headless:=true for no GUI)
ros2 launch climbot_gazebo climbot_wall.launch.py

# 3. Preview coverage planning in RViz without driving the robot
ros2 launch climbot_bringup coverage_sim.launch.py

# 4. Run a full autonomous coverage & capture mission (add sweep_direction:=vertical for vertical sweeps)
ros2 launch climbot_bringup coverage_mission.launch.py

# 5. Run the full parallel test suite (matches GitHub Actions CI)
colcon test --executor parallel --parallel-workers 8
colcon test-result --verbose
```

> Keep the repository and generated assets on the Linux filesystem. Raw photos, rosbags, and large mosaics are written under `$CLIMBOT_DATA_ROOT` (default `$HOME/climbot_data`) and are kept out of Git.

---

## Documentation

> Note: Detailed technical guides under `docs/`, `PROJECT_GUIDE.md`, and `results/` are currently maintained in Simplified Chinese.

| Topic | Entry Point |
| :--- | :--- |
| Documentation map, archiving, and maintenance boundaries | [docs/README.md](docs/README.md) |
| Installation, dependencies, asset baking, CUDA, and testing | [INSTALLATION.md](docs/INSTALLATION.md) |
| End-to-end workflow: simulation, calibration, capture & mosaic | [QUICKSTART.md](docs/QUICKSTART.md) |
| WSL2 D3D12 patched Mesa build and verification | [MESA_SETUP.md](docs/MESA_SETUP.md) |
| Batch regressions, parameter variants, and troubleshooting | [OPERATION.md](docs/OPERATION.md) |
| Project goals, scope, and non-negotiable engineering constraints | [PROJECT_GUIDE.md](PROJECT_GUIDE.md) |
| System architecture, package boundaries, and runtime data flow | [ARCHITECTURE.md](docs/ARCHITECTURE.md) |
| ROS topics, services, actions, parameters, and file schemas | [INTERFACES.md](docs/INTERFACES.md) |
| Acceptance verification matrix and formal evidence | [ACCEPTANCE.md](docs/ACCEPTANCE.md) |
| Current project status, risks, and stop boundaries | [STATUS.md](docs/STATUS.md) |
| M2 undulating wall, real joints, and compliant tyre design | [SUCTION_M2_PLAN.md](docs/SUCTION_M2_PLAN.md) |
| Offline mosaicking design and quality gates | [MOSAIC_PLAN.md](docs/MOSAIC_PLAN.md) |
| Subtle bugs, intermittent races, and incident postmortems | [INCIDENTS.md](docs/INCIDENTS.md) |
| Formal experiment results index and baselines | [results/README.md](results/README.md) |
| Local large-data retention and cleanup policy | [DATA_RETENTION.md](docs/DATA_RETENTION.md) |

---

## Safety & Scope Boundaries

> [!WARNING]
> Gazebo `DiffDrive` holds the last received velocity command indefinitely. This repository enforces a dedicated velocity watchdog as the **sole publisher** to `/cmd_vel`; teleop, autonomous controllers, and scripts all publish to `/control/cmd_vel`, and only one upstream command source may be active at a time.
>
> **A ROS software controlled stop (`/control/hold`) is NOT a hardware emergency stop.** Hardware fail-safe enable/E-stop circuits, real-world suction/friction calibration, and physical safety thresholds are outside the scope of this simulation repository and must be independently validated before hardware deployment.

---

## License

This project is licensed under the **GNU General Public License v3.0 or later (GPL-3.0-or-later)** — see [LICENSE](LICENSE) for the full license text.

> Note: The optional concrete wall texture source (`Concrete044D` from ambientCG) is licensed under [CC0](https://docs.ambientcg.com/license/) and is fetched and baked locally per the installation guide rather than redistributed in this repository.
