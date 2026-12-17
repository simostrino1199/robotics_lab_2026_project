# Collaborative Quality-Inspection & Smart Routing Workcell (ROS 2 Jazzy + Gazebo Harmonic)

Final Technical Project for **Robotics Lab 2026** — **Simone Strino** (`sim.strino@studenti.unina.it`)  
Course Instructor: Prof. Mario Selvaggio.

This project implements a **closed-loop collaborative multi-robot workcell** in **Gazebo Harmonic** using **ROS 2 Jazzy**, integrating:
- An **autonomous differential-drive mobile rover** (`coop_rover`) navigated via **Vision-Based IBVS** and **2D LiDAR reactive obstacle avoidance**;
- A **4-DOF articulated manipulator** (`coop_arm`) controlled purely in **joint effort (torque)** via an **Operational-Space Cartesian controller** written in **C++ (`Eigen`)**;
- **Markerless 3D RGB-D perception** (`OpenCV` HSV segmentation + depth elevation slicing + pinhole back-projection + `TF2`, zero ArUco/AprilTags);
- **ROS 2 Actions** (`NavigateAndDock.action`, `ArmCartesianTask.action`) driving bidirectional robot collaboration;
- **Configurable launch** system with YAML parameter profiles and runtime scenario switching (`defect` vs `ok`).

---

## 1. Problem Addressed & Collaborative Mission

A mobile courier rover transports an incoming payload cube from an **Input Bay** across an obstacle-cluttered workshop to a **Manipulator Inspection Workbench**, where both robots collaborate to inspect, sort/swap, and return a validated payload to a **Shipping Bay**:

1. **Vision-Based Corridor Traversal & Docking**: `coop_rover` navigates around corridor pillar obstacles using its front RGB-D camera (Image-Based Visual Servoing on a markerless yellow docking bar) fused with a 2D LiDAR safety shield.
2. **Closed-Loop Markerless Inspection & Alignment**: An overhead gantry RGB-D camera (`coop_vision`) detects and classifies the incoming payload on the rover's cradle in 3D without fiducial markers. If a large lateral misalignment is detected, the coordinator sends a closed-loop realignment correction (`workbench_realign`) back to the rover before grasping.
3. **Cartesian Effort Manipulation & Dynamic Routing**:
   - **Branch A (`incoming_quality:=defect`, Red Cube)**: `coop_arm` unlatches the rover's `DetachableJoint`, picks the defective red cube in **Cartesian Effort control**, places it into the **Red Quarantine Bin**, fetches a **Blue Validated Cube** from the buffer pad, visually verifies the rover's cyan cradle, and loads it onto the rover.
   - **Branch B (`incoming_quality:=ok`, Green Cube)**: `coop_arm` transfers the validated green cube to the **Green Inspection Pad**, verifies it, and loads it back onto the rover.
4. **Autonomous Return Delivery**: After the arm retracts to its upright `HOME` pose, `coop_rover` locks its cradle `DetachableJoint`, clears the workbench/obstacle corridor, and homes visually onto the tall magenta **Shipping Beacon** to park inside the **Shipping Bay**.

---

## 2. Evaluation Criteria Alignment

| Criterion | Implemented Solution | Target Level |
| :--- | :--- | :--- |
| **Robot Roles** | Bidirectional closed-loop synchronization (visual alignment feedback + synchronized `DetachableJoint` dual handovers) | **Collaboration** |
| **ROS Architecture** | Custom `coop_interfaces` ROS 2 Actions (`NavigateAndDock`, `ArmCartesianTask`) with Goal / Feedback / Result | **Actions** |
| **World Complexity** | Custom walled workshop (`coop_workshop.sdf`, 8m × 6m) with corridor obstacles, workbench stations, bays, and visual beacons | **Custom world** |
| **Arm Controller** | Pure torque actuation via `effort_controllers/JointGroupEffortController` (`ros2_control` + `gz_ros2_control`) | **Effort** |
| **Arm Motion** | C++ Operational-Space Jacobian-Transpose PD+I + analytical Gravity Compensation $g(q)$ with quintic Cartesian trajectories | **Cartesian** |
| **Navigation** | Onboard RGB-D Image-Based Visual Servoing (IBVS) + wall-normal alignment + 2D LiDAR reactive obstacle shield | **Vision-based** |
| **Vision** | Markerless OpenCV HSV + depth surface slicing + pinhole 3D back-projection + TF2 (zero ArUco/AprilTags) | **Markerless** |
| **Code** | Modular multi-package architecture + `DeclareLaunchArgument` flags + YAML parameter profiles (`cell_params.yaml`) | **Configurable launch** |

---

## 3. System Architecture

```mermaid
flowchart LR
    GZ["Gazebo Harmonic\ncoop_workshop.sdf\ncoop_arm + coop_rover"] -->|"ros_gz_bridge\nRGB-D, LiDAR, /clock"| VIS["coop_vision\nmarkerless_vision_node.py"]
    GZ -->|"ros_gz_bridge\nRGB-D, LiDAR, Odom"| NAV["coop_rover_nav\nvision_nav_node.py"]
    GZ <-->|"gz_ros2_control\n/joint_states & /effort_controller"| ARM["coop_arm_control\ncartesian_effort_controller_node (C++)"]

    VIS -->|"/vision/incoming_object\n/vision/buffer_object\n/vision/rover_cradle"| ORCH["coop_orchestrator\nmission_orchestrator_node.py"]
    ORCH <-->|"Action: /rover/navigate_and_dock"| NAV
    ORCH <-->|"Action: /arm/cartesian_task"| ARM
    ORCH -->|"DetachableJoint\nattach/detach topics"| GZ
    NAV -->|"/rover/cmd_vel"| GZ
```

### Packages
- `coop_interfaces`: Custom `.action` (`NavigateAndDock`, `ArmCartesianTask`) and `.msg` (`DetectedObject`) definitions.
- `coop_cell_description`: Custom SDF world (`coop_workshop.sdf`), Xacro robot models (`coop_arm.urdf.xacro`, `coop_rover.urdf.xacro`, `payload_cube.urdf.xacro`), `ros2_control` config (`arm_controllers.yaml`), RViz config.
- `coop_arm_control`: C++ (`Eigen`) 200 Hz Cartesian Operational-Space Effort controller with quintic trajectory generator, analytical FK/Jacobian/gravity compensation, velocity LPF, and CSV telemetry logger.
- `coop_vision`: Python OpenCV + TF2 markerless 3D RGB-D object localizer and debug visualizer.
- `coop_rover_nav`: Python Action server implementing IBVS + RGB-D wall-tilt alignment + 2D LiDAR reactive obstacle avoidance with heading-memory bypass.
- `coop_orchestrator`: Closed-loop mission coordinator and Matplotlib telemetry plotting tool (`generate_plots.py`).
- `coop_bringup`: Configurable launch file (`coop_cell.launch.py`) and YAML config (`cell_params.yaml`).

---

## 4. Build & Run Instructions

### Prerequisites
- Docker environment (ROS 2 Jazzy + Gazebo Harmonic + `gz_ros2_control` + `ros2_controllers` + `OpenCV` + `Eigen3`), or native ROS 2 Jazzy + Gazebo Harmonic.

### Docker Environment Setup
```bash
cd docker_scripts
./docker_build_image.sh
./docker_run_container.sh
```
*(Use `./docker_connect.sh` from a second host terminal to attach to the running container.)*

### Build Workspace
```bash
cd /home/user/ros2_ws
colcon build --packages-up-to coop_bringup --symlink-install
source install/setup.bash
```

### Run Default Collaborative Mission (`defect` branch: Red Cube Rejected & Replaced)
```bash
ros2 launch coop_bringup coop_cell.launch.py incoming_quality:=defect rviz:=false
```

### Configurable Launch Options
| Argument | Default | Description |
| :--- | :--- | :--- |
| `incoming_quality` | `defect` | `defect` (red cube rejected, blue cube returned) or `ok` (green cube inspected and returned) |
| `gui` | `true` | Set `false` to run Gazebo Harmonic headless (`-s`) |
| `rviz` | `false` | Set `true` to launch RViz2 with TF, RobotModels, LiDAR, and vision debug feeds |
| `run_mission` | `true` | Set `false` to spawn the cell without auto-starting the mission |
| `kp_pos` | `155.0` | Cartesian proportional stiffness (N/m) |
| `kd_pos` | `19.0` | Cartesian derivative damping (N·s/m) |

Example running the **OK branch** with RViz2 enabled:
```bash
ros2 launch coop_bringup coop_cell.launch.py incoming_quality:=ok rviz:=true
```

### Generate Result Plots (after mission completion)
In a second terminal inside the container:
```bash
ros2 run coop_orchestrator generate_plots.py
```
Plots are saved to `results/`.

---

## 5. Expected Simulation Results

### Manipulator Cartesian Tracking (Effort Control)
The C++ Operational-Space Effort controller tracks smooth quintic Cartesian trajectories across all pick, reject, buffer, and handover waypoints, converging cleanly to `< 1 mm` steady-state error:

![Arm Cartesian Tracking](results/arm_cartesian_tracking.png)

### Manipulator Joint Torques
Joint efforts remain smooth and bounded well within actuator limits (`tau_1` peaking around `-12 Nm` during full forward extension over the rover, and `tau_2 ≈ -3.5 Nm` static gravity compensation at `HOME`), with zero high-frequency chatter:

![Arm Joint Efforts](results/arm_joint_efforts.png)

### Rover Vision-Based Navigation & 2D Trajectory
The rover navigates around both corridor pillars using reactive LiDAR repulsion and IBVS visual homing, converging to `0.0 px` lateral visual error at both the workbench (`0.22 m` docking distance) and the shipping bay (`0.28 m` docking distance), completely compensating for wheel-odometry drift:

![Rover Navigation Profile](results/rover_navigation_profile.png)
![Rover 2D Trajectory](results/rover_trajectory_2d.png)

### Final Delivery State & Simulation Videos
![Final Delivery in Gazebo Harmonic](results/final_delivery_gazebo.png)

- **Simulation Demo Video 1**: [https://youtu.be/_Xf5C1DHrYw](https://youtu.be/_Xf5C1DHrYw?is=TaJVAPQVsUYzBCvB)
- **Simulation Demo Video 2**: [https://youtu.be/yAIhrq0VkyA](https://youtu.be/yAIhrq0VkyA?is=2xtZeZKGSWBxUNym)
