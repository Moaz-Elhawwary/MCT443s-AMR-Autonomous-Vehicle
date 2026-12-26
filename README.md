# MCT443s — Autonomous Mobile Robot (AMR)

ROS 2 Humble codebase, Ignition Gazebo simulation worlds, Raspberry Pi 4 Docker deployment, and optional MATLAB/Simulink Hybrid Digital Twin for the **MCT443s Design of Autonomous Systems** project (10 m single- and dual-lane Ackermann autonomous driving with dynamic obstacle avoidance).

> **Submission Privacy Note:** Keep this GitHub repository **private** until the submission deadline and switch it to **public** at submission, as required by Section 9.2 of the project specification.

---

## Challenge Results — 1st Place Overall — Our TEAM (TEAM 5)

**Our TEAM (TEAM 5)** finished **1st overall** in the **MCT443 · Autonomous Robot Challenge** with a combined time of **18.61 s** (**4.71 s faster** than 2nd place).

| Rank | Team | Task 1 (Lane Keeping) | Task 2 (Obstacle Avoidance) | Total Time | Bonus | Status |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **1st** | **Our TEAM (TEAM 5)** | **9.40 s** | **9.21 s** | **18.61 s** | **+5** | Finished |
| 2nd | Team 3 | 11.98 s | 11.33 s | 23.32 s | +4 | Finished |
| 3rd | Team 13 | 10.49 s | 16.00 s | 26.49 s | +3 | Finished |
| 4th | Team 7 | 13.07 s | 13.59 s | 26.66 s | +2 | Finished |

![MCT443 Autonomous Robot Challenge — Final Leaderboard (Our TEAM (TEAM 5), 1st Place)](docs/challenge_leaderboard.jpg)

---

## Repository Structure

```text
MCT443s-AMR-Autonomous-Vehicle/
├── README.md
├── .gitignore
├── docs/
│   └── challenge_leaderboard.jpg   # MCT443 Autonomous Robot Challenge 1st-place leaderboard
├── ros2_ws/
│   ├── Dockerfile                  # ros:humble-ros-base image for Raspberry Pi 4
│   ├── docker-compose.yml          # Host networking, /dev mount, ROS_DOMAIN_ID=7
│   ├── ros.sh                      # Shell helper inside container
│   ├── sync_to_pi.sh               # MD5-verified laptop -> Pi deployment script
│   ├── pi_panel/                   # Systemd web dashboard (ARM / GO / E-STOP / bags)
│   │   ├── amr_panel.py
│   │   ├── amr_robot.py
│   │   └── amr-panel.service
│   └── src/
│       ├── amr_perception/         # OpenCV IPM BEV + Black-Hat lane detector
│       │   ├── amr_perception/     # lane_core.py, lane_detector.py, ipm_calibrator.py
│       │   ├── config/             # lane_detector.yaml (calibrated homography)
│       │   ├── launch/             # perception.launch.py
│       │   └── test/               # test_lane_core.py
│       ├── amr_control/            # Control, supervisor, odometry, MCL & HW drivers
│       │   ├── amr_control/        # settings.py, drive_logic.py, drive_controller.py,
│       │   │                       # robot_driver.py, odometry_*, localization_*,
│       │   │                       # imu_node.py, encoder_node.py, ultrasonic_node.py,
│       │   │                       # servo_pwm.py, i2c_bus.py, teleop.py, panel_bridge.py
│       │   ├── launch/             # task1.launch.py, task2.launch.py, robot.launch.py, manual.launch.py
│       │   ├── rviz/               # amr.rviz
│       │   ├── imu_cal.json        # Calibrated MPU6050 axis mapping & bias
│       │   └── test/               # Offline pytest suites + steering_sim.py
│       └── amr_sim/                # Ignition Gazebo simulation (laptop-only)
│           ├── amr_sim/            # sim_hardware.py, sim_monitor.py, sim_tool.py, camera_delay.py
│           ├── launch/             # sim.launch.py
│           └── worlds/             # task1.sdf, task2.sdf, make_worlds.py
└── matlab_simulink/                # Optional MATLAB/Simulink Hybrid Digital Twin
    ├── hybrid_amr_ros_model.slx    # Closed-loop Simulink model
    ├── setup_hybrid_mission.m      # Hardware-calibrated parameters & drivingScenario
    ├── HybridMarkovMCL.m           # 300-particle Markov MCL System object
    ├── HybridUltrasonicBlock.m     # ultrasonicDetectionGenerator + median-3 filter
    ├── HybridChaseCamera3D.m       # 3D chase camera visualization
    ├── run_and_log_experiment.m    # Run simulation & export CSV/PNG/TXT logs
    ├── record_hybrid_video.m       # Export 3D animation video
    └── logs/                       # Verified experiment outputs
```

---

## System Architecture Summary

- **Perception (`amr_perception`, 10–12 Hz):** OV5647 grayscale image → homography IPM bird's-eye view (2.5 mm/px) → row glare clip → horizontal Black-Hat filter → sliding-window linear fit → `/lane/offset`, `/lane/heading`, `/lane/valid`, `/lane/index`, `/lane/stamp`.
- **State Estimation (`amr_control`):**
  - `odometry` (25 Hz): Encoders `ds` + MPU6050 gyro `yaw_rate`, Midpoint Runge-Kutta, 0.2 s stationary ZUPT, I2C spike rejection → `/odom`, `odom -> base_link` TF.
  - `localization` (10 Hz): 150-particle Markov Particle Filter (MCL, observer only on real car) → `/robot_pose`, `/particles`, `map -> odom` TF.
- **Control & Supervisor (`amr_control`, 30 Hz):**
  - 8-state priority FSM (`SENSOR_FAULT`, `OBSTACLE_STOP`, `DONE`, `WAITING`, `FINISHING`, `LANE_LOST`, `CHANGING`, `FOLLOW`).
  - `FOLLOW`: Odometry delay-predicted Modified Stanley (`STEER_SOURCE = "predict"` using `/lane/stamp`, fallback `STANLEY_YAW_DAMP = 0.2 s`), launch steering cap (`4° -> 15°`), and online gyro `AUTO_TRIM`.
  - `CHANGING`: Off-camera `/odom` cosine S-curve (`L_c = 2.2 m`, `0.5 m` settle) with Ackermann curvature feedforward `atan(L * kappa)`.
  - `FINISHING`: Remembered median lane centerline tracking from `9.0 m` to `10.0 m` (+ `STOP_HOLD_STEER`).
- **Hardware Actuation (`robot_driver`, 50 Hz):** GPIO18 hardware PWM steering servo (`83.5° + 0.8 * delta`, `±1.5°` backlash compensation, `300 deg/s` slew limit) + Hiwonder I2C `0x34` closed-loop speed control (`reg 51`, `0.5 s` ramp), `0.30 s` command watchdog, and latched `/estop`.

---

## Prerequisites

- **Real Robot (Raspberry Pi 4):** Docker + Docker Compose, Ubuntu/Raspberry Pi OS, I2C enabled (`/dev/i2c-1`), hardware PWM overlay on GPIO18 (`dtoverlay=pwm,pin=18,func=2`).
- **Laptop (Simulation & Development):** Ubuntu 22.04, **ROS 2 Humble**, **Ignition Gazebo** (`ros_gz_bridge`), Python 3.10+, `pytest`, `numpy`, `opencv-python`.
- **Optional MATLAB Twin:** MATLAB/Simulink R2024a+ with Automated Driving Toolbox, Robotics System Toolbox, Navigation Toolbox, and Stateflow.

---

## 1. Build the ROS 2 Workspace (Laptop or Inside Pi Container)

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/amr_build && cd ~/amr_build
colcon build --symlink-install --base-paths /path/to/MCT443s-AMR-Autonomous-Vehicle/ros2_ws/src
source ~/amr_build/install/setup.bash
```

> With `--symlink-install`, edits to `settings.py` or Python files take effect immediately on relaunch without rebuilding.

---

## 2. Run Ignition Gazebo Simulation (Laptop)

Simulation runs on isolated domain **`ROS_DOMAIN_ID=77`** (`ROS_LOCALHOST_ONLY=1`) so it can never conflict with the physical robot (domain **`7`**).

```bash
source ~/amr_build/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
ros2 daemon stop

# Launch Task 1 (single lane) or Task 2 (dual lane with obstacles)
ros2 launch amr_sim sim.launch.py task:=1 rviz:=true
ros2 launch amr_sim sim.launch.py task:=2 rviz:=true

# Optional realistic perturbations & custom obstacle layouts
ros2 launch amr_sim sim.launch.py task:=2 obstacles:=random seed:=7
ros2 launch amr_sim sim.launch.py task:=2 backlash:=3.0 camera_delay:=0.15 camera_hz:=15
```

Start the run and inspect or modify the world from a second terminal:

```bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
ros2 run amr_sim sim_tool go
ros2 run amr_sim sim_tool obstacle add 6.0 left
ros2 topic echo /mission/state
```

Simulation metrics (stop position, elapsed time, lane offset, tape touches, obstacle clearance) print automatically when the run ends and export to `/tmp/amr_sim_task<N>_<time>.csv`.

---

## 3. Run on the Physical Robot (Raspberry Pi 4 Docker)

Build and enter the container inside `ros2_ws/`:

```bash
cd ros2_ws
docker compose up -d --build
docker exec -it amr_ros2 bash
# Inside container (ROS_DOMAIN_ID=7 is set automatically):
cd /ros2_ws && colcon build --symlink-install
source /ros2_ws/install/setup.bash
```

Launch either task:

```bash
# Task 1: single 40 cm lane, 10 m, stop on obstacle
ros2 launch amr_control task1.launch.py speed:=1.0

# Task 2: dual lane, ultrasonic-triggered lane changes, 10 m
ros2 launch amr_control task2.launch.py speed:=1.0 start_lane:=0

# Temporary one-run override without editing settings.py
AMR_SETTINGS="FULL_SPEED=0.4;STOP_DISTANCE_M=2.0" ros2 launch amr_control task2.launch.py

# Trigger start (when WAIT_FOR_GO=True)
ros2 topic pub --once /mission/go std_msgs/msg/Empty "{}"

# Software E-STOP
ros2 topic pub --once /estop std_msgs/msg/Empty "{}"
```

To sync code from laptop to Pi with MD5 verification and rebuild:

```bash
cd ~/amr_ws
./sync_to_pi.sh        # dry run
./sync_to_pi.sh --go   # backup, sync, verify md5, build, restart panel
```

---

## 4. Offline Unit Tests (No Robot or Gazebo Required)

```bash
source /opt/ros/humble/setup.bash
source ~/amr_build/install/setup.bash

cd ros2_ws/src/amr_control
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -p no:cacheprovider test

cd ../amr_perception
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -p no:cacheprovider test

# Offline Stanley noise/delay tuning simulator
python3 ../amr_control/test/steering_sim.py
```

---

## 5. Run the Optional MATLAB/Simulink Hybrid Digital Twin

Open MATLAB in `matlab_simulink/`:

```matlab
setup_hybrid_mission          % Load calibrated chassis/track params & drivingScenario
open_system('hybrid_amr_ros_model')
run_and_log_experiment        % Run mission and save CSV/PNG/TXT logs under logs/
```

---

## Key Runtime Configuration (`ros2_ws/src/amr_control/amr_control/settings.py`)

| Parameter | Default | Description |
|---|---:|---|
| `STANLEY_K` / `STANLEY_HEADING_GAIN` | `1.0` / `0.6` | Modified Stanley gains |
| `STEER_SOURCE` / `CAM_DELAY_S` | `"predict"` / `0.20 s` | Odometry delay compensation using `/lane/stamp` |
| `STANLEY_YAW_DAMP` | `0.2 s` | Fallback IMU gyro damping when prediction is off |
| `AUTO_TRIM` / `STEERING_TRIM_DEG` | `True` / `-0.7°` | Online gyro straight-zero calibration (`±7.0°` max) |
| `LANE_CHANGE_LENGTH_M` / `SETTLE_M` | `2.2 m` / `0.5 m` | Off-camera cosine S-curve dimensions |
| `SWITCH_RANGE` / `STOP_RANGE` | `2.00 m` / `0.25 m` | Lane-change trigger and emergency stop |
| `OBSTACLE_CONFIRM_READINGS` | `6` | Consecutive approaching readings starting `>= 0.90 m` |
| `SERVO_CENTER_DEG` / `SERVO_BACKLASH_DEG` | `83.5°` / `3.0°` | Linkage center & `±1.5°` hysteresis backlash comp |
| `CMD_TIMEOUT` / `ESTOP_HOLD_S` | `0.30 s` / `2.0 s` | Hardware watchdog and latched E-STOP duration |

---

## License

MIT License — MCT443s Autonomous Mobile Robot Team.
