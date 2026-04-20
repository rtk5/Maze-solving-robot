# 🤖 WallWhisperer — Autonomous Maze-Solving Robot

> A ROS 2 + Gazebo simulation of a differential-drive robot that autonomously navigates a custom maze using the **right-hand rule** wall-following algorithm — no map, no GPS, no prior knowledge required.

![ROS 2](https://img.shields.io/badge/ROS_2-Humble-blue?logo=ros)
![Gazebo](https://img.shields.io/badge/Gazebo-Classic-orange)
![Python](https://img.shields.io/badge/Python-3.10+-green?logo=python)
![License](https://img.shields.io/badge/License-Apache_2.0-lightgrey)

---

## Table of Contents

- [Overview](#overview)
- [How It Works](#how-it-works)
  - [The Right-Hand Rule](#the-right-hand-rule)
  - [LIDAR Sensing](#lidar-sensing)
  - [State Machine](#state-machine)
  - [The P-Controller](#the-p-controller)
- [System Architecture](#system-architecture)
- [Project Structure](#project-structure)
- [Key Files Explained](#key-files-explained)
- [Robot Description](#robot-description)
- [Maze World](#maze-world)
- [Prerequisites](#prerequisites)
- [Installation & Build](#installation--build)
- [Running the Simulation](#running-the-simulation)
- [Tuning Parameters](#tuning-parameters)
- [Design Decisions](#design-decisions)
- [Why Not SLAM / TurtleSim / A*?](#why-not-slam--turtlesim--a)
- [Known Limitations](#known-limitations)
- [Troubleshooting](#troubleshooting)

---

## Overview

WallWhisperer is a ROS 2 robotics project that simulates an autonomous ground robot solving a maze entirely from real-time sensor data. The robot:

- Has no pre-loaded map of the maze
- Uses a 360° simulated LIDAR to measure distances to surrounding walls
- Runs a reactive right-hand rule algorithm to decide its next move
- Publishes velocity commands that drive a physically simulated differential-drive robot through Gazebo

The robot spawns at position `(-5.0, 5.0)` in the scaled maze world and navigates to the exit using only what it can currently "see" with its LIDAR.

---

## How It Works

### The Right-Hand Rule

The right-hand rule is a classic maze-solving heuristic: **always keep your right hand touching a wall**. Translated to a robot:

1. If there is a wall ahead → turn left (in place)
2. If there is open space to the right → turn right to find the wall again
3. If there is a wall to the right → move forward while maintaining a fixed distance from it

This guarantees the robot will find the exit in any **simply-connected maze** — one where all inner walls are connected to the outer boundary with no floating island walls.

### LIDAR Sensing

The robot's LIDAR sensor generates 360 distance readings per scan (one per degree), published as a `sensor_msgs/LaserScan` message on the `/scan` topic. The indices are:

```
Index 0   = directly forward
Index 90  = directly left  (counter-clockwise convention)
Index 270 = directly right
```

The solver divides this into four sectors and takes the **minimum distance** in each (closest obstacle):

| Sector       | Index Range | Meaning                              |
|--------------|-------------|--------------------------------------|
| `front`      | 170 – 190   | Dead ahead ± 10°                     |
| `front_right`| 120 – 170   | Forward-right corner                 |
| `right`      | 80  – 100   | 90° starboard                        |
| `left`       | 260 – 280   | 90° port                             |

`inf` and `nan` values (no obstacle in range) are filtered out before the minimum is computed. If all values in a sector are `inf`, it defaults to `10.0 m`.

### State Machine

The `scan_callback` runs at 10 Hz and evaluates these conditions in strict priority order:

```
┌─────────────────────────────────────┐
│         New /scan message           │
└──────────────────┬──────────────────┘
                   │
         front < 0.6 m?
          ┌────────┴────────┐
         YES               NO
          │                │
     TURN_LEFT      right > 0.7 m?
    (spin in place)  ┌─────┴─────┐
                    YES          NO
                     │           │
                TURN_RIGHT   FOLLOW_WALL
               (arc right)  (P-controller)
```

**TURN_LEFT** — Obstacle detected ahead. Robot stops linear motion and rotates counter-clockwise (positive `angular.z`) until the front is clear.

**TURN_RIGHT** — No wall on the right. Robot arcs to the right at reduced speed to locate a wall and re-engage following mode.

**FOLLOW_WALL** — Wall detected on the right at a followable distance. Robot moves forward while a proportional controller adjusts heading to maintain exactly 0.5 m from the right wall.

### The P-Controller

In `FOLLOW_WALL` state, a simple proportional controller keeps the robot at the target wall distance:

```python
error      = right - WALL_FOLLOW_DIST    # e.g. right=0.65, error=+0.15 (too far)
correction = WALL_ALIGN_GAIN * error     # 1.2 × 0.15 = 0.18 rad/s
cmd.angular.z = -correction              # steer right (negative = clockwise)
```

- If `right > 0.5` (too far from wall): error is positive → negative angular.z → steers right toward wall
- If `right < 0.5` (too close to wall): error is negative → positive angular.z → steers left away from wall
- If `right == 0.5`: error is zero → drives straight

This keeps the robot tracking smoothly along corridors without oscillation at the chosen gain of 1.2.

---

## System Architecture

```
┌─────────────────────────────────────────────────────────┐
│                        Gazebo                           │
│                                                         │
│  ┌─────────────────┐        ┌───────────────────────┐   │
│  │  LIDAR Plugin   │        │  Diff Drive Plugin    │   │
│  │ (ray sensor)    │        │ (libgazebo_ros_       │   │
│  │                 │        │  diff_drive.so)       │   │
│  └────────┬────────┘        └──────────┬────────────┘   │
│           │                            │                │
└───────────┼────────────────────────────┼────────────────┘
            │ /scan                      │ /cmd_vel
            │ (LaserScan)                │ (Twist)
            ▼                            ▲
┌───────────────────────────────────────────────────────┐
│                   ROS 2 Middleware                     │
└───────────────────────────────────────────────────────┘
            │                            │
            ▼                            │
┌───────────────────────┐                │
│    MazeSolver Node    │────────────────┘
│  (maze_solver.py)     │
│                       │
│  scan_callback()      │
│  ├─ sector_min()      │
│  ├─ state machine     │
│  └─ publish Twist     │
└───────────────────────┘

Additional nodes (launched automatically):
  robot_state_publisher  →  /tf, /tf_static  (URDF → transforms)
  gazebo                 →  physics engine, sensor simulation
  spawn_entity           →  loads robot URDF into Gazebo at startup
```

**Topic summary:**

| Topic           | Type                        | Direction         | Purpose                          |
|-----------------|-----------------------------|-------------------|----------------------------------|
| `/scan`         | `sensor_msgs/LaserScan`     | Gazebo → Solver   | 360° LIDAR distance readings     |
| `/cmd_vel`      | `geometry_msgs/Twist`       | Solver → Gazebo   | Linear/angular velocity commands |
| `/tf`           | `tf2_msgs/TFMessage`        | RSP → All         | Robot coordinate frame tree      |
| `/odom`         | `nav_msgs/Odometry`         | Gazebo → All      | Odometry (published but unused)  |

---

## Project Structure

```
ros2_ws/
└── src/
    └── my_bot/
        ├── package.xml                    # ROS 2 package manifest
        ├── CMakeLists.txt                 # ament_cmake build config
        │
        ├── scripts/
        │   └── maze_solver.py             # ★ Main algorithm (right-hand rule)
        │
        ├── launch/
        │   ├── launch_sim.launch.py       # ★ Master launch file
        │   └── rsp.launch.py              # Robot state publisher launch
        │
        ├── description/
        │   ├── robot.urdf.xacro           # Root URDF entry point
        │   ├── robot_core.xacro           # Chassis, wheels, LIDAR geometry
        │   ├── gazebo_control.xacro       # Diff drive + sensor plugins
        │   ├── camera.xacro               # Camera sensor (optional)
        │   └── inertial_macros.xacro      # Helper macros for inertia tensors
        │
        ├── worlds/
        │   ├── maze_world_scaled.world    # ★ Main demo maze (SDF)
        │   ├── maze.world                 # Smaller test maze (SDF)
        │   ├── empty.world                # Empty world for testing
        │   └── house.world                # Alternative environment
        │
        └── config/
            └── empty.yaml                 # Config placeholder
```

★ = files you need to know for the demo

---

## Key Files Explained

### `scripts/maze_solver.py` — The Brain

The entire algorithm in ~80 lines of Python. A ROS 2 node that:

1. Subscribes to `/scan` (LIDAR data)
2. Slices the 360-element range array into 4 sectors
3. Evaluates the 3-state decision tree
4. Publishes a `Twist` message to `/cmd_vel`

```python
class MazeSolver(Node):
    def __init__(self):
        super().__init__('maze_solver')
        self.sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
```

The `qos_profile_sensor_data` QoS profile uses **best-effort** reliability — appropriate for sensor data where a dropped packet is better than waiting for retransmission.

---

### `launch/launch_sim.launch.py` — One Command to Rule Them All

Starts everything in sequence:

1. **`rsp.launch.py`** — processes the xacro URDF and starts `robot_state_publisher` (broadcasts TF frames)
2. **`gazebo.launch.py`** — starts Gazebo with the maze world loaded
3. **`spawn_entity.py`** — spawns the robot into Gazebo at `(-5.0, 5.0, 0.1)` facing East
4. **`maze_solver`** node — starts the algorithm immediately after spawn

The world file is a launch argument with a default:
```bash
ros2 launch my_bot launch_sim.launch.py world:=maze_world_scaled.world
```

---

### `description/robot_core.xacro` — The Robot Body

Defines the physical robot as URDF links and joints:

| Component      | Type       | Dimensions              | Mass   |
|----------------|------------|-------------------------|--------|
| Chassis        | Box        | 0.3 × 0.3 × 0.15 m     | 0.5 kg |
| Left wheel     | Cylinder   | r=0.05 m, l=0.04 m      | 0.1 kg |
| Right wheel    | Cylinder   | r=0.05 m, l=0.04 m      | 0.1 kg |
| Caster wheel   | Sphere     | r=0.05 m                | 0.1 kg |
| LIDAR          | Cylinder   | r=0.03 m, l=0.05 m      | 0.05 kg|

LIDAR sensor configuration (inside the xacro):
- **360 rays**, horizontal scan
- **Range:** 0.1 m – 5.0 m
- **Update rate:** 10 Hz
- **Output:** `sensor_msgs/LaserScan` on `/scan`

---

### `description/gazebo_control.xacro` — Making It Move

Loads `libgazebo_ros_diff_drive.so` which translates `Twist` messages into actual wheel velocities:

```xml
<wheel_separation>0.35</wheel_separation>   <!-- 35 cm between wheels -->
<wheel_diameter>0.1</wheel_diameter>         <!-- 10 cm diameter wheels -->
<max_wheel_torque>200</max_wheel_torque>
<max_wheel_acceleration>10.0</max_wheel_acceleration>
```

Given a `Twist` command with `linear.x = v` and `angular.z = ω`:
```
left_wheel_speed  = (v - ω × wheel_separation/2) / wheel_radius
right_wheel_speed = (v + ω × wheel_separation/2) / wheel_radius
```

---

### `worlds/maze_world_scaled.world` — The Arena

An SDF (Simulation Description Format) file defining the maze environment. Each wall is a `<model>` with:
- `<static>true</static>` — walls don't move under physics
- `<collision>` geometry — for physics contact detection
- `<visual>` geometry — for rendering

The scaled world is larger than `maze.world`, giving the robot room to navigate without the tight clearances that can cause physics instability.

---

## Robot Description

```
         ┌───────────────────────────────┐
         │                               │
 ●───────│          [LIDAR]              │───────●
Left     │                               │      Right
Wheel    │         Chassis               │      Wheel
         │        (white box)            │
         │                               │───── ● Caster
         └───────────────────────────────┘

Side view:
         ___LIDAR___
        |           |
  ○─────|  Chassis  |─────○     ●
  L     |___________|     R   Caster
```

The robot is a **two-wheeled differential drive** with a passive front caster for stability. The LIDAR is mounted on top of the chassis at `(0.1, 0, 0.2)` relative to the chassis origin, giving it an unobstructed 360° view.

---

## Maze World

The maze uses a coordinate system where:
- **Start position:** `(-5.0, 5.0)` — top-left region
- Walls are static box models placed at specific XYZ coordinates in the SDF
- The ground plane and sun are included from Gazebo's model library

The maze is **simply-connected** — all walls physically connect to the outer boundary. This is a prerequisite for the right-hand rule to guarantee exit.

---

## Prerequisites

| Dependency      | Version       | Notes                                      |
|-----------------|---------------|--------------------------------------------|
| Ubuntu          | 22.04 LTS     | Jammy — required for ROS 2 Humble          |
| ROS 2           | Humble Hawksbill | LTS release                             |
| Gazebo          | Classic (11)  | `gazebo_ros_pkgs` bridge required          |
| Python          | 3.10+         | Ships with Ubuntu 22.04                    |
| colcon          | Latest        | `python3-colcon-common-extensions`         |
| xacro           | Latest        | `ros-humble-xacro`                         |

Install ROS 2 Humble: https://docs.ros.org/en/humble/Installation.html

Install Gazebo and ROS 2 dependencies:
```bash
sudo apt install ros-humble-gazebo-ros-pkgs \
                 ros-humble-xacro \
                 ros-humble-robot-state-publisher \
                 python3-colcon-common-extensions
```

---

## Installation & Build

### 1. Create or use your ROS 2 workspace

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws
```

### 2. Clone / place the package

```bash
# If cloning from GitHub:
cd ~/ros2_ws/src
git clone https://github.com/<your-username>/wallwhisperer.git my_bot

# Or if you already have the src folder:
cp -r /path/to/src/my_bot ~/ros2_ws/src/
```

### 3. Source ROS 2

```bash
source /opt/ros/humble/setup.bash
```

> **Tip:** Add this to your `~/.bashrc` so you don't have to run it every session:
> ```bash
> echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
> ```

### 4. Build the package

```bash
cd ~/ros2_ws
colcon build --packages-select my_bot
```

Successful output looks like:
```
Starting >>> my_bot
Finished <<< my_bot [Xs]
Summary: 1 package finished [Xs]
```

### 5. Source the workspace install

```bash
source install/setup.bash
```

> ⚠️ **Important:** You must re-run steps 4 and 5 after every code change, even changes to Python files.

---

## Running the Simulation

### Launch everything (Gazebo + robot + solver)

```bash
ros2 launch my_bot launch_sim.launch.py
```

This single command:
- Starts Gazebo with the scaled maze world
- Spawns the robot at the start position
- Starts the `robot_state_publisher`
- Starts the `maze_solver` node

You should see Gazebo open, the robot appear in the maze, and it will start moving within a second or two.

### Use a different world

```bash
ros2 launch my_bot launch_sim.launch.py world:=maze.world
```

### Monitor what the robot is seeing (in a separate terminal)

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

# Watch LIDAR data:
ros2 topic echo /scan

# Watch velocity commands being published:
ros2 topic echo /cmd_vel

# Check all active topics:
ros2 topic list

# Check topic publish rate:
ros2 topic hz /scan
```

### Run the solver separately (if Gazebo is already running)

```bash
ros2 run my_bot maze_solver.py
```

### Rebuild and relaunch after code changes

```bash
cd ~/ros2_ws
colcon build --packages-select my_bot && source install/setup.bash
ros2 launch my_bot launch_sim.launch.py
```

---

## Tuning Parameters

All tuning parameters are defined at the top of `maze_solver.py`:

```python
self.WALL_FOLLOW_DIST = 0.5   # desired distance to right wall (m)
self.FRONT_CLEAR_DIST = 0.6   # obstacle threshold ahead — trigger left turn (m)
self.RIGHT_OPEN_DIST  = 0.7   # right is "open" if distance > this value (m)

self.LINEAR_SPEED     = 0.18  # forward speed (m/s)
self.TURN_SPEED       = 0.55  # turning speed (rad/s) ≈ 31.5°/s
self.WALL_ALIGN_GAIN  = 1.2   # P-gain for right-wall following
```

### Understanding the values

**`LINEAR_SPEED = 0.18 m/s`**
At 10 Hz LIDAR update rate, the robot moves ~1.8 cm between scans — small enough to react before hitting any wall. Faster speeds risk outrunning the sensor update cycle.

**`TURN_SPEED = 0.55 rad/s`**
0.55 rad/s ≈ 31.5°/s. A 90° turn (most common in a grid maze) takes ~2.9 seconds. The TURN_RIGHT state uses `0.55 × 0.8 = 0.44 rad/s` because it combines rotation with forward motion.

**`FRONT_CLEAR_DIST = 0.6 m`**
Must be large enough to give the robot time to complete a turn before hitting the wall. At 0.18 m/s, 0.6 m gives ~3.3 seconds of reaction time (the robot is also decelerating angular during this window).

**`RIGHT_OPEN_DIST = 0.7 m`**
Must be > `WALL_FOLLOW_DIST` to avoid ambiguity. The 0.2 m gap between 0.5 and 0.7 creates a stable hysteresis band — once following, the robot won't immediately switch to TURN_RIGHT from small measurement noise.

**`WALL_ALIGN_GAIN = 1.2`**
Higher gain → faster correction → more oscillation risk. Lower gain → sluggish correction → robot drifts. 1.2 is experimentally stable for this robot's speed and the maze's corridor widths.

### Effect of changes

| Parameter              | Increase                              | Decrease                           |
|------------------------|---------------------------------------|------------------------------------|
| `LINEAR_SPEED`         | Faster solve, more collision risk     | Safer, slower                      |
| `TURN_SPEED`           | Snappier turns, overshoot risk        | Smoother, slower turns             |
| `WALL_ALIGN_GAIN`      | Tighter tracking, oscillation risk    | Gentle tracking, wider arc         |
| `FRONT_CLEAR_DIST`     | Earlier braking, more cautious        | Later braking, faster but riskier  |
| `WALL_FOLLOW_DIST`     | Hugs wall tighter                     | More centred in corridor           |

---

## Design Decisions

### Why a state machine instead of a single formula?

The three states have distinct physical interpretations and different velocity profiles. A unified formula would need to handle discontinuities (stop vs. move forward) which leads to poor transitions and corner-case bugs. The explicit state machine is also far easier to debug — the logs print the state on every tick, so you can trace exactly what the robot was thinking at any point.

### Why proportional-only (P) control for wall following?

A full PID controller would add integral wind-up risk and derivative noise amplification. At low speeds in a maze, the robot doesn't need aggressive disturbance rejection. The P-controller with gain 1.2 provides sufficient correction bandwidth and the behaviour is easy to reason about and tune.

### Why `qos_profile_sensor_data` for the LIDAR subscription?

This profile uses **best-effort** reliability and **volatile** durability. For sensor data, it's better to skip a scan than to queue stale data. If the solver is briefly busy, the next fresh scan is more valuable than a buffered old one. Using the default reliable QoS with Gazebo's sensor publishers can cause QoS incompatibility warnings and dropped connections.

### Why Gazebo Classic instead of Gazebo Ignition/Fortress?

Gazebo Classic (version 11) has mature, stable ROS 2 bridges via `gazebo_ros_pkgs`. The `libgazebo_ros_diff_drive.so` and `libgazebo_ros_ray_sensor.so` plugins are battle-tested. Ignition/Gz is the future but the tooling and plugin ecosystem is still maturing for ROS 2 Humble.

---

## Why Not SLAM / TurtleSim / A*?

### TurtleSim

TurtleSim is a 2D, physics-free tutorial tool. It has no collision detection, no sensor simulation, no differential drive model, and no 3D environment. It's appropriate for learning ROS 2 topics and services — not for simulating a robot navigating a physical environment.

### SLAM (Simultaneous Localisation and Mapping)

SLAM solves a fundamentally harder problem: build a map while navigating an unknown environment, then plan paths on that map. It requires:

- A SLAM package (e.g. SLAM Toolbox)
- Navigation stack (Nav2) with costmaps, planners, and controllers
- Odometry fusion (robot_localization or EKF)
- Significant parameter tuning across 5+ packages

The right-hand rule solves maze navigation with **zero map, zero planning, zero extra dependencies** — just sensor → decision → actuate. For a maze with a guaranteed simply-connected structure, wall following is the optimal-simplicity solution.

### A\* / Dijkstra Path Planning

Graph search algorithms require a **complete map** before they can compute a path. Without a pre-loaded map, you'd need SLAM first (see above). The right-hand rule is an *online* algorithm — it operates purely on current sensor readings with no memory of where it's been.

### Random walk / bug algorithms

Simpler reactive algorithms (random turning, Bug0, Bug1) don't guarantee exit in structured mazes and tend to get stuck in local loops. The right-hand rule is the simplest algorithm that provides a theoretical guarantee for simply-connected mazes.

---

## Known Limitations

**Simply-connected maze assumption**
The right-hand rule fails in mazes with *island walls* — inner obstacles not connected to the outer boundary. The robot can get trapped circling the island forever. The provided maze worlds are designed to be simply-connected.

**No loop detection**
The algorithm has no memory of visited positions. If it somehow enters a degenerate configuration it will not self-recover beyond normal state transitions.

**LIDAR index assumption**
The sector indices (170–190 for front, etc.) assume a 360-sample LIDAR where index 0 = forward. If you swap in a different LIDAR configuration with a different zero-angle or sample count, the sector indices must be recalculated.

**Narrow corridor performance**
In corridors narrower than ~0.8 m, the `RIGHT_OPEN_DIST` and `WALL_FOLLOW_DIST` thresholds may need adjustment to prevent the robot from triggering TURN_LEFT due to wall proximity.

---

## Troubleshooting

**Gazebo opens but robot doesn't appear**
```bash
# Check if robot_state_publisher is publishing the description:
ros2 topic echo /robot_description --once
```

**`maze_solver.py` not found by ros2 run**
```bash
# Ensure it's marked executable and rebuilt:
chmod +x src/my_bot/scripts/maze_solver.py
colcon build --packages-select my_bot
source install/setup.bash
```

**QoS incompatibility warnings on /scan**
The solver uses `qos_profile_sensor_data`. If you see QoS mismatch warnings, verify the LIDAR plugin is outputting `sensor_msgs/LaserScan` (not `PointCloud2`) by checking the xacro: `<output_type>sensor_msgs/LaserScan</output_type>`.

**Robot vibrates or spins in place**
Lower `WALL_ALIGN_GAIN` (try 0.8) and check that `RIGHT_OPEN_DIST > WALL_FOLLOW_DIST`. If both are equal, the robot will oscillate between FOLLOW_WALL and TURN_RIGHT states.

**`colcon build` fails with missing packages**
```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-xacro
rosdep install --from-paths src --ignore-src -r -y
```

---

## License

Apache 2.0 — see [LICENSE.md](LICENSE.md)

---

*Built with ROS 2 Humble · Gazebo Classic · Python 3 · colcon · xacro*
