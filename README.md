# Warehouse Swarm Coordination

**A ROS 2 and Gazebo Classic research prototype for studying decentralized coordination and reactive navigation in multi-robot warehouse environments.**

<p align="left">
  <a href="https://github.com/ayulikhar/Warehouse-Swarm"><img src="https://img.shields.io/github/stars/ayulikhar/Warehouse-Swarm?style=flat-square&logo=github&label=stars" alt="GitHub stars"></a>
  <a href="https://github.com/ayulikhar/Warehouse-Swarm/network/members"><img src="https://img.shields.io/github/forks/ayulikhar/Warehouse-Swarm?style=flat-square&logo=github&label=forks" alt="GitHub forks"></a>
  <a href="https://github.com/ayulikhar/Warehouse-Swarm/issues"><img src="https://img.shields.io/github/issues/ayulikhar/Warehouse-Swarm?style=flat-square&logo=github" alt="GitHub issues"></a>
  <img src="https://img.shields.io/github/languages/top/ayulikhar/Warehouse-Swarm?style=flat-square" alt="Top language">
  <img src="https://img.shields.io/badge/ROS_2-Humble-22314E?style=flat-square&logo=ros" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Simulator-Gazebo_Classic-orange?style=flat-square" alt="Gazebo Classic">
  <img src="https://img.shields.io/badge/Status-Research_prototype-6f42c1?style=flat-square" alt="Research prototype">
</p>

---

## Overview

Warehouse-Swarm is an experimental multi-robot simulation project built around a simple question:

> How can a small group of mobile robots coordinate their motion using local state information and lightweight behavioural rules?

The repository contains a single-robot navigation baseline and experimental multi-robot branches. The multi-robot controller uses a Boids-inspired combination of **separation, alignment and cohesion** to generate motion commands for three simulated differential-drive robots. A separate reactive controller uses LiDAR scans to avoid nearby obstacles.

The work is intended as a starting point for controlled experiments in decentralized robot coordination. It is a simulation prototype—not a validated warehouse deployment or a complete multi-robot navigation stack.

## Repository scope

The implementations are distributed across branches. They should not be interpreted as one fully integrated system.

| Branch | Scope |
|---|---|
| [`main`](https://github.com/ayulikhar/Warehouse-Swarm/tree/main) | Default branch; older single-robot warehouse simulation and reactive LiDAR obstacle-avoidance baseline |
| [`two-bot-system`](https://github.com/ayulikhar/Warehouse-Swarm/tree/two-bot-system) | Two-robot system development snapshot |
| [`three-bot-system`](https://github.com/ayulikhar/Warehouse-Swarm/tree/three-bot-system) | Three-robot system development snapshot |
| [`multi-robot-test`](https://github.com/ayulikhar/Warehouse-Swarm/tree/multi-robot-test) | Multi-robot testing and integration work |
| [`stable-working`](https://github.com/ayulikhar/Warehouse-Swarm/tree/stable-working) | Stable-working development snapshot |
| [`swarm-v1-flocking`](https://github.com/ayulikhar/Warehouse-Swarm/tree/swarm-v1-flocking) | Three-robot setup with Boids-inspired separation, alignment, cohesion and aggregation behaviours |
| [`swarm-v2-override`](https://github.com/ayulikhar/Warehouse-Swarm/tree/swarm-v2-override) | Flocking controller with a basic LiDAR-triggered obstacle override |
| [`swarm-v3-cafa`](https://github.com/ayulikhar/Warehouse-Swarm/tree/swarm-v3-cafa) | Experimental controller variant; implementation should be reviewed before drawing performance comparisons |
| [`nav2-integration`](https://github.com/ayulikhar/Warehouse-Swarm/tree/nav2-integration) | Zone-based goal-navigation development alongside the multi-robot codebase |
| [`env-zones-stable`](https://github.com/ayulikhar/Warehouse-Swarm/tree/env-zones-stable) | Environment and zone configuration development snapshot |

The current source does **not** provide a verified leader–follower formation controller, centralized task allocator, shared global planner or complete SLAM/navigation pipeline. Those are possible extensions, not claimed features.

## System architecture

### Multi-robot state and command flow

In the three-robot flocking implementation, the controller maintains a state record for each robot and subscribes to its odometry and laser scan topics. It publishes velocity commands independently for each robot.

```text
                  ROS 2 / Gazebo simulation
                             |
          +------------------+------------------+
          |                  |                  |
       robot1             robot2             robot3
          |                  |                  |
      /odom, /scan       /odom, /scan       /odom, /scan
          |                  |                  |
          +------------------+------------------+
                             |
                   Swarm controller node
                             |
             +---------------+---------------+
             |               |               |
          Boids rules    Neighbor state   Aggregation
             |               |               |
             +---------------+---------------+
                             |
                   Desired heading / speed
                             |
             +---------------+---------------+
             |               |               |
          /cmd_vel         /cmd_vel         /cmd_vel
```

The controller calculates each robot's motion from the available robot states. The implementation uses ROS 2 topics with per-robot namespaces; it does not implement a separate inter-robot communication protocol.

### Coordination rules

The flocking controller combines three behavioural terms:

| Rule | Purpose | Implementation |
|---|---|---|
| Separation | Reduce close-range crowding | Repulsive direction from nearby robots inside the separation radius |
| Alignment | Align motion direction | Average heading direction of neighbouring robots |
| Cohesion | Maintain group proximity | Direction toward the neighbours' centroid |
| Aggregation | Reconnect separated robots | Steer toward the closest available robot when no neighbours are inside the neighbourhood radius |

The weighted direction is formed from the three Boids terms:

```text
v_desired = w_sep * v_sep
          + w_align * v_align
          + w_cohesion * v_cohesion
```

The desired direction is converted into an angular command. Linear speed is reduced as the commanded turn rate increases.

### Reactive obstacle avoidance

The single-robot baseline processes `LaserScan` readings in front, left and right angular sectors. It uses a small state machine:

- **FORWARD:** move ahead while the front sector is clear.
- **TURN_LEFT / TURN_RIGHT:** rotate when an obstacle enters the front threshold.
- **Resume:** return to forward motion once the front clearance exceeds a release threshold.

The `swarm-v2-override` controller contains a simpler scan-triggered override: when its scan check detects a close return, it stops forward motion and commands a turn. This is a basic reactive behaviour, not a full local planner or safety-certified collision-avoidance system.

**Integration note:** In the three-robot launch file, per-robot obstacle-avoidance nodes are started. The flocking controller also publishes to the robots' `cmd_vel` topics. Do not run both command-producing controllers against the same robot simultaneously without first resolving command arbitration; competing publishers can produce unpredictable motion.

## Simulation configuration

The following values are controller configuration parameters found in the `swarm-v1-flocking` source. They are **not measured performance results**.

| Parameter | Configured value |
|---|---:|
| Number of robot states | 3 |
| Control timer period | 0.1 s (10 Hz target) |
| Maximum linear command | 0.30 m/s |
| Minimum linear command | 0.05 m/s |
| Maximum angular command | 0.80 rad/s |
| Separation radius | 1.50 m |
| Neighbourhood radius | 4.00 m |
| Separation weight | 2.50 |
| Alignment weight | 1.00 |
| Cohesion weight | 0.80 |

Values are hard-coded in the current controller rather than exposed as ROS parameters. The control timer period indicates the configured callback interval; actual execution frequency has not been benchmarked.

## Evaluation status

Quantitative evaluation is not yet documented in this repository. No collision-rate, navigation-success, formation-error, travel-time or multi-run statistics are reported here.

For a reproducible comparison, the following metrics are recommended:

| Metric | Definition | Status |
|---|---|---|
| Minimum inter-robot distance | Minimum pairwise separation over a run | Not measured |
| Collision count | Number of robot–robot and robot–obstacle contacts | Not measured |
| Group compactness | Mean distance from each robot to the group centroid | Not measured |
| Heading alignment | Dispersion of robot headings over time | Not measured |
| Task / route completion time | Simulated time to reach a defined endpoint or finish a trial | Not measured |
| Control-loop frequency | Observed callback rate under simulation load | Not measured |
| Repeatability | Variation across repeated runs and initial configurations | Not measured |

### Suggested experiment protocol

1. Fix the world, robot spawn positions and controller parameters.
2. Run each controller with the same initial conditions.
3. Record odometry, laser scans, velocity commands and contact/collision information.
4. Repeat each condition with multiple initial configurations or random seeds.
5. Report mean, standard deviation, number of trials and any excluded runs.
6. Compare behaviours only when the tested controllers and conditions are clearly specified.

Do not populate the table with estimates. Add results only after collecting and analysing simulation data.

## Software and dependencies

- Ubuntu Linux
- ROS 2 Humble
- Gazebo Classic with `gazebo_ros`
- Python 3
- `rclpy`
- ROS 2 message packages: `geometry_msgs`, `nav_msgs`, `sensor_msgs`
- `numpy` (used by the flocking controller branch)
- `xacro` and `robot_state_publisher`

Exact package versions and a pinned environment file are not currently provided.

## Build and run

The commands below use the ROS 2 package layout in the repository. Run them from a ROS 2 Humble environment.

### 1. Create a workspace and clone the repository

```bash
mkdir -p ~/warehouse_ws/src
cd ~/warehouse_ws/src
git clone https://github.com/ayulikhar/Warehouse-Swarm.git
cd Warehouse-Swarm
```

### 2. Select a branch

For the single-robot baseline:

```bash
git switch main
```

For the three-robot flocking implementation:

```bash
git switch swarm-v1-flocking
```

### 3. Install dependencies and build

Return to the workspace root:

```bash
cd ~/warehouse_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

### 4. Launch the simulation

```bash
ros2 launch warehouse_robot warehouse_robot.launch.py
```

The launch file starts Gazebo, publishes the robot descriptions and spawns the robot model(s). In the multi-robot branch, it also starts the per-robot reactive obstacle-avoidance nodes.

**Important:** The current multi-robot launch and flocking controller both publish velocity commands. Before running the flocking controller, disable or remove the per-robot obstacle-avoidance nodes from the launch configuration, or implement a single command-arbitration layer. Do not start competing controllers on the same `cmd_vel` topic.

After resolving that controller integration, the flocking node is exposed as:

```bash
ros2 run warehouse_robot swarm_controller_node
```

## ROS 2 interfaces

The multi-robot controller uses the following per-robot interfaces:

| Robot | Odometry input | LiDAR input | Velocity output |
|---|---|---|---|
| robot1 | `/robot1/odom` | `/robot1/scan` | `/robot1/cmd_vel` |
| robot2 | `/robot2/odom` | `/robot2/scan` | `/robot2/cmd_vel` |
| robot3 | `/robot3/odom` | `/robot3/scan` | `/robot3/cmd_vel` |

The flocking controller reads odometry to estimate planar position and yaw. Although it subscribes to laser scans in the v1 branch, those readings are not used in the v1 Boids control calculation.

## Limitations

- Simulation only; no physical robot deployment is documented.
- The flocking controller is configured for three named robots.
- Behavioural weights and radii are hard-coded in the current implementation.
- The v1 flocking calculation does not incorporate LiDAR obstacle repulsion.
- The obstacle-avoidance node is reactive and does not perform mapping, localization or global path planning.
- Controller arbitration between flocking and obstacle avoidance needs to be addressed before they are run together.
- No automated test suite, benchmark dataset or quantitative evaluation results are currently documented.

## Research directions

Potential extensions include:

- Adaptive behavioural weights under changing aisle density.
- Explicit safety constraints integrated into the coordination controller.
- Robust command arbitration between coordination and obstacle avoidance.
- Scaling experiments with different swarm sizes and initial configurations.
- Quantitative comparison of flocking parameters and coordination behaviours.
- Integration with task allocation and a global navigation stack.

These are proposed directions and are not part of the currently documented implementation.

## Repository structure

```text
Warehouse-Swarm/
├── src/
│   └── warehouse_robot/
│       ├── launch/
│       ├── urdf/
│       ├── worlds/
│       └── warehouse_robot/
│           ├── obstacle_avoidance_node.py
│           └── swarm_controller_node.py  # available on swarm branches
└── README.md
```

## Author

**Ayush Likhar**  
Automation & Robotics Engineering  
[GitHub](https://github.com/ayulikhar) · [LinkedIn](https://www.linkedin.com/in/ayush-likhar-2a067a273/)

---

*This repository is an ongoing experimental project. Descriptions and evaluation status should be updated as implementations and repeatable results are added.*
