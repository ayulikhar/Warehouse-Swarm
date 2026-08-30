
# Constraint-Aware Multi-Robot Swarm Coordination

> **Decentralized multi-robot coordination and formation control for autonomous warehouse navigation using ROS2 and Gazebo.**

<p align="center">
  <b>ROS2</b> · <b>Gazebo</b> · <b>Multi-Robot Systems</b> · <b>Swarm Robotics</b> · <b>Formation Control</b> · <b>LiDAR</b>
</p>

## Overview

This project explores how multiple autonomous robots can **coordinate, form groups, and navigate cluttered warehouse environments without relying on a centralized controller**.

The system implements two complementary coordination paradigms:

```text
                    Multi-Robot Coordination
                             │
              ┌──────────────┴──────────────┐
              ▼                             ▼
       Swarm / Flocking              Formation Control
              │                             │
     Separation · Alignment          Leader → Follower
          · Cohesion                  Distance Regulation
              │                             │
              └──────────────┬──────────────┘
                             ▼
                 Constraint-Aware Navigation
                             │
                       LiDAR Perception
                             │
                             ▼
                    Collision Avoidance
```

The same warehouse environment is used to compare **emergent swarm behavior** with **structured formation-based coordination**.

---
# Demo
<img width="400" height="225" alt="warehouse (1)" src="https://github.com/user-attachments/assets/3d7ddecb-b12f-4019-ad4a-5e3980709d0f" />

## 🧠 Coordination Strategies

### Swarm Flocking

A decentralized Boids-inspired controller combines:

* **Separation** — maintain safe inter-robot distances
* **Alignment** — match neighboring robot headings
* **Cohesion** — remain connected to the swarm
* **Aggregation** — self-organize before coordinated motion

No single robot acts as a global coordinator; collective behavior emerges from local interactions.

### Leader–Follower Formation

A structured alternative uses a decentralized leader–follower topology:

```text
Robot 1 (Leader)
       │
       ▼
Robot 2 (Follower)
       │
       ▼
Robot 3 (Follower)
```

Followers regulate relative distance and heading while adapting their velocity during turns and obstacle interactions.

---

## Constraint-Aware Navigation

Collective coordination alone is insufficient in a cluttered warehouse.

A priority-based safety layer uses **LiDAR observations** to override nominal swarm or formation commands when collision risks are detected.

```text
Coordination Command
        │
        ▼
   Safety Layer
        │
   ┌────┴────┐
   │         │
Clear      Obstacle
   │         │
   ▼         ▼
Execute    Override
Command    / Avoid
```

This allows high-level collective behavior to coexist with local collision constraints.

---

## ROS2 Architecture

Each robot operates through its own ROS2 namespace and publishes local state and perception information.

Representative interfaces include:

```text
/robotX/odom
/robotX/scan
/robotX/cmd_vel
```

The architecture is designed around **decentralized ROS2 nodes**, allowing additional robots and coordination strategies to be introduced without redesigning the entire system.

The repository separates the different coordination architectures into dedicated branches:

* `feature/swarm-flocking` — decentralized flocking and constraint-aware navigation
* `feature/leader-follower` — leader–follower formation and platooning

---

## Demonstrated Behaviors

| Behavior               | Approach                                       |
| ---------------------- | ---------------------------------------------- |
| **Flocking**           | Decentralized separation, alignment & cohesion |
| **Aggregation**        | Self-organization before coordinated motion    |
| **Platooning**         | Leader–follower formation                      |
| **Obstacle Avoidance** | LiDAR-based local constraints                  |
| **Turn Handling**      | Adaptive velocity and angular control          |

The project specifically explores the trade-off between **emergent coordination** and **structured formation control** under the same environmental constraints.

---

## Key Contributions

* Decentralized multi-robot coordination using ROS2
* Boids-inspired flocking and aggregation
* Leader–follower formation control
* LiDAR-based obstacle perception
* Priority-based safety / constraint layer
* Turn-aware velocity adaptation
* Modular multi-agent architecture
* Common simulation environment for comparing coordination strategies

---

## Run

### Requirements

* ROS2 Humble
* Gazebo Classic
* Python
* `rclpy`

### Build

```bash
cd ~/warehouse_robot_ws
colcon build
source install/setup.bash
```

### Launch

```bash
ros2 launch warehouse_robot warehouse_robot.launch.py
```

### Flocking

```bash
ros2 run warehouse_robot swarm_controller_node
```

### Leader–Follower / Platooning

```bash
ros2 run warehouse_robot platooning_node
```

---

## Research Directions

The current system provides a foundation for studying:

* Multi-agent reinforcement learning
* Distributed task allocation
* Dynamic formation reconfiguration
* Communication-constrained coordination
* Warehouse traffic optimization
* Decentralized path planning
* Collision avoidance under dense traffic
* Sim-to-real multi-robot deployment

A natural next step is to move from hand-designed coordination rules toward **learned decentralized policies** while retaining explicit safety constraints.

---

## Stack

**ROS2 Humble · Gazebo Classic · Python · rclpy · LiDAR · Multi-Robot Systems**

---

### 👤 Author

**Ayush Likhar**

Robotics · Multi-Agent Systems · Autonomous Systems · Robot Learning · Motion & Control

<p align="center">
  <i>From local interactions to collective intelligence.</i> 🤖
</p>
