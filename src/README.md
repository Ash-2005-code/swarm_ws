# ROS 2 Swarm Formation & Morphing 🤖📐

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-blue.svg)
![Python](https://img.shields.io/badge/Code-Python_3-yellow.svg)
![License](https://img.shields.io/badge/License-MIT-green.svg)
![Status](https://img.shields.io/badge/Status-Working-brightgreen)

A centralized multi-robot coordination system developed in **ROS 2 Humble** that enables a swarm of autonomous agents (TurtleBot3) to form geometric shapes and dynamically morph between them (Triangle $\to$ Vertical Line).

## 📸 Project Demo

### 1. The "God Eye" Perception
The system simulates an overhead camera/LiDAR. The blue lines below show the **Synthetic Laser Scans** that are generated mathematically and injected into each robot to prevent collisions:

![Synthetic Sensors](media/Screenshot%20from%202026-01-17%2011-58-17.png)

### 2. Autonomous Formation
Robots use these sensors to autonomously navigate and form a perfect Equilateral Triangle:

![Triangle Formation](media/Screenshot%20from%202026-01-17%2011-58-59.png)

### 3. Precision Reporting
Once the formation is complete, the system calculates the error for every robot and prints a "Final Report" to the terminal before morphing:

![Terminal Report](media/Screenshot%20from%202026-01-17%2011-59-35.png)

## 🚀 Key Features

* **Autonomous Shape Formation:** Robots autonomously calculate optimal assignments to form a **Triangle** and then morph into a **Vertical Line**.
* **Centralized Perception ("God Eye"):** Utilizes a simulated overhead camera/LiDAR system to track global positions of all agents.
* **Synthetic Sensor Injection:** Converts global perception data into **synthetic local LaserScan** messages for each robot, simulating onboard sensors without physical hardware.
* **Dynamic Collision Avoidance:** Implements **Artificial Potential Fields (APF)** to generate repulsive forces between robots and obstacles in real-time.

## 📦 Prerequisites

* **OS:** Ubuntu 22.04 LTS (Jammy Jellyfish)
* **Framework:** ROS 2 Humble Hawksbill
* **Simulation:** Gazebo Classic

## 🔧 Installation & Setup

### 1. Install System Dependencies
You must install the official TurtleBot3 simulation packages. This downloads the robot models to `/opt/ros/humble/share`.

```bash
sudo apt update
sudo apt install ros-humble-gazebo-ros-pkgs \
                 ros-humble-turtlebot3-gazebo \
                 ros-humble-turtlebot3-msgs \
                 ros-humble-turtlebot3-description
pip3 install scipy numpy

2. Configure Environment Variables (Crucial Step)

Since the robot models are installed in the system folder, you must export the model path so Gazebo can find the visual meshes (prevents the "Orange Screen" error).

Run these commands (or add them to your ~/.bashrc):
Bash

export TURTLEBOT3_MODEL=waffle
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:/opt/ros/humble/share/turtlebot3_gazebo/models

3. Clone and Build
Bash

# Create the workspace
mkdir -p ~/swarm_ws/src
cd ~/swarm_ws/src

# Clone the repository
git clone [https://github.com/ASH-2709/ros2-swarm-formation.git](https://github.com/ASH-2709/ros2-swarm-formation.git)

# Build
cd ~/swarm_ws
colcon build
source install/setup.bash

▶️ Usage
Launch the Swarm

This single launch file starts Gazebo, spawns 3 robots, and activates the control nodes.
Bash

ros2 launch swarm_control swarm.launch.py

Simulation Phases

    Spawn: 3 Robots appear in scattered positions.

    Triangle Formation: Robots autonomously navigate to form an Equilateral Triangle.

    Report Generation: Upon success (Error < 2cm), a "Final Report" is logged to the terminal.

    Morphing: The swarm automatically reconfigures into a Vertical Line.

📊 Sample Output
Plaintext

============================================================
FINAL REPORT: TRIANGLE (SUCCESS)
============================================================
[INFO] ID 1 | Target: (0.00, 1.20)  | Actual: (-0.00, 1.20) | Error: (0.00, 0.00)
[INFO] ID 2 | Target: (-1.04, -0.6) | Actual: (-1.04, -0.6) | Error: (0.00, -0.00)
[INFO] ID 3 | Target: (1.04, -0.6)  | Actual: (1.03, -0.6)  | Error: (-0.01, 0.00)
============================================================
MORPHING TO: VERTICAL LINE
