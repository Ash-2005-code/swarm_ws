# ROS 2 Swarm Formation & Morphing 🤖📐

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-blue.svg)
![Python](https://img.shields.io/badge/Code-Python_3-yellow.svg)
![Algorithm](https://img.shields.io/badge/Algo-SCP_%2B_Avoidance-orange.svg)
![License](https://img.shields.io/badge/License-MIT-green.svg)

A centralized multi-robot coordination system developed in **ROS 2 Humble**. This project implements **Sequential Convex Programming (SCP)** for optimal shape fitting, the **Hungarian Algorithm** for efficient task assignment, and a custom **Collision Avoidance System** for safe navigation.

## 📸 Project Demo

### 1. Initial State (Spawn)
The simulation begins with 3 TurtleBots spawned in random positions. The system initializes the "God's Eye" tracker for global localization.

![Initial Spawn](media/home.png)

### 2. The "God's Eye" AR Perception
A custom **ArUco Tracker** node acts as the global localization system. It visualizes:
* **Real-Time Poses:** Detected via simulated overhead camera.
* **Target Goals:** Red Crosses indicating the SCP-calculated targets.
* **Trajectories:** Green curves showing the predictive path.

![ArUco Tracking](media/aruco.png)

### 3. SCP Optimization & Triangle Formation
The system uses **SCP (via `scipy.optimize`)** to mathematically fit the desired shape (Triangle) to the swarm's current center of mass. This minimizes the total distance the robots need to travel.

![Triangle Formation](media/triangle.png)

### 4. Dynamic Morphing
The swarm supports dynamic reconfiguration. Once the error tolerance (<2cm) is met, the State Machine triggers a morph to the next geometric configuration.

**Vertical Formation:**
![Vertical Line](media/vertical.png)

**Horizontal Formation:**
![Horizontal Line](media/horizontal.png)

### 5. Precision Reporting
A live terminal report logs the exact position error for every robot. The mission only proceeds if the swarm error is below the strict tolerance threshold.

![Terminal Report](media/terminal.png)

## 🚀 Key Features

* **SCP Shape Optimization:** Uses **Sequential Convex Programming** to dynamically calculate the optimal Translation $(t_x, t_y)$, Rotation $(\theta)$, and Scale $(s)$ of the target shape to fit the current robot positions.
* **Hungarian Assignment:** Implements the **Hungarian Algorithm** (`linear_sum_assignment`) to optimally assign each robot to a specific vertex of the shape, ensuring the minimum total travel distance.
* **Collision Avoidance:** A local planning algorithm detects obstacles (walls, boxes, other robots) using LIDAR/Simulation data and steers the robot around them while maintaining progress toward the goal.
* **Smart Recovery Behavior:** Includes "Stuck Detection" logic that triggers autonomous recovery maneuvers (reverse & turn) if a robot gets trapped.
* **ArUco Localization:** Replaces noisy GPS/Odom with a precision computer vision system.

## 📦 Prerequisites

* **OS:** Ubuntu 22.04 LTS (Jammy Jellyfish)
* **Framework:** ROS 2 Humble Hawksbill
* **Simulation:** Gazebo Classic
* **Libraries:** `opencv-python`, `scipy`, `numpy`

## 🔧 Installation & Setup

### 1. Install System Dependencies

```bash
sudo apt update
sudo apt install ros-humble-gazebo-ros-pkgs \
                 ros-humble-turtlebot3-gazebo \
                 ros-humble-turtlebot3-msgs \
                 ros-humble-turtlebot3-description
pip3 install scipy numpy opencv-python

2. Configure Environment Variables

Add these lines to your ~/.bashrc to ensure Gazebo finds the robot models:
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
1. Launch the Simulation

This starts Gazebo, spawns the robots, and loads the world with obstacles.
Bash

ros2 launch swarm_control swarm_launch.py

2. Start the AR Visualizer

Open a new terminal to view the "God's Eye" tracker.
Bash

python3 ~/swarm_ws/src/swarm_control/scripts/aruco_tracker.py# ROS 2 Swarm Formation & Morphing 🤖📐

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-blue.svg)
![Python](https://img.shields.io/badge/Code-Python_3-yellow.svg)
![License](https://img.shields.io/badge/License-MIT-green.svg)
![Status](https://img.shields.io/badge/Status-Working-brightgreen)

A centralized multi-robot coordination system developed in **ROS 2 Humble** that enables a swarm of autonomous agents (TurtleBot3) to form geometric shapes, avoid obstacles using DWA, and dynamically morph between formations (Triangle $\to$ Vertical Line $\to$ Horizontal Line).

## 📸 Project Demo

### 1. Initial State (Spawn)
The simulation begins with 3 TurtleBots spawned in random or pre-set positions, ready to receive formation commands.

![Initial Spawn](media/home.png)

### 2. The "God's Eye" AR Perception
The system uses a custom **ArUco Tracker** node that acts as a global localization system. It visualizes the **Real-Time Position**, **Target Goals** (Red Crosses), and **Planned Trajectories** (Green Curves) in an Augmented Reality (AR) window.

![ArUco Tracking](media/aruco.png)

### 3. DWA Path Planning & Obstacle Avoidance
Robots utilize a **Dynamic Window Approach (DWA)** local planner to generate smooth, collision-free trajectories. They can autonomously navigate around static obstacles (boxes, cylinders) to reach their formation points.

![Triangle Formation](media/triangle.png)

### 4. Dynamic Morphing
The swarm supports dynamic reconfiguration. Once a shape is achieved (e.g., Triangle), the system verifies the error tolerance and automatically triggers a morph to the next shape (e.g., Vertical Line).

**Vertical Formation:**
![Vertical Line](media/vertical.png)

**Horizontal Formation:**
![Horizontal Line](media/horizontal.png)

### 5. Precision Reporting
A live terminal report logs the exact position error for every robot. The mission only proceeds if the swarm error is below the strict tolerance threshold (2cm).

![Terminal Report](media/terminal.png)

## 🚀 Key Features

* **ArUco Localization:** Replaces noisy GPS/Odom with a precision computer vision system using OpenCV and ArUco markers.
* **DWA Local Planner:** Implements a custom **Dynamic Window Approach** algorithm from scratch for smooth motion and obstacle avoidance.
* **Smart Visualization:** Includes a lightweight Python visualizer (`aruco_tracker.py`) that draws robot IDs, guide lines, and predicted paths on the camera feed.
* **Autonomous Morphing:** State machine logic handles the transition between different geometric configurations (Triangle, Line, Matrix).
* **Gazebo Simulation:** Fully integrated with Gazebo Classic for physics-based testing.

## 📦 Prerequisites

* **OS:** Ubuntu 22.04 LTS (Jammy Jellyfish)
* **Framework:** ROS 2 Humble Hawksbill
* **Simulation:** Gazebo Classic
* **Libraries:** `opencv-python`, `scipy`, `numpy`

## 🔧 Installation & Setup

### 1. Install System Dependencies
Install the official TurtleBot3 simulation packages and Python math libraries.

```bash
sudo apt update
sudo apt install ros-humble-gazebo-ros-pkgs \
                 ros-humble-turtlebot3-gazebo \
                 ros-humble-turtlebot3-msgs \
                 ros-humble-turtlebot3-description
pip3 install scipy numpy opencv-python

2. Configure Environment Variables (Crucial)

Export the model path so Gazebo can find the visual meshes. Add these lines to your ~/.bashrc:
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
1. Launch the Simulation

This starts Gazebo, spawns the robots, and loads the world with obstacles.
Bash

ros2 launch swarm_control swarm_launch.py

2. Start the AR Visualizer

Open a new terminal to view the "God's Eye" tracker with trajectory lines.
Bash

python3 ~/swarm_ws/src/swarm_control/scripts/aruco_tracker.py
