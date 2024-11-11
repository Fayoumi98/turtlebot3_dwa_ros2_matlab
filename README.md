# TurtleBot3 Dynamic Window Approach (DWA) in MATLAB

This project implements the Dynamic Window Approach (DWA) algorithm in MATLAB to control a TurtleBot3 robot in a ROS2 environment. The DWA algorithm is a motion planning method that enables a robot to navigate around obstacles while moving toward a specified goal.

## Table of Contents
1. [Prerequisites](#prerequisites)
2. [Project Setup](#project-setup)
3. [Steps](#steps)
4. [Code Overview](#code-overview)
5. [Stopping the Robot](#stopping-the-robot)
6. [Velocity Profile Visualization](#velocity-profile-visualization)
7. [Shutdown](#shutdown)

---

## Prerequisites

- **TurtleBot3** robot running ROS2
- **MATLAB** with ROS2 Toolbox
- **SSH access** to TurtleBot3

## Project Setup

Clone this repository and connect to the TurtleBot3 via SSH. Set up your MATLAB environment for ROS2 by defining the necessary node and publishers/subscribers for the DWA.

---

## Steps

### Step 1: Connect to the TurtleBot3 via SSH and Launch ROS2 Environment

Open a terminal and connect to your TurtleBot3:

```bash
ssh turtlebot@192.168.2.xxx  # Replace xxx with your TurtleBot's IP
# Password: turtlebot
ros2 launch turtlebot3_bringup robot.launch.py
```

### Step 2: Set up a MATLAB ROS2 Node

In MATLAB, create a ROS2 node for communication with the TurtleBot3:

```matlab
setenv("ROS_DOMAIN_ID","33");  % Set the ROS2 domain ID
turtlebot3 = ros2node('turtlebot3_dwa');
```

### Step 3: Create a ROS2 Publisher for `/cmd_vel` Topic

The `/cmd_vel` topic is used to control the robot's velocity (both linear and angular).

```matlab
V_Publ = ros2publisher(turtlebot3, "/cmd_vel");
```

### Step 4: Create ROS2 Subscribers for `/odom` and `/scan` Topics

Set up subscribers to receive odometry and LIDAR scan data.

```matlab
Odom_Sub = ros2subscriber(turtlebot3, "/odom", "nav_msgs/Odometry");
Lidar_Sub = ros2subscriber(turtlebot3, "/scan", "Reliability", "besteffort");
```

### Step 5: Read LIDAR Data and Compute Centroids & Clusters

Process LIDAR data to determine the robot's surroundings using DBSCAN clustering.

```matlab
scanMSG = receive(Lidar_Sub);
scans = rosReadLidarScan(scanMSG);
laser_scan_data = [scans.Cartesian(:,1), scans.Cartesian(:,2)];
labels = dbscan(laser_scan_data, 0.5, 2);  % Adjust `epsilon` and `minPts` as needed
[clusters, centroids] = calculate_centroid(laser_scan_data, labels);
```

### Step 6: Visualize Obstacle Clusters (Optional)

```matlab
figure;
hold on;
for i = 1:length(clusters)
    scatter(clusters{i}(:,1), clusters{i}(:,2), 36, 'filled');
    plot(centroids(i,1), centroids(i,2), 'kx', 'MarkerSize', 10, 'LineWidth', 2);
end
xlabel('X'); ylabel('Y');
title('Clusters and Centroids from (x, y) Coordinates');
hold off;
```

### Step 7: Initialize DWA Parameters, Initial Pose, and Goal Pose

Set the parameters for DWA, the robot's initial pose, and the goal position.

```matlab
obstacleR = 0.2;  % Radius of obstacles
Kinematic = [0.22, 2.84, 0.5, 3.2, 0.01, 0.1];  % Max speeds and increments
evalParam = [0.2, 0.3, 0.1, 0.5];  % DWA evaluation weights
pose_init = [xi yi wi 0 0]';  % Initial pose
goal = [1.6, 1.2];  % Goal position
```

### Step 8: Run Main Control Loop

The main loop continuously receives sensor data, updates the robot’s position, and computes velocities to navigate toward the goal.

---

## Code Overview

1. **Calculate Clusters & Centroids:** Uses DBSCAN clustering on LIDAR data to find obstacles.
2. **Dynamic Window Approach:** Computes optimal velocity commands using DWA based on the current robot pose, goal position, and obstacles.
3. **Visualize:** Displays the robot's trajectory and goal.

### Step 9: Stop Robot Motion

Stop the robot after the main loop completes:

```matlab
V_MSG.angular.z = 0;
V_MSG.linear.x = 0;
send(V_Publ, V_MSG);
```

### Step 10: Velocity Profile Visualization

Visualize the linear and angular velocity profiles over time:

```matlab
figure;
subplot(2, 1, 1);
plot(results_V(:, 1), results_V(:, 2), 'LineWidth', 1);
title('Linear Velocity (V) Over Time');
xlabel('Time Stamp'); ylabel('Velocity (V)');
grid on;

subplot(2, 1, 2);
plot(results_W(:, 1), results_W(:, 2), 'LineWidth', 1);
title('Angular Velocity (W) Over Time');
xlabel('Time Stamp'); ylabel('Velocity (W)');
grid on;
sgtitle('Velocity Results');
```

### Step 11: Shutdown

Clear the node to remove it from the network and free resources:

```matlab
clear all
close all
```

---

## New Obstacle Patterns

The script also includes an option to generate additional obstacles in specific patterns, useful for testing navigation in various environments.

```matlab
% Generate dense obstacle points in specified area
density = 100;
x_corners = [0, length_main, length_main, length_main + length_top, ...];
y_corners = [-width_main / 2, -width_main / 2, -width_top / 2, ...];

for i = 1:length(x_corners) - 1
    x_points = linspace(x_corners(i), x_corners(i + 1), density);
    y_points = linspace(y_corners(i), y_corners(i + 1), density);
    obstacles = [obstacles; x_points', y_points'];
end
```

---

## License

This project is licensed under the MIT License. See the [LICENSE](LICENSE) file for details.

---

Enjoy navigating your TurtleBot3 with Dynamic Window Approach!
