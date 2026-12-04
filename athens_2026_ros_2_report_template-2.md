# ROS 2 and the STM32 Station: Project Report
**ATHENS Week 2026 — Introduction to ROS 2**

* **Author(s):** `Alexandre Dziedzic-Tomas, Bogdan `
* **Institution:** `[TO FILL IN: School / University]`
* **Group ID / Namespace:** `group_6`
* **ROS_DOMAIN_ID:** `1`
* **ROS 2 Distribution:** Jazzy Jalisco
* **Date:** 

---

## 1. Introduction & ROS 2 Fundamentals

### 1.1 Overview of ROS 2
ROS 2 is an open-source robotics middleware widely used in research and industry. Unlike ROS 1, which relied on a centralized `rosmaster` (single point of failure), ROS 2 uses a decentralized **DDS (Data Distribution Service)** layer enabling automatic node discovery, real-time capabilities via Quality of Service (QoS), multi-platform support, and improved security.

`[TO FILL IN: Briefly summarize your key points from V1 on the benefits of ROS 2: hardware abstraction, network communication, standard messages, modularity, built-in tools (RViz2, Gazebo, TF2). Correct the mention "C/C++ for make files" to "CMake / ament_cmake for build configuration".]`
ROS 2 benefits:
• Link to the hardware: the STM board is connected through a bridge node, and its data
then becomes available to any other node, without that node needing to know anything
about the serial port
• Communication over the network: ROS 2 uses DDS, which automatically finds the
nodes on the same network. This is how two stations, on different computers, could
exchange data without extra setup
• Standard messages: speeds, LiDAR scans and coordinate transforms have common
formats, so the same node works with a simulated robot or a real one
• Modularity: each node can be started, stopped, tested and reused separately, which is
very important for debugging
• Ready-made tools: RViz2 for visualization, Gazebo for simulation, TF2 for coordinates


### 1.2 Workspace, Packages & CLI Tools
A ROS 2 workspace (`~/ros2_athens_ws`) is organized into four main directories: `src/` (source code), `build/` (intermediate build files), `install/` (final executables and setup scripts), and `log/`. Packages are built using `colcon build` and made visible to the environment by sourcing `install/setup.bash`. Two build types were used during the course:
* **`ament_python`** for Python nodes (e.g., `first_package`, `stm_station`).
* **`ament_cmake`** for custom interface definitions (e.g., `first_interfaces`, `stm_interfaces`).

`[TO FILL IN: Insert a short summary table of the CLI commands used (ros2 node list, ros2 topic list/echo/pub/hz, rqt_graph, ros2 bag record/play/info, ros2 service call, ros2 param set).]`
?

### 1.3 Preliminary Exercises Summary
`[TO FILL IN: Summarize in 5-8 lines your initial hands-on exercises: talker/listener, network isolation via ROS_DOMAIN_ID, creation of simple_publisher / simple_subscriber / simple_pubsub_node, first custom message (ExampleMessage.msg), first service (ExampleService.srv / add_two_ints), and dynamic parameter extra_term.]`

---

## 2. STM32 Hardware Station & Low-Level Control

### 2.1 Hardware Architecture
The experimental testbed consists of five main components:
* **Microcontroller:** Nucleo-STM32F446RE (ARM Cortex-M4, 32-bit, 3.3 V).
* **Motor Driver:** X-NUCLEO-IHM04A1 (L6206 H-bridge, 8–52 V, up to 2.8 A).
* **Actuator:** Pololu 25 mm Brushed DC Metal Gearmotor (1:9 gear ratio).
* **Position/Speed Sensor:** Magnetic quadrature encoder (12 CPR on motor shaft, channels A & B for direction detection).
* **IMU:** MPU6050 (GY-521) providing 3-axis linear acceleration ($\text{m/s}^2$) and 3-axis angular velocity ($\text{rad/s}$) via MEMS sensing.

> **[INSERT PHOTO: Figure 1 — Your photo of the STM32 testbed connected to the PC, with a caption identifying the components.]**

### 2.2 Motor Actuation: PWM and H-Bridge
`[TO FILL IN: Keep your very clear explanations from V1 on PWM (duty cycle, average voltage = duty cycle * V_supply, range [-250, 250]) and the 4-MOSFET H-bridge (diagonals Q1-Q4 and Q2-Q3, short-circuit protection).]`

> **[INSERT DIAGRAM: Figure 2 — H-bridge diagram (clean and numbered).]**

### 2.3 Serial Protocol & Embedded Control Modes
Communication between the host PC and the STM32 runs over USB serial (`pyserial`, baudrate `[TO FILL IN: e.g., 115200]`) using brace-delimited ASCII frames:
* **PC $\rightarrow$ STM32:** `"{control_type, encoder_position_setpoint, kp, pwm}\n"`
* **STM32 $\rightarrow$ PC:** `"{encoder_pos, motor_speed, gx, gy, gz, ax, ay, az}\n"` *(verify the exact order in your code)*

Three embedded control modes are available on the STM32:
* **Mode 0 (Stop):** Motor disabled.
* **Mode 1 (Closed-loop position control):** The microcontroller computes $\text{PWM} = K_p \cdot (\text{setpoint} - \text{encoder})$ internally.
* **Mode 2 (Open-loop PWM control):** The requested PWM value is directly applied to the H-bridge.

`[TO FILL IN: Add 2-3 lines on your observations during the standalone Python test (5_stm_serial_communication_python.py): effect of varying K_p (speed vs. oscillations) and varying PWM.]`

---

## 3. Deliverable 1 — Hardware Integration into ROS 2 (`D.1`)

### 3.1 Package Creation & Bridge Node (`D.1.1` & `D.1.2`)
To interface the STM32 hardware with ROS 2, we created the `stm_station` Python package (`ament_python`) containing `stm_serial_node`. This node decouples hardware serial communication from the rest of the ROS 2 graph:
* A timer at `[TO FILL IN: e.g., 1 kHz / 100 Hz]` reads and parses incoming serial frames and publishes them on `stm_state`.
* A subscriber listens to `stm_control` and forwards formatted commands to the STM32.

```python
# [TO FILL IN: Paste here the key snippet of your stm_serial_node:
#  serial initialization, timer_callback (reading + publishing), and control_callback (serial writing)]
```

```python
# [TO FILL IN: Paste here the entry_points block of your setup.py]
```

### 3.2 Custom Interfaces (`D.1.3`)
To replace the untyped `Float32MultiArray` with explicit, self-documented fields and timestamps (`std_msgs/Header`), we created the `ament_cmake` package `stm_interfaces` defining `STMState.msg` and `STMControl.msg`.

```text
# [TO FILL IN: Paste the exact content of your STMState.msg]
```

```text
# [TO FILL IN: Paste the exact content of your STMControl.msg]
```

```cmake
# [TO FILL IN: Paste the rosidl_generate_interfaces(...) block of your CMakeLists.txt
#  showing DEPENDENCIES std_msgs]
```

### 3.3 Experimental Verification (`D.1.1.4` & `D.1.2.2`)
> **[INSERT SCREENSHOT: Figure 3 — Terminal output of `ros2 interface show stm_interfaces/msg/STMState` and `STMControl`.]**

> **[INSERT SCREENSHOT: Figure 4 — Output of `ros2 topic list` and `ros2 topic echo /stm_state` displaying real measurements from your station.]**

> **[INSERT SCREENSHOT: Figure 5 — `ros2 topic pub` command on `/stm_control` and `rqt_graph` of `stm_serial_node`.]**

```text
# [TO FILL IN: Paste the terminal output of `ros2 bag info <your_bag_D1>` proving data recording]
```

---

## 4. Deliverable 2 — Master-Slave Network Control (`D.2`)

### 4.1 Multi-Station Architecture & Namespaces (`D.2.1`)
When two STM32 stations share the same `ROS_DOMAIN_ID`, identical node and topic names collide. We solved this by launching each `stm_serial_node` in its own namespace (`/group_X` and `/group_Y`) using `--ros-args -r __ns:=/group_X`, while ensuring all topic names in the source code are **relative** (no leading `/`).

> **[INSERT SCREENSHOT: Figure 6 — Your own `rqt_graph` showing the two `stm_serial_node` nodes and `stm_control_node` connected.]**

> **[INSERT PHOTO (optional): Figure 7 — Photo of the two STM32 stations side by side during the master-slave test.]**

### 4.2 Custom Service & Control Node Implementation (`D.2.1`)
We defined `STMSetControlType.srv` in `stm_interfaces` to switch control modes and gains ($K_p, K_d$) at runtime.

```text
# [TO FILL IN: Paste the exact content of STMSetControlType.srv]
```

The `stm_control_node` integrates:
* **2 subscribers** (`/<master_id>/stm_state` and `/<slave_id>/stm_state`) storing the latest states.
* **1 publisher** (`/<slave_id>/stm_control`) sending `STMControl` commands at `[TO FILL IN: e.g., 50 Hz]`.
* **1 service server** (`/stm_setcontrol_type`) updating the active control mode and gains.
* **Dynamic parameters** (`master_id`, `slave_id`) allowing runtime remapping of master and slave stations.

```python
# [TO FILL IN: Paste the completed snippets of your stm_control_node:
#  parameter declaration/callback, service callback, and timer_callback loop]
```

> **[INSERT SCREENSHOT: Figure 8 — Terminal output of a `ros2 service call` on `/stm_setcontrol_type` (returning `success=True`) and a `ros2 param set`.]**

### 4.3 Control Laws: Embedded Position, Network P (`D.2.2*`) & Impedance (`D.2.3*`)
Three tracking strategies were implemented and compared:
1. **Embedded Position Control (`D.2.1`):** The master encoder position is forwarded as `setpoint` with `control_type = 1`; the control loop closes locally on the slave STM32.
2. **Network Proportional Control (`D.2.2*`):** The ROS 2 node computes the position error $\theta_\xi = \theta_{\text{ref}} - \theta_{\text{real}}$ and sends a saturated PWM command (`control_type = 2`):
   $$u = \text{clip}\left(K_p \cdot (\theta_{\text{ref}} - \theta_{\text{real}}),\ -250,\ 250\right)$$
3. **Network Impedance (PD) Control (`D.2.3*`):** A velocity damping term is added to emulate a virtual spring-damper system ($K_p$ = stiffness, $K_d$ = damping):
   $$u = \text{clip}\left(K_p \cdot (\theta_{\text{ref}} - \theta_{\text{real}}) + K_d \cdot (\dot{\theta}_{\text{ref}} - \dot{\theta}_{\text{real}}),\ -250,\ 250\right)$$

```python
# [TO FILL IN: Paste the exact lines computing u and saturation in your D.2.2 and D.2.3 files]
```

> **[INSERT PLOT: Figure 9 — Graph from your `ros2 bag` comparing $\theta_{\text{master}}(t)$ and $\theta_{\text{slave}}(t)$ (e.g., P mode vs. Impedance mode).]**

`[TO FILL IN: Analyze your experimental results in 4-6 lines: stability comparison between embedded loop and network loop (effect of network delay), impact of increasing K_p (oscillations), and damping effect of K_d in impedance mode.]`

---

## 5. Deliverable 3 — Automation with Launch Files (`D.3`)

### 5.1 Launch File & Configuration (`D.3.1`)
To start `stm_serial_node` and `stm_control_node` simultaneously with their namespaces and parameters, we created `launch/stm_station_launch.py` (and a YAML parameter file if used) and registered them in `setup.py` under `data_files`.

```python
# [TO FILL IN: Paste the full content of stm_station_launch.py]
```

```yaml
# [TO FILL IN (if used): Paste the content of your config/*.yaml file]
```

```python
# [TO FILL IN: Paste the data_files snippet of setup.py including launch/*.py and config/*.yaml]
```

### 5.2 Execution Verification
> **[INSERT SCREENSHOT: Figure 10 — Terminal output of `ros2 launch stm_station stm_station_launch.py` and `ros2 node list` showing active nodes in the right namespace.]**

---

## 6. Deliverable 4 — 3D Visualization with TF2 & RViz2 (`D.4`)

### 6.1 `stm_visualization_node` Implementation (`D.4.1`)
The node subscribes to `stm_state` and broadcasts the 3D pose of the STM32 station using a `tf2_ros.TransformBroadcaster`:
* **Translation:** Obtained by double numerical integration of the IMU linear acceleration:
  $$v_k = v_{k-1} + a_k \Delta t, \qquad p_k = p_{k-1} + v_k \Delta t$$
* **Rotation:** Obtained by converting the motor encoder ticks into radians and then into a quaternion $(x, y, z, w)$.

```python
# [TO FILL IN: Paste the key snippets of 11_stm_visualization.py:
#  double integration, ticks -> radians -> quaternion conversion, and TransformStamped broadcasting]
```

### 6.2 Visualization, TF Tree & Drift Analysis (`D.4.2`)
> **[INSERT SCREENSHOT: Figure 11 — RViz2 screenshot showing the `world` frame and the STM station / motor frame.]**

> **[INSERT IMAGE: Figure 12 — TF tree generated by `ros2 run tf2_tools view_frames` (`frames.pdf`).]**

```text
# [TO FILL IN: Paste a snippet of `ros2 run tf2_ros tf2_echo <source_frame> <target_frame>`
#  and `ros2 bag info <your_bag_D4>`]
```

> **[INSERT PLOT: Figure 13 — Plot of the integrated position $(x, y, z)$ over time highlighting the quadratic drift, and/or encoder angle.]**

`[TO FILL IN: Explain in 3-4 lines why the position drifts rapidly (constant accelerometer bias + gravity component integrated twice -> error proportional to t^2).]`

---

## 7. Deliverable 5 — Gazebo Simulation, Bug0 & Real Robot (`D.5`)

### 7.1 Simulation Concepts (URDF, LiDAR & Gazebo)
`[TO FILL IN: Summarize in 4-5 lines the role of the URDF file (links, joints, visual/collision, inertia), the LiDAR sensor (/scan, sensor_msgs/LaserScan), and Gazebo (physics engine, ROS 2 plugins, validation without hardware risk).]`

### 7.2 Autonomous Navigation with Bug0 (`D.5.1`)
We implemented the Bug0 obstacle-avoidance algorithm for the Galileo robot in Gazebo (`sim_galileo_gazebo`) and deployed the same node on the real robot. The node subscribes to `/scan` and publishes velocity commands on `/cmd_vel` (`geometry_msgs/msg/Twist`).

```python
# [TO FILL IN: Paste the main logic of your Bug0 node (13_bug0_lidar_stm.py):
#  LiDAR sector slicing, distance threshold, and publishing on /cmd_vel]
```

> **[INSERT SCREENSHOT: Figure 14 — Gazebo simulation of the Galileo robot + RViz2 view with URDF model and LiDAR `/scan` point cloud.]**

> **[INSERT SCREENSHOT: Figure 15 — `rqt_graph` of the Bug0 loop (`/scan` $\rightarrow$ Bug0 node $\rightarrow$ `/cmd_vel`) and snippet of `ros2 topic echo /cmd_vel`.]**

> **[INSERT PHOTO: Figure 16 — Photo of the real Galileo robot under test (reuse and clean up the photo from your V1) + 3-4 lines on the simulation $\rightarrow$ real transition.]**

### 7.3 Teleoperation of Simulated Robot via STM32 (`D.5.2*`)
The `stm_turtlebot_control` node reads `/group_X/stm_state` and maps the STM32 station into a physical remote controller publishing on `/cmd_vel`:
* **Linear velocity (`linear.x`):** Mapped from `motor_velocity` (`[TO FILL IN: specify your scaling factor]`).
* **Angular velocity (`angular.z`):** Mapped from the IMU gyroscope (`[TO FILL IN: specify the axis and scaling factor]`).

```python
# [TO FILL IN: Paste the conversion lines in 12_stm_turtlebot_control.py]
```

> **[INSERT SCREENSHOT: Figure 17 — Gazebo screenshot of the robot controlled by the STM station + full `rqt_graph` (`stm_serial_node` $\rightarrow$ `stm_turtlebot_control` $\rightarrow$ `/cmd_vel`).]**

```text
# [TO FILL IN: Paste a snippet of `ros2 topic echo /cmd_vel` and `ros2 bag info <your_bag_D5>`]
```

### 7.4 Real Robot Control (`D.5*`)
`[TO FILL IN: Indicate whether you were able to test controlling the real robot with the STM station. If yes, insert a photo/screenshot and describe the differences observed compared to Gazebo (latency, sensitivity, safety). If no, explain how the ROS 2 architecture would enable this deployment without modifying the control node thanks to standard interfaces (/cmd_vel).]`

---

## 8. Conclusion & Key Takeaways
`[TO FILL IN: Conclude in 6-8 lines on:
1. Skills acquired (modular ROS 2 architecture, hardware interfacing, networked closed-loop control, TF2, Gazebo simulation).
2. Main technical challenges encountered and how you solved them (sourcing, ROS_DOMAIN_ID, namespaces and relative topics, network latency, IMU drift).
3. Possible improvements (Kalman/complementary filter for the IMU, full PID controller, SLAM/Nav2 navigation).]`