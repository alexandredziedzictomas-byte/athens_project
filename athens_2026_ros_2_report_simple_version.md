# ROS 2 and the STM32 Station: Project Report
**ATHENS Week 2026 — Introduction to ROS 2**

* **Author(s):** `Alexandre Dziedzic-Tomas, Dumitriu Bogdan-Costin`
* **Institution:** `, National University of Science and Technology POLITEHNICA Bucharest`
* **Group ID / Namespace:** `group_6`
* **ROS_DOMAIN_ID:** `1`
* **ROS 2 Distribution:** Jazzy Jalisco
* **Date:** December 2026

---

## 1. Introduction & ROS 2 Fundamentals

### 1.1 Overview of ROS 2
ROS 2 is an open-source robotics middleware widely used in research and industry. Unlike ROS 1, which relied on a centralized `rosmaster` (a single point of failure), ROS 2 is built on a decentralized **DDS (Data Distribution Service)** layer that enables automatic node discovery over the network, Quality of Service (QoS) policies, multi-platform support, and improved security.

Key benefits leveraged in this project:
* **Hardware abstraction:** The STM32 microcontroller is interfaced through a dedicated bridge node (`stm_serial_node`), making sensor data and motor commands available to any node without exposing low-level serial details.
* **Decoupled network communication:** Nodes communicate over named **topics** (asynchronous publish/subscribe) and **services** (synchronous request/response).
* **Standardized interfaces & modularity:** Common message types (`std_msgs`, `geometry_msgs`, `sensor_msgs`) allow the exact same control or navigation node to run in simulation (Gazebo) and on physical robots.
* **Built-in tooling:** CLI inspection tools (`ros2 node`, `ros2 topic`, `ros2 service`, `ros2 param`), `rqt_graph`, `ros2 bag`, `TF2`, and `RViz2`.

### 1.2 Workspace Structure & Preliminary Exercises
Development was carried out inside a standard ROS 2 workspace (`~/ros2_athens_ws`) divided into `src/`, `build/`, `install/`, and `log/`, compiled with `colcon build` and loaded via `source install/setup.bash`. Two package types were used:
* **`ament_python`** for Python nodes (`first_package`, `stm_station`).
* **`ament_cmake`** for custom message and service generation (`first_interfaces`, `stm_interfaces`).

During the introductory sessions, we validated basic ROS 2 concepts using `talker`/`listener`, isolated group traffic on the shared Wi-Fi network using `ROS_DOMAIN_ID`, built a combined publisher-subscriber node (`simple_pubsub_node`), defined custom `.msg`/`.srv` interfaces, and dynamically tuned node behavior at runtime using ROS 2 parameters (`extra_term`).

---

## 2. STM32 Hardware Station & Low-Level Control

### 2.1 Hardware Architecture
The physical station combines five main elements:
* **Microcontroller:** Nucleo-STM32F446RE (ARM Cortex-M4, 32-bit, 3.3 V).
* **Motor Driver:** X-NUCLEO-IHM04A1 expansion board featuring an L6206 H-bridge (8–52 V, up to 2.8 A).
* **Actuator:** Pololu 25 mm Brushed DC Metal Gearmotor (1:9 gear ratio).
* **Encoder:** Magnetic quadrature encoder (12 CPR on motor shaft, channels A and B for direction sensing).
* **IMU:** MPU6050 (GY-521) providing 3-axis linear acceleration ($\text{m/s}^2$) and 3-axis angular velocity ($\text{rad/s}$).

> **[INSERT PHOTO: Figure 1 — Your photo of the STM32 testbed from V1 (cleaned caption identifying the Nucleo board, L6206 driver, DC motor, encoder, and MPU6050).]**
![Figure 1: STM32 hardware testbed connected to the host PC](images/components.jpeg)

### 2.2 PWM & H-Bridge Motor Control
To regulate motor speed and direction from digital microcontroller pins, we use **Pulse Width Modulation (PWM)** combined with an **H-bridge**:
* **PWM:** By switching a fixed supply voltage $V_{\text{supply}}$ on and off at high frequency with a given duty cycle, the motor experiences an average voltage $V_{\text{avg}} = \text{duty cycle} \times V_{\text{supply}}$. Commands are bounded to $[-250, 250]$, where the magnitude sets the duty cycle and the sign sets the rotation direction.
* **H-Bridge:** Four MOSFET transistors ($Q_1$–$Q_4$) are driven in diagonal pairs ($Q_1 + Q_4$ for forward rotation, $Q_2 + Q_3$ for reverse rotation, all off to stop), while same-side transistors are never activated simultaneously to avoid short-circuiting the power supply.

![Figure 2: H-bridge MOSFET schematic](images/H-bridge.jpeg)


### 2.3 Serial Protocol & Embedded Modes
The host PC communicates with the STM32 over USB serial (`pyserial`, `115200` baud) using brace-delimited ASCII frames:
* **PC $\rightarrow$ STM32:** `"{control_type, setpoint, kp, pwm}"`
* **STM32 $\rightarrow$ PC:** `"{motor_encoder, motor_velocity, accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z}"`

The firmware supports three embedded modes:
* **Mode 0 (Stop):** Disables motor actuation.
* **Mode 1 (Embedded Position Control):** Closes a proportional loop directly on the STM32 ($\text{PWM} = K_p \cdot (\text{setpoint} - \text{encoder})$).
* **Mode 2 (Open-Loop PWM Control):** Applies the requested PWM value directly to the driver.

---

## 3. Deliverable 1 — Hardware Integration into ROS 2 (`D.1`)

### 3.1 Serial Bridge Node (`D.1.1` & `D.1.2`)
We created the `stm_station` (`ament_python`) package and implemented `stm_serial_node` (`stm_serial_node_pub_sub.py`) to bridge the USB serial link and the ROS 2 network:
* A `1000 Hz` timer (`timer_read_pub_callback`) reads incoming serial lines, strips the `{}` delimiters, parses the 8 floating-point sensor values, attaches a timestamp (`header.stamp`), and publishes an `STMState` message on the relative topic `stm_state`.
* A subscriber on `stm_control` (`stm_control_callback`) formats incoming `STMControl` commands and writes them over the serial port.

```python
# Excerpt from stm_station/stm_serial_node_pub_sub.py
self.port = '/dev/ttyACM0'
self.baudrate = 115200
self.loop_frequency = 1000

self.serial_port = serial.Serial(self.port, self.baudrate, timeout=0.01)
self.stm_state_publisher = self.create_publisher(STMState, 'stm_state', 10)
self.timer = self.create_timer(1 / self.loop_frequency, self.timer_read_pub_callback)
self.stm_control_subscriber = self.create_subscription(
    STMControl, 'stm_control', self.stm_control_callback, 10
)
```

### 3.2 Custom Message Interfaces (`D.1.3`)
To replace untyped `Float32MultiArray` arrays with explicit, timestamped fields, we created the `stm_interfaces` (`ament_cmake`) package defining `STMState.msg` and `STMControl.msg`, configured with `rosidl_generate_interfaces` and `DEPENDENCIES std_msgs` in `CMakeLists.txt`.

```text
# stm_interfaces/msg/STMState.msg
std_msgs/Header header
float32 motor_encoder
float32 motor_velocity
float32 accel_x
float32 accel_y
float32 accel_z
float32 gyro_x
float32 gyro_y
float32 gyro_z
```

```text
# stm_interfaces/msg/STMControl.msg
std_msgs/Header header
int32 control_type
float32 setpoint
float32 kp
float32 pwm
```

During lab testing, data flow and message rates were verified using `ros2 topic list`, `ros2 topic echo /stm_state`, `ros2 topic pub` on `/stm_control`, `rqt_graph`, and `ros2 bag record`.

---

## 4. Deliverable 2 — Master-Slave Network Control (`D.2`)

### 4.1 Multi-Station Architecture & Namespaces (`D.2.1`)
To connect two STM32 stations on the same `ROS_DOMAIN_ID` without topic or node name collisions, each `stm_serial_node` is launched inside a distinct namespace (`/group_1`, `/group_2`, etc.) using `--ros-args -r __ns:=/group_X`. Because `stm_state` and `stm_control` are declared as relative names (without a leading `/`), ROS 2 automatically prefixes them with the active namespace.

### 4.2 Custom Service & Control Node (`D.2.1`)
We added `STMSetControlType.srv` to `stm_interfaces` to dynamically switch control modes and gains while the system is running:

```text
# stm_interfaces/srv/STMSetControlType.srv
int32 control_type
float64 kp
float64 kd
---
bool success
```

The `stm_control_node` (`stm_control_node_master_slave_poscontrol.py`) orchestrates the master-slave loop at `50 Hz` using:
* **2 subscribers:** `/group_<master_group_id>/stm_state` and `/group_<slave_group_id>/stm_state`.
* **1 publisher:** `/group_<slave_group_id>/stm_control`.
* **1 service server:** `set_control_type` (`STMSetControlType`).
* **2 dynamic parameters:** `master_group_id` and `slave_group_id` (handled via `add_on_set_parameters_callback` to recreate subscribers and publishers on the fly when group IDs change).

### 4.3 Control Laws: Embedded Position, Network P (`D.2.2*`) & Impedance (`D.2.3*`)
Three master-slave tracking modes were studied:
1. **Embedded Position Control (`D.2.1`, `control_type = 1`):** `stm_control_node` forwards `master_position` as `setpoint` to the slave station, and the position loop closes locally on the slave STM32 microcontroller.
2. **Network Proportional Control (`D.2.2*`, `control_type = 2`):** The control loop closes inside the ROS 2 node over the network. The position error $e = \theta_{\text{master}} - \theta_{\text{slave}}$ is multiplied by $K_p$ and saturated to $[-250, 250]$ before being sent as an open-loop PWM command:
   $$u = \text{clip}\left(K_p \cdot (\theta_{\text{master}} - \theta_{\text{slave}}),\ -250,\ 250\right)$$
3. **Network Impedance Control (`D.2.3*`):** Extends the network controller with a velocity damping term ($K_d$), emulating a virtual spring-damper system:
   $$u = \text{clip}\left(K_p \cdot (\theta_{\text{master}} - \theta_{\text{slave}}) + K_d \cdot (\dot{\theta}_{\text{master}} - \dot{\theta}_{\text{slave}}),\ -250,\ 250\right)$$

```python
# Excerpt from stm_control_node_master_slave_poscontrol.py (timer_callback)
if self.control_type == 1:
    control_msg.control_type = 1
    control_msg.setpoint = self.master_position
    control_msg.kp = self.kp
elif self.control_type == 0:
    control_msg.control_type = 0
else:
    error = self.master_position - self.slave_position
    control_command = self.kp * error
    pwm_limit = 250.0
    control_command = max(-pwm_limit, min(pwm_limit, control_command))
    control_msg.pwm = control_command
    control_msg.control_type = 2
```

**Experimental Observations:** Closing the loop on the microcontroller (Mode 1) allows higher $K_p$ gains because there is no network latency. When closing the loop over ROS 2 (Mode 2), network delay introduces phase lag, causing oscillations if $K_p$ is set too high; adding the derivative damping term $K_d$ in impedance control smooths out these oscillations.

---

## 5. Deliverable 3 — Automation with Launch Files (`D.3`)

To start `stm_serial_node` and `stm_control_node` together with their namespaces and parameters in a single command (`ros2 launch stm_station stm_station_launch.py`), ROS 2 launch files (`launch/stm_station_launch.py`) and YAML parameter files (`config/*.yaml`) are declared in `setup.py` under `data_files`:

```python
# Excerpt from setup.py
data_files=[
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
],
```

`[TO FILL IN (optional): Paste your stm_station_launch.py code here if you have it, otherwise keep this explanation as is.]`
```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    master_group_id_arg = DeclareLaunchArgument(
        'master_group_id', default_value='1'
    )
    slave_group_id_arg = DeclareLaunchArgument(
        'slave_group_id', default_value='2'
    )

    master_group_id = LaunchConfiguration('master_group_id')
    slave_group_id = LaunchConfiguration('slave_group_id')

    serial_node = Node(
        package='stm_station',
        executable='serial_node_pub_sub',
        name='stm_serial_node',
        output='screen'
    )

    control_node_poscontrol = Node(
        package='stm_station',
        executable='control_node_master_slave_poscontrol',
        name='stm_control_node',
        parameters=[{
            'master_group_id': master_group_id,
            'slave_group_id': slave_group_id,
        }],
        output='screen'
    )

    control_node_impedance = Node(
        package='stm_station',
        executable='control_node_master_slave_impedance_control',
        name='stm_control_node_impedance',
        parameters=[{
            'master_group_id': master_group_id,
            'slave_group_id': slave_group_id,
        }],
        output='screen'
    )

    visualization_node = Node(
        package='stm_station',
        executable='visualization_node',
        name='stm_visualization_node',
        parameters=[{
            'group_id': master_group_id,
        }],
        output='screen'
    )

    return LaunchDescription([
        master_group_id_arg,
        slave_group_id_arg,
        serial_node,
        control_node_poscontrol,
        control_node_impedance,
        visualization_node,
    ])

```

---

## 6. Deliverable 4 — 3D Visualization with TF2 & RViz2 (`D.4`)

To visualize the state of the STM32 station in 3D inside **RViz2**, `stm_visualization_node` subscribes to `stm_state` and broadcasts a `TransformStamped` message relative to the `world` frame using `tf2_ros.TransformBroadcaster`:
* **Orientation:** Computed from the motor encoder angle (converted from ticks to radians, then transformed into a quaternion $(x, y, z, w)$).
* **Position:** Estimated by double numerical integration of the IMU linear acceleration:
  $$v_k = v_{k-1} + a_k \Delta t, \qquad p_k = p_{k-1} + v_k \Delta t$$

`[TO FILL IN (optional): Paste the key snippet of your 11_stm_visualization.py here if you completed it.]`
```python
def stm_state_callback(self, msg):
        """
        Callback for receiving STM data, updating position and orientation, and broadcasting TF transform.
        
        :param msg: STMState message containing IMU acceleration and encoder data.
        """

        # Step 3.1: Read acceleration and encoder data from the STMState message
        linear_acceleration = np.array([msg.accel_x, msg.accel_y, msg.accel_z])  # Acceleration data from the IMU

        # Step 3.2 TODO: Update the rotation based on the received motors turns
        # Change the units from encoder ticks to radians, remember that 1 revolution = 2*pi radians, 
        # the reduction ratio is 1:9.7, and the encoder has 24 ticks per revolution
        self.rotation = (msg.motor_encoder/24)*2*math.pi


        # Step 3.2 TODO: If it is the first reading, set the offset acceleration       
        if self.first_reading:                          # Check if it is the first reading
            self.first_reading = False                  # Set the first reading flag to False
            self.offset_acceleration = np.array(linear_acceleration)    # Set the offset acceleration

        # Step 3.3 Integrate acceleration to get velocity and position
        # Get the elapsed time since the last reading
        current_time = self.get_clock().now()                       # Get the current time
        dt = (current_time - self.last_time).nanoseconds * 1e-9     # Convert to seconds
        self.last_time = current_time                               # Update the last time  

        # Step 3.4 TODO: Remove the offset acceleration from the received acceleration
        corrected_accel = linear_acceleration - self.offset_acceleration  # Corrected acceleration

        # Step 3.5 Integrate the corrected acceleration to get velocity and position
        # Avoid Drift: Integrate only when the acceleration is greater than a given threshold
        threshold = 0.5
        if np.linalg.norm(corrected_accel) > threshold:
            # Integrate the acceleration to get the position
            self.velocity[0] = self.velocity[0] + corrected_accel[0] * dt  # Update velocity in x direction
            self.velocity[1] = self.velocity[1] + corrected_accel[1] * dt  # Update velocity in y direction
            self.velocity[2] = self.velocity[2] + corrected_accel[2] * dt  # Update velocity in z direction
            
            # TODO: Integrate the velocity to get the position
            self.position[0] = self.position[0] + self.velocity[0]*dt
            self.position[1] = self.position[1] + self.velocity[1]*dt
            self.position[2] = self.position[2] + self.velocity[2]*dt

        # Step 3.6: Broadcast the TF transform
        self.broadcast_transform()
```



**Observations:** While the encoder-driven rotation accurately tracks the motor shaft in RViz2, the integrated 3D position exhibits rapid quadratic drift ($\propto t^2$) because small constant accelerometer offsets and uncompensated gravity projections are integrated twice over time.

---

## 7. Deliverable 5 — Gazebo Simulation, Bug0 & Real Robot (`D.5`)

### 7.1 Simulation Environment & Autonomous Bug0 Navigation (`D.5.1`)
Before deploying navigation algorithms on physical hardware, robots are modeled in **URDF** (defining rigid links, joints, visual/collision meshes, and inertia) and simulated in **Gazebo**, which publishes sensor topics such as `/scan` (`sensor_msgs/msg/LaserScan`) and accepts velocity commands on `/cmd_vel` (`geometry_msgs/msg/Twist`).

For the Galileo robot (`sim_galileo_gazebo`), the **Bug0** reactive navigation algorithm processes `/scan` ranges:
* When the front sector is clear beyond a safety threshold, the robot moves forward (`linear.x > 0`).
* When an obstacle is detected ahead, the robot rotates (`angular.z`) toward the more open side until the path clears again.


> **[INSERT PHOTO: Figure 2 — Photo of the real Galileo mobile robot from your V1 (with clean caption).]**
![Figure 3: Real Galileo robot during experimental testing](images/robot1.jpeg)

Because both the Gazebo simulation and the physical Galileo platform expose identical `/scan` and `/cmd_vel` ROS 2 interfaces, the same Bug0 node can be transferred from simulation to the real robot without changing the navigation logic.

### 7.2 Teleoperation via the STM32 Station (`D.5.2*` & `D.5*`)
In `stm_turtlebot_control` (`12_stm_turtlebot_control.py`), the STM32 station acts as a physical remote controller for simulated (TurtleBot3 in Gazebo) and real mobile robots by subscribing to `/group_6/stm_state` and publishing `Twist` messages to `/cmd_vel`:
* **Forward speed (`linear.x`):** Proportional to `motor_velocity`.
* **Turning rate (`angular.z`):** Proportional to the IMU gyroscope reading (`gyro_z`).

---

## 8. Conclusion
This project demonstrated how ROS 2 structures a complete robotic software stack, from low-level microcontroller interfacing (`Nucleo-STM32F446RE` over USB serial) to distributed master-slave control, 3D frame transforms (`TF2`), and simulated/real mobile robot navigation. Key engineering takeaways included managing multi-group network isolation (`ROS_DOMAIN_ID` and relative topics under namespaces), accounting for network latency when closing feedback loops over ROS 2 versus on embedded hardware, and leveraging standard ROS 2 interfaces (`/scan`, `/cmd_vel`) to seamlessly bridge simulation and physical robots.
