# ROS 2 and the STM32 Station: Project Report
**ATHENS Week 2026 — Introduction to ROS 2**

* **Author(s):** `Alexandre Dziedzic-Tomas, Bogdan `
* **Institution:** `[À REMPLIR : École / Université]`
* **Group ID / Namespace:** `group_6`
* **ROS_DOMAIN_ID:** `1`
* **ROS 2 Distribution:** Jazzy Jalisco
* **Date:** 

---

## 1. Introduction & ROS 2 Fundamentals

### 1.1 Overview of ROS 2
ROS 2 is an open-source robotics middleware widely used in research and industry. Unlike ROS 1, which relied on a centralized `rosmaster` (single point of failure), ROS 2 uses a decentralized **DDS (Data Distribution Service)** layer enabling automatic node discovery, real-time capabilities via Quality of Service (QoS), multi-platform support, and improved security.

`[À REMPLIR : Reprendre brièvement vos points clés de la V1 sur les avantages de ROS 2 : abstraction matérielle, communication réseau, messages standards, modularité, outils intégrés (RViz2, Gazebo, TF2). Corriger la mention "C/C++ for make files" en "CMake / ament_cmake for build configuration".]`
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

`[À REMPLIR : Insérer un court tableau récapitulatif des commandes CLI utilisées (ros2 node list, ros2 topic list/echo/pub/hz, rqt_graph, ros2 bag record/play/info, ros2 service call, ros2 param set).]`
?

### 1.3 Preliminary Exercises Summary
`[À REMPLIR : Résumer en 5-8 lignes votre prise en main initiale : talker/listener, isolation réseau par ROS_DOMAIN_ID, création de simple_publisher / simple_subscriber / simple_pubsub_node, premier message custom (ExampleMessage.msg), premier service (ExampleService.srv / add_two_ints) et paramètre dynamique extra_term.]`

---

## 2. STM32 Hardware Station & Low-Level Control

### 2.1 Hardware Architecture
The experimental testbed consists of five main components:
* **Microcontroller:** Nucleo-STM32F446RE (ARM Cortex-M4, 32-bit, 3.3 V).
* **Motor Driver:** X-NUCLEO-IHM04A1 (L6206 H-bridge, 8–52 V, up to 2.8 A).
* **Actuator:** Pololu 25 mm Brushed DC Metal Gearmotor (1:9 gear ratio).
* **Position/Speed Sensor:** Magnetic quadrature encoder (12 CPR on motor shaft, channels A & B for direction detection).
* **IMU:** MPU6050 (GY-521) providing 3-axis linear acceleration ($\text{m/s}^2$) and 3-axis angular velocity ($\text{rad/s}$) via MEMS sensing.

> **[INSÉRER PHOTO : Figure 1 — Votre photo du banc STM32 connecté au PC, avec légende identifiant les composants.]**

### 2.2 Motor Actuation: PWM and H-Bridge
`[À REMPLIR : Conserver vos explications très claires de la V1 sur le PWM (duty cycle, tension moyenne = duty cycle * V_supply, plage [-250, 250]) et le pont en H à 4 MOSFETs (diagonales Q1-Q4 et Q2-Q3, protection contre les courts-circuits).]`

> **[INSÉRER SCHÉMA : Figure 2 — Schéma du pont en H (propre et numéroté).]**

### 2.3 Serial Protocol & Embedded Control Modes
Communication between the host PC and the STM32 runs over USB serial (`pyserial`, baudrate `[À REMPLIR : ex. 115200]`) using brace-delimited ASCII frames:
* **PC $\rightarrow$ STM32:** `"{control_type, encoder_position_setpoint, kp, pwm}\n"`
* **STM32 $\rightarrow$ PC:** `"{encoder_pos, motor_speed, gx, gy, gz, ax, ay, az}\n"` *(vérifier l'ordre exact dans votre code)*

Three embedded control modes are available on the STM32:
* **Mode 0 (Stop):** Motor disabled.
* **Mode 1 (Closed-loop position control):** The microcontroller computes $\text{PWM} = K_p \cdot (\text{setpoint} - \text{encoder})$ internally.
* **Mode 2 (Open-loop PWM control):** The requested PWM value is directly applied to the H-bridge.

`[À REMPLIR : Ajouter 2-3 lignes sur vos observations lors du test Python autonome (5_stm_serial_communication_python.py) : effet de la variation de K_p (rapidité vs oscillations) et de la variation du PWM.]`

---

## 3. Deliverable 1 — Hardware Integration into ROS 2 (`D.1`)

### 3.1 Package Creation & Bridge Node (`D.1.1` & `D.1.2`)
To interface the STM32 hardware with ROS 2, we created the `stm_station` Python package (`ament_python`) containing `stm_serial_node`. This node decouples hardware serial communication from the rest of the ROS 2 graph:
* A timer at `[À REMPLIR : ex. 1 kHz / 100 Hz]` reads and parses incoming serial frames and publishes them on `stm_state`.
* A subscriber listens to `stm_control` and forwards formatted commands to the STM32.

```python
# [À REMPLIR : Coller ici l'extrait clé de votre stm_serial_node :
#  initialisation série, timer_callback (lecture + publication) et control_callback (écriture série)]
```

```python
# [À REMPLIR : Coller ici le bloc entry_points de votre setup.py]
```

### 3.2 Custom Interfaces (`D.1.3`)
To replace the untyped `Float32MultiArray` with explicit, self-documented fields and timestamps (`std_msgs/Header`), we created the `ament_cmake` package `stm_interfaces` defining `STMState.msg` and `STMControl.msg`.

```text
# [À REMPLIR : Coller le contenu exact de votre STMState.msg]
```

```text
# [À REMPLIR : Coller le contenu exact de votre STMControl.msg]
```

```cmake
# [À REMPLIR : Coller le bloc rosidl_generate_interfaces(...) de votre CMakeLists.txt
#  en montrant DEPENDENCIES std_msgs]
```

### 3.3 Experimental Verification (`D.1.1.4` & `D.1.2.2`)
> **[INSÉRER CAPTURE : Figure 3 — Sortie terminal de `ros2 interface show stm_interfaces/msg/STMState` et `STMControl`.]**

> **[INSÉRER CAPTURE : Figure 4 — Sortie de `ros2 topic list` et `ros2 topic echo /stm_state` affichant des mesures réelles de votre station.]**

> **[INSÉRER CAPTURE : Figure 5 — Commande `ros2 topic pub` sur `/stm_control` et `rqt_graph` de `stm_serial_node`.]**

```text
# [À REMPLIR : Coller la sortie terminal de `ros2 bag info <votre_bag_D1>` prouvant l'enregistrement des données]
```

---

## 4. Deliverable 2 — Master-Slave Network Control (`D.2`)

### 4.1 Multi-Station Architecture & Namespaces (`D.2.1`)
When two STM32 stations share the same `ROS_DOMAIN_ID`, identical node and topic names collide. We solved this by launching each `stm_serial_node` in its own namespace (`/group_X` and `/group_Y`) using `--ros-args -r __ns:=/group_X`, while ensuring all topic names in the source code are **relative** (no leading `/`).

> **[INSÉRER CAPTURE : Figure 6 — Votre propre `rqt_graph` montrant les deux `stm_serial_node` et le `stm_control_node` reliés.]**

> **[INSÉRER PHOTO (optionnel) : Figure 7 — Photo des deux stations STM32 côte à côte pendant le test maître-esclave.]**

### 4.2 Custom Service & Control Node Implementation (`D.2.1`)
We defined `STMSetControlType.srv` in `stm_interfaces` to switch control modes and gains ($K_p, K_d$) at runtime.

```text
# [À REMPLIR : Coller le contenu exact de STMSetControlType.srv]
```

The `stm_control_node` integrates:
* **2 subscribers** (`/<master_id>/stm_state` and `/<slave_id>/stm_state`) storing the latest states.
* **1 publisher** (`/<slave_id>/stm_control`) sending `STMControl` commands at `[À REMPLIR : ex. 50 Hz]`.
* **1 service server** (`/stm_setcontrol_type`) updating the active control mode and gains.
* **Dynamic parameters** (`master_id`, `slave_id`) allowing runtime remapping of master and slave stations.

```python
# [À REMPLIR : Coller les extraits complétés de votre stm_control_node :
#  déclaration/callback des paramètres, callback du service, et boucle timer_callback]
```

> **[INSÉRER CAPTURE : Figure 8 — Sortie terminal d'un `ros2 service call` sur `/stm_setcontrol_type` (retournant `success=True`) et d'un `ros2 param set`.]**

### 4.3 Control Laws: Embedded Position, Network P (`D.2.2*`) & Impedance (`D.2.3*`)
Three tracking strategies were implemented and compared:
1. **Embedded Position Control (`D.2.1`):** The master encoder position is forwarded as `setpoint` with `control_type = 1`; the control loop closes locally on the slave STM32.
2. **Network Proportional Control (`D.2.2*`):** The ROS 2 node computes the position error $\theta_\xi = \theta_{\text{ref}} - \theta_{\text{real}}$ and sends a saturated PWM command (`control_type = 2`):
   $$u = \text{clip}\left(K_p \cdot (\theta_{\text{ref}} - \theta_{\text{real}}),\ -250,\ 250\right)$$
3. **Network Impedance (PD) Control (`D.2.3*`):** A velocity damping term is added to emulate a virtual spring-damper system ($K_p$ = stiffness, $K_d$ = damping):
   $$u = \text{clip}\left(K_p \cdot (\theta_{\text{ref}} - \theta_{\text{real}}) + K_d \cdot (\dot{\theta}_{\text{ref}} - \dot{\theta}_{\text{real}}),\ -250,\ 250\right)$$

```python
# [À REMPLIR : Coller les lignes exactes de calcul de u et de saturation dans vos fichiers D.2.2 et D.2.3]
```

> **[INSÉRER COURBE : Figure 9 — Graphique issu de votre `ros2 bag` comparant $\theta_{\text{master}}(t)$ et $\theta_{\text{slave}}(t)$ (ex. mode P vs mode Impédance).]**

`[À REMPLIR : Analyser en 4-6 lignes vos résultats expérimentaux : stabilité comparée entre boucle embarquée et boucle réseau (effet du délai réseau), impact de l'augmentation de K_p (oscillations), et effet amortisseur de K_d en impédance.]`

---

## 5. Deliverable 3 — Automation with Launch Files (`D.3`)

### 5.1 Launch File & Configuration (`D.3.1`)
To start `stm_serial_node` and `stm_control_node` simultaneously with their namespaces and parameters, we created `launch/stm_station_launch.py` (and a YAML parameter file if used) and registered them in `setup.py` under `data_files`.

```python
# [À REMPLIR : Coller le contenu complet de stm_station_launch.py]
```

```yaml
# [À REMPLIR (si utilisé) : Coller le contenu de votre fichier config/*.yaml]
```

```python
# [À REMPLIR : Coller l'extrait data_files de setup.py incluant launch/*.py et config/*.yaml]
```

### 5.2 Execution Verification
> **[INSÉRER CAPTURE : Figure 10 — Sortie terminal de `ros2 launch stm_station stm_station_launch.py` et de `ros2 node list` montrant les nœuds actifs dans le bon namespace.]**

---

## 6. Deliverable 4 — 3D Visualization with TF2 & RViz2 (`D.4`)

### 6.1 `stm_visualization_node` Implementation (`D.4.1`)
The node subscribes to `stm_state` and broadcasts the 3D pose of the STM32 station using a `tf2_ros.TransformBroadcaster`:
* **Translation:** Obtained by double numerical integration of the IMU linear acceleration:
  $$v_k = v_{k-1} + a_k \Delta t, \qquad p_k = p_{k-1} + v_k \Delta t$$
* **Rotation:** Obtained by converting the motor encoder ticks into radians and then into a quaternion $(x, y, z, w)$.

```python
# [À REMPLIR : Coller les extraits clés de 11_stm_visualization.py :
#  double intégration, conversion ticks -> radians -> quaternion, et envoi TransformStamped]
```

### 6.2 Visualization, TF Tree & Drift Analysis (`D.4.2`)
> **[INSÉRER CAPTURE : Figure 11 — Capture d'écran de RViz2 montrant le repère `world` et le repère de la station STM / du moteur.]**

> **[INSÉRER IMAGE : Figure 12 — Arbre TF généré par `ros2 run tf2_tools view_frames` (`frames.pdf`).]**

```text
# [À REMPLIR : Coller un extrait de `ros2 run tf2_ros tf2_echo <source_frame> <target_frame>`
#  et de `ros2 bag info <votre_bag_D4>`]
```

> **[INSÉRER COURBE : Figure 13 — Courbe de la position intégrée $(x, y, z)$ au cours du temps mettant en évidence la dérive quadratique, et/ou angle encodeur.]**

`[À REMPLIR : Expliquer en 3-4 lignes pourquoi la position dérive rapidement (biais constant de l'accéléromètre + composante de gravité intégrée deux fois -> erreur proportionnelle à t^2).]`

---

## 7. Deliverable 5 — Gazebo Simulation, Bug0 & Real Robot (`D.5`)

### 7.1 Simulation Concepts (URDF, LiDAR & Gazebo)
`[À REMPLIR : Résumer en 4-5 lignes le rôle du fichier URDF (links, joints, visual/collision, inertie), du capteur LiDAR (/scan, sensor_msgs/LaserScan) et de Gazebo (moteur physique, plugins ROS 2, validation sans risque matériel).]`

### 7.2 Autonomous Navigation with Bug0 (`D.5.1`)
We implemented the Bug0 obstacle-avoidance algorithm for the Galileo robot in Gazebo (`sim_galileo_gazebo`) and deployed the same node on the real robot. The node subscribes to `/scan` and publishes velocity commands on `/cmd_vel` (`geometry_msgs/msg/Twist`).

```python
# [À REMPLIR : Coller la logique principale de votre nœud Bug0 (13_bug0_lidar_stm.py) :
#  découpage des secteurs LiDAR, seuil de distance et publication sur /cmd_vel]
```

> **[INSÉRER CAPTURE : Figure 14 — Simulation Gazebo du robot Galileo + vue RViz2 avec modèle URDF et nuage de points LiDAR `/scan`.]**

> **[INSÉRER CAPTURE : Figure 15 — `rqt_graph` de la boucle Bug0 (`/scan` $\rightarrow$ nœud Bug0 $\rightarrow$ `/cmd_vel`) et extrait de `ros2 topic echo /cmd_vel`.]**

> **[INSÉRER PHOTO : Figure 16 — Photo du robot Galileo réel en test (reprendre et nettoyer la photo de votre V1) + 3-4 lignes sur le passage simulation $\rightarrow$ réel.]**

### 7.3 Teleoperation of Simulated Robot via STM32 (`D.5.2*`)
The `stm_turtlebot_control` node reads `/group_X/stm_state` and maps the STM32 station into a physical remote controller publishing on `/cmd_vel`:
* **Linear velocity (`linear.x`):** Mapped from `motor_velocity` (`[À REMPLIR : indiquer votre facteur d'échelle]`).
* **Angular velocity (`angular.z`):** Mapped from the IMU gyroscope (`[À REMPLIR : indiquer l'axe et le facteur d'échelle]`).

```python
# [À REMPLIR : Coller les lignes de conversion dans 12_stm_turtlebot_control.py]
```

> **[INSÉRER CAPTURE : Figure 17 — Capture Gazebo du robot piloté par la station STM + `rqt_graph` complet (`stm_serial_node` $\rightarrow$ `stm_turtlebot_control` $\rightarrow$ `/cmd_vel`).]**

```text
# [À REMPLIR : Coller un extrait de `ros2 topic echo /cmd_vel` et `ros2 bag info <votre_bag_D5>`]
```

### 7.4 Real Robot Control (`D.5*`)
`[À REMPLIR : Indiquer si vous avez pu tester le contrôle du robot réel avec la station STM. Si oui, insérer une photo/capture et décrire les différences observées par rapport à Gazebo (latence, sensibilité, sécurité). Si non, expliquer comment l'architecture ROS 2 permettrait ce déploiement sans modifier le nœud de contrôle grâce aux interfaces standards (/cmd_vel).]`

---

## 8. Conclusion & Key Takeaways
`[À REMPLIR : Conclure en 6-8 lignes sur :
1. Les compétences acquises (architecture modulaire ROS 2, interfacing matériel, contrôle en boucle fermée réseau, TF2, simulation Gazebo).
2. Les principales difficultés techniques rencontrées et comment vous les avez résolues (sourcing, ROS_DOMAIN_ID, namespaces et topics relatifs, latence réseau, dérive IMU).
3. Les pistes d'amélioration possibles (filtre de Kalman/complémentaire pour l'IMU, contrôleur PID complet, navigation SLAM/Nav2).]`