# JAKA KARGO ROS2 Workspace

ROS 2 workspace for controlling, simulating and planning for the **JAKA KARGO** robot.
This repo contains a low-level driver that wraps the JAKA K1 SDK, a MoveIt server/action bridge, URDF/meshes, and an Isaac Sim integration layer.

## Overview

The JAKA KARGO system in this workspace includes:

- **Dual arms**
  - left arm: 7 joints
  - right arm: 7 joints
- **External axes / body**
  - 4 joints
- **AGV base**
  - 3 virtual planning joints:
    - `agv_x`
    - `agv_y`
    - `agv_yaw`

So the full robot MoveIt model contains **21 joints total**.

The system supports:
- dual-arm robot control
- External-axis / body control
- AGV command / state bridging
- MoveIt-based planning for arm-only, body-only, AGV-only, dual-arm and full-robot trajectories.

> **Robot model:** the MoveIt configuration (`jaka_kargo_moveit_config`) uses the **Kargo 50** model from
> `jaka_kargo50_description`. The Kargo 10 model in `jaka_kargo_description` is kept for the Isaac Sim
> integration (its USD is still Kargo 10). Both models use the same joint names, but their geometry differs,
> so `use_isaac_sim:=true` plans with the Kargo 50 model while Isaac Sim shows a Kargo 10.

## 🏁 Quick start 

**Prereqs:** ROS 2 Humble or Jazzy (the MoveIt demo and the reachability tool were tested on Jazzy), compiler with C++17, and JAKA K1 SDK library shipped in this workspace with its header files.

### 🔧 Build Instructions

```bash
git clone git@github.com:JAKARobotics/JAKA_KARGO.git
cd JAKA_KARGO/jaka_kargo_ros2/
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 📁 Workspace Structure

```bash
jaka_kargo_ros2/
├── jaka_kargo_driver            # ROS2 node: wraps JAKA K1 SDK, AGV bridge, publishes topics, offers services
├── jaka_kargo_msgs              # custom ROS2 messages & services used by driver
├── jaka_kargo_moveit_config     # MoveIt2 configuration for planning groups (full-robot, left-arm, right-arm, body / external-axis, AGV)
├── jaka_kargo_planner           # MoveIt action server / trajectory bridge (FollowJointTrajectory)
├── jaka_kargo_description       # Kargo 10 URDF + meshes + RViz configs (used by Isaac Sim)
├── jaka_kargo50_description     # Kargo 50 URDF + meshes + RViz config (used by MoveIt)
├── jaka_kargo_isaacsim          # Isaac Sim bridge / scripts and launch files
└── README.md
```

### 🚀 Launch Instructions  

#### 1) Start the driver (connects to real robot controller)

```bash
# Adjust parameters as needed
ros2 launch jaka_kargo_driver kargo_driver_start.launch.py ip:=10.5.5.100
```

#### 2) Start MoveIt server (action server)

```bash
# Adjust parameters as needed
ros2 launch jaka_kargo_planner kargo_moveit_server.launch.py \
  ip:=10.5.5.100 \
  ext_vel:=50.0 \
  ext_acc:=50.0 \
  agv_map_name:=testmap \
  agv_linear_speed:=0.1
```

#### 3) Start MoveIt / RViz demo
Real robot planning/execution:
```bash
ros2 launch jaka_kargo_moveit_config demo.launch.py
```

RViz-only simulation:
```bash
ros2 launch jaka_kargo_moveit_config demo.launch.py use_rviz_sim:=true
```

Isaac Sim enabled RViz startup: 
```bash
ros2 launch jaka_kargo_isaacsim run_kargo_isaacsim.launch.py
ros2 launch jaka_kargo_moveit_config demo.launch.py use_isaac_sim:=true
```

## Important Notes

### 1) Robotic arms  

For real-robot MoveIt execution, a wired Ethernet connection to the KARGO controller is strongly recommended.

When connected over Wi-Fi, network latency or packet loss may affect high-frequency EDG servo command transmission. Arm trajectory execution uses `edg_servo_j` commands at approximately **500 Hz**. If the network connection is unstable, some servo command packets may be delayed or lost, especially during complex arm trajectories. This can cause discontinuous motion, sudden jumps, protective stops, or robot disable.

This is especially important when executing coordinated whole-robot plans involving the arms, external axes, and AGV together. Whole-robot planning is supported, but when using Wi-Fi, it is recommended to use simple and smooth arm trajectories to reduce the risk of command loss.

For stable execution of complex arm trajectories or coordinated whole-robot motion, connect to the KARGO controller directly using an Ethernet cable.

### 2) AGV  

To move the AGV through MoveIt, the target map must already be created/defined in the JAKA app. The map name should be provided through `agv_map_name` when launching `kargo_moveit_server`, so the server can set the target map at startup.

Before executing AGV motion through MoveIt, or before calling the driver service `/jaka_kargo_driver/agv_auto_move`, the user should perform AGV relocalization. Relocalization can be performed either manually in the JAKA app, or through the driver services:
- `/jaka_kargo_driver/agv_post_map_location` — relocalize AGV to a predefined map node
- `/jaka_kargo_driver/agv_set_map_location` — relocalize / set AGV pose by map coordinates

Otherwise, coordinate navigation may fail because the AGV may not know its correct pose in the selected map.

## 📖 Package Description

### 1. jaka_kargo_driver

- Node `jaka_kargo_driver` — connects to controller using JAKA's SDK `libjakaAPI_2_3_0_DUAL_9.so` included in **jaka_kargo_driver/lib**, also acts as a ROS bridge to AGV interfaces. 

    - **Topics published by `jaka_kargo_driver`**
        - `/jaka_kargo_driver/tool_position` (geometry_msgs/TwistStamped) — dual-arm TCP cartesian pose
        - `/jaka_kargo_driver/joint_position` (sensor_msgs/JointState) — full-robot joint feedback: left-arm, right-arm, body / external-axis, and AGV joints
        - `/jaka_kargo_driver/robot_states` (jaka_kargo_msgs/RobotStates) — aggregated full-robot state flags including: 
          - robot power / servo / collision / drag / error states
          - external-axis states
          - AGV motion states

    - **AGV interfaces used by `jaka_kargo_driver`**  
      The driver uses a hybrid AGV bridge:  
      - AGV pose feedback:
        - Automatically subscribes to the discovered AGV odom topic:
          - `*/agv/global_nav_odom` — AGV odometry / pose feedback
          - type: `nav_msgs/msg/Odometry`  
      - AGV velocity command:
        - Automatically publishes to the discovered AGV velocity topic:
          - `*/agv/cmd_vel` — AGV velocity command topic
          - type: `geometry_msgs/msg/Twist`  
      - AGV HTTP interfaces:
        - `GET /HomePage/GetStateInfo` — reads AGV states
        - `POST /HomePage/PostMapChange` — changes map
        - `POST /MapPage/SetAutoMove` — moves to map coordinate
        - `POST /MapPage/SetStateCode`— sends commands: pause / continue / stop
        - `POST /HomePage/PostMapLocation` — relocates to node
        - `POST /HomePage/PostMapNavigation` — moves to node
        - `POST /MapPage/SetMapLocation` — relocates to map coordinate

    - **Services provided by `jaka_kargo_driver`**  
    **Robot arm / controller services**  
      - `/jaka_kargo_driver/linear_move` — cartesian linear movement (dual/single)
      - `/jaka_kargo_driver/joint_move` — joint movement (dual/single)
      - `/jaka_kargo_driver/servo_move_enable` — enable servo mode
      - `/jaka_kargo_driver/edg_servo_p` — EDG servo in Cartesian space (per-arm)
      - `/jaka_kargo_driver/edg_servo_j` — EDG servo in joint space (per-arm)
      - `/jaka_kargo_driver/stop_move` — abort current robot motion
      - `/jaka_kargo_driver/get_fk` — forward kinematics solution
      - `/jaka_kargo_driver/get_ik` — inverse kinematics solution
      - `/jaka_kargo_driver/drag_mode` — enable / disable free drag mode
      - `/jaka_kargo_driver/set_tool_offset,` `/jaka_kargo_driver/get_tool_offset` — set / get tool offset
      - `/jaka_kargo_driver/set_tool_payload`, `/jaka_kargo_driver/get_tool_payload` — set / get tool payload
      - `/jaka_kargo_driver/set_collision_level`, `/jaka_kargo_driver/get_collision_level` — set / get collision sensitivity
      - `/jaka_kargo_driver/get_default_base` — get base frame
      - `/jaka_kargo_driver/clear_error` — clear error
      - `/jaka_kargo_driver/get_sdk_version` — get JAKA SDK version
      - `/jaka_kargo_driver/set_debug_mode` — enable / disable SDK debug mode
      - `/jaka_kargo_driver/get_dh_params` — get DH parameters   

      **External-axis services**  
      - `/jaka_kargo_driver/ext_enable` — enable or disable a single external axis
      - `/jaka_kargo_driver/jog_ext` — jog a single external axis
      - `/jaka_kargo_driver/multi_move_ext` — generic multi-axes motion command for external axes and/or robot arm   

      **AGV bridge services**  
      - `/jaka_kargo_driver/agv_get_current_map` (jaka_kargo_msgs/srv/AgvGetCurrentMap) — reads current AGV map name using HTTP `GET /HomePage/GetStateInfo`
      - `/jaka_kargo_driver/agv_map_change` (jaka_kargo_msgs/srv/AgvMapChange) — changes AGV map using HTTP `POST /HomePage/PostMapChange`
      - `/jaka_kargo_driver/agv_auto_move` (jaka_kargo_msgs/srv/AgvAutoMove) — sends coordinate navigation command using HTTP `POST /MapPage/SetAutoMove`
        - Note: 
          - Relocalization is required before using `/jaka_kargo_driver/agv_auto_move`, because coordinate navigation depends on the AGV knowing its current pose in the selected map.
          - Relocalization can be performed either manually in the JAKA app, or through the driver services: 
            - `/jaka_kargo_driver/agv_post_map_location` 
            - `/jaka_kargo_driver/agv_set_map_location`
      - `/jaka_kargo_driver/agv_motion_state_control` (jaka_kargo_msgs/srv/AgvMotionStateControl) — sends pause / continue / stop command using HTTP `POST /MapPage/SetStateCode`
      - `/jaka_kargo_driver/agv_cmd_vel` (jaka_kargo_msgs/srv/AgvCmdVel) — publishes velocity commands to the discovered AGV `cmd_vel` topic
      - `/jaka_kargo_driver/agv_post_map_location` (jaka_kargo_msgs/srv/AgvPostMapLocation) — relocates AGV to a predefined node using HTTP `POST /HomePage/PostMapLocation`
      - `/jaka_kargo_driver/agv_post_map_navigation` (jaka_kargo_msgs/srv/AgvPostMapNavigation) — navigates AGV to a predefined node using HTTP `POST /HomePage/PostMapNavigation`
      - `/jaka_kargo_driver/agv_set_map_location` (jaka_kargo_msgs/srv/AgvSetMapLocation) — sets / relocates AGV pose by coordinates using HTTP `POST /MapPage/SetMapLocation`
      - `/jaka_kargo_driver/agv_get_current_node` (jaka_kargo_msgs/srv/AgvGetCurrentNode) — reads current AGV node ID using HTTP `GET /HomePage/GetStateInfo`
      - `/jaka_kargo_driver/agv_get_battery` (jaka_kargo_msgs/srv/AgvGetBattery) — reads AGV Main/Sub battery channels using HTTP `GET /HomePage/GetStateInfo`

### 2. jaka_kargo_msgs

- ROS2 message & service definitions used by the `jaka_kargo_driver` package.

### 3. jaka_kargo_planner

- links against `libjakaAPI_2_3_0_DUAL_9.so` included in **jaka_kargo_planner/lib**. 
- Provides `FollowJointTrajectory` action servers for moveit:
    - `/jaka_kargo_full_robot_controller/follow_joint_trajectory` (21 joints — full-robot: 7 left arm + 7 right arm + 4 body / external axis + 3 AGV joints)
    - `/jaka_kargo_arm_l_controller/follow_joint_trajectory` (7 joints — left-arm)
    - `/jaka_kargo_arm_r_controller/follow_joint_trajectory` (7 joints — right-arm)
    - `/jaka_kargo_body_controller/follow_joint_trajectory` (4 joints — body / external axis)
    - `/jaka_kargo_agv_controller/follow_joint_trajectory` (3 joints — AGV) 
- Publishes `/kargo_joint_states` — full-robot state topic consumed by MoveIt in this project after topic remapping.
- Uses the following AGV-side interfaces:
  - Automatically subscribes to the discovered AGV odom topic:
    - `*/agv/global_nav_odom` — AGV odometry / pose feedback
    - type: `nav_msgs/msg/Odometry`
  - Sends AGV coordinate navigation command through HTTP:
    - `POST /MapPage/SetAutoMove`
  - Sends AGV stop / pause / continue command through HTTP:
    - `POST /MapPage/SetStateCode`
- Launch parameters:
  - `ip` —  Robot controller IP address, also used as the AGV HTTP host.
  - `ext_vel` — External-axis joint velocity.
  - `ext_acc` — External-axis joint acceleration.
  - `agv_map_name` — The name of the current AGV map.
  - `agv_linear_speed` — AGV linear speed.
- AGV MoveIt execution requirements:
  - The map must already be created/defined in the JAKA app.
  - The correct map name must be provided using `agv_map_name` when launching `kargo_moveit_server`.
  - `kargo_moveit_server` sets the target map at startup using the AGV HTTP map-change interface.
  - Before executing AGV motion through MoveIt, the user should perform AGV relocalization in the JAKA app.


### 4. jaka_kargo_moveit_config

- XACRO, SRDF, joint limits and MoveIt controller configuration for: **left arm**, **right arm**, **body / external-axis**, **AGV**, and **full robot** controllers, built on the Kargo 50 URDF.
- Planning groups: `jaka_kargo_arm_l`, `jaka_kargo_arm_r`, `jaka_kargo_dual_arm` (both arms, the RViz default, so both TCP interactive markers appear), `jaka_kargo_body`, `jaka_kargo_agv`, `jaka_kargo_full_robot`.
- `config/joint_limits.yaml`: acceleration limits are required by MoveIt's time parameterisation. The Kargo 50 arm velocity / effort / acceleration values are **placeholders** until the official Kargo 50 specifications are available.
- The Kargo 50 reachability study tools are not part of this package; they live in `kargo50_reachability/scripts/`, see [Kargo 50 reachability study](#-kargo-50-reachability-study).

### 4b. jaka_kargo50_description

- Kargo 50 URDF (`urdf/jaka_kargo50.urdf`) and meshes, converted from the SolidWorks URDF export: link / joint names follow the Kargo 10 scheme (`arm_lj1`, `body_j1`, ...), AGV virtual joints (`agv_x`, `agv_y`, `agv_yaw`) and TCP frames `arm_l_tcp` / `arm_r_tcp` (link-7 flange face) are added.
- View the model on its own:
  ```bash
  ros2 launch jaka_kargo50_description view_kargo50.launch.py
  ```

### 5. jaka_kargo_isaacsim

- Scripts and launch files to run Isaac Sim with the robot USD for simulation + MoveIt integration.

### 6. AGV HTTP interfaces

AGV navigation and state control are handled through HTTP APIs exposed by the AGV controller:

- `GET /HomePage/GetStateInfo` — reads AGV state information, including map name, current node ID, battery, motion state, and wheel state
- `POST /HomePage/PostMapChange` — changes the active AGV map
- `POST /MapPage/SetAutoMove` — sends coordinate-based AGV navigation command
- `POST /MapPage/SetStateCode` — sends AGV navigation control command: pause / continue / stop
- `POST /HomePage/PostMapLocation` — relocates the AGV to a predefined map node
- `POST /HomePage/PostMapNavigation` — navigates the AGV to a predefined map node
- `POST /MapPage/SetMapLocation` — relocates / sets the AGV current pose by map coordinates


The ROS 2 driver wraps these HTTP APIs using custom services in `jaka_kargo_msgs`.
  
### Example Driver Service Calls

#### 1. Joint move (right arm only)

```bash
ros2 service call /jaka_kargo_driver/joint_move jaka_kargo_msgs/srv/Move "{
  robot_index: 1,
  is_block: true,
  mode_left: 0,
  mode_right: 0,
  pose_left:  [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],   # placeholder (will be filled)
  pose_right: [1.57 ,0 ,0 ,-1.57 ,-1.57 ,1.57 ,0],   # radians
  vel_left: 0.0,
  vel_right: 0.1,
  acc_left: 0.0,
  acc_right: 0.1
}"
```

#### 2. Get Inverse kinematics solution (right arm)

```bash
ros2 service call /jaka_kargo_driver/get_ik jaka_kargo_msgs/srv/GetIK "{robot_index: 1, ref_joints: [1.57 ,0 ,0 ,-1.57 ,0.0 ,0.0 ,0.0], cartesian_pose: [449.133, -353.160, 227.806, -3.1319, 0.0037, 0.5220]}"
```

#### 3. Enable Drag mode (left arm)

```bash
ros2 service call /jaka_kargo_driver/drag_mode jaka_kargo_msgs/srv/DragMode "{robot_index: 0, enable: 1}"
```

#### 4. Get tool payload (left arm)

```bash
ros2 service call /jaka_kargo_driver/get_tool_payload jaka_kargo_msgs/srv/GetToolPayload "{robot_index: 0}"
```

#### 5. Get Collision Level (right arm)

```bash
ros2 service call /jaka_kargo_driver/get_collision_level jaka_kargo_msgs/srv/GetCollisionLevel "{robot_index: 1}"
```

#### 6. Clear error

```bash
ros2 service call /jaka_kargo_driver/clear_error jaka_kargo_msgs/srv/ClearError 
```

#### 7. Get SDK version

```bash
ros2 service call /jaka_kargo_driver/get_sdk_version jaka_kargo_msgs/srv/GetSdkVersion 
```

### External-axis Driver Service Calls

#### 8. Enable one external-axis  

```bash
ros2 service call /jaka_kargo_driver/ext_enable jaka_kargo_msgs/srv/ExtEnable "{ext_id: 0, enable: true}"
```

#### 9. Disable one external-axis

```bash
ros2 service call /jaka_kargo_driver/ext_enable jaka_kargo_msgs/srv/ExtEnable "{ext_id: 2, enable: false}"
```
#### 10. Jog external-axis

```bash
ros2 service call /jaka_kargo_driver/jog_ext jaka_kargo_msgs/srv/JogExt "{ext_id: 1, is_abs: 1, vel: 10.0, step: 5.0}"
```

### multi_move_ext examples

The `/jaka_kargo_driver/multi_move_ext` service is a generic wrapper around the SDK interface `multi_mov_with_ext(...)`.
It can be used for:
- external axis joint motion
- robot arm joint motion
- robot arm linear motion
- robot arm circular motion
- mixed motion requests containing multiple motion units  

#### 11. Move one external-axis 

```bash
ros2 service call /jaka_kargo_driver/multi_move_ext jaka_kargo_msgs/srv/MultiMoveExt "{
  is_block: true,
  use_di_info: false,
  moves: [
    {
      motion_unit_type: 1,
      motion_unit_id: 0,
      move_type: 0,
      move_mode: 0,
      movej_end_pos: [100.0],
      movej_j_vel: 80.0,
      movej_j_acc: 80.0,
      movej_j_jerk: 0.0,
      movej_blend_tol: 0.0,
    }
  ]
}"
```

#### 12. Move all 4 external-axes together

```bash
ros2 service call /jaka_kargo_driver/multi_move_ext jaka_kargo_msgs/srv/MultiMoveExt "{
  is_block: true,
  use_di_info: false,
  moves: [
    {
      motion_unit_type: 1,
      motion_unit_id: 0,
      move_type: 0,
      move_mode: 0,
      movej_end_pos: [200.0],
      movej_j_vel: 80.0,
      movej_j_acc: 80.0,
      movej_j_jerk: 0.0,
      movej_blend_tol: 0.0,
    },
    {
      motion_unit_type: 1,
      motion_unit_id: 1,
      move_type: 0,
      move_mode: 0,
      movej_end_pos: [10.0],
      movej_j_vel: 80.0,
      movej_j_acc: 80.0,
      movej_j_jerk: 0.0,
      movej_blend_tol: 0.0,
    },
    {
      motion_unit_type: 1,
      motion_unit_id: 2,
      move_type: 0,
      move_mode: 0,
      movej_end_pos: [15.0],
      movej_j_vel: 80.0,
      movej_j_acc: 80.0,
      movej_j_jerk: 0.0,
      movej_blend_tol: 0.0,
    },
    {
      motion_unit_type: 1,
      motion_unit_id: 3,
      move_type: 0,
      move_mode: 0,
      movej_end_pos: [20.0],
      movej_j_vel: 80.0,
      movej_j_acc: 80.0,
      movej_j_jerk: 0.0,
      movej_blend_tol: 0.0,
    }
  ]
}"
```

#### 13. Move 2 external-axis + 2 robot-arms (joint motion)

```bash
ros2 service call /jaka_kargo_driver/multi_move_ext jaka_kargo_msgs/srv/MultiMoveExt "{
  is_block: true,
  use_di_info: false,
  moves: [
    {
      motion_unit_type: 1,
      motion_unit_id: 0,
      move_type: 0,
      move_mode: 0,
      movej_end_pos: [150.0], 
      movej_j_vel: 80.0,
      movej_j_acc: 80.0,
      movej_j_jerk: 0.0,
      movej_blend_tol: 0.0,
    },
    {
      motion_unit_type: 1,
      motion_unit_id: 1,
      move_type: 0,
      move_mode: 0,
      movej_end_pos: [20.0],
      movej_j_vel: 80.0,
      movej_j_acc: 80.0,
      movej_j_jerk: 0.0,
      movej_blend_tol: 0.0,
    },
    {
      motion_unit_type: 0, 
      motion_unit_id: 0, 
      move_type: 0,
      move_mode: 0,
      movej_end_pos: [1.57 ,0 ,0 ,-1.57 ,-1.57 ,1.57 ,0], 
      movej_j_vel: 80.0,
      movej_j_acc: 80.0,
      movej_j_jerk: 0.0,
      movej_blend_tol: 0.0,
    },
    {
      motion_unit_type: 0, 
      motion_unit_id: 1, 
      move_type: 0,
      move_mode: 0,
      movej_end_pos: [1.57 ,0 ,0 ,-1.57 ,-1.57 ,1.57 ,0], 
      movej_j_vel: 80.0,
      movej_j_acc: 80.0,
      movej_j_jerk: 0.0,
      movej_blend_tol: 0.0,
    }
  ]
}"
```

### AGV Driver Service Calls

#### 14. Get current AGV map

```bash
ros2 service call /jaka_kargo_driver/agv_get_current_map jaka_kargo_msgs/srv/AgvGetCurrentMap "{}"
```

#### 15. Change AGV map

```bash
ros2 service call /jaka_kargo_driver/agv_map_change jaka_kargo_msgs/srv/AgvMapChange "{
  map_name: 'test0407'
}"
```

#### 16. AGV auto_move navigation

```bash
ros2 service call /jaka_kargo_driver/agv_auto_move jaka_kargo_msgs/srv/AgvAutoMove "{
  target_x: 500.0,
  target_y: 0.0,
  target_yaw: 0.0,
  speed: 100
}"
```
- Notes:  
  - `target_x` and `target_y` are in **millimeters**
  - `target_yaw` is in **degrees**
  - `speed` is an **integer** in **mm/s**

#### 17. Pause AGV navigation

```bash
ros2 service call /jaka_kargo_driver/agv_motion_state_control jaka_kargo_msgs/srv/AgvMotionStateControl "{
  state_code: 1
}"
```

#### 18. Resume AGV navigation

```bash
ros2 service call /jaka_kargo_driver/agv_motion_state_control jaka_kargo_msgs/srv/AgvMotionStateControl "{
  state_code: 2
}"
```

#### 19. Stop AGV navigation

```bash
ros2 service call /jaka_kargo_driver/agv_motion_state_control jaka_kargo_msgs/srv/AgvMotionStateControl "{
  state_code: 3
}"
```

#### 20. AGV continuous velocity motion command  

```bash
ros2 service call /jaka_kargo_driver/agv_cmd_vel jaka_kargo_msgs/srv/AgvCmdVel "{
  linear_x: 0.05,
  linear_y: 0.0,
  angular_z: 0.0,
  duration: 2.0,
  publish_rate: 20.0,
  stop_after: true
}"
```
- Notes:
  - `publish_rate` must be **greater than 10 Hz**
  - when both translation and rotation are requested together, the AGV backend prioritizes rotation
  - Set `duration: 0.0` to publish only one **cmd_vel** message.

#### 21. Relocate AGV to predefined node

```bash
ros2 service call /jaka_kargo_driver/agv_post_map_location jaka_kargo_msgs/srv/AgvPostMapLocation "{
  node: 1
}"
```

#### 22. Navigate AGV to predefined node

```bash
ros2 service call /jaka_kargo_driver/agv_post_map_navigation jaka_kargo_msgs/srv/AgvPostMapNavigation "{
  node: 1,
  speed: 100
}"
```

#### 23. Set / relocate AGV pose by map coordinates

```bash
ros2 service call /jaka_kargo_driver/agv_set_map_location jaka_kargo_msgs/srv/AgvSetMapLocation "{
  pos_x: 500.0,
  pos_y: 0.0,
  pos_ang: 0.0
}"
```  
- Notes:
  - `pos_x` and `pos_y` are in **millimeters**
  - `pos_ang` is in **degrees**

#### 24. Get current AGV node

```bash
ros2 service call /jaka_kargo_driver/agv_get_current_node jaka_kargo_msgs/srv/AgvGetCurrentNode "{}"
```

#### 25. Get AGV battery

```bash
ros2 service call /jaka_kargo_driver/agv_get_battery jaka_kargo_msgs/srv/AgvGetBattery "{}"
```  
- Notes:

  - KARGO has two battery channels: **MainBattery** and **SubBattery**.
  - A value from **0 to 100** means a valid battery percentage. 
  - A value of **65535** means that battery channel is not connected or is off.
  - The service returns both channel values and an effective battery percentage.

## 🧪 MoveIt Simulation Modes

To support both RViz-only simulation and Isaac Sim integration, `jaka_kargo_moveit_config` ships a modified copy of MoveIt2's `moveit_configs_utils/launches.py` as `jaka_kargo_moveit_config/launch/jaka_kargo_launches.py`. The package's launch files import it directly, so the system MoveIt installation does **not** need to be patched.

🛠️ **Modifications**:

- Adds **use_rviz_sim** and **use_isaac_sim** arguments.
- Determines whether fake controllers or Isaac Sim interfaces are spawned, based on the provided argument.
- `robot_state_publisher` publishes the robot description built with these arguments (since Jazzy, `controller_manager` reads the `<hardware>` plugin from the `/robot_description` topic).
- In simulation, `jaka_kargo_full_robot_controller` is not spawned (it would claim the same joints as the arm / body / AGV controllers); MoveIt executes full-robot trajectories through those controllers instead.

⚙️ **Setup**:

- Source environments:
  ```bash
  source /opt/ros/$ROS_DISTRO/setup.bash
  source ~/JAKA_KARGO/jaka_kargo_ros2/install/setup.bash
  ```

### 🚀 Launch Moveit Simulation Modes  

### a. RViz-only simulation mode
```bash
ros2 launch jaka_kargo_moveit_config demo.launch.py use_rviz_sim:=true
```

### b. Isaac Sim simulation mode 

#### 1. Install Isaac Sim

Follow the [official instructions](
https://docs.isaacsim.omniverse.nvidia.com/4.5.0/installation/install_workstation.html) to install Isaac-sim.

#### 2. Launch Isaac Sim

We provide the ROS 2 launch interface for running Isaac Sim and loading the robot model directly into a USD stage.  

```bash
ros2 launch jaka_kargo_isaacsim run_kargo_isaacsim.launch.py
```

  This internally:

  - Launches Isaac Sim through `python.sh`.
  - Loads the USD from `jaka_kargo_description`.
  - Sets up **/isaac_joint_states** and **isaac_joint_commands** topics for communication with MoveIt2 and RViz.

Launch MoveIt2 + RViz with Isaac Sim integration enabled:
```bash
ros2 launch jaka_kargo_moveit_config demo.launch.py use_isaac_sim:=true
```

This setup enables planning trajectories in RViz and executing them directly in Isaac Sim.

### 🎮 Controller Switching in RViz

In RViz:
- Plan and execute trajectories to target poses or joint states.
- Only one planning group (left-arm or right-arm or body / external-axis or full_robot) can be selected at a time.
- A full-robot controller can be enabled to control left-arm, right-arm, body / external-axis and AGV together.

⚠️ **Note:**  
ROS 2 controllers use a claiming property:
- A joint can be controlled by only one controller at a time.
- If the full-robot controller is enabled, the left-arm, right-arm and body controllers are automatically disabled, and vice-versa.

#### 🔧 Switching Controllers

Activate the full-robot controller (disable subgroup controllers):

```bash
ros2 control switch_controllers \
  --activate jaka_kargo_full_robot_controller \
  --deactivate jaka_kargo_arm_l_controller jaka_kargo_arm_r_controller jaka_kargo_body_controller jaka_kargo_agv_controller \
  --strict
```

Activate subgroup controllers (left-arm + right-arm + body + AGV controllers):

```bash
ros2 control switch_controllers \
  --activate jaka_kargo_arm_l_controller jaka_kargo_arm_r_controller jaka_kargo_body_controller jaka_kargo_agv_controller \
  --deactivate jaka_kargo_full_robot_controller \
  --strict
```

### 🧯 Troubleshooting Isaac Sim

#### ❌ Segmentation Fault When Using ROS2 Launch

If you see an error like:

```swift
Fatal Python error: Segmentation fault
...
```

Try these solutions:

✅ 1: Clear Corrupted IsaacSim Configs

```bash
rm -rf ~/.nvidia-omniverse/logs
rm -rf ~/.nvidia-omniverse/config
```

Then relaunch:

```bash
ros2 launch jaka_kargo_isaacsim run_kargo_isaacsim.launch.py
```

✅ 2: Test IsaacSim Without ROS

```bash
cd jaka_kargo_isaacsim/scripts
./python.sh isaacsim_moveit.py
```

- If this works, your Isaac Sim install and python shell are fine → the problem is in the ROS launch environment.
- If it crashes: the issue is deeper (likely the Python shell or an Isaac Sim extension).  

✅ 3. Launch Empty IsaacSim and Load Manually  
As a fallback, start Isaac Sim without your robot usd loaded:
  ```bash
  ros2 launch jaka_kargo_isaacsim run_isaacsim.launch.py
  ```
In the GUI:

  1. Go to File → Open.
  2. Browse to and select kargo's usd file: `jaka_kargo_description/kargo-de/urdf/jaka_kargo/jaka_kargo_moveit.usd`.
  3. Press Play ▶ to start simulation.

To confirm the ROS bridge is active, check topics:
  ```bash
  ros2 topic list
  ```
  
 You should see:
- /isaac_joint_commands
- /isaac_joint_states

## 📐 Kargo 50 reachability study

`kargo50_reachability/scripts/kargo50_reachability.py` computes the region the arm flanges (`arm_l_tcp`, `arm_r_tcp`) can reach **without collision**, with the AGV base stationary and the torso (lift `body_j1`, waist `body_j2`) and all arm joints free within their URDF limits. Self-collisions and the floor are checked with MoveIt; contacts with the other arm are ignored, since it can move out of the way.

### Results

Stored in `kargo50_reachability/free_space/` (2 cm envelope; key-direction values optimised and collision-checked, ±1 mm). Horizontal values are measured past the edge of the base footprint in that direction; heights above the floor (wheel contact plane).

| Direction | Max reach (both arms) | Reference |
|---|---|---|
| Up | 2.444 m | above the floor |
| Front | 0.862 m | past the front edge of the base |
| Back | 0.223 m | past the rear edge of the base |
| Left / Right | 0.854 m | past that side edge of the base |
| Down | reaches the floor | |

- One arm alone reaches 0.172 m past the opposite side edge (only if the other arm moves out of the way).
- Reachable volume: 7.62 m³ for both arms, 4.81 m³ per arm.
- Values are for the bare flange; a tool adds its length in the direction it points.

Files in `kargo50_reachability/free_space/`:

| File | Content |
|---|---|
| `kargo50_reach.png` | top / side / front projections with reach arrows, polar and reach-vs-height plots, summary |
| `kargo50_reach_3d.png` | 3D render of the envelope with reach arrows |
| `kargo50_reach_viewer_*.png` | screenshots of the interactive viewer |
| `kargo50_reach.json` | reach table (voxel and exact values) |
| `kargo50_reach_extremes.json` | exact key-direction extremes with their joint values |
| `kargo50_reach_{both,left,right}.stl` | envelope meshes (base_link frame) |
| `kargo50_reach_voxels.npz`, `kargo50_reach_poses.npz` | voxel volumes and one collision-free pose per surface voxel |
| `previous_3cm/` | the earlier 3 cm run |

The interactive viewer (`kargo50_reach_viewer.html`, about 70 MB because it embeds the robot meshes) is committed as a backup; regenerate it with the `viewer` command below. It shows the envelopes, reach arrows, height rings and the robot; the **Max-reach poses** toggle shows a ghost robot at each extreme, clicking the envelope poses the robot in a collision-free configuration reaching that point, and clicking a row of the reach table shows that max-reach pose. It loads three.js from jsDelivr, so it needs internet access.

### Running it

`compute` and `extremes` need a running `move_group` (for `/check_state_validity`); the other commands work offline.

```bash
# terminal 1: MoveIt backend (RViz optional)
ros2 launch jaka_kargo_moveit_config demo.launch.py use_rviz_sim:=true

# terminal 2 (from jaka_kargo_ros2/, workspace sourced); --out defaults to kargo50_reachability/free_space
S=kargo50_reachability/scripts/kargo50_reachability.py
python3 $S compute --resolution 0.02 --samples 12000000   # ~55 min at 2 cm (~10 min at 3 cm)
python3 $S extremes      # exact key-direction reach (~1 min), redraws kargo50_reach.png
python3 $S render        # kargo50_reach_3d.png (VTK)
python3 $S viewer        # kargo50_reach_viewer.html (three.js)
python3 $S report        # rebuild the table and kargo50_reach.png
python3 $S publish       # envelopes as a MarkerArray on /kargo_reachability for RViz
```

The rack studies (box picking from `Rack_QR_lab_mock`, and the reach envelope with the rack in place), the method
slides and the code layout are described in [`kargo50_reachability/README.md`](kargo50_reachability/README.md).

In RViz, the `Reachability` display of the MoveIt config shows the published envelopes (`reach_both`; enable `reach_left` / `reach_right` in its namespaces).

How it works: random torso + arm configurations (with extra samples near straight-arm poses and repeated perturbation of the outermost configurations) are pushed through the forward kinematics and voxelised; the outer layer of voxels is then peeled with MoveIt collision checks until every outer voxel has a collision-free configuration; the key-direction extremes are refined by optimisation from the best surface poses. Voxel values are accurate to half a voxel; the exact extremes to about 1 mm.

