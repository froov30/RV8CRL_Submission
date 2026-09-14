# RV-8CRL-D-S15 ROS 2 Simulation Package

**Robot:** Mitsubishi Electric RV-8CRL-D-S15
**Controller:** CR800-D
**ROS Version:** ROS 2 Humble
**OS:** Ubuntu 22.04 LTS

---

## Package Contents

| Package | Purpose |
|---------|---------|
| `melfa_description` | URDF, meshes, controllers, launch files for RV-8CRL |
| `melfa_rv8crl_moveit_config` | Full MoveIt2 configuration for RV-8CRL |
| `melfa_bringup` | Controller bringup launch file |

---

## Prerequisites
```bash
sudo apt install -y \
  ros-humble-moveit \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-xacro \
  ros-humble-joint-state-publisher-gui \
  ros-humble-robot-state-publisher \
  ros-humble-rviz2 \
  ros-humble-tf2-tools \
  ros-humble-gazebo-ros-pkgs
```

---

## Build
```bash
# Create workspace
mkdir -p ~/ros2_ws/src
cp -r melfa_description        ~/ros2_ws/src/
cp -r melfa_rv8crl_moveit_config ~/ros2_ws/src/
cp -r melfa_bringup            ~/ros2_ws/src/

cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y

colcon build --packages-select \
  melfa_description \
  melfa_rv8crl_moveit_config \
  melfa_bringup \
  --symlink-install

source install/setup.bash
```

---

## Run

### Validate URDF
```bash
ros2 run xacro xacro \
  ~/ros2_ws/src/melfa_description/urdf/rv8crl/rv8crl.urdf.xacro \
  use_fake_hardware:=true \
  initial_positions_file:=$(ros2 pkg prefix melfa_description)/share/melfa_description/config/initial_positions_rv.yaml \
  > /tmp/rv8crl_full.urdf && check_urdf /tmp/rv8crl_full.urdf
# Expected: Successfully Parsed XML
```

### Standalone Visualization
```bash
ros2 launch melfa_description view_rv8crl.launch.py
# RViz2 opens with RV-8CRL model — Fixed Frame: world
# Move joint sliders to verify all 6 joints
```

### Simstack Integration
```bash
ros2 launch melfa_description rv8crl_simstack_bringup.launch.py
```

### MoveIt2 Demo (no robot needed)
```bash
ros2 launch melfa_rv8crl_moveit_config demo.launch.py
# Planning Group → rv8crl → Goal State → home → Plan → Execute
```

### Controller Bringup
```bash
ros2 launch melfa_bringup rv8crl_control.launch.py \
  use_fake_hardware:=true \
  robot_controller:=rv8crl_controller
```

### MoveIt2 with Controllers
```bash
# Terminal 1
ros2 launch melfa_bringup rv8crl_control.launch.py \
  use_fake_hardware:=true robot_controller:=rv8crl_controller

# Terminal 2
ros2 launch melfa_rv8crl_moveit_config move_group.launch.py

# Terminal 3
ros2 launch melfa_rv8crl_moveit_config moveit_rviz.launch.py
```

---

## Robot Frames

| Frame | Name |
|-------|------|
| Root | `world` |
| Base | `rv8crl_base` |
| End-effector | `rv8crl_hand_flange` |
| TCP | `rv8crl_default_tcp` |
| Planning group | `rv8crl` |
| Controller | `rv8crl_controller` |

## Joint Names
- rv8crl_joint_1 through rv8crl_joint_6

EOF
