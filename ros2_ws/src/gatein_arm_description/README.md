# gatein_arm_description (ROS 2 + Gazebo)

CAD-verified ROS 2 description and Gazebo simulation package for the **GateIn 4-DOF Articulated Robotic Arm** (`GateIn_4Axis_Articulated.STEP`).

## Verified Link Chain & Masses
- `base_link` (`01_Base_Plate`, `210 × 180 × 50 mm`)
- `joint_1_base_yaw` (+Z @ `z = 0.050 m`) $\to$ `shoulder_column_link` (rises `0.100 m` to shoulder pivot `z = 0.150 m`)
- `joint_2_shoulder_pitch` (-Y @ `z = 0.150 m`) $\to$ `upper_arm_link` (`L2 = 0.300 m`, twin-plate 6061-T6 + `0.8 kg` elbow drive)
- `joint_3_elbow_pitch` (-Y @ `x = 0.300 m`) $\to$ `forearm_link` (`L3 = 0.250 m`, twin-plate 6061-T6 + `0.4 kg` wrist drive)
- `joint_4_wrist_pitch` (-Y @ `x = 0.250 m`) $\to$ `gripper_link` (`0.500 kg` Rev 2 conservative mass @ `0.0444 m`)
- `fixed_cylinder_joint` (`L4 = 0.050 m`) $\to$ `steel_cylinder_link` (`Ø63.68 × 100 mm`, **`2.500 kg`** AISI 1045 steel, COM at `0.100 m` past wrist $\implies$ matches Rev 2 static wrist torque `2.67 N·m`!)
- `fixed_tcp_joint` (`+0.100 m`) $\to$ `cylinder_tcp` (exact insertion tip)

## Build & Run (ROS 2 Jazzy / Humble + Gazebo)
```bash
cd /home/oussama/.gemini/antigravity/scratch/robot-arm-4dof-kinematics/ros2_ws
colcon build --packages-select gatein_arm_description
source install/setup.bash

# 1) Inspect URDF & joints in RViz2:
ros2 launch gatein_arm_description display.launch.py

# 2) Spawn in Gazebo with the Peg-in-Hole fixture world & ros2_control:
ros2 launch gatein_arm_description gazebo.launch.py
```

## Validate URDF Anytime
```bash
check_urdf src/gatein_arm_description/urdf/gatein_4dof.urdf
```
