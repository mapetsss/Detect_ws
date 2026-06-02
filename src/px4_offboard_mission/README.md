# px4_offboard_mission

This package runs a small MAVROS/PX4 offboard mission:

1. Wait for MAVROS and PX4 local pose.
2. Stream setpoints and enter OFFBOARD.
3. Wait for you to arm manually from the RC.
4. After manual arm, climb automatically to 1.4 m above the start position.
5. Hover for 3 seconds.
6. Move 1 m to the vehicle's left side based on current local yaw.
7. Switch to AUTO.LAND.

Start the FAST-LIO to PX4 EKF2 chain first, then run:

```bash
source /opt/ros/humble/setup.bash
source /home/banana/detect_ws/install/setup.bash
ros2 launch px4_offboard_mission offboard_mission.launch.py
```

Set the automatic climb speed if needed:

```bash
ros2 launch px4_offboard_mission offboard_mission.launch.py takeoff_climb_rate_mps:=0.35
```

## Direction convention

This node uses MAVROS local position topics in ROS convention:

- World/local frame: ENU, `x` east, `y` north, `z` up.
- Body frame: FLU, `x` forward, `y` left, `z` up.
- MAVROS converts between ROS ENU/FLU and PX4 NED/FRD internally.

The left move is computed from the current ROS yaw:

```text
forward = (cos(yaw), sin(yaw))
left    = (-sin(yaw), cos(yaw))
```

Quick examples:

```text
yaw =   0 deg: forward +x, left +y
yaw =  90 deg: forward +y, left -x
yaw = -90 deg: forward -y, left +x
```

Before flying, verify the local pose direction with the vehicle disarmed:

```bash
ros2 topic echo /mavros/local_position/pose --once
```

Move the vehicle by hand:

- Nose-forward movement should mostly change position in the displayed yaw forward direction.
- Left-side movement should mostly change position in the computed left direction.
- Upward movement should increase `pose.position.z`.

If those checks disagree, fix the FAST-LIO to MAVROS odometry alignment first; do not compensate by changing this mission node.
