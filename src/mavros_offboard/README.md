# mavros_offboard

ROS 2 MAVROS offboard mission nodes for this workspace. This package only starts one offboard controller at a time. Do not run it together with `px4_offboard_mission` or any other node publishing `/mavros/setpoint_position/local`.

## Environment

Use it with the FAST-LIO/PX4 bridge from `/home/banana/fastlio_ws`:

```bash
source /opt/ros/humble/setup.bash
source /home/banana/fastlio_ws/install/setup.bash
source /home/banana/detect_ws/install/setup.bash
```

The expected localization chain is:

```text
FAST-LIO /Odometry -> drone_bridge -> /mavros/odometry/out -> PX4 EKF2 -> /mavros/local_position/pose
```

Start the localization and MAVROS chain first. A typical sequence is:

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
ros2 launch fast_lio mapping.launch.py rviz:=false
ros2 launch drone_bridge fastlio_to_px4_odom.launch.py
```

Start MAVROS with your flight-controller link as well, for example `/dev/ttyACM0:115200` if that is the active port. After `/mavros/state` is connected and `/mavros/local_position/pose` is fresh, start exactly one offboard mission.

## Robocup Mission

```bash
ros2 launch mavros_offboard robocup_v1.launch.py param1:=2 param2:=3 param3:=2 param4:=10
```

Parameters:

- `param1`: first picture target index, 0-3.
- `param2`: second picture target index, 0-3.
- `param3`: home side, 1 for left and 2 for right.
- `param4`: obstacle orbit count, minimum 1.
- `pose_timeout_s`: stop advancing the state machine if `/mavros/local_position/pose` is stale.

The node requests `OFFBOARD`, but it never sends an arming command. Arm manually from the RC after OFFBOARD is accepted.
