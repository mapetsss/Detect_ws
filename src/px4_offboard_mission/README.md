# px4_offboard_mission

本包包含两个 MAVROS/PX4 Offboard 节点：

- `offboard_mission_node`：基础演示任务，保留。
- `wildlife_mission_node`：地面站航线驱动的 9 x 7 方格遍历任务主节点。

## wildlife_mission_node

当前主线只负责飞行逻辑：接收地面站方格航线，转换成 MAVROS local 绝对航点，然后依次执行。视觉接口保留，但不参与路径控制。

### 坐标约定

任务开始时飞机当前位置固定解释为 `HOME/A9B1` 中心，任务开始时机头方向固定解释为地图向上方向：`A9B1 -> A8B1 -> A1B1`。

方格范围为 `A1..A9`、`B1..B7`。默认每格 `0.5 m`：

```text
A8B1 = HOME 前方 0.5 m
A9B2 = HOME 右侧 0.5 m
A1B7 = HOME 前方 4.0 m、右侧 3.0 m
```

每个目标点都从 `HOME/A9B1` 直接计算，不使用上一航点增量累加。

### 状态机

```text
IDLE
-> WAIT_FCU
-> OFFBOARD_PREPARE
-> ARM
-> TAKEOFF
-> FOLLOW_ROUTE
-> HOLD_AT_GRID
-> RETURN_HOME
-> LAND
-> LANDING
-> DONE
```

- `IDLE`：等待有效 `/mission/route_upload` 和 `/mission/start`；无航线时不切 OFFBOARD、不解锁。
- `WAIT_FCU`：等待 MAVROS 连接和新鲜 `/mavros/local_position/pose`，锁定 `HOME/A9B1` 与 yaw。
- `OFFBOARD_PREPARE`：预发送 HOME 上方 setpoint，切 `OFFBOARD`。
- `ARM`：默认自动调用 `/mavros/cmd/arming`。
- `FOLLOW_ROUTE`：依次执行地面站上传的绝对方格航点。
- `RETURN_HOME`：全部航点完成后返回 `HOME/A9B1` 上方。
- `FAILSAFE`：定位、起飞、航点、返航超时或 `/mission/stop` 时请求 `AUTO.LAND`。

### 接口

| Topic/Service | Type | 说明 |
| --- | --- | --- |
| `/mission/route_upload` | `std_msgs/msg/String` | 地面站上传完整航线，如 `A9B1,A8B1,A7B1,A7B2` |
| `/mission/no_fly_zones` | `std_msgs/msg/String` | 禁飞格，如 `A4B3,A5B3` |
| `/mission/start` | `std_srvs/srv/Trigger` | 启动任务 |
| `/mission/stop` | `std_srvs/srv/Trigger` | 停止任务并 FAILSAFE 降落 |
| `/mission/land` | `std_srvs/srv/Trigger` | 立即降落 |
| `/mission/status` | `std_msgs/msg/String` | JSON 状态，含当前点、目标点和 local 坐标 |
| `/mission/waypoint_reached` | `std_msgs/msg/String` | 到达方格时发布 JSON |
| `/mission/done` | `std_msgs/msg/Bool` | 任务完成或失败 |
| `/vision/animal_report` | `std_msgs/msg/String` | 视觉预留 |
| `/vision/target_offset` | `geometry_msgs/msg/Vector3Stamped` | 视觉预留 |

### 关键参数

配置文件：`config/wildlife_mission.yaml`

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `target_height_m` | `1.2` | 巡航高度，相对 HOME 高度 |
| `grid_cell_size_m` | `0.5` | 方格边长 |
| `auto_arm_enabled` | `true` | OFFBOARD 后自动解锁 |
| `failsafe_land_on_error` | `true` | FAILSAFE 时请求 `AUTO.LAND` |
| `waypoint_hold_time_s` | `1.0` | 到点停留时间 |
| `horizontal_tolerance_m` | `0.10` | 水平到达阈值 |
| `vertical_tolerance_m` | `0.08` | 高度到达阈值 |
| `pose_timeout_s` | `2.5` | local pose 超时阈值 |

### 构建和运行

```bash
cd /home/banana/detect_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select px4_offboard_mission --symlink-install
source install/setup.bash
ros2 launch px4_offboard_mission wildlife_mission.launch.py
```

地面站流程：

```bash
ros2 topic pub --once /mission/route_upload std_msgs/msg/String "{data: 'A9B1,A8B1,A7B1,A7B2'}"
ros2 service call /mission/start std_srvs/srv/Trigger {}
```

起飞前确认：飞机摆在 `A9B1` 中心，机头朝向 `A8B1/A1B1`。任务会自动解锁，实飞前必须确认 PX4、MAVROS、定位链路和遥控器接管方式正常。
