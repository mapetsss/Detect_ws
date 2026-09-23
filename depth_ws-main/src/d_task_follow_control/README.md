# d_task_follow_control

飞控节点是任务期间唯一的 MAVROS setpoint 发布者。雷达管理器独立负责定位栈启动、原始 `/Odometry` 订阅和健康诊断；飞控节点只消费诊断结果，不再启动或直接订阅雷达。D435 只提供目标偏差，控制节点把视觉速度意图积分成滚动的 `x/y` 位置目标，并始终发布完整的 `x/y/z + yaw` 位置设定值。

## 单舵机接线与依赖

默认硬件链路为 `CH341 -> /dev/i2c-2 -> PCA9685 (0x40) -> PWM15`。舵机信号接 PWM15，舵机电源必须使用合适的独立供电，并与 PCA9685 共地。`/dev/ttyUSB0` 属于飞控，舵机节点不会访问该串口。

安装硬件依赖：

```bash
/usr/bin/python3 -m pip install --user \
  adafruit-circuitpython-servokit adafruit-extended-bus
```

舵机节点启动时转到 0 度。状态机调用 `/servo/big_90` 后转到 90 度并保持：

```bash
ros2 service call /servo/big_90 std_srvs/srv/Trigger '{}'
```

状态机进入 `DROP` 后从该时刻开始计时，并在 `drop_max_attempts` 限制内调用投放服务。默认最多尝试 2 次；若 `drop_timeout_s: 3.0` 秒内没有收到 `success=true`，状态机会记录“投放超时，跳过并自动返航”，无条件进入 `RETURN_HOME`，不受 `return_policy: manual_only` 影响。超时后到达的旧服务响应会被忽略。`drop_enabled: false` 时仍按模拟成功处理，并沿用 `return_delay_s`。

相关参数位于 `config/d_task_follow_control.yaml` 的 `servo_driver_node` 段。若之后更换接线，修改 `channel` 为对应的 PWM 通道号。无硬件调试时可将 `dry_run` 改为 `true`，此时服务正常响应但不会写 I2C。

## 启动顺序

直接启动任务 launch。第一阶段只启动 `radar_localization_manager`，由它自动拉起 Livox、FAST-LIO、MAVROS 和里程计桥，并独立检查原始里程计。`radar_ready_gate` 使用可靠、transient-local QoS 等待 `/radar_localization/ready=true`；只有定位连续健康后，第二阶段才启动飞控状态机、视觉、舵机和 NanoDAP。`/mission/start` 仍会再次检查雷达诊断及其他飞控预检条件：

```bash
source /opt/ros/humble/setup.bash
source /home/banana/fastlio_ws/install/setup.bash
source /home/banana/depth_ws-main/install/setup.bash
ros2 launch d_task_follow_control d_task_follow.launch.py
```

门控默认等待 120 秒，可在手动调试时覆盖话题或超时：

```bash
ros2 launch d_task_follow_control d_task_follow.launch.py \
  radar_ready_topic:=/radar_localization/ready \
  radar_ready_timeout_s:=120
```

舵机 ROS 入口固定使用 `/usr/bin/python3`，从 banana 用户的 `~/.local/lib/python3.10/site-packages` 加载 Adafruit 驱动，不使用或激活虚拟环境。该解释器会继承上述 ROS 和工作空间环境，因此三个 setup 文件仍需按顺序加载。默认启用 `auto_discover_ch341` 和 `reconnect_on_write_error`：若 CH341 USB 复位导致原 I2C 文件描述符失效或总线号变化，下一次角度写入会重新发现 CH341、初始化 PCA9685 并重试一次；重连后仍写入失败才向状态机返回失败。

### 开机自启动

安装并启用系统级服务后，无需登录桌面即可自动启动定位栈和任务等待节点：

```bash
sudo install -m 0644 \
  /home/banana/depth_ws-main/install/d_task_follow_control/share/d_task_follow_control/systemd/d-task-follow.service \
  /etc/systemd/system/d-task-follow.service
sudo systemctl daemon-reload
sudo systemctl enable --now d-task-follow.service
```

systemd 通过 `/bin/bash` 执行 `start_d_task_follow.sh`。脚本记录 `/dev/i2c-2`、飞控串口、NanoDAP 稳定串口路径以及雷达网卡 `enp1s0` 的检查结果，然后启动第一阶段定位节点；这些检查只提供诊断信息，不代替 ROS 健康判据。若 `/radar_localization/ready` 在 120 秒内没有变为 `true`，launch 以失败状态退出，systemd 每 5 秒重新启动整套定位流程。任务节点启动不会自动解锁；只有 NanoDAP 收到小车发送的 `AA 01 01 01` 且所有预检通过后，状态机才会接受 `/mission/start` 并起飞。

查看状态和持续日志：

```bash
systemctl status d-task-follow.service
journalctl -u d-task-follow.service -f
```

手动调试 launch 前必须先停止服务，避免重复启动定位、串口和 setpoint 发布者：

```bash
sudo systemctl stop d-task-follow.service
# 调试完成后恢复
sudo systemctl start d-task-follow.service
```

关闭开机自启动：

```bash
sudo systemctl disable --now d-task-follow.service
```

管理器通过 `/radar_localization/ready`、`/radar_localization/status` 和 `/radar_localization/diagnostics` 报告状态。若启动前已经检测到一个 `/Odometry` 发布者，会标记为外部定位栈并避免重复启动；检测到多个发布者会进入 `FAILED`，托管栈还会被停止。`ready=true` 表示进程正常、发布者唯一，并且频率、时间戳、最大间隔、消息年龄、四元数、frame 和连续稳定时间全部通过。诊断使用 `diagnostic_msgs/msg/DiagnosticArray`，级别分别为 `OK`、`WARN`、`ERROR` 和 `STALE`。

可独立检查接口：

```bash
ros2 service call /radar_localization/start std_srvs/srv/Trigger '{}'
ros2 topic echo --once /radar_localization/status
ros2 topic echo --once /radar_localization/diagnostics
ros2 service call /radar_localization/stop std_srvs/srv/Trigger '{}'
```

飞行任务期间不要调用停止服务。管理器默认自动启动；手动 start 保持幂等，stop 只停止由管理器创建的进程，不会终止被识别为外部栈的进程。飞控节点不会请求重启或关闭定位链路。

节点不会因启动而解锁。显式开始任务：

```bash
ros2 service call /mission/start std_srvs/srv/Trigger '{}'
```

默认还会启动 `nanodap_mission_trigger`。它监听 NanoDAP 的稳定设备路径，按
`115200 8N1` 解析原始四字节帧 `AA 01 01 XX`；收到 `AA 01 01 01` 后会通过
ROS 2 客户端调用 `/mission/start`，等价于上面的手动命令。调用结果会显示在
launch 终端。连续帧在服务调用期间和 2 秒冷却期内不会重复触发。

NanoDAP 串口同一时间只能由一个程序打开。运行任务 launch 前，先停止独立的
`nanodap-receive`。若需暂时禁用无线触发：

```bash
ros2 launch d_task_follow_control d_task_follow.launch.py start_nanodap_trigger:=false
```

任务开始前同时检查：MAVROS 连接和本地位姿、雷达诊断新鲜且为 `OK`、estimator 连续稳定，以及本地坐标突跳监控已经建立稳定基线且最近 3 秒没有突跳。基线只会在 MAVROS 已连接、local pose 新鲜且频率合格、姿态有效、estimator 连续稳定后建立；PX4/MAVROS 接入过程中发生的初始航向参考切换不会计入 reset counter。稳定前 `/mission/start` 会被拒绝。飞控节点在 MAVROS 连接后会通过 `/mavros/set_message_interval` 自动请求 PX4 以 10 Hz 发送 MAVLink `ESTIMATOR_STATUS`（消息 ID 230），请求失败或状态仍然超时时每 2 秒重试，不需要手工设置消息频率。雷达节点内部要求恰好一个原始 `/Odometry` 发布者、接收频率和时间戳频率严格高于 8 Hz、最大间隔不超过 0.20 秒、消息年龄不超过 0.25 秒、时间戳单调、姿态和 frame 有效，并连续稳定至少 3 秒。

任务期间飞控持续检查雷达诊断和 estimator。雷达诊断超时或非 `OK`、estimator 无效、惯性推算代理成立或本地坐标突跳都会执行策略 A：停止视觉和航点推进，以当前坐标和当前航向发布一次保持目标并请求 `AUTO.LAND`。故障后的任务不会继续使用旧 `home_pose`、旧航点或旧 `locked_yaw`。`/mission/status` 保留原有雷达指标，并由结构化诊断更新；其中 `reset_monitor=initializing|ready|disabled` 表示突跳基线状态，`fault_reason` 会保留首次降落根因直到任务复位。

标准 MAVROS `mavros_msgs/msg/EstimatorStatus` 只包含 MAVLink 通用姿态、位置、速度和 constant-position 标志，不包含 PX4 的 `cs_ev_pos/cs_ev_hgt/cs_ev_yaw`、`cs_inertial_dead_reckoning` 和三个 reset counter。当前节点把这些通用标志作为保守代理，并从 `/mavros/local_position/pose` 突跳推断大幅重置；不能把它描述为精确 EV 融合证明。

精确方案是在 PX4 启用 uXRCE-DDS，并使用与飞控固件分支一致的 `px4_msgs`。订阅 `/fmu/out/estimator_status_flags` (`px4_msgs/msg/EstimatorStatusFlags`) 读取 `cs_ev_pos`、`cs_ev_hgt`、`cs_ev_yaw` 和 `cs_inertial_dead_reckoning`；订阅 `/fmu/out/vehicle_local_position` (`px4_msgs/msg/VehicleLocalPosition`) 读取 `xy_valid`、`z_valid`、`heading_good_for_control`、`xy_reset_counter`、`z_reset_counter`、`heading_reset_counter` 及对应 delta。若还要直接读取 `vision_data_stopped`/reset event，需在该固件版本的 `dds_topics.yaml` 中额外导出 `estimator_event_flags`。接入这些精确话题后再替换当前 MAVROS 代理，而不是放宽现有门槛。

MAVROS 状态停更或报告飞控断连时同样冻结最后位置目标并暂停任务，默认连续失联 2 秒才进入降落流程。断连期间无法向飞控发送模式命令，节点会等待连接恢复后重试 `AUTO.LAND`。该宽限由 `mavros_disconnect_grace_s` 配置，不会改变 PX4 自身的 OFFBOARD-loss failsafe。竞争 setpoint 发布者和飞手退出 OFFBOARD 仍不使用宽限时间。

## 不解锁对比测试

每组至少运行 2 分钟并记录 `/mission/status`、`/Odometry`、`/mavros/odometry/out`、CPU/内存、`dmesg` USB 错误以及 PX4 ULog。A 只启动 Livox、FAST-LIO、桥和 MAVROS；B 在 A 上启动 D435 pipeline 但关闭检测；C 启动完整视觉和任务控制节点，但不要调用 `/mission/start`。

- A 异常：先查 FAST-LIO 算力、时间戳、Livox 输入、桥和 MAVROS 串口。
- A 正常、B 异常：先查 USB 控制器共享、D435 带宽、线缆和供电。
- A/B 正常、C 异常：先查检测算法 CPU 峰值、进程调度和 enable 状态变化次数。

每组至少比较 `radar_receive_rate_hz`、`radar_stamp_rate_hz`、`radar_message_age_ms`、`radar_max_gap_ms`、两个 stamp error counter、发布者数量、reset counters 和 `vision_data_stopped` 次数。不得通过增大 timeout 或降低 8 Hz 门槛让测试通过。

D435 进程随其他节点立即启动，但不会在地面或 TAKEOFF 阶段打开。到达 1.2 m 并进入 `HOVER` 后才发送 enable；相机完成 15 帧预热并发布 `/car_vision/ready=true` 后任务才继续。启动超过 10 秒未就绪会安全降落；搜索或跟随期间失效会冻结最后位置目标，10 秒内恢复时重新确认目标，超时则依靠雷达位置返航。返航、降落、结束或飞手接管均会关闭 D435。

任务中可随时返航或紧急原地降落：

```bash
ros2 service call /mission/return_home std_srvs/srv/Trigger '{}'
ros2 service call /mission/land std_srvs/srv/Trigger '{}'
```

运行中改变返航策略：

```bash
ros2 param set /d_task_follow_control return_policy manual_only
ros2 param set /d_task_follow_control return_delay_s 3.0
```

实机前必须拆桨，先用 `/home/banana/servo/servo_manual.py` 确认 PWM15、0 度和 90 度方向，再验证投放服务；同时确认 `image_row_direction_sign`、`image_column_direction_sign` 和相机旋转方向。不得同时启动任何发布 MAVROS position、velocity 或 raw local setpoint 的旧航点节点。
