//位置控制
//飞行不低于1.2
//投放不高于0.8
#include <rclcpp/rclcpp.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cmath>
#include <string>
#include <algorithm>

#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

using namespace std::chrono_literals;

// 任务状态机
enum class MissionState {

    WAITING,           // 等待连接与位置
    STREAMING,         // 持续发送期望值
    WAIT_ARM,          // 切 OFFBOARD 后等待手动解锁
    TAKEOFF,          // 起飞到1.4m
    HOVERING1,        // 到达后悬停

    MOVE_TO_QRCODE,      // 先飞往二维码
    HOVERING2,           // 到达后悬停
    MOVE_TO_OBSTA,       // 扫码后飞到绕障起点
    TURNING,             // 按参数绕障若干圈

    MOVE_TO_POINT1,     // 往左飞1m 
    MOVE_TO_POINT2,     // 往前飞3.5m 
    DROP1,              //下降至0.7 xy不变
    PUT_1,              // 投放物料300g
    RISE1,              //上升回1.4 xy不变

    MOVE_TO_POINT3,     // 后退2.4m
    MOVE_TO_PICTURE1,   // 飞往图片靶param1  硬编码
    DROP2,              //下降至0.7 xy不变
    PUT_2,              // 投放物料150g
    RISE2,              //上升回1.4 xy不变

    MOVE_TO_PICTURE2,   // 飞往图片靶param2  硬编码
    DROP3,              //下降至0.7 xy不变
    PUT_3,              // 投放物料150g
    RISE3,              //上升回1.4 xy不变

    JUDGE1,             // 判断Y方向是否在1.4m附近(相对local_position) 若不是 则控制Y方向飞到这个位置 
    JUDGE2,             // 判断X方向是否在7.5m附近(相对local_position) 若不是 则控制X方向飞到这个位置 

    MOVE_TO_DETECT,     // 飞到合适的YOLO识别点
    DETECT,             // 检测获取微调距离
    ADJUST,             // 微调
    ADJUST_HOVER,     // 专门用于纠偏微调的悬停检查
    PASSING_RING,       // 穿环

    JUDGE3,             // 判断X方向是否在1.5m附近(相对local_position) 若不是 则控制X方向飞到这个位置 
    RETURN_HOME,        // 回到原点  硬编码



    FINAL_HOVER,      // 专门用于回到起点后的悬停
    LANDING,        // 降落
    FINISHED        // 任务结束
};

int picture_num_1;
int picture_num_2;

int home_num; //1为左 2为右
int obstacle_turn_count = 1; // 绕障圈数

class MavrosOffboard : public rclcpp::Node
{
public:
    MavrosOffboard() : Node("mavros_offboard")
    {
        // QoS 匹配 mavros
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();

        // 订阅
        state_sub_ = this->create_subscription<mavros_msgs::msg::State>(
            "/mavros/state", 10,
            std::bind(&MavrosOffboard::state_cb, this, std::placeholders::_1));

        local_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/mavros/local_position/pose", qos,
            std::bind(&MavrosOffboard::local_pose_cb, this, std::placeholders::_1));

        // 发布
        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/mavros/setpoint_position/local", 10);

        // 服务客户端
        mode_client_ = this->create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");


        yolo_trigger_client_ = this->create_client<std_srvs::srv::Trigger>("/yolos_detector/trigger_detection");
        yolo_offset_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/yolos_detector/offset_m", 10, std::bind(&MavrosOffboard::yolo_offset_cb, this, std::placeholders::_1));


        // 主定时器 20Hz
        timer_ = this->create_wall_timer(50ms, std::bind(&MavrosOffboard::timer_cb, this));

        last_request_ = this->now();
        const auto param1 = static_cast<int>(this->declare_parameter<int>("param1", 2));
        const auto param2 = static_cast<int>(this->declare_parameter<int>("param2", 3));
        const auto param3 = static_cast<int>(this->declare_parameter<int>("param3", 2));
        const auto param4 = static_cast<int>(this->declare_parameter<int>("param4", 10));
        picture_num_1 = std::clamp(param1, 0, 3);
        picture_num_2 = std::clamp(param2, 0, 3);
        home_num = std::clamp(param3, 1, 2);
        obstacle_turn_count = std::max(param4, 1);
        pose_timeout_s_ = std::max(this->declare_parameter<double>("pose_timeout_s", 1.0), 0.2);
        RCLCPP_INFO(
            this->get_logger(),
            "任务参数: picture1=%d picture2=%d home=%d obstacle_turns=%d pose_timeout=%.1fs",
            picture_num_1, picture_num_2, home_num, obstacle_turn_count, pose_timeout_s_);
        RCLCPP_INFO(this->get_logger(), "✅ offboard节点已启动");
    }

private:
    // 状态机
    MissionState mission_state_ = MissionState::WAITING;

    // 飞控状态
    mavros_msgs::msg::State current_state_;
    geometry_msgs::msg::PoseStamped current_pose_;
    bool pose_received_ = false;

    // 悬停计时
    rclcpp::Time hover_start_time_;
    rclcpp::Time last_request_;
    rclcpp::Time last_pose_time_;
    double pose_timeout_s_ = 1.0;

    // 安全停止
    bool stop_auto_ = false;

    // ====================== 1. 只加这个函数 ======================
    bool set_target_pose(geometry_msgs::msg::PoseStamped& target_pose, double x, double y, double z)
    {
        target_pose.pose.position.x = x;
        target_pose.pose.position.y = y;
        target_pose.pose.position.z = z;
        return true;
    }

    double obstacle_footprint_radius() const
    {
        const double half_x = obstacle_size_x_ / 2.0;
        const double half_y = obstacle_size_y_ / 2.0;
        return std::sqrt(half_x * half_x + half_y * half_y);
    }

    double obstacle_orbit_radius() const
    {
        return obstacle_footprint_radius() + obstacle_clearance_m_;
    }

    // 订阅回调
    void state_cb(const mavros_msgs::msg::State::SharedPtr msg)
    {
        current_state_ = *msg;
        if(current_state_.mode == "STABILIZED")
            stop_auto_ = true;
    }

    void local_pose_cb(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        current_pose_ = *msg;
        last_pose_time_ = this->now();
        pose_received_ = true;
    }

    // 判断是否到达目标点（0.1米误差）
    bool is_reached(double tx, double ty, double tz)
    {
        double dx = current_pose_.pose.position.x - tx;
        double dy = current_pose_.pose.position.y - ty;
        double dz = current_pose_.pose.position.z - tz;
        return sqrt(dx*dx + dy*dy + dz*dz) < 0.1;
    }

    bool request_mode(const std::string& mode)
    {
        if (!mode_client_->service_is_ready()) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 3000,
                "等待 /mavros/set_mode 服务");
            return false;
        }

        auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
        request->base_mode = 0;
        request->custom_mode = mode;
        mode_client_->async_send_request(
            request,
            [this, mode](rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
                const auto response = future.get();
                if (response->mode_sent) {
                    RCLCPP_INFO(this->get_logger(), "模式请求已发送: %s", mode.c_str());
                } else {
                    RCLCPP_WARN(this->get_logger(), "模式请求被拒绝: %s", mode.c_str());
                }
            });
        return true;
    }



    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr yolo_trigger_client_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr yolo_offset_sub_;
    
    double yolo_offset_x_m_ = 0.0;
    bool offset_updated_ = false;
    bool request_sent_ = false;
    
    // 存储识别时的基准点
    double base_x_ = 6.0;
    double base_y_ = 2.0; // 根据你描述的识别前位置
    double base_z_ = 1.6;

    // 绕障轨迹参数
    const double obstacle_center_x_ = 4.3;
    const double obstacle_center_y_ = 0.0;
    const double obstacle_size_x_ = 0.6;
    const double obstacle_size_y_ = 0.6;
    const double obstacle_size_z_ = 2.4;
    const double obstacle_clearance_m_ = 0.6;
    const double obstacle_altitude_ = 1.4;
    const double obstacle_turn_duration_per_circle_s_ = 6.0;
    bool obstacle_turn_initialized_ = false;
    rclcpp::Time obstacle_turn_start_time_;

    // 回调函数获取检测结果
    void yolo_offset_cb(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (!msg->data.empty()) {
            yolo_offset_x_m_ = msg->data[0];
            offset_updated_ = true;
        }
    }

    rclcpp::Time last_service_call_time_{0, 0, RCL_ROS_TIME};







// 主循环
void timer_cb()
{
    if(stop_auto_) {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "🛑 已手动切STABILIZED，自动控制已停止");
        return;
    }
    if (!current_state_.connected || !pose_received_) {
        return;
    }
    if ((this->now() - last_pose_time_).seconds() > pose_timeout_s_) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000,
            "等待新的 /mavros/local_position/pose，暂停推进任务");
        return;
    }

    geometry_msgs::msg::PoseStamped target_pose;
    target_pose.header.stamp = this->now();
    target_pose.header.frame_id = "map";
    target_pose.pose.orientation.w = 1.0;
    bool target_set = false;

    // ====================== 完整状态机 ======================
    switch (mission_state_)
    {
        // 初始化
        case MissionState::WAITING:
            RCLCPP_INFO(this->get_logger(), "[状态] WAITING → 开始初始化控制流");
            mission_state_ = MissionState::STREAMING;
            break;

        case MissionState::STREAMING:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] STREAMING → 预占位 (0,0,1.4)");
            target_set = set_target_pose(target_pose, 0.0, 0.0, 1.4);

            static int cnt = 0;
            if (++cnt > 100) {
                RCLCPP_INFO(this->get_logger(), "[状态] STREAMING → 准备切换 OFFBOARD，随后等待手动解锁");
                mission_state_ = MissionState::WAIT_ARM;
            }
            break;

        case MissionState::WAIT_ARM:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] WAIT_ARM → 等待 OFFBOARD 与手动解锁");
            target_set = set_target_pose(target_pose, 0.0, 0.0, 1.4);

            if (this->now() - last_request_ > 2s)
            {
                if (current_state_.mode != "OFFBOARD") {
                    RCLCPP_INFO(this->get_logger(), "[状态] 请求切换到 OFFBOARD 模式");
                    if (request_mode("OFFBOARD")) {
                        last_request_ = this->now();
                    }
                } else if (!current_state_.armed) {
                    RCLCPP_INFO_THROTTLE(
                        this->get_logger(),
                        *this->get_clock(),
                        2000,
                        "[状态] WAIT_ARM → 等待遥控器手动解锁");
                }
            }

            if (current_state_.mode == "OFFBOARD" && current_state_.armed) {
                RCLCPP_INFO(this->get_logger(), "[状态] WAIT_ARM → 检测到手动解锁，开始起飞");
                mission_state_ = MissionState::TAKEOFF;
            }
            break;

        case MissionState::TAKEOFF:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] TAKEOFF → 飞往起飞点 (0,0,1.4)");
            target_set = set_target_pose(target_pose, 0.0, 0.0, 1.4);

            if (is_reached(0.0, 0.0, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] TAKEOFF → 已到达起飞点");
                mission_state_ = MissionState::HOVERING1;
                hover_start_time_ = this->now();
            }
            break;

        case MissionState::HOVERING1:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] HOVERING1 → 起飞点悬停中");
            target_set = set_target_pose(target_pose, 0.0, 0.0, 1.4);

            if (this->now() - hover_start_time_ > 3s) {
                RCLCPP_INFO(this->get_logger(), "[状态] HOVERING1 → 悬停结束，先前往二维码");
                mission_state_ = MissionState::MOVE_TO_QRCODE;
            }
            break;

        // 二维码
        case MissionState::MOVE_TO_QRCODE:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] MOVE_TO_QRCODE → 飞往二维码 (1.8,0,1.4)");
            target_set = set_target_pose(target_pose, 1.8, 0.0, 1.4);

            if (is_reached(1.8, 0.0, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_QRCODE → 已到达二维码位置");
                mission_state_ = MissionState::HOVERING2;
                hover_start_time_ = this->now();
            }
            break;

        case MissionState::HOVERING2:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] HOVERING2 → 二维码悬停扫描");
            target_set = set_target_pose(target_pose, 1.8, 0.0, 1.4);

            if (this->now() - hover_start_time_ > 2s) {
                RCLCPP_INFO(this->get_logger(), "[状态] HOVERING2 → 扫描完成，前往障碍物绕圈");
                mission_state_ = MissionState::MOVE_TO_OBSTA;
            }
            break;

        // 绕障
        case MissionState::MOVE_TO_OBSTA:
        {
            const double orbit_radius = obstacle_orbit_radius();
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                 "[状态] MOVE_TO_OBSTA → 飞往绕障起点 (%.2f,%.2f,%.2f), 绕飞半径 %.2f m",
                                 obstacle_center_x_, obstacle_center_y_ + orbit_radius, obstacle_altitude_, orbit_radius);
            target_set = set_target_pose(target_pose, obstacle_center_x_, obstacle_center_y_ + orbit_radius, obstacle_altitude_);

            if (is_reached(obstacle_center_x_, obstacle_center_y_ + orbit_radius, obstacle_altitude_)) {
                RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_OBSTA → 已到达绕障起点，开始顺时针绕圈");
                obstacle_turn_initialized_ = false;
                mission_state_ = MissionState::TURNING;
            }
            break;
        }

        case MissionState::TURNING:
            if (!obstacle_turn_initialized_) {
                obstacle_turn_start_time_ = this->now();
                obstacle_turn_initialized_ = true;
            }

            {
                const int turn_count = std::max(obstacle_turn_count, 1);
                const double total_turn_duration_s =
                    obstacle_turn_duration_per_circle_s_ * static_cast<double>(turn_count);
                const double elapsed_s = (this->now() - obstacle_turn_start_time_).seconds();
                const double progress = std::min(elapsed_s / total_turn_duration_s, 1.0);
                const double orbit_radius = obstacle_orbit_radius();
                const double theta = (M_PI / 2.0) - 2.0 * M_PI * static_cast<double>(turn_count) * progress;
                const double x = obstacle_center_x_ + orbit_radius * std::cos(theta);
                const double y = obstacle_center_y_ + orbit_radius * std::sin(theta);

                target_set = set_target_pose(target_pose, x, y, obstacle_altitude_);
            }

            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                 "[状态] TURNING → 正在顺时针绕障，共 %d 圈", std::max(obstacle_turn_count, 1));

            if ((this->now() - obstacle_turn_start_time_).seconds() >=
                obstacle_turn_duration_per_circle_s_ * static_cast<double>(std::max(obstacle_turn_count, 1))) {
                RCLCPP_INFO(this->get_logger(), "[状态] TURNING → 绕障完成，前往投放点1");
                obstacle_turn_initialized_ = false;
                mission_state_ = MissionState::MOVE_TO_POINT1;
            }
            break;

        // 投放航线
        case MissionState::MOVE_TO_POINT1:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] MOVE_TO_POINT1 → 飞往投放点1 (2.5,1.0,1.4)");
            target_set = set_target_pose(target_pose, 2.5, 1.0, 1.4);

            if (is_reached(2.5, 1.0, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_POINT1 → 已到达，前往投放点2");
                mission_state_ = MissionState::MOVE_TO_POINT2;
            }
            break;

        case MissionState::MOVE_TO_POINT2:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] MOVE_TO_POINT2 → 飞往投放点2 (6.0,1.0,1.4)");
            target_set = set_target_pose(target_pose, 6.0, 1.0, 1.4);

            if (is_reached(6.0, 1.0, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_POINT2 → 到达投放点，开始下降");
                mission_state_ = MissionState::DROP1;
            }
            break;

        case MissionState::DROP1:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] DROP1 → 下降至投放高度0.7m");
            target_set = set_target_pose(target_pose, 6.0, 1.0, 0.7);
            if (is_reached(6.0, 1.0, 0.7)) {
                RCLCPP_INFO(this->get_logger(), "[状态] DROP1 → 已到达投放高度，开始投放");
                mission_state_ = MissionState::PUT_1;
                hover_start_time_ = this->now();
            }
            break;

        case MissionState::PUT_1:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] PUT_1 → 投放300g物料中");
            target_set = set_target_pose(target_pose, 6.0, 1.0, 0.7);
            if (this->now() - hover_start_time_ > 2s) {
                RCLCPP_INFO(this->get_logger(), "[状态] PUT_1 → 投放完成，开始上升");
                mission_state_ = MissionState::RISE1;
            }
            break;

        case MissionState::RISE1:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] RISE1 → 上升至安全高度1.4m");
            target_set = set_target_pose(target_pose, 6.0, 1.0, 1.4);
            if (is_reached(6.0, 1.0, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] RISE1 → 上升完成，前往返航点");
                mission_state_ = MissionState::MOVE_TO_POINT3;
            }
            break;

        case MissionState::MOVE_TO_POINT3:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] MOVE_TO_POINT3 → 飞往中转点 (3.6,1.0,1.4)");
            target_set = set_target_pose(target_pose, 3.6, 1.0, 1.4);

            if (is_reached(3.6, 1.0, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_POINT3 → 到达中转点，前往图片靶1");
                mission_state_ = MissionState::MOVE_TO_PICTURE1;
            }
            break;

        // 图片靶
        case MissionState::MOVE_TO_PICTURE1:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] MOVE_TO_PICTURE1 → 飞往图片靶%d", picture_num_1);
            target_set = set_target_pose(target_pose, PICTURE[picture_num_1][0], PICTURE[picture_num_1][1], 1.4);

            if (is_reached(PICTURE[picture_num_1][0], PICTURE[picture_num_1][1], 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_PICTURE1 → 到达图片靶%d，开始下降", picture_num_1);
                mission_state_ = MissionState::DROP2;
            }
            break;

        case MissionState::DROP2:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] DROP2 → 图片靶1下降至0.7m");
            target_set = set_target_pose(target_pose, PICTURE[picture_num_1][0], PICTURE[picture_num_1][1], 0.7);
            if (is_reached(PICTURE[picture_num_1][0], PICTURE[picture_num_1][1], 0.7)) {
                RCLCPP_INFO(this->get_logger(), "[状态] DROP2 → 到达高度，开始投放");
                mission_state_ = MissionState::PUT_2;
                hover_start_time_ = this->now();
            }
            break;

        case MissionState::PUT_2:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] PUT_2 → 图片靶1投放150g物料");
            target_set = set_target_pose(target_pose, PICTURE[picture_num_1][0], PICTURE[picture_num_1][1], 0.7);
            if (this->now() - hover_start_time_ > 2s) {
                RCLCPP_INFO(this->get_logger(), "[状态] PUT_2 → 投放完成，上升");
                mission_state_ = MissionState::RISE2;
            }
            break;

        case MissionState::RISE2:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] RISE2 → 上升回安全高度1.4m");
            target_set = set_target_pose(target_pose, PICTURE[picture_num_1][0], PICTURE[picture_num_1][1], 1.4);
            if (is_reached(PICTURE[picture_num_1][0], PICTURE[picture_num_1][1], 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] RISE2 → 前往图片靶2");
                mission_state_ = MissionState::MOVE_TO_PICTURE2;
            }
            break;

        case MissionState::MOVE_TO_PICTURE2:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] MOVE_TO_PICTURE2 → 飞往图片靶%d", picture_num_2);
            target_set = set_target_pose(target_pose, PICTURE[picture_num_2][0], PICTURE[picture_num_2][1], 1.4);

            if (is_reached(PICTURE[picture_num_2][0], PICTURE[picture_num_2][1], 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] MOVE_TO_PICTURE2 → 到达图片靶%d，开始下降", picture_num_2);
                mission_state_ = MissionState::DROP3;
            }
            break;

        case MissionState::DROP3:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] DROP3 → 图片靶2下降至0.7m");
            target_set = set_target_pose(target_pose, PICTURE[picture_num_2][0], PICTURE[picture_num_2][1], 0.7);
            if (is_reached(PICTURE[picture_num_2][0], PICTURE[picture_num_2][1], 0.7)) {
                RCLCPP_INFO(this->get_logger(), "[状态] DROP3 → 到达高度，开始投放");
                mission_state_ = MissionState::PUT_3;
                hover_start_time_ = this->now();
            }
            break;

        case MissionState::PUT_3:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] PUT_3 → 图片靶2投放150g物料");
            target_set = set_target_pose(target_pose, PICTURE[picture_num_2][0], PICTURE[picture_num_2][1], 0.7);
            if (this->now() - hover_start_time_ > 2s) {
                RCLCPP_INFO(this->get_logger(), "[状态] PUT_3 → 投放完成，准备上升");
                mission_state_ = MissionState::RISE3;
            }
            break;

        case MissionState::RISE3:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] RISE3 → 上升回安全高度1.4m");
            target_set = set_target_pose(target_pose, PICTURE[picture_num_2][0], PICTURE[picture_num_2][1], 1.4);
            if (is_reached(PICTURE[picture_num_2][0], PICTURE[picture_num_2][1], 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] RISE3 → 全部投放结束，开始坐标校准");
                mission_state_ = MissionState::JUDGE1;
            }
            break;

        // 位置校准  
        case MissionState::JUDGE1:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] JUDGE1 → 校准Y坐标至1.4");
            target_set = set_target_pose(target_pose, PICTURE[picture_num_2][0], 1.6, 1.4);

            if (is_reached(PICTURE[picture_num_2][0], 1.6, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] JUDGE1 → Y坐标校准完成");
                mission_state_ = MissionState::JUDGE2;
            }
            break;

        case MissionState::JUDGE2:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] JUDGE2 → 校准X坐标至7.5");
            target_set = set_target_pose(target_pose, 6.0, 1.6, 1.4);

            if (is_reached(6.0, 1.6, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] JUDGE2 → 坐标校准完成，前往识别点");
                mission_state_ = MissionState::MOVE_TO_DETECT;
            }
            break;



// YOLO 识别穿环
        case MissionState::MOVE_TO_DETECT:
            target_set = set_target_pose(target_pose, 6.0, 2.0, 1.6);
            if (is_reached(6.0, 2.0, 1.6)) {
                RCLCPP_INFO(this->get_logger(), "[状态] 到达识别点，准备检测");
                
                // --- 修复处：在这里初始化时间戳 ---
                last_service_call_time_ = this->now(); 
                
                request_sent_ = false;
                offset_updated_ = false;
                mission_state_ = MissionState::DETECT;
            }
            break;

        case MissionState::DETECT:  
            target_set = set_target_pose(target_pose, base_x_, base_y_, base_z_); 
            
            if (!offset_updated_) {
                auto now = this->now();
                
                // 第一次进入或超过 1.5s 重试
                if (request_sent_ == false || (now - last_service_call_time_ > 1500ms)) {
                    last_service_call_time_ = now;
                    
                    if (yolo_trigger_client_->service_is_ready()) {
                        auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
                        yolo_trigger_client_->async_send_request(request);
                        request_sent_ = true; // 标记已发送
                        RCLCPP_INFO(this->get_logger(), "[DETECT] 发送/重试采样请求...");
                    }
                }
            } else {
                RCLCPP_INFO(this->get_logger(), "[DETECT] 采样成功！偏移: %.3f m", yolo_offset_x_m_);
                mission_state_ = MissionState::ADJUST;
                offset_updated_ = false;
            }
            break;

        case MissionState::ADJUST:  
                    base_x_ = base_x_ + yolo_offset_x_m_; 
                    RCLCPP_INFO(this->get_logger(), "[ADJUST] 调整目标 X 至: %.3f", base_x_);
                    
                    offset_updated_ = false;
                    mission_state_ = MissionState::ADJUST_HOVER; // 使用专用状态
                    hover_start_time_ = this->now();
                    break;

        case MissionState::ADJUST_HOVER: // 专用微调检查
                    target_set = set_target_pose(target_pose, base_x_, base_y_, base_z_);
                    if (is_reached(base_x_, base_y_, base_z_) && (this->now() - hover_start_time_ > 2s)) {
                        if (std::abs(yolo_offset_x_m_) < 0.1) {
                            RCLCPP_INFO(this->get_logger(), "✅ 精度达标 (%.3f), 开始穿环", yolo_offset_x_m_);
                            mission_state_ = MissionState::PASSING_RING;
                            // 穿环前可以重置一下偏移量，防止干扰后续
                            yolo_offset_x_m_ = 999.0; 
                        } else {
                            RCLCPP_INFO(this->get_logger(), "🔄 精度不足 (%.3f), 重新触发检测", yolo_offset_x_m_);
                            request_sent_ = false;
                            mission_state_ = MissionState::DETECT;
                        }
                    }
                    break;

        case MissionState::PASSING_RING:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] PASSING_RING → 正在穿过 (Y: 2.0 -> -2.0)");
            
            // 穿环动作：X轴保持微调后的 base_x_，Y轴飞向目标
            target_set = set_target_pose(target_pose, base_x_, -2.0, base_z_);

            if (is_reached(base_x_, -2.0, base_z_)) {
                RCLCPP_INFO(this->get_logger(), "[状态] 穿环完成");
                mission_state_ = MissionState::JUDGE3;
            }
            break;



        // 返航校准
        case MissionState::JUDGE3:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] JUDGE3 → 返航前校准X=1.5");
            target_set = set_target_pose(target_pose, 0.0, -2, 1.4);

            if (is_reached(0.0, -2, 1.4)) {
                RCLCPP_INFO(this->get_logger(), "[状态] JUDGE3 → 校准完成，开始返航");
                mission_state_ = MissionState::RETURN_HOME;
            }
            break;

        // 返航
        case MissionState::RETURN_HOME:
                    target_set = set_target_pose(target_pose, 0.0, HOME_POS[home_num], 1.4);
                    if (is_reached(0.0, HOME_POS[home_num], 1.4)) {
                        RCLCPP_INFO(this->get_logger(), "[状态] RETURN_HOME → 已回到起点");
                        mission_state_ = MissionState::FINAL_HOVER; // 修改跳转
                        hover_start_time_ = this->now();
                    }
                    break;

        case MissionState::FINAL_HOVER: // 专用结尾悬停
                    target_set = set_target_pose(target_pose, 0.0, HOME_POS[home_num], 1.4);
                    if (this->now() - hover_start_time_ > 2s) {
                        RCLCPP_INFO(this->get_logger(), "[状态] 悬停结束，开始降落");
                        mission_state_ = MissionState::LANDING;
                    }
                    break;

        // 降落结束
        case MissionState::LANDING:
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "[状态] LANDING → 自动降落中");
            if (current_state_.mode != "AUTO.LAND" && this->now() - last_request_ > 2s)
            {
                if (request_mode("AUTO.LAND")) {
                    last_request_ = this->now();
                }
            }

            if (!current_state_.armed) {
                RCLCPP_INFO(this->get_logger(), "[状态] LANDING → 降落完成，任务即将结束");
                mission_state_ = MissionState::FINISHED;
            }
            break;

        case MissionState::FINISHED:
            RCLCPP_INFO(this->get_logger(), "🏁 全部任务圆满完成！");
            rclcpp::shutdown();
            return;
    }

    if (target_set) {
        pose_pub_->publish(target_pose);
    }
}
















    // 成员变量
    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr local_pose_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr mode_client_;
    rclcpp::TimerBase::SharedPtr timer_;

    // 4个图片靶坐标：[序号][0=X, 1=Y]
    const float PICTURE[4][2] = {
        {3.6, -1.6},   // 0号
        {1.8, -1.6},   // 1号
        {3.6,  1.6},   // 2号
        {1.8,  1.6}    // 3号
    };
    const float HOME_POS[3] = { 0, -1.6, 1.6 };//第一个不要 

};


// ====================== main 函数 ======================
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto drone_node = std::make_shared<MavrosOffboard>();
    rclcpp::spin(drone_node);
    rclcpp::shutdown();
    return 0;
}
