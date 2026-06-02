#include <rclcpp/rclcpp.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cmath>
#include <algorithm>
#include <string>

using namespace std::chrono_literals;

// 任务状态机 —— 只在这里添加了新状态
enum class MissionState {
    WAITING,        // 等待连接与位置
    STREAMING,      // 持续发送期望值
    WAIT_ARM,       // 切 OFFBOARD 后等待手动解锁
    FLY_TO_HOVER,   // 起飞悬停 0 0 0.5
    HOVER_START,    // 初始悬停

    FLY_TO_LEFT,    // 向左飞 0.5m
    HOVER_LEFT,     // 左边悬停2s

    FLY_TO_RIGHT,   // 向右飞 0.5m
    HOVER_RIGHT,    // 右边悬停2s

    LANDING,        // 降落
    FINISHED        // 任务结束
};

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

        // 主定时器 20Hz
        timer_ = this->create_wall_timer(50ms, std::bind(&MavrosOffboard::timer_cb, this));

        last_request_ = this->now();
        pose_timeout_s_ = std::max(this->declare_parameter<double>("pose_timeout_s", 1.0), 0.2);
        RCLCPP_INFO(this->get_logger(), "✅ 定点 0 0 0.5 控制版已启动");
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

    // 主循环 —— 只修改这里的状态机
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

        // ====================== 状态机 已修改 ======================
        switch (mission_state_)
        {
            case MissionState::WAITING:
                mission_state_ = MissionState::STREAMING;
                RCLCPP_INFO(this->get_logger(), "📶 开始发送控制流");
                break;

            case MissionState::STREAMING:
                target_set = set_target_pose(target_pose, 0.0, 0.0, 0.5);

                static int cnt = 0;
                if (++cnt > 100) {
                    mission_state_ = MissionState::WAIT_ARM;
                    RCLCPP_INFO(this->get_logger(), "🔐 准备切 OFFBOARD，随后等待手动解锁");
                }
                break;

            case MissionState::WAIT_ARM:
                target_set = set_target_pose(target_pose, 0.0, 0.0, 0.5);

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
                            "[状态] 已进入 OFFBOARD，等待你手动解锁");
                    }
                }

                if (current_state_.mode == "OFFBOARD" && current_state_.armed) {
                    mission_state_ = MissionState::FLY_TO_HOVER;
                    RCLCPP_INFO(this->get_logger(), "✈️ 起飞至 0 0 0.5");
                }
                break;

            // 起飞到原点
            case MissionState::FLY_TO_HOVER:
                target_set = set_target_pose(target_pose, 0.0, 0.0, 0.5);
                if (is_reached(0.0, 0.0, 0.5)) {
                    mission_state_ = MissionState::HOVER_START;
                    hover_start_time_ = this->now();
                    RCLCPP_INFO(this->get_logger(), "✅ 已到达起飞点");
                }
                break;

            // 初始悬停 → 左飞
            case MissionState::HOVER_START:
                target_set = set_target_pose(target_pose, 0.0, 0.0, 0.5);
                if (this->now() - hover_start_time_ > 1s) {
                    mission_state_ = MissionState::FLY_TO_LEFT;
                    RCLCPP_INFO(this->get_logger(), "⬅️ 开始向左飞 0.5m");
                }
                break;

            // 向左飞 0.5m
            case MissionState::FLY_TO_LEFT:
                target_set = set_target_pose(target_pose, 0.0, -0.5, 0.5);
                if (is_reached(0.0, -0.5, 0.5)) {
                    mission_state_ = MissionState::HOVER_LEFT;
                    hover_start_time_ = this->now();
                    RCLCPP_INFO(this->get_logger(), "✅ 已到达左侧，悬停2秒");
                }
                break;

            // 左侧悬停2s → 右飞
            case MissionState::HOVER_LEFT:
                target_set = set_target_pose(target_pose, 0.0, -0.5, 0.5);
                if (this->now() - hover_start_time_ > 2s) {
                    mission_state_ = MissionState::FLY_TO_RIGHT;
                    RCLCPP_INFO(this->get_logger(), "➡️ 开始向右飞 0.5m");
                }
                break;

            // 向右飞 0.5m
            case MissionState::FLY_TO_RIGHT:
                target_set = set_target_pose(target_pose, 0.0, 0.5, 0.5);
                if (is_reached(0.0, 0.5, 0.5)) {
                    mission_state_ = MissionState::HOVER_RIGHT;
                    hover_start_time_ = this->now();
                    RCLCPP_INFO(this->get_logger(), "✅ 已到达右侧，悬停2秒");
                }
                break;

            // 右侧悬停2s → 降落
            case MissionState::HOVER_RIGHT:
                target_set = set_target_pose(target_pose, 0.0, 0.5, 0.5);
                if (this->now() - hover_start_time_ > 2s) {
                    mission_state_ = MissionState::LANDING;
                    RCLCPP_INFO(this->get_logger(), "⬇️ 开始自动降落");
                }
                break;

            case MissionState::LANDING:
                if (current_state_.mode != "AUTO.LAND" && this->now() - last_request_ > 2s)
                {
                    if (request_mode("AUTO.LAND")) {
                        last_request_ = this->now();
                    }
                }

                if (!current_state_.armed) {
                    mission_state_ = MissionState::FINISHED;
                }
                break;

            case MissionState::FINISHED:
                RCLCPP_INFO(this->get_logger(), "🏁 自动降落完成，任务结束！");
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
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MavrosOffboard>());
    rclcpp::shutdown();
    return 0;
}
