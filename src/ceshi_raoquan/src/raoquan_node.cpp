#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "mavros_msgs/srv/set_mode.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

namespace
{
double yaw_from_pose(const geometry_msgs::msg::PoseStamped & pose)
{
  const auto & q = pose.pose.orientation;
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw * 0.5);
  q.w = std::cos(yaw * 0.5);
  return q;
}
}  // namespace

class CeshiRaoquanNode : public rclcpp::Node
{
public:
  CeshiRaoquanNode()
  : Node("ceshi_raoquan")
  {
    takeoff_x_m_ = declare_parameter<double>("takeoff_x_m", 0.0);
    takeoff_y_m_ = declare_parameter<double>("takeoff_y_m", 0.0);
    flight_altitude_m_ = declare_parameter<double>("flight_altitude_m", 1.4);
    orbit_radius_m_ = declare_parameter<double>("orbit_radius_m", 1.024);
    turn_count_ = declare_parameter<int>("turn_count", 1);
    turn_duration_per_circle_s_ = declare_parameter<double>("turn_duration_per_circle_s", 10.0);
    position_tolerance_m_ = declare_parameter<double>("position_tolerance_m", 0.15);
    setpoint_rate_hz_ = declare_parameter<double>("setpoint_rate_hz", 20.0);
    prestream_time_s_ = declare_parameter<double>("prestream_time_s", 3.0);
    pose_timeout_s_ = declare_parameter<double>("pose_timeout_s", 2.5);
    mode_retry_period_s_ = declare_parameter<double>("mode_retry_period_s", 1.0);
    land_mode_ = declare_parameter<std::string>("land_mode", "AUTO.LAND");
    setpoint_frame_id_ = declare_parameter<std::string>("setpoint_frame_id", "map");

    sanitize_parameters();

    state_sub_ = create_subscription<mavros_msgs::msg::State>(
      "/mavros/state", 10,
      [this](mavros_msgs::msg::State::SharedPtr msg) {
        current_state_ = *msg;
        has_state_ = true;
        if (current_state_.mode == "OFFBOARD") {
          offboard_was_active_ = true;
        } else if (offboard_was_active_ && manual_takeover_mode(current_state_.mode)) {
          stop_auto_ = true;
        }
      });

    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/mavros/local_position/pose", rclcpp::SensorDataQoS(),
      [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        latest_pose_ = *msg;
        last_pose_time_ = get_clock()->now();
        has_pose_ = true;
      });

    setpoint_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/mavros/setpoint_position/local", 10);
    set_mode_client_ = create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");

    const auto now = get_clock()->now();
    phase_started_at_ = now;
    last_mode_request_time_ = now - rclcpp::Duration::from_seconds(mode_retry_period_s_);
    last_pose_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());

    const auto timer_period = std::chrono::duration<double>(1.0 / setpoint_rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
      std::bind(&CeshiRaoquanNode::on_timer, this));

    RCLCPP_INFO(
      get_logger(),
      "ceshi_raoquan ready: origin offset=(%.2f, %.2f), radius=%.2f, climb=%.2f, turns=%d, circle %.1fs/turn.",
      takeoff_x_m_, takeoff_y_m_, orbit_radius_m_, flight_altitude_m_, turn_count_,
      turn_duration_per_circle_s_);
  }

private:
  enum class Phase
  {
    WAIT_CONNECTION,
    WAIT_POSE,
    PRESTREAM,
    SET_OFFBOARD,
    WAIT_ARM,
    TAKEOFF,
    FLY_TO_ORBIT_START,
    ORBIT,
    RETURN_TO_INITIAL,
    LAND,
    LANDING,
    FINISHED
  };

  void sanitize_parameters()
  {
    flight_altitude_m_ = std::max(0.3, flight_altitude_m_);
    orbit_radius_m_ = std::max(0.1, orbit_radius_m_);
    turn_count_ = std::max(1, turn_count_);
    turn_duration_per_circle_s_ = std::max(1.0, turn_duration_per_circle_s_);
    position_tolerance_m_ = std::max(0.03, position_tolerance_m_);
    setpoint_rate_hz_ = std::max(5.0, setpoint_rate_hz_);
    prestream_time_s_ = std::max(1.0, prestream_time_s_);
    pose_timeout_s_ = std::max(0.2, pose_timeout_s_);
    mode_retry_period_s_ = std::max(0.2, mode_retry_period_s_);
  }

  void on_timer()
  {
    const auto now = get_clock()->now();

    if (stop_auto_) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Manual takeover detected in %s mode; automatic setpoint control is stopped.",
        current_state_.mode.c_str());
      return;
    }

    if (should_publish_setpoint()) {
      publish_target(now);
    }

    if (requires_fresh_pose() && !pose_is_fresh(now)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for fresh /mavros/local_position/pose before progressing.");
      return;
    }

    switch (phase_) {
      case Phase::WAIT_CONNECTION:
        wait_for_connection();
        break;
      case Phase::WAIT_POSE:
        wait_for_pose();
        break;
      case Phase::PRESTREAM:
        if (elapsed_s(now) >= prestream_time_s_) {
          transition_to(Phase::SET_OFFBOARD, "setpoint stream is warm");
        }
        break;
      case Phase::SET_OFFBOARD:
        if (current_state_.mode == "OFFBOARD") {
          transition_to(Phase::WAIT_ARM, "OFFBOARD accepted; arm manually with RC");
        } else {
          request_mode("OFFBOARD");
        }
        break;
      case Phase::WAIT_ARM:
        if (current_state_.mode != "OFFBOARD") {
          transition_to(Phase::SET_OFFBOARD, "mode left OFFBOARD");
          break;
        }
        if (current_state_.armed) {
          transition_to(Phase::TAKEOFF, "manual arm detected");
        } else {
          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 3000,
            "Waiting for RC manual arm. This node does not send arming commands.");
        }
        break;
      case Phase::TAKEOFF:
        if (target_reached()) {
          set_orbit_start_target();
          transition_to(Phase::FLY_TO_ORBIT_START, "takeoff target reached");
        }
        break;
      case Phase::FLY_TO_ORBIT_START:
        if (target_reached()) {
          orbit_started_at_ = now;
          transition_to(Phase::ORBIT, "orbit start reached");
        }
        break;
      case Phase::ORBIT:
        run_orbit(now);
        break;
      case Phase::RETURN_TO_INITIAL:
        if (target_reached()) {
          transition_to(Phase::LAND, "returned to initial point");
        }
        break;
      case Phase::LAND:
        request_land();
        break;
      case Phase::LANDING:
        wait_for_disarm();
        break;
      case Phase::FINISHED:
        break;
    }
  }

  void wait_for_connection()
  {
    if (has_state_ && current_state_.connected) {
      transition_to(Phase::WAIT_POSE, "MAVROS connected to FCU");
      return;
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "Waiting for /mavros/state connected=true.");
  }

  void wait_for_pose()
  {
    if (!has_pose_) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "Waiting for /mavros/local_position/pose.");
      return;
    }

    initialize_mission_frame();
    set_target_local(0.0, 0.0);
    transition_to(Phase::PRESTREAM, "local pose is available");
  }

  void run_orbit(const rclcpp::Time & now)
  {
    const double total_duration_s =
      turn_duration_per_circle_s_ * static_cast<double>(turn_count_);
    const double elapsed = (now - orbit_started_at_).seconds();
    const double progress = std::clamp(elapsed / total_duration_s, 0.0, 1.0);
    const double theta = M_PI - 2.0 * M_PI * static_cast<double>(turn_count_) * progress;
    const double center_x = orbit_radius_m_;
    const double center_y = -orbit_radius_m_;
    const double x = center_x + orbit_radius_m_ * std::sin(theta);
    const double y = center_y - orbit_radius_m_ * std::cos(theta);

    set_target_local(x, y);

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Orbiting clockwise: progress %.1f%%, target=(%.2f, %.2f, %.2f), turns=%d.",
      progress * 100.0, x, y, flight_altitude_m_, turn_count_);

    if (progress >= 1.0) {
      set_initial_target();
      transition_to(Phase::RETURN_TO_INITIAL, "orbit finished");
    }
  }

  void request_land()
  {
    if (current_state_.mode == land_mode_) {
      transition_to(Phase::LANDING, "land mode accepted");
      return;
    }

    request_mode(land_mode_);
  }

  void wait_for_disarm()
  {
    if (!current_state_.armed) {
      transition_to(Phase::FINISHED, "vehicle disarmed");
      RCLCPP_INFO(get_logger(), "ceshi_raoquan finished.");
      rclcpp::shutdown();
      return;
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Landing in progress; waiting for disarm.");
  }

  void set_orbit_start_target()
  {
    set_target_local(orbit_radius_m_, 0.0);
  }

  void set_initial_target()
  {
    set_target_local(0.0, 0.0);
  }

  bool manual_takeover_mode(const std::string & mode) const
  {
    return mode == "POSCTL" || mode == "STABILIZED";
  }

  void initialize_mission_frame()
  {
    if (mission_frame_initialized_) {
      return;
    }

    const double yaw = yaw_from_pose(latest_pose_);
    mission_origin_x_m_ = latest_pose_.pose.position.x +
      takeoff_x_m_ * std::cos(yaw) - takeoff_y_m_ * std::sin(yaw);
    mission_origin_y_m_ = latest_pose_.pose.position.y +
      takeoff_x_m_ * std::sin(yaw) + takeoff_y_m_ * std::cos(yaw);
    mission_altitude_m_ = latest_pose_.pose.position.z + flight_altitude_m_;
    mission_yaw_rad_ = yaw;
    mission_frame_initialized_ = true;

    RCLCPP_INFO(
      get_logger(),
      "Mission frame locked: origin=(%.3f, %.3f, %.3f), yaw=%.1f deg. Local +X follows actual POSCTL-forward direction.",
      mission_origin_x_m_, mission_origin_y_m_, mission_altitude_m_,
      mission_yaw_rad_ * 180.0 / M_PI);
  }

  void set_target_local(double local_x_m, double local_y_m)
  {
    const double cos_yaw = std::cos(mission_yaw_rad_);
    const double sin_yaw = std::sin(mission_yaw_rad_);
    const double map_x = mission_origin_x_m_ + local_x_m * cos_yaw - local_y_m * sin_yaw;
    const double map_y = mission_origin_y_m_ + local_x_m * sin_yaw + local_y_m * cos_yaw;
    set_target(map_x, map_y, mission_altitude_m_);
  }

  void set_target(double x, double y, double z)
  {
    target_pose_.header.frame_id = setpoint_frame_id_;
    target_pose_.pose.position.x = x;
    target_pose_.pose.position.y = y;
    target_pose_.pose.position.z = z;
    target_pose_.pose.orientation = quaternion_from_yaw(mission_yaw_rad_);
    has_target_ = true;
  }

  void publish_target(const rclcpp::Time & now)
  {
    if (!has_target_) {
      return;
    }

    target_pose_.header.stamp = now;
    setpoint_pub_->publish(target_pose_);
  }

  bool should_publish_setpoint() const
  {
    switch (phase_) {
      case Phase::PRESTREAM:
      case Phase::SET_OFFBOARD:
      case Phase::WAIT_ARM:
      case Phase::TAKEOFF:
      case Phase::FLY_TO_ORBIT_START:
      case Phase::ORBIT:
      case Phase::RETURN_TO_INITIAL:
      case Phase::LAND:
        return has_target_;
      default:
        return false;
    }
  }

  bool requires_fresh_pose() const
  {
    switch (phase_) {
      case Phase::WAIT_POSE:
      case Phase::PRESTREAM:
      case Phase::SET_OFFBOARD:
      case Phase::WAIT_ARM:
      case Phase::TAKEOFF:
      case Phase::FLY_TO_ORBIT_START:
      case Phase::ORBIT:
      case Phase::RETURN_TO_INITIAL:
        return true;
      default:
        return false;
    }
  }

  bool pose_is_fresh(const rclcpp::Time & now) const
  {
    if (!has_pose_) {
      return false;
    }
    return (now - last_pose_time_).seconds() <= pose_timeout_s_;
  }

  bool target_reached() const
  {
    if (!has_pose_ || !has_target_) {
      return false;
    }

    const double dx = latest_pose_.pose.position.x - target_pose_.pose.position.x;
    const double dy = latest_pose_.pose.position.y - target_pose_.pose.position.y;
    const double dz = latest_pose_.pose.position.z - target_pose_.pose.position.z;
    const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
    return distance <= position_tolerance_m_;
  }

  void request_mode(const std::string & mode)
  {
    const auto now = get_clock()->now();
    if (mode_request_pending_ ||
      (now - last_mode_request_time_).seconds() < mode_retry_period_s_)
    {
      return;
    }

    if (!set_mode_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "Waiting for /mavros/set_mode service.");
      return;
    }

    auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
    request->base_mode = 0;
    request->custom_mode = mode;

    mode_request_pending_ = true;
    last_mode_request_time_ = now;
    RCLCPP_INFO(get_logger(), "Requesting mode: %s", mode.c_str());
    set_mode_client_->async_send_request(
      request,
      [this, mode](rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
        mode_request_pending_ = false;
        const auto response = future.get();
        if (response->mode_sent) {
          RCLCPP_INFO(get_logger(), "Mode request sent: %s", mode.c_str());
        } else {
          RCLCPP_WARN(get_logger(), "Mode request was rejected before send: %s", mode.c_str());
        }
      });
  }

  void transition_to(Phase next, const std::string & reason)
  {
    phase_ = next;
    phase_started_at_ = get_clock()->now();
    RCLCPP_INFO(get_logger(), "Phase -> %s (%s).", phase_name(next), reason.c_str());
  }

  double elapsed_s(const rclcpp::Time & now) const
  {
    return (now - phase_started_at_).seconds();
  }

  const char * phase_name(Phase phase) const
  {
    switch (phase) {
      case Phase::WAIT_CONNECTION:
        return "WAIT_CONNECTION";
      case Phase::WAIT_POSE:
        return "WAIT_POSE";
      case Phase::PRESTREAM:
        return "PRESTREAM";
      case Phase::SET_OFFBOARD:
        return "SET_OFFBOARD";
      case Phase::WAIT_ARM:
        return "WAIT_ARM";
      case Phase::TAKEOFF:
        return "TAKEOFF";
      case Phase::FLY_TO_ORBIT_START:
        return "FLY_TO_ORBIT_START";
      case Phase::ORBIT:
        return "ORBIT";
      case Phase::RETURN_TO_INITIAL:
        return "RETURN_TO_INITIAL";
      case Phase::LAND:
        return "LAND";
      case Phase::LANDING:
        return "LANDING";
      case Phase::FINISHED:
        return "FINISHED";
    }
    return "UNKNOWN";
  }

  double takeoff_x_m_{0.0};
  double takeoff_y_m_{0.0};
  double flight_altitude_m_{1.4};
  double orbit_radius_m_{1.024};
  int turn_count_{1};
  double turn_duration_per_circle_s_{10.0};
  double position_tolerance_m_{0.15};
  double setpoint_rate_hz_{20.0};
  double prestream_time_s_{3.0};
  double pose_timeout_s_{2.5};
  double mode_retry_period_s_{1.0};
  std::string land_mode_{"AUTO.LAND"};
  std::string setpoint_frame_id_{"map"};

  Phase phase_{Phase::WAIT_CONNECTION};
  rclcpp::Time phase_started_at_;
  rclcpp::Time last_pose_time_;
  rclcpp::Time last_mode_request_time_;
  rclcpp::Time orbit_started_at_;

  bool has_state_{false};
  bool has_pose_{false};
  bool has_target_{false};
  bool mode_request_pending_{false};
  bool stop_auto_{false};
  bool offboard_was_active_{false};
  bool mission_frame_initialized_{false};

  double mission_origin_x_m_{0.0};
  double mission_origin_y_m_{0.0};
  double mission_altitude_m_{1.4};
  double mission_yaw_rad_{0.0};

  mavros_msgs::msg::State current_state_;
  geometry_msgs::msg::PoseStamped latest_pose_;
  geometry_msgs::msg::PoseStamped target_pose_;

  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr setpoint_pub_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr set_mode_client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CeshiRaoquanNode>());
  rclcpp::shutdown();
  return 0;
}
