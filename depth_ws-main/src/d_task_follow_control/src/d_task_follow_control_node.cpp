#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "car_vision_msgs/msg/car_target.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mavros_msgs/msg/estimator_status.hpp"
#include "mavros_msgs/msg/position_target.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "mavros_msgs/msg/status_text.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/message_interval.hpp"
#include "mavros_msgs/srv/set_mode.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "d_task_follow_control/follow_math.hpp"

namespace d_task_follow_control
{
namespace
{

enum class MissionState
{
  WAITING,
  TAKEOFF,
  HOVER,
  GO_TO_SEARCH_POINT,
  ACQUIRE_TARGET,
  VISION_FOLLOW,
  DROP,
  RETURN_HOME,
  LANDING,
  FINISHED,
};

const char * state_name(MissionState state)
{
  switch (state) {
    case MissionState::WAITING: return "WAITING";
    case MissionState::TAKEOFF: return "TAKEOFF";
    case MissionState::HOVER: return "HOVER";
    case MissionState::GO_TO_SEARCH_POINT: return "GO_TO_SEARCH_POINT";
    case MissionState::ACQUIRE_TARGET: return "ACQUIRE_TARGET";
    case MissionState::VISION_FOLLOW: return "VISION_FOLLOW";
    case MissionState::DROP: return "DROP";
    case MissionState::RETURN_HOME: return "RETURN_HOME";
    case MissionState::LANDING: return "LANDING";
    case MissionState::FINISHED: return "FINISHED";
  }
  return "UNKNOWN";
}

bool finite_point(const geometry_msgs::msg::Point & point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

bool finite_quaternion(const geometry_msgs::msg::Quaternion & q)
{
  return std::isfinite(q.x) && std::isfinite(q.y) &&
         std::isfinite(q.z) && std::isfinite(q.w);
}

double quaternion_norm(const geometry_msgs::msg::Quaternion & q)
{
  return std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
}

double yaw_from_quaternion(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

double planar_distance(double x1, double y1, double x2, double y2)
{
  return std::hypot(x2 - x1, y2 - y1);
}

double wrapped_angle_difference(double current, double previous)
{
  return std::atan2(std::sin(current - previous), std::cos(current - previous));
}

double finite_age(const rclcpp::Time & now, const rclcpp::Time & then)
{
  if (then.nanoseconds() == 0) {
    return std::numeric_limits<double>::infinity();
  }
  return std::max(0.0, (now - then).seconds());
}

}  // namespace

class DTaskFollowControlNode : public rclcpp::Node
{
public:
  DTaskFollowControlNode()
  : Node("d_task_follow_control")
  {
    load_parameters();
    initialize_times();
    create_interfaces();

    parameter_callback_handle_ = add_on_set_parameters_callback(
      std::bind(&DTaskFollowControlNode::on_parameters, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
    control_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&DTaskFollowControlNode::on_control_tick, this));

    set_vision_enabled(false, true);
    publish_state();
    RCLCPP_WARN(
      get_logger(),
      "控制节点已启动但不会自动解锁；请确认 local position 频率后显式调用 /mission/start。");
    RCLCPP_INFO(
      get_logger(),
      "本节点是任务期间唯一允许发布 %s 的节点。", setpoint_topic_.c_str());
  }

private:
  enum class FollowResult
  {
    VALID,
    SHORT_LOSS,
    POSITION_HOLD,
    LONG_LOSS,
  };

  void load_parameters()
  {
    control_rate_hz_ = std::max(5.0, declare_parameter<double>("control_rate_hz", 20.0));
    status_rate_hz_ = std::max(0.5, declare_parameter<double>("status_rate_hz", 2.0));

    flight_height_m_ = std::max(0.2, declare_parameter<double>("flight_height_m", 1.20));
    height_tolerance_m_ = std::max(
      0.02, declare_parameter<double>("height_tolerance_m", 0.10));
    hover_stable_time_s_ = std::max(
      0.1, declare_parameter<double>("hover_stable_time_s", 3.0));
    takeoff_climb_rate_mps_ = std::clamp(
      declare_parameter<double>("takeoff_climb_rate_mps", 0.40), 0.05, 1.0);
    offboard_prestream_s_ = std::max(
      1.0, declare_parameter<double>("offboard_prestream_s", 2.0));
    takeoff_timeout_s_ = std::max(
      5.0, declare_parameter<double>("takeoff_timeout_s", 25.0));

    search_forward_m_ = declare_parameter<double>("search_forward_m", 1.625);
    search_right_m_ = declare_parameter<double>("search_right_m", 0.375);
    cruise_reference_speed_mps_ = std::clamp(
      declare_parameter<double>("cruise_reference_speed_mps", 0.50), 0.05, 1.5);
    waypoint_tolerance_m_ = std::max(
      0.03, declare_parameter<double>("waypoint_tolerance_m", 0.15));
    waypoint_stable_time_s_ = std::max(
      0.1, declare_parameter<double>("waypoint_stable_time_s", 0.50));

    target_confirm_frames_ = static_cast<int>(std::max<int64_t>(
        1, declare_parameter<int64_t>("target_confirm_frames", 5)));
    min_target_confidence_ = std::clamp(
      declare_parameter<double>("min_target_confidence", 0.50), 0.0, 1.0);
    target_message_timeout_s_ = std::max(
      0.05, declare_parameter<double>("target_message_timeout_s", 0.20));
    center_stable_time_s_ = std::max(
      0.1, declare_parameter<double>("center_stable_time_s", 1.0));
    reacquire_hold_time_s_ = std::max(
      0.1, declare_parameter<double>("reacquire_hold_time_s", 2.0));

    low_grid_speed_mps_ = std::max(
      0.0, declare_parameter<double>("low_grid_speed_mps", 0.10));
    high_grid_speed_mps_ = std::max(
      low_grid_speed_mps_, declare_parameter<double>("high_grid_speed_mps", 0.20));
    image_row_direction_sign_ = declare_parameter<double>("image_row_direction_sign", -1.0);
    image_column_direction_sign_ = declare_parameter<double>(
      "image_column_direction_sign", 1.0);

    return_policy_ = declare_parameter<std::string>("return_policy", "after_drop");
    return_delay_s_ = declare_parameter<double>("return_delay_s", 0.0);
    if (!valid_return_policy(return_policy_)) {
      throw std::invalid_argument("return_policy 只允许 after_drop 或 manual_only");
    }
    if (!std::isfinite(return_delay_s_) || return_delay_s_ < 0.0) {
      throw std::invalid_argument("return_delay_s 必须是大于等于零的有限值");
    }

    drop_enabled_ = declare_parameter<bool>("drop_enabled", false);
    drop_service_name_ = declare_parameter<std::string>("drop_service", "/servo/big_90");
    drop_max_attempts_ = static_cast<int>(std::max<int64_t>(
        1, declare_parameter<int64_t>("drop_max_attempts", 2)));
    drop_timeout_s_ = std::max(
      0.1, declare_parameter<double>("drop_timeout_s", 3.0));

    pose_timeout_s_ = std::max(0.1, declare_parameter<double>("pose_timeout_s", 0.50));
    local_pose_min_rate_hz_ = std::max(
      0.1, declare_parameter<double>("local_pose_min_rate_hz", 8.0));
    local_pose_rate_window_s_ = std::max(
      0.1, declare_parameter<double>("local_pose_rate_window_s", 1.0));
    state_timeout_s_ = std::max(0.2, declare_parameter<double>("state_timeout_s", 1.0));
    mavros_disconnect_grace_s_ = std::max(
      0.0, declare_parameter<double>("mavros_disconnect_grace_s", 2.0));
    vision_start_timeout_s_ = std::max(
      0.1, declare_parameter<double>("vision_start_timeout_s", 10.0));
    vision_runtime_loss_timeout_s_ = std::max(
      0.1, declare_parameter<double>("vision_runtime_loss_timeout_s", 10.0));
    mission_timeout_s_ = std::max(
      10.0, declare_parameter<double>("mission_timeout_s", 90.0));
    service_retry_period_s_ = std::max(
      0.2, declare_parameter<double>("service_retry_period_s", 1.0));
    require_vision_node_ = declare_parameter<bool>("require_vision_node", true);
    require_radar_health_ = declare_parameter<bool>("require_radar_health", true);
    radar_health_timeout_s_ = std::max(
      0.05, declare_parameter<double>("radar_health_timeout_s", 0.25));
    require_estimator_status_ = declare_parameter<bool>("require_estimator_status", true);
    require_local_reset_monitor_ = declare_parameter<bool>(
      "require_local_reset_monitor", true);
    pose_quaternion_norm_tolerance_ = std::clamp(
      declare_parameter<double>("pose_quaternion_norm_tolerance", 0.05), 0.001, 0.25);
    estimator_status_timeout_s_ = std::max(
      0.1, declare_parameter<double>("estimator_status_timeout_s", 1.0));
    estimator_stable_time_s_ = std::max(
      0.5, declare_parameter<double>("estimator_stable_time_s", 3.0));
    request_estimator_status_stream_ = declare_parameter<bool>(
      "request_estimator_status_stream", true);
    estimator_status_message_id_ = static_cast<std::uint32_t>(std::clamp<int64_t>(
        declare_parameter<int64_t>("estimator_status_message_id", 230),
        0, static_cast<int64_t>(std::numeric_limits<std::uint32_t>::max())));
    estimator_status_rate_hz_ = std::max(
      0.5, declare_parameter<double>("estimator_status_rate_hz", 10.0));
    estimator_stream_retry_period_s_ = std::max(
      0.2, declare_parameter<double>("estimator_stream_retry_period_s", 2.0));
    reset_stable_time_s_ = std::max(
      0.5, declare_parameter<double>("reset_stable_time_s", 3.0));
    reset_xy_threshold_m_ = std::max(
      0.05, declare_parameter<double>("reset_xy_threshold_m", 0.50));
    reset_z_threshold_m_ = std::max(
      0.05, declare_parameter<double>("reset_z_threshold_m", 0.30));
    reset_heading_threshold_rad_ = std::max(
      0.05, declare_parameter<double>("reset_heading_threshold_deg", 20.0) *
      std::acos(-1.0) / 180.0);

    target_topic_ = declare_parameter<std::string>("target_topic", "/car_vision/target");
    vision_enable_topic_ = declare_parameter<std::string>(
      "vision_enable_topic", "/car_vision/enable");
    vision_ready_topic_ = declare_parameter<std::string>(
      "vision_ready_topic", "/car_vision/ready");
    mavros_state_topic_ = declare_parameter<std::string>(
      "mavros_state_topic", "/mavros/state");
    local_pose_topic_ = declare_parameter<std::string>(
      "local_pose_topic", "/mavros/local_position/pose");
    radar_diagnostics_topic_ = declare_parameter<std::string>(
      "radar_diagnostics_topic", "/radar_localization/diagnostics");
    estimator_status_topic_ = declare_parameter<std::string>(
      "estimator_status_topic", "/mavros/estimator_status");
    message_interval_service_ = declare_parameter<std::string>(
      "message_interval_service", "/mavros/set_message_interval");
    status_text_topic_ = declare_parameter<std::string>(
      "status_text_topic", "/mavros/statustext/recv");
    setpoint_topic_ = declare_parameter<std::string>(
      "setpoint_topic", "/mavros/setpoint_raw/local");
  }

  void initialize_times()
  {
    const auto zero = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    phase_started_at_ = zero;
    mission_started_at_ = zero;
    last_state_time_ = zero;
    last_pose_time_ = zero;
    mavros_disconnect_started_at_ = zero;
    vision_outage_started_at_ = zero;
    last_target_message_time_ = zero;
    last_valid_target_time_ = zero;
    hover_stable_since_ = zero;
    waypoint_stable_since_ = zero;
    center_stable_since_ = zero;
    drop_completed_at_ = zero;
    last_mode_request_time_ = zero;
    last_arm_request_time_ = zero;
    last_status_time_ = zero;
    last_graph_check_time_ = zero;
    last_radar_diagnostics_time_ = zero;
    last_estimator_status_time_ = zero;
    last_estimator_stream_request_time_ = zero;
    estimator_continuous_since_ = zero;
    last_ekf_reset_time_ = zero;
    last_estimator_fault_time_ = zero;
    last_control_tick_ = now();
  }

  void create_interfaces()
  {
    auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    auto state_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();

    target_sub_ = create_subscription<car_vision_msgs::msg::CarTarget>(
      target_topic_, 10,
      std::bind(&DTaskFollowControlNode::on_target, this, std::placeholders::_1));
    mavros_state_sub_ = create_subscription<mavros_msgs::msg::State>(
      mavros_state_topic_, state_qos,
      std::bind(&DTaskFollowControlNode::on_mavros_state, this, std::placeholders::_1));
    local_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      local_pose_topic_, rclcpp::SensorDataQoS(),
      std::bind(&DTaskFollowControlNode::on_local_pose, this, std::placeholders::_1));
    if (require_estimator_status_) {
      estimator_status_sub_ = create_subscription<mavros_msgs::msg::EstimatorStatus>(
        estimator_status_topic_, rclcpp::SensorDataQoS(),
        std::bind(&DTaskFollowControlNode::on_estimator_status, this, std::placeholders::_1));
      status_text_sub_ = create_subscription<mavros_msgs::msg::StatusText>(
        status_text_topic_, rclcpp::SensorDataQoS(),
        std::bind(&DTaskFollowControlNode::on_status_text, this, std::placeholders::_1));
      if (request_estimator_status_stream_) {
        message_interval_client_ = create_client<mavros_msgs::srv::MessageInterval>(
          message_interval_service_);
      }
    }
    vision_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
      vision_ready_topic_, latched_qos,
      std::bind(&DTaskFollowControlNode::on_vision_ready, this, std::placeholders::_1));
    radar_diagnostics_sub_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      radar_diagnostics_topic_, latched_qos,
      std::bind(&DTaskFollowControlNode::on_radar_diagnostics, this, std::placeholders::_1));

    setpoint_pub_ = create_publisher<mavros_msgs::msg::PositionTarget>(setpoint_topic_, 10);
    vision_enable_pub_ = create_publisher<std_msgs::msg::Bool>(vision_enable_topic_, latched_qos);
    mission_state_pub_ = create_publisher<std_msgs::msg::String>(
      "/mission/state", latched_qos);
    mission_status_pub_ = create_publisher<std_msgs::msg::String>(
      "/mission/status", latched_qos);

    set_mode_client_ = create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");
    arm_client_ = create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
    drop_client_ = create_client<std_srvs::srv::Trigger>(drop_service_name_);
    start_service_ = create_service<std_srvs::srv::Trigger>(
      "/mission/start",
      std::bind(
        &DTaskFollowControlNode::on_start, this,
        std::placeholders::_1, std::placeholders::_2));
    return_service_ = create_service<std_srvs::srv::Trigger>(
      "/mission/return_home",
      std::bind(
        &DTaskFollowControlNode::on_return_home, this,
        std::placeholders::_1, std::placeholders::_2));
    land_service_ = create_service<std_srvs::srv::Trigger>(
      "/mission/land",
      std::bind(
        &DTaskFollowControlNode::on_land, this,
        std::placeholders::_1, std::placeholders::_2));
    reset_service_ = create_service<std_srvs::srv::Trigger>(
      "/mission/reset",
      std::bind(
        &DTaskFollowControlNode::on_reset, this,
        std::placeholders::_1, std::placeholders::_2));
  }

  rcl_interfaces::msg::SetParametersResult on_parameters(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    auto policy = return_policy_;
    auto delay = return_delay_s_;
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const auto & parameter : parameters) {
      if (parameter.get_name() == "return_policy") {
        policy = parameter.as_string();
      } else if (parameter.get_name() == "return_delay_s") {
        delay = parameter.as_double();
      } else {
        result.successful = false;
        result.reason = "运行中只允许修改 return_policy 和 return_delay_s";
        return result;
      }
    }
    if (!valid_return_policy(policy)) {
      result.successful = false;
      result.reason = "return_policy 只允许 after_drop 或 manual_only";
      return result;
    }
    if (!std::isfinite(delay) || delay < 0.0) {
      result.successful = false;
      result.reason = "return_delay_s 必须是大于等于零的有限值";
      return result;
    }

    return_policy_ = policy;
    return_delay_s_ = delay;
    last_reason_ = "返航策略已动态更新为 " + policy;
    RCLCPP_WARN(
      get_logger(), "返航策略更新：policy=%s delay=%.2f s",
      policy.c_str(), delay);
    return result;
  }

  void on_mavros_state(const mavros_msgs::msg::State::SharedPtr message)
  {
    mavros_state_ = *message;
    has_mavros_state_ = true;
    if (message->armed && mission_active()) {
      armed_once_ = true;
    }
    last_state_time_ = now();
  }

  void on_local_pose(const geometry_msgs::msg::PoseStamped::SharedPtr message)
  {
    if (!finite_point(message->pose.position) || !finite_quaternion(message->pose.orientation)) {
      return;
    }
    const auto stamp = now();
    const double norm = quaternion_norm(message->pose.orientation);
    if (!std::isfinite(norm) || std::abs(norm - 1.0) > pose_quaternion_norm_tolerance_) {
      return;
    }

    if (has_local_pose_ && require_local_reset_monitor_ &&
      local_reset_monitor_initialized_)
    {
      const double xy_delta = planar_distance(
        local_pose_.pose.position.x, local_pose_.pose.position.y,
        message->pose.position.x, message->pose.position.y);
      const double z_delta = std::abs(message->pose.position.z - local_pose_.pose.position.z);
      const double heading_delta = std::abs(wrapped_angle_difference(
          yaw_from_quaternion(message->pose.orientation),
          yaw_from_quaternion(local_pose_.pose.orientation)));
      const bool frame_changed = !local_pose_.header.frame_id.empty() &&
        !message->header.frame_id.empty() &&
        local_pose_.header.frame_id != message->header.frame_id;
      const bool xy_reset = frame_changed || xy_delta > reset_xy_threshold_m_;
      const bool z_reset = frame_changed || z_delta > reset_z_threshold_m_;
      const bool heading_reset = frame_changed || heading_delta > reset_heading_threshold_rad_;
      if (xy_reset || z_reset || heading_reset) {
        if (xy_reset) {
          ++inferred_xy_reset_counter_;
        }
        if (z_reset) {
          ++inferred_z_reset_counter_;
        }
        if (heading_reset) {
          ++inferred_heading_reset_counter_;
        }
        last_ekf_reset_time_ = stamp;
        std::ostringstream stream;
        stream << "检测到MAVROS本地坐标突跳"
               << " xy_delta_m=" << xy_delta
               << " z_delta_m=" << z_delta
               << " heading_delta_deg=" << heading_delta * 180.0 / std::acos(-1.0)
               << " frame_changed=" << (frame_changed ? "true" : "false");
        last_reason_ = stream.str();
        RCLCPP_ERROR(get_logger(), "%s", last_reason_.c_str());
      }
    }

    local_pose_ = *message;
    has_local_pose_ = true;
    last_pose_time_ = stamp;
    local_pose_sample_times_.push_back(stamp);
    while (local_pose_sample_times_.size() >= 2U &&
      (stamp - local_pose_sample_times_[1]).seconds() >= local_pose_rate_window_s_)
    {
      local_pose_sample_times_.pop_front();
    }
    if (local_pose_sample_times_.size() >= 2U) {
      const double span_s =
        (local_pose_sample_times_.back() - local_pose_sample_times_.front()).seconds();
      local_pose_rate_window_complete_ = span_s >= local_pose_rate_window_s_;
      if (local_pose_rate_window_complete_) {
        local_pose_rate_hz_ =
          static_cast<double>(local_pose_sample_times_.size() - 1U) / span_s;
      }
    }
    if (!message->header.frame_id.empty()) {
      local_frame_id_ = message->header.frame_id;
    }
  }

  void on_estimator_status(const mavros_msgs::msg::EstimatorStatus::SharedPtr message)
  {
    const auto stamp = now();
    has_estimator_status_ = true;
    last_estimator_status_time_ = stamp;

    // Standard MAVROS exposes general estimator validity, not PX4's EV-specific uORB flags.
    ev_position_fused_ = message->pos_horiz_rel_status_flag &&
      message->velocity_horiz_status_flag;
    ev_height_fused_ = message->pos_vert_abs_status_flag &&
      message->velocity_vert_status_flag;
    ev_yaw_fused_ = message->attitude_status_flag;
    heading_good_for_control_ = message->attitude_status_flag;
    local_position_valid_ = message->pos_horiz_rel_status_flag &&
      message->pos_vert_abs_status_flag;
    inertial_dead_reckoning_ = message->const_pos_mode_status_flag ||
      !message->velocity_horiz_status_flag;
    const bool valid = ev_position_fused_ && ev_height_fused_ && ev_yaw_fused_ &&
      heading_good_for_control_ && local_position_valid_ && !inertial_dead_reckoning_ &&
      !message->gps_glitch_status_flag && !message->accel_error_status_flag;
    if (!valid) {
      estimator_continuous_since_ = zero_time();
    } else if (estimator_continuous_since_.nanoseconds() == 0) {
      estimator_continuous_since_ = stamp;
    }
  }

  void on_status_text(const mavros_msgs::msg::StatusText::SharedPtr message)
  {
    std::string text = message->text;
    std::transform(text.begin(), text.end(), text.begin(),
      [](unsigned char value) {return static_cast<char>(std::tolower(value));});
    const bool external_odom_text = text.find("vision") != std::string::npos ||
      text.find("external nav") != std::string::npos ||
      text.find("ev data") != std::string::npos;
    const bool vision_fault = external_odom_text &&
      (text.find("stop") != std::string::npos || text.find("fail") != std::string::npos ||
      text.find("timeout") != std::string::npos || text.find("lost") != std::string::npos);
    const bool dead_reckoning = text.find("dead reckoning") != std::string::npos;
    const bool reset_text = text.find("reset") != std::string::npos;
    const bool xy_reset = reset_text &&
      (text.find("position") != std::string::npos || text.find(" pos") != std::string::npos);
    const bool z_reset = reset_text && text.find("height") != std::string::npos;
    const bool heading_reset = reset_text &&
      (text.find("heading") != std::string::npos || text.find("yaw") != std::string::npos);
    const bool reset_reported = xy_reset || z_reset || heading_reset;
    const bool track_reported_reset = !require_local_reset_monitor_ ||
      local_reset_monitor_initialized_;
    if (reset_reported && track_reported_reset) {
      if (xy_reset) {
        ++inferred_xy_reset_counter_;
      }
      if (z_reset) {
        ++inferred_z_reset_counter_;
      }
      if (heading_reset) {
        ++inferred_heading_reset_counter_;
      }
      last_ekf_reset_time_ = now();
    }
    if (reset_reported && !track_reported_reset) {
      estimator_continuous_since_ = zero_time();
      RCLCPP_WARN(
        get_logger(),
        "PX4 在本地坐标监控建立稳定基线前报告 reset，重新开始稳定计时：%s",
        message->text.c_str());
    }
    if (vision_fault || dead_reckoning || (reset_reported && track_reported_reset)) {
      last_estimator_fault_time_ = now();
      estimator_continuous_since_ = zero_time();
      last_reason_ = "PX4估计器报告故障：" + message->text;
      RCLCPP_ERROR(get_logger(), "%s", last_reason_.c_str());
    }
  }

  bool radar_health_ready(const rclcpp::Time & stamp, std::string & reason) const
  {
    if (!has_radar_diagnostics_ ||
      finite_age(stamp, last_radar_diagnostics_time_) > radar_health_timeout_s_)
    {
      reason = "雷达定位诊断缺失或超时";
      return false;
    }
    if (radar_diagnostic_level_ != diagnostic_msgs::msg::DiagnosticStatus::OK) {
      reason = "雷达定位未就绪：" + radar_diagnostic_message_;
      return false;
    }
    return true;
  }

  bool estimator_ready(const rclcpp::Time & stamp, std::string & reason) const
  {
    if (!has_estimator_status_ ||
      finite_age(stamp, last_estimator_status_time_) > estimator_status_timeout_s_)
    {
      reason = "PX4/MAVROS 估计器状态缺失或超时";
      return false;
    }
    if (!ev_position_fused_ || !ev_height_fused_ || !ev_yaw_fused_) {
      reason = "估计器位置、高度或航向有效状态不完整";
      return false;
    }
    if (inertial_dead_reckoning_) {
      reason = "估计器进入惯性推算或恒定位置模式";
      return false;
    }
    if (!heading_good_for_control_ || !local_position_valid_) {
      reason = "估计器航向或本地位置不适合控制";
      return false;
    }
    if (last_estimator_fault_time_.nanoseconds() != 0 &&
      finite_age(stamp, last_estimator_fault_time_) < estimator_stable_time_s_)
    {
      reason = "PX4 最近报告过视觉里程计或惯性推算故障";
      return false;
    }
    if (estimator_continuous_since_.nanoseconds() == 0 ||
      finite_age(stamp, estimator_continuous_since_) < estimator_stable_time_s_)
    {
      std::ostringstream stream;
      stream << "估计器状态尚未连续稳定 " << estimator_stable_time_s_ << " s";
      reason = stream.str();
      return false;
    }
    return true;
  }

  bool reset_monitor_ready(const rclcpp::Time & stamp, std::string & reason) const
  {
    if (!local_reset_monitor_initialized_) {
      reason = "本地坐标突跳监控尚未完成稳定基线";
      return false;
    }
    if (last_ekf_reset_time_.nanoseconds() != 0 &&
      finite_age(stamp, last_ekf_reset_time_) < reset_stable_time_s_)
    {
      std::ostringstream stream;
      stream << "最近 " << reset_stable_time_s_ << " s 内检测到本地坐标重置";
      reason = stream.str();
      return false;
    }
    return true;
  }

  void on_vision_ready(const std_msgs::msg::Bool::SharedPtr message)
  {
    has_vision_ready_ = true;
    vision_ready_ = message->data;
  }

  void on_radar_diagnostics(
    const diagnostic_msgs::msg::DiagnosticArray::SharedPtr message)
  {
    const auto status = std::find_if(
      message->status.begin(), message->status.end(),
      [](const diagnostic_msgs::msg::DiagnosticStatus & item) {
        return item.name == "radar_localization";
      });
    if (status == message->status.end()) {
      return;
    }

    has_radar_diagnostics_ = true;
    last_radar_diagnostics_time_ = now();
    radar_diagnostic_level_ = status->level;
    radar_diagnostic_message_ = status->message;
    for (const auto & value : status->values) {
      try {
        if (value.key == "state") {
          radar_state_ = value.value;
        } else if (value.key == "publisher_count") {
          radar_publisher_count_ = static_cast<std::size_t>(std::stoull(value.value));
        } else if (value.key == "receive_rate_hz") {
          radar_odom_rate_hz_ = std::stod(value.value);
        } else if (value.key == "stamp_rate_hz") {
          radar_stamp_rate_hz_ = std::stod(value.value);
        } else if (value.key == "message_age_ms") {
          radar_message_age_s_ = std::stod(value.value) / 1000.0;
        } else if (value.key == "max_gap_ms") {
          radar_odom_max_gap_s_ = std::stod(value.value) / 1000.0;
        } else if (value.key == "stamp_monotonic") {
          radar_stamp_monotonic_ = value.value == "true";
        } else if (value.key == "quaternion_valid") {
          radar_quaternion_valid_ = value.value == "true";
        } else if (value.key == "stamp_backwards_count") {
          radar_stamp_backwards_count_ = std::stoull(value.value);
        } else if (value.key == "duplicate_stamp_count") {
          radar_duplicate_stamp_count_ = std::stoull(value.value);
        } else if (value.key == "receive_clock_jump_count") {
          radar_receive_clock_jump_count_ = std::stoull(value.value);
        }
      } catch (const std::exception & error) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "忽略无效雷达诊断字段 %s=%s：%s",
          value.key.c_str(), value.value.c_str(), error.what());
      }
    }
  }

  void on_target(const car_vision_msgs::msg::CarTarget::SharedPtr message)
  {
    const auto stamp = now();
    last_target_message_time_ = stamp;
    latest_target_ = *message;
    const bool values_finite =
      std::isfinite(message->error_u_px) && std::isfinite(message->error_v_px) &&
      std::isfinite(message->target_depth_m) && std::isfinite(message->target_height_m) &&
      std::isfinite(message->confidence);
    latest_target_valid_ = message->valid && message->grid_id >= 0 && message->grid_id <= 24 &&
      values_finite && message->confidence >= min_target_confidence_;

    if (latest_target_valid_) {
      last_valid_target_time_ = stamp;
      if (mission_state_ == MissionState::ACQUIRE_TARGET) {
        ++target_confirm_count_;
      }
    } else if (mission_state_ == MissionState::ACQUIRE_TARGET) {
      target_confirm_count_ = 0;
    }
  }

  void on_start(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    if (mission_state_ != MissionState::WAITING) {
      response->success = false;
      response->message = "任务不在 WAITING 状态";
      return;
    }

    std::string reason;
    if (!preflight_ready(reason)) {
      response->success = false;
      response->message = reason;
      last_reason_ = reason;
      return;
    }

    home_pose_ = local_pose_;
    locked_yaw_rad_ = yaw_from_quaternion(home_pose_.pose.orientation);
    flight_z_ = home_pose_.pose.position.z + flight_height_m_;
    search_x_ = home_pose_.pose.position.x +
      search_forward_m_ * std::cos(locked_yaw_rad_) +
      search_right_m_ * std::sin(locked_yaw_rad_);
    search_y_ = home_pose_.pose.position.y +
      search_forward_m_ * std::sin(locked_yaw_rad_) -
      search_right_m_ * std::cos(locked_yaw_rad_);

    reset_mission_runtime();
    mission_started_at_ = now();
    mission_xy_reset_counter_ = inferred_xy_reset_counter_;
    mission_z_reset_counter_ = inferred_z_reset_counter_;
    mission_heading_reset_counter_ = inferred_heading_reset_counter_;
    position_reference_x_ = home_pose_.pose.position.x;
    position_reference_y_ = home_pose_.pose.position.y;
    position_reference_z_ = home_pose_.pose.position.z;
    transition_to(MissionState::TAKEOFF, "预检通过，开始 Offboard 预发送");
    response->success = true;
    response->message = "任务已开始";
  }

  void on_return_home(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    if (pilot_override_) {
      response->success = false;
      response->message = "飞手已接管，控制节点不会重新抢回模式";
      return;
    }
    if (mission_state_ == MissionState::WAITING) {
      response->success = true;
      response->message = "无人机尚未起飞，已在起点";
      return;
    }
    if (mission_state_ == MissionState::LANDING) {
      response->success = false;
      response->message = "已经开始降落，拒绝重新返航";
      return;
    }
    if (mission_state_ == MissionState::FINISHED) {
      response->success = true;
      response->message = "任务已完成";
      return;
    }
    if (!mavros_state_.armed) {
      request_mode("POSCTL", now());
      transition_to(MissionState::FINISHED, "返航请求到达时尚未离地，任务结束");
      response->success = true;
      response->message = "尚未离地，已取消任务";
      return;
    }

    begin_return_home("收到手动返航命令");
    response->success = true;
    response->message = "已切换到 RETURN_HOME";
  }

  void on_land(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    if (mission_state_ == MissionState::WAITING || mission_state_ == MissionState::FINISHED) {
      response->success = true;
      response->message = "无人机未处于活动任务";
      return;
    }
    if (pilot_override_) {
      response->success = false;
      response->message = "飞手已接管，请通过遥控器降落";
      return;
    }
    emergency_land("收到 /mission/land 紧急降落命令");
    response->success = true;
    response->message = "已请求当前位置降落";
  }

  void on_reset(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr response)
  {
    const bool resettable = mission_state_ == MissionState::WAITING ||
      mission_state_ == MissionState::FINISHED;
    if (!resettable || (has_mavros_state_ && mavros_state_.armed)) {
      response->success = false;
      response->message = "只有未解锁的 WAITING 或 FINISHED 状态允许复位";
      return;
    }
    reset_mission_runtime();
    transition_to(MissionState::WAITING, "任务已复位");
    response->success = true;
    response->message = "已复位到 WAITING";
  }

  void on_control_tick()
  {
    const auto stamp = now();
    const double dt_s = std::clamp((stamp - last_control_tick_).seconds(), 0.001, 0.20);
    last_control_tick_ = stamp;
    request_estimator_stream_if_needed(stamp);
    set_vision_enabled(vision_should_be_enabled(), false);
    update_local_reset_monitor(stamp);

    bool hold_for_safety = false;
    if (!pilot_override_ && mission_active() && mission_state_ != MissionState::LANDING) {
      hold_for_safety = run_safety_checks(stamp);
    }

    bool hold_for_vision = false;
    if (!pilot_override_ && !hold_for_safety && mission_active()) {
      hold_for_vision = handle_vision_outage(stamp);
    }

    if (!pilot_override_ && !hold_for_safety && !hold_for_vision) {
      switch (mission_state_) {
        case MissionState::WAITING:
        case MissionState::FINISHED:
          break;
        case MissionState::TAKEOFF:
          handle_takeoff(stamp, dt_s);
          break;
        case MissionState::HOVER:
          handle_hover(stamp);
          break;
        case MissionState::GO_TO_SEARCH_POINT:
          handle_go_to_search(stamp, dt_s);
          break;
        case MissionState::ACQUIRE_TARGET:
          handle_acquire_target(stamp);
          break;
        case MissionState::VISION_FOLLOW:
          handle_vision_follow(stamp, dt_s);
          break;
        case MissionState::DROP:
          handle_drop(stamp, dt_s);
          break;
        case MissionState::RETURN_HOME:
          handle_return_home(stamp, dt_s);
          break;
        case MissionState::LANDING:
          handle_landing(stamp);
          break;
      }
    }

    if (finite_age(stamp, last_status_time_) >= 1.0 / status_rate_hz_) {
      publish_status(stamp);
      last_status_time_ = stamp;
    }
  }

  bool mission_active() const
  {
    return mission_state_ != MissionState::WAITING && mission_state_ != MissionState::FINISHED;
  }

  bool local_reset_monitor_prerequisites_ready(const rclcpp::Time & stamp) const
  {
    if (!has_mavros_state_ || !mavros_state_.connected ||
      finite_age(stamp, last_state_time_) > state_timeout_s_)
    {
      return false;
    }
    if (!has_local_pose_ || finite_age(stamp, last_pose_time_) > pose_timeout_s_ ||
      !local_pose_rate_window_complete_ || local_pose_rate_hz_ <= local_pose_min_rate_hz_ ||
      !finite_point(local_pose_.pose.position) ||
      !finite_quaternion(local_pose_.pose.orientation))
    {
      return false;
    }
    const double norm = quaternion_norm(local_pose_.pose.orientation);
    const double yaw = yaw_from_quaternion(local_pose_.pose.orientation);
    if (!std::isfinite(norm) || !std::isfinite(yaw) ||
      std::abs(norm - 1.0) > pose_quaternion_norm_tolerance_)
    {
      return false;
    }
    if (require_estimator_status_) {
      std::string reason;
      if (!estimator_ready(stamp, reason)) {
        return false;
      }
    }
    return true;
  }

  void update_local_reset_monitor(const rclcpp::Time & stamp)
  {
    if (!require_local_reset_monitor_ || mission_active()) {
      return;
    }
    if (!local_reset_monitor_prerequisites_ready(stamp)) {
      if (local_reset_monitor_initialized_) {
        local_reset_monitor_initialized_ = false;
        RCLCPP_WARN(get_logger(), "本地坐标突跳监控基线失效，等待定位重新稳定");
      }
      return;
    }
    if (local_reset_monitor_initialized_) {
      return;
    }

    local_reset_monitor_initialized_ = true;
    last_ekf_reset_time_ = zero_time();
    if (mission_state_ == MissionState::WAITING) {
      last_reason_ = "等待显式起飞命令";
    }
    RCLCPP_INFO(get_logger(), "本地坐标突跳监控稳定基线已建立");
  }

  void request_estimator_stream_if_needed(const rclcpp::Time & stamp)
  {
    if (!require_estimator_status_ || !request_estimator_status_stream_ ||
      !message_interval_client_ || pending_estimator_stream_request_ ||
      !has_mavros_state_ || !mavros_state_.connected)
    {
      return;
    }

    const bool status_fresh = has_estimator_status_ &&
      finite_age(stamp, last_estimator_status_time_) <= estimator_status_timeout_s_;
    if (estimator_stream_configured_ && status_fresh) {
      return;
    }
    if (finite_age(stamp, last_estimator_stream_request_time_) <
      estimator_stream_retry_period_s_ || !message_interval_client_->service_is_ready())
    {
      return;
    }

    auto request = std::make_shared<mavros_msgs::srv::MessageInterval::Request>();
    request->message_id = estimator_status_message_id_;
    request->message_rate = static_cast<float>(estimator_status_rate_hz_);
    pending_estimator_stream_request_ = true;
    last_estimator_stream_request_time_ = stamp;
    message_interval_client_->async_send_request(
      request,
      [this](rclcpp::Client<mavros_msgs::srv::MessageInterval>::SharedFuture future) {
        pending_estimator_stream_request_ = false;
        try {
          const auto response = future.get();
          estimator_stream_configured_ = response->success;
          if (response->success) {
            RCLCPP_INFO(
              get_logger(), "已请求 PX4 ESTIMATOR_STATUS（消息 ID %u）以 %.1f Hz 发送",
              estimator_status_message_id_, estimator_status_rate_hz_);
          } else {
            RCLCPP_WARN(
              get_logger(), "PX4 拒绝 ESTIMATOR_STATUS 消息频率请求，将自动重试");
          }
        } catch (const std::exception & error) {
          estimator_stream_configured_ = false;
          RCLCPP_WARN(get_logger(), "估计器消息频率服务异常，将自动重试：%s", error.what());
        }
      });
  }

  bool vision_should_be_enabled() const
  {
    return mission_state_ == MissionState::HOVER ||
           mission_state_ == MissionState::GO_TO_SEARCH_POINT ||
           mission_state_ == MissionState::ACQUIRE_TARGET ||
           mission_state_ == MissionState::VISION_FOLLOW ||
           mission_state_ == MissionState::DROP;
  }

  bool vision_available() const
  {
    return !require_vision_node_ ||
           (has_vision_ready_ && vision_ready_ &&
           vision_enable_pub_->get_subscription_count() > 0U);
  }

  bool vision_runtime_state() const
  {
    return mission_state_ == MissionState::GO_TO_SEARCH_POINT ||
           mission_state_ == MissionState::ACQUIRE_TARGET ||
           mission_state_ == MissionState::VISION_FOLLOW ||
           mission_state_ == MissionState::DROP;
  }

  bool handle_vision_outage(const rclcpp::Time & stamp)
  {
    if (!vision_runtime_state()) {
      vision_outage_started_at_ = zero_time();
      return false;
    }

    if (vision_available()) {
      if (vision_outage_started_at_.nanoseconds() != 0) {
        vision_outage_started_at_ = zero_time();
        latest_target_valid_ = false;
        target_confirm_count_ = 0;
        last_valid_target_time_ = zero_time();
        if ((mission_state_ == MissionState::VISION_FOLLOW ||
          mission_state_ == MissionState::DROP) && !payload_released_)
        {
          enter_acquire(true, "D435 恢复，重新确认目标");
        } else {
          last_reason_ = "D435 恢复，等待重新确认目标";
        }
      }
      return false;
    }

    if (vision_outage_started_at_.nanoseconds() == 0) {
      vision_outage_started_at_ = stamp;
      vision_outage_hold_x_ = has_position_target_ ?
        last_position_target_x_ : local_pose_.pose.position.x;
      vision_outage_hold_y_ = has_position_target_ ?
        last_position_target_y_ : local_pose_.pose.position.y;
      latest_target_valid_ = false;
      target_confirm_count_ = 0;
      last_reason_ = "D435 未就绪，冻结最后位置目标";
      RCLCPP_ERROR(get_logger(), "%s", last_reason_.c_str());
    }

    publish_position_setpoint(vision_outage_hold_x_, vision_outage_hold_y_, flight_z_);
    if (finite_age(stamp, vision_outage_started_at_) >= vision_runtime_loss_timeout_s_) {
      std::ostringstream reason;
      reason << "D435 连续失效 " << vision_runtime_loss_timeout_s_
             << " 秒，使用本地位置返航";
      begin_return_home(reason.str());
    }
    return true;
  }

  bool preflight_ready(std::string & reason) const
  {
    const auto stamp = now();
    if (!has_mavros_state_ || finite_age(stamp, last_state_time_) > state_timeout_s_) {
      reason = "没有新鲜的 /mavros/state";
      return false;
    }
    if (!mavros_state_.connected) {
      reason = "MAVROS 尚未连接飞控";
      return false;
    }
    if (mavros_state_.armed) {
      reason = "飞控已经解锁，拒绝自动任务起飞";
      return false;
    }
    if (!has_local_pose_ || finite_age(stamp, last_pose_time_) > pose_timeout_s_ ||
      !finite_point(local_pose_.pose.position))
    {
      reason = "MAVROS 本地位姿无效或超时";
      return false;
    }
    if (!local_pose_rate_window_complete_) {
      std::ostringstream stream;
      stream << "正在统计 MAVROS 本地位姿频率，需要连续 "
             << local_pose_rate_window_s_ << " s";
      reason = stream.str();
      return false;
    }
    if (local_pose_rate_hz_ <= local_pose_min_rate_hz_) {
      std::ostringstream stream;
      stream << "MAVROS 本地位姿频率 " << local_pose_rate_hz_
             << " Hz，必须严格高于 " << local_pose_min_rate_hz_ << " Hz";
      reason = stream.str();
      return false;
    }
    const double local_quaternion_norm = quaternion_norm(local_pose_.pose.orientation);
    const double yaw = yaw_from_quaternion(local_pose_.pose.orientation);
    if (!finite_quaternion(local_pose_.pose.orientation) || !std::isfinite(yaw) ||
      !std::isfinite(local_quaternion_norm) ||
      std::abs(local_quaternion_norm - 1.0) > pose_quaternion_norm_tolerance_)
    {
      reason = "起飞姿态四元数或航向无效";
      return false;
    }
    if (require_radar_health_ && !radar_health_ready(stamp, reason)) {
      return false;
    }
    if (require_estimator_status_ && !estimator_ready(stamp, reason)) {
      return false;
    }
    if (require_local_reset_monitor_ && !reset_monitor_ready(stamp, reason)) {
      return false;
    }
    if (require_vision_node_ && vision_enable_pub_->get_subscription_count() == 0U) {
      reason = "没有发现 /car_vision/enable 订阅者";
      return false;
    }
    if (!set_mode_client_->service_is_ready() || !arm_client_->service_is_ready()) {
      reason = "MAVROS 模式或解锁服务尚未就绪";
      return false;
    }
    const auto conflicts = conflicting_setpoint_publishers();
    if (!conflicts.empty()) {
      reason = "检测到其他 MAVROS setpoint 发布者：" + conflicts;
      return false;
    }
    reason = "预检通过";
    return true;
  }

  bool run_safety_checks(const rclcpp::Time & stamp)
  {
    if (mission_started_at_.nanoseconds() != 0 &&
      finite_age(stamp, mission_started_at_) >= mission_timeout_s_)
    {
      emergency_land("任务达到 90 秒安全时限");
      return true;
    }
    const bool state_fresh = has_mavros_state_ &&
      finite_age(stamp, last_state_time_) <= state_timeout_s_;
    if (!state_fresh || !mavros_state_.connected) {
      const std::string reason = state_fresh ?
        "MAVROS 报告飞控断连" : "MAVROS 状态缺失或超时";
      if (mavros_disconnect_started_at_.nanoseconds() == 0) {
        mavros_disconnect_started_at_ = stamp;
        mavros_hold_x_ = has_position_target_ ?
          last_position_target_x_ : home_pose_.pose.position.x;
        mavros_hold_y_ = has_position_target_ ?
          last_position_target_y_ : home_pose_.pose.position.y;
        mavros_hold_z_ = has_position_target_ ?
          last_position_target_z_ : position_reference_z_;
        last_reason_ = reason + "，暂停任务并冻结位置";
        RCLCPP_WARN(get_logger(), "%s", last_reason_.c_str());
      }
      publish_position_setpoint(mavros_hold_x_, mavros_hold_y_, mavros_hold_z_);
      if (finite_age(stamp, mavros_disconnect_started_at_) >= mavros_disconnect_grace_s_) {
        std::ostringstream stream;
        stream << reason << "连续 " << mavros_disconnect_grace_s_ << " 秒";
        emergency_land(stream.str());
        return true;
      }
      return true;
    }
    if (mavros_disconnect_started_at_.nanoseconds() != 0) {
      mavros_disconnect_started_at_ = zero_time();
      last_reason_ = "MAVROS 连接恢复，继续任务";
      RCLCPP_INFO(get_logger(), "%s", last_reason_.c_str());
    }
    if (armed_once_ && !mavros_state_.armed) {
      transition_to(MissionState::FINISHED, "飞控在任务期间解除锁定，停止控制输出");
      return true;
    }

    std::string health_reason;
    if (require_radar_health_ && !radar_health_ready(stamp, health_reason)) {
      emergency_land("雷达定位故障：" + health_reason);
      return true;
    }
    if (require_estimator_status_ && !estimator_ready(stamp, health_reason)) {
      emergency_land("PX4估计器故障：" + health_reason);
      return true;
    }
    if (require_local_reset_monitor_ &&
      (inferred_xy_reset_counter_ != mission_xy_reset_counter_ ||
      inferred_z_reset_counter_ != mission_z_reset_counter_ ||
      inferred_heading_reset_counter_ != mission_heading_reset_counter_))
    {
      std::ostringstream stream;
      stream << "检测到EKF本地坐标重置，终止任务"
             << " xy=" << inferred_xy_reset_counter_
             << " z=" << inferred_z_reset_counter_
             << " heading=" << inferred_heading_reset_counter_;
      emergency_land(stream.str());
      return true;
    }
    if (finite_age(stamp, last_graph_check_time_) >= 1.0) {
      last_graph_check_time_ = stamp;
      const auto conflicts = conflicting_setpoint_publishers();
      if (!conflicts.empty()) {
        emergency_land("检测到竞争控制发布者：" + conflicts);
        return true;
      }
    }
    if (offboard_established_ && mavros_state_.armed && mavros_state_.mode != "OFFBOARD") {
      if (mavros_state_.mode == "AUTO.LAND") {
        transition_to(MissionState::LANDING, "飞控已进入 AUTO.LAND");
      } else {
        pilot_override_ = true;
        set_vision_enabled(false, false);
        last_reason_ = "检测到飞手退出 OFFBOARD，停止发布控制指令";
        RCLCPP_ERROR(get_logger(), "%s", last_reason_.c_str());
      }
    }
    return false;
  }

  void handle_takeoff(const rclcpp::Time & stamp, double dt_s)
  {
    if (!mavros_state_.armed) {
      position_reference_z_ = home_pose_.pose.position.z;
    } else {
      position_reference_z_ = std::min(
        flight_z_, position_reference_z_ + takeoff_climb_rate_mps_ * dt_s);
    }
    publish_position_setpoint(
      home_pose_.pose.position.x, home_pose_.pose.position.y, position_reference_z_);

    const double elapsed = finite_age(stamp, phase_started_at_);
    if (elapsed < offboard_prestream_s_) {
      return;
    }
    if (mavros_state_.mode != "OFFBOARD") {
      request_mode("OFFBOARD", stamp);
    } else {
      offboard_established_ = true;
      if (!mavros_state_.armed) {
        request_arm(stamp);
      }
    }

    const bool climb_reference_complete =
      position_reference_z_ >= flight_z_ - 1e-6;
    if (mavros_state_.armed && climb_reference_complete &&
      std::abs(local_pose_.pose.position.z - flight_z_) <= height_tolerance_m_)
    {
      transition_to(MissionState::HOVER, "达到 1.20 m 起飞高度，开始稳定悬停");
      return;
    }
    if (elapsed >= takeoff_timeout_s_) {
      if (mavros_state_.armed) {
        emergency_land("起飞阶段超时");
      } else {
        request_mode("POSCTL", stamp);
        transition_to(MissionState::FINISHED, "起飞服务或模式切换超时，未离地");
      }
    }
  }

  void handle_hover(const rclcpp::Time & stamp)
  {
    publish_position_setpoint(
      home_pose_.pose.position.x, home_pose_.pose.position.y, flight_z_);
    if (!vision_available() &&
      finite_age(stamp, phase_started_at_) >= vision_start_timeout_s_)
    {
      std::ostringstream reason;
      reason << "D435 在悬停阶段 " << vision_start_timeout_s_
             << " 秒内未完成启动和预热";
      emergency_land(reason.str());
      return;
    }
    if (std::abs(local_pose_.pose.position.z - flight_z_) <= height_tolerance_m_) {
      if (hover_stable_since_.nanoseconds() == 0) {
        hover_stable_since_ = stamp;
      }
      if (vision_available() &&
        finite_age(stamp, hover_stable_since_) >= hover_stable_time_s_)
      {
        transition_to(MissionState::GO_TO_SEARCH_POINT, "定高稳定，前往 A-B 搜索点");
      }
    } else {
      hover_stable_since_ = zero_time();
    }
  }

  void handle_go_to_search(const rclcpp::Time & stamp, double dt_s)
  {
    if (target_fresh(stamp)) {
      enter_acquire(false, "前往搜索点途中发现目标");
      return;
    }
    advance_planar_reference(search_x_, search_y_, dt_s);
    publish_position_setpoint(position_reference_x_, position_reference_y_, flight_z_);
    if (planar_distance(
        local_pose_.pose.position.x, local_pose_.pose.position.y, search_x_, search_y_) <=
      waypoint_tolerance_m_)
    {
      transition_to(MissionState::ACQUIRE_TARGET, "到达 A-B 搜索点，等待稳定目标");
      acquire_from_loss_ = false;
      target_confirm_count_ = 0;
    }
  }

  void handle_acquire_target(const rclcpp::Time & stamp)
  {
    publish_position_setpoint(acquire_hold_x_, acquire_hold_y_, flight_z_);
    if (!target_fresh(stamp)) {
      target_confirm_count_ = 0;
    }
    if (target_fresh(stamp) && target_confirm_count_ >= target_confirm_frames_) {
      transition_to(MissionState::VISION_FOLLOW, "目标连续稳定达到 5 帧，进入视觉伴飞");
      return;
    }
    if (payload_released_ && return_policy_ == "after_drop" && return_delay_elapsed(stamp)) {
      begin_return_home("投放完成后的返航延时已到");
      return;
    }
    if (acquire_from_loss_ && finite_age(stamp, phase_started_at_) >= reacquire_hold_time_s_) {
      position_reference_x_ = local_pose_.pose.position.x;
      position_reference_y_ = local_pose_.pose.position.y;
      transition_to(MissionState::GO_TO_SEARCH_POINT, "丢失位置重新识别 2 秒失败，返回搜索点");
    }
  }

  void handle_vision_follow(const rclcpp::Time & stamp, double dt_s)
  {
    const FollowResult result = publish_follow_or_loss(stamp, dt_s);
    if (result == FollowResult::LONG_LOSS) {
      enter_acquire(true, "目标丢失超过 1 秒，原地重新识别");
      return;
    }

    if (payload_released_) {
      if (return_policy_ == "after_drop" && return_delay_elapsed(stamp)) {
        begin_return_home("投放完成后的返航延时已到");
      }
      return;
    }

    if (result == FollowResult::VALID && latest_target_.grid_id == 12) {
      if (center_stable_since_.nanoseconds() == 0) {
        center_stable_since_ = stamp;
      }
      if (finite_age(stamp, center_stable_since_) >= center_stable_time_s_) {
        enter_drop();
      }
    } else {
      center_stable_since_ = zero_time();
    }
  }

  void handle_drop(const rclcpp::Time & stamp, double dt_s)
  {
    const FollowResult result = publish_follow_or_loss(stamp, dt_s);
    if (!payload_released_) {
      if (drop_timed_out(
          payload_released_, finite_age(stamp, phase_started_at_), drop_timeout_s_))
      {
        drop_request_pending_ = false;
        std::ostringstream reason;
        reason << "投放 " << drop_timeout_s_
               << " 秒未成功，跳过投放并自动返航";
        begin_return_home(reason.str());
        return;
      }
      request_drop_if_needed();
      return;
    }

    if (return_policy_ == "after_drop" && return_delay_elapsed(stamp)) {
      begin_return_home("投放动作完成，自动返航");
      return;
    }
    if (return_policy_ == "manual_only" && result == FollowResult::LONG_LOSS) {
      enter_acquire(true, "投放已完成，等待手动返航期间目标丢失");
    }
  }

  void handle_return_home(const rclcpp::Time & stamp, double dt_s)
  {
    if (return_climb_first_) {
      position_reference_z_ = std::min(
        flight_z_, position_reference_z_ + takeoff_climb_rate_mps_ * dt_s);
      publish_position_setpoint(
        return_hold_x_, return_hold_y_, position_reference_z_);
      if (std::abs(local_pose_.pose.position.z - flight_z_) <= height_tolerance_m_) {
        return_climb_first_ = false;
        position_reference_x_ = local_pose_.pose.position.x;
        position_reference_y_ = local_pose_.pose.position.y;
      }
      return;
    }

    advance_planar_reference(
      home_pose_.pose.position.x, home_pose_.pose.position.y, dt_s);
    publish_position_setpoint(position_reference_x_, position_reference_y_, flight_z_);
    const bool at_home = planar_distance(
      local_pose_.pose.position.x, local_pose_.pose.position.y,
      home_pose_.pose.position.x, home_pose_.pose.position.y) <= waypoint_tolerance_m_;
    const bool at_height = std::abs(local_pose_.pose.position.z - flight_z_) <=
      height_tolerance_m_;
    if (at_home && at_height) {
      if (waypoint_stable_since_.nanoseconds() == 0) {
        waypoint_stable_since_ = stamp;
      }
      if (finite_age(stamp, waypoint_stable_since_) >= waypoint_stable_time_s_) {
        transition_to(MissionState::LANDING, "返航到达起飞点，开始自动降落");
      }
    } else {
      waypoint_stable_since_ = zero_time();
    }
  }

  void handle_landing(const rclcpp::Time & stamp)
  {
    const bool mavros_connected = has_mavros_state_ &&
      finite_age(stamp, last_state_time_) <= state_timeout_s_ && mavros_state_.connected;
    publish_position_setpoint(
      landing_hold_x_, landing_hold_y_, landing_hold_z_, landing_hold_yaw_rad_);
    if (!mavros_connected) {
      last_reason_ = "等待 MAVROS 恢复后请求 AUTO.LAND";
      return;
    }
    if (!mavros_state_.armed) {
      transition_to(MissionState::FINISHED, "飞控已落地并解除锁定");
      return;
    }
    if (mavros_state_.mode == "AUTO.LAND") {
      last_reason_ = "AUTO.LAND 已接受，等待飞控落地";
      return;
    }
    request_mode("AUTO.LAND", stamp);
  }

  FollowResult publish_follow_or_loss(const rclcpp::Time & stamp, double dt_s)
  {
    if (target_fresh(stamp)) {
      const auto body = grid_velocity(
        latest_target_.grid_id, low_grid_speed_mps_, high_grid_speed_mps_,
        image_row_direction_sign_, image_column_direction_sign_);
      const auto enu = body_to_enu(body, locked_yaw_rad_);
      last_follow_east_mps_ = enu.east;
      last_follow_north_mps_ = enu.north;
      position_reference_x_ += enu.east * dt_s;
      position_reference_y_ += enu.north * dt_s;
      publish_position_setpoint(position_reference_x_, position_reference_y_, flight_z_);
      return FollowResult::VALID;
    }

    const double age_s = finite_age(stamp, last_valid_target_time_);
    if (age_s < 0.50) {
      const double scale = loss_velocity_scale(age_s);
      position_reference_x_ += last_follow_east_mps_ * scale * dt_s;
      position_reference_y_ += last_follow_north_mps_ * scale * dt_s;
      publish_position_setpoint(position_reference_x_, position_reference_y_, flight_z_);
      return FollowResult::SHORT_LOSS;
    }

    publish_position_setpoint(position_reference_x_, position_reference_y_, flight_z_);
    return age_s > 1.0 ? FollowResult::LONG_LOSS : FollowResult::POSITION_HOLD;
  }

  bool target_fresh(const rclcpp::Time & stamp) const
  {
    return latest_target_valid_ &&
           finite_age(stamp, last_valid_target_time_) <= target_message_timeout_s_;
  }

  void enter_acquire(bool from_loss, const std::string & reason)
  {
    acquire_hold_x_ = local_pose_.pose.position.x;
    acquire_hold_y_ = local_pose_.pose.position.y;
    acquire_from_loss_ = from_loss;
    target_confirm_count_ = 0;
    transition_to(MissionState::ACQUIRE_TARGET, reason);
  }

  void enter_drop()
  {
    ++drop_generation_;
    drop_attempts_ = 0;
    drop_request_pending_ = false;
    if (!drop_enabled_) {
      payload_released_ = true;
      drop_completed_at_ = now();
      transition_to(MissionState::DROP, "投放接口暂未启用，按模拟成功处理");
      return;
    }
    transition_to(MissionState::DROP, "目标已稳定居中，调用投放舵机");
    request_drop_if_needed();
  }

  void request_drop_if_needed()
  {
    if (!drop_enabled_ || payload_released_ || drop_request_pending_ ||
      drop_attempts_ >= drop_max_attempts_)
    {
      if (drop_attempts_ >= drop_max_attempts_ && !payload_released_) {
        std::ostringstream reason;
        reason << "投放服务失败次数达到上限，等待 " << drop_timeout_s_
               << " 秒超时后自动返航";
        last_reason_ = reason.str();
      }
      return;
    }
    if (!drop_client_->service_is_ready()) {
      last_reason_ = "等待舵机服务 " + drop_service_name_;
      return;
    }

    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    drop_request_pending_ = true;
    ++drop_attempts_;
    const std::uint64_t generation = drop_generation_;
    try {
      drop_client_->async_send_request(
        request,
        [this, generation](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
          if (!drop_response_is_current(
              generation, drop_generation_, mission_state_ == MissionState::DROP,
              finite_age(now(), phase_started_at_), drop_timeout_s_))
          {
            RCLCPP_WARN(get_logger(), "忽略投放超时或旧任务的舵机响应");
            return;
          }
          drop_request_pending_ = false;
          try {
            const auto response = future.get();
            if (response->success) {
              payload_released_ = true;
              drop_completed_at_ = now();
              last_reason_ = "舵机投放动作成功完成";
              RCLCPP_WARN(get_logger(), "%s", last_reason_.c_str());
            } else {
              last_reason_ = "舵机投放失败：" + response->message;
            }
          } catch (const std::exception & error) {
            last_reason_ = std::string("投放服务异常：") + error.what();
          }
        });
    } catch (const std::exception & error) {
      drop_request_pending_ = false;
      last_reason_ = std::string("发送投放服务请求异常：") + error.what();
      RCLCPP_ERROR(get_logger(), "%s", last_reason_.c_str());
    }
  }

  bool return_delay_elapsed(const rclcpp::Time & stamp) const
  {
    return payload_released_ && drop_completed_at_.nanoseconds() != 0 &&
           finite_age(stamp, drop_completed_at_) >= return_delay_s_;
  }

  void begin_return_home(const std::string & reason)
  {
    return_hold_x_ = local_pose_.pose.position.x;
    return_hold_y_ = local_pose_.pose.position.y;
    position_reference_x_ = return_hold_x_;
    position_reference_y_ = return_hold_y_;
    position_reference_z_ = local_pose_.pose.position.z;
    return_climb_first_ = local_pose_.pose.position.z < flight_z_ - height_tolerance_m_;
    transition_to(MissionState::RETURN_HOME, reason);
  }

  void emergency_land(const std::string & reason)
  {
    if (mission_state_ == MissionState::LANDING || mission_state_ == MissionState::FINISHED) {
      return;
    }
    mission_fault_reason_ = reason;
    if (has_mavros_state_ && !mavros_state_.armed) {
      transition_to(MissionState::FINISHED, reason + "；无人机未解锁");
      return;
    }
    transition_to(MissionState::LANDING, reason);
    publish_position_setpoint(
      landing_hold_x_, landing_hold_y_, landing_hold_z_, landing_hold_yaw_rad_);
    const auto stamp = now();
    if (has_mavros_state_ && mavros_state_.connected &&
      finite_age(stamp, last_state_time_) <= state_timeout_s_)
    {
      request_mode("AUTO.LAND", stamp);
    }
  }

  void transition_to(MissionState next, const std::string & reason)
  {
    mission_state_ = next;
    phase_started_at_ = now();
    last_reason_ = reason;
    center_stable_since_ = zero_time();
    waypoint_stable_since_ = zero_time();

    if (next == MissionState::GO_TO_SEARCH_POINT || next == MissionState::RETURN_HOME) {
      position_reference_x_ = local_pose_.pose.position.x;
      position_reference_y_ = local_pose_.pose.position.y;
    }
    if (next == MissionState::VISION_FOLLOW) {
      position_reference_x_ = local_pose_.pose.position.x;
      position_reference_y_ = local_pose_.pose.position.y;
    }
    if (next == MissionState::ACQUIRE_TARGET) {
      acquire_hold_x_ = local_pose_.pose.position.x;
      acquire_hold_y_ = local_pose_.pose.position.y;
      target_confirm_count_ = 0;
    }
    if (next == MissionState::LANDING) {
      landing_hold_x_ = has_local_pose_ ? local_pose_.pose.position.x : 0.0;
      landing_hold_y_ = has_local_pose_ ? local_pose_.pose.position.y : 0.0;
      landing_hold_z_ = has_local_pose_ ? local_pose_.pose.position.z : 0.0;
      const double current_yaw = has_local_pose_ ?
        yaw_from_quaternion(local_pose_.pose.orientation) : locked_yaw_rad_;
      landing_hold_yaw_rad_ = std::isfinite(current_yaw) ? current_yaw : 0.0;
      pending_mode_request_ = false;
      last_mode_request_time_ = zero_time();
    }
    if (next == MissionState::WAITING || next == MissionState::RETURN_HOME ||
      next == MissionState::LANDING || next == MissionState::FINISHED)
    {
      set_vision_enabled(false, false);
    } else if (vision_should_be_enabled()) {
      set_vision_enabled(true, false);
    }

    publish_state();
    RCLCPP_WARN(get_logger(), "状态 -> %s：%s", state_name(next), reason.c_str());
  }

  void reset_mission_runtime()
  {
    offboard_established_ = false;
    armed_once_ = false;
    pilot_override_ = false;
    latest_target_valid_ = false;
    target_confirm_count_ = 0;
    acquire_from_loss_ = false;
    last_follow_east_mps_ = 0.0;
    last_follow_north_mps_ = 0.0;
    payload_released_ = false;
    drop_request_pending_ = false;
    drop_attempts_ = 0;
    return_climb_first_ = false;
    pending_mode_request_ = false;
    pending_arm_request_ = false;
    has_position_target_ = false;
    mavros_disconnect_started_at_ = zero_time();
    mission_started_at_ = zero_time();
    last_valid_target_time_ = zero_time();
    vision_outage_started_at_ = zero_time();
    drop_completed_at_ = zero_time();
    hover_stable_since_ = zero_time();
    waypoint_stable_since_ = zero_time();
    center_stable_since_ = zero_time();
    mission_fault_reason_.clear();
  }

  void advance_planar_reference(double destination_x, double destination_y, double dt_s)
  {
    const double dx = destination_x - position_reference_x_;
    const double dy = destination_y - position_reference_y_;
    const double remaining = std::hypot(dx, dy);
    if (remaining <= 1.0e-9) {
      position_reference_x_ = destination_x;
      position_reference_y_ = destination_y;
      return;
    }
    const double step = std::min(remaining, cruise_reference_speed_mps_ * dt_s);
    position_reference_x_ += dx * step / remaining;
    position_reference_y_ += dy * step / remaining;
  }

  void publish_position_setpoint(double x, double y, double z)
  {
    publish_position_setpoint(x, y, z, locked_yaw_rad_);
  }

  void publish_position_setpoint(double x, double y, double z, double yaw_rad)
  {
    mavros_msgs::msg::PositionTarget message;
    message.header.stamp = now();
    message.header.frame_id = local_frame_id_;
    message.coordinate_frame = mavros_msgs::msg::PositionTarget::FRAME_LOCAL_NED;
    message.type_mask =
      mavros_msgs::msg::PositionTarget::IGNORE_VX |
      mavros_msgs::msg::PositionTarget::IGNORE_VY |
      mavros_msgs::msg::PositionTarget::IGNORE_VZ |
      mavros_msgs::msg::PositionTarget::IGNORE_AFX |
      mavros_msgs::msg::PositionTarget::IGNORE_AFY |
      mavros_msgs::msg::PositionTarget::IGNORE_AFZ |
      mavros_msgs::msg::PositionTarget::IGNORE_YAW_RATE;
    message.position.x = x;
    message.position.y = y;
    message.position.z = z;
    message.yaw = static_cast<float>(yaw_rad);
    setpoint_pub_->publish(message);
    last_position_target_x_ = x;
    last_position_target_y_ = y;
    last_position_target_z_ = z;
    has_position_target_ = true;
  }

  void request_mode(const std::string & mode, const rclcpp::Time & stamp)
  {
    if (pending_mode_request_ || finite_age(stamp, last_mode_request_time_) <
      service_retry_period_s_ || !set_mode_client_->service_is_ready())
    {
      return;
    }
    auto request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
    request->custom_mode = mode;
    pending_mode_request_ = true;
    last_mode_request_time_ = stamp;
    set_mode_client_->async_send_request(
      request,
      [this, mode](rclcpp::Client<mavros_msgs::srv::SetMode>::SharedFuture future) {
        pending_mode_request_ = false;
        try {
          const auto response = future.get();
          RCLCPP_INFO(
            get_logger(), "模式请求 %s 返回 mode_sent=%s", mode.c_str(),
            response->mode_sent ? "true" : "false");
        } catch (const std::exception & error) {
          RCLCPP_ERROR(get_logger(), "模式服务异常：%s", error.what());
        }
      });
  }

  void request_arm(const rclcpp::Time & stamp)
  {
    if (pending_arm_request_ || finite_age(stamp, last_arm_request_time_) <
      service_retry_period_s_ || !arm_client_->service_is_ready() ||
      mission_state_ != MissionState::TAKEOFF || mavros_state_.mode != "OFFBOARD" ||
      mavros_state_.armed)
    {
      return;
    }
    auto request = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
    request->value = true;
    pending_arm_request_ = true;
    last_arm_request_time_ = stamp;
    arm_client_->async_send_request(
      request,
      [this](rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedFuture future) {
        pending_arm_request_ = false;
        try {
          const auto response = future.get();
          RCLCPP_INFO(
            get_logger(), "解锁请求返回 success=%s result=%u",
            response->success ? "true" : "false",
            static_cast<unsigned int>(response->result));
        } catch (const std::exception & error) {
          RCLCPP_ERROR(get_logger(), "解锁服务异常：%s", error.what());
        }
      });
  }

  std::string conflicting_setpoint_publishers() const
  {
    const std::vector<std::string> topics = {
      setpoint_topic_,
      "/mavros/setpoint_position/local",
      "/mavros/setpoint_velocity/cmd_vel",
      "/mavros/setpoint_velocity/cmd_vel_unstamped"};
    std::ostringstream conflicts;
    bool first = true;
    for (const auto & topic : topics) {
      for (const auto & endpoint : get_publishers_info_by_topic(topic)) {
        const bool is_this_node = endpoint.node_name() == get_name() &&
          endpoint.node_namespace() == get_namespace();
        if (is_this_node) {
          continue;
        }
        if (!first) {
          conflicts << ", ";
        }
        first = false;
        conflicts << endpoint.node_namespace() << "/" << endpoint.node_name()
                  << " -> " << topic;
      }
    }
    return conflicts.str();
  }

  void set_vision_enabled(bool enabled, bool force = false)
  {
    if (!force && enabled == vision_enabled_) {
      return;
    }
    std_msgs::msg::Bool message;
    message.data = enabled;
    vision_enable_pub_->publish(message);
    vision_enabled_ = enabled;
  }

  void publish_state()
  {
    std_msgs::msg::String message;
    message.data = state_name(mission_state_);
    mission_state_pub_->publish(message);
  }

  void publish_status(const rclcpp::Time & stamp)
  {
    const double reported_local_pose_rate_hz =
      finite_age(stamp, last_pose_time_) <= pose_timeout_s_ ? local_pose_rate_hz_ : 0.0;
    const bool radar_healthy = has_radar_diagnostics_ &&
      finite_age(stamp, last_radar_diagnostics_time_) <= radar_health_timeout_s_ &&
      radar_diagnostic_level_ == diagnostic_msgs::msg::DiagnosticStatus::OK;
    const char * reset_monitor_state = "disabled";
    if (require_local_reset_monitor_) {
      reset_monitor_state = local_reset_monitor_initialized_ ? "ready" : "initializing";
    }
    std::ostringstream stream;
    stream << "state=" << state_name(mission_state_)
           << " reason=\"" << last_reason_ << "\""
           << " fault_reason=\"" << mission_fault_reason_ << "\""
           << " policy=" << return_policy_
           << " return_delay_s=" << return_delay_s_
           << " armed=" << (has_mavros_state_ && mavros_state_.armed ? "true" : "false")
           << " mode=" << (has_mavros_state_ ? mavros_state_.mode : "unknown")
           << " local_pose_rate_hz=" << reported_local_pose_rate_hz
           << " radar_manager=" << (radar_healthy ? "ready" : "not_ready")
           << " radar_state=" << radar_state_
           << " radar_publishers=" << radar_publisher_count_
           << " radar_receive_rate_hz=" << radar_odom_rate_hz_
           << " radar_stamp_rate_hz=" << radar_stamp_rate_hz_
           << " radar_message_age_ms=" << radar_message_age_s_ * 1000.0
           << " radar_max_gap_ms=" << radar_odom_max_gap_s_ * 1000.0
           << " radar_stamp_monotonic=" << (radar_stamp_monotonic_ ? "true" : "false")
           << " radar_quaternion_valid=" << (radar_quaternion_valid_ ? "true" : "false")
           << " radar_stamp_backwards_count=" << radar_stamp_backwards_count_
           << " radar_duplicate_stamp_count=" << radar_duplicate_stamp_count_
           << " radar_receive_clock_jump_count=" << radar_receive_clock_jump_count_
           << " estimator_fused_proxy="
           << (ev_position_fused_ && ev_height_fused_ && ev_yaw_fused_ ? "true" : "false")
           << " estimator_stream_configured="
           << (estimator_stream_configured_ ? "true" : "false")
           << " inertial_dead_reckoning_proxy="
           << (inertial_dead_reckoning_ ? "true" : "false")
           << " local_position_valid=" << (local_position_valid_ ? "true" : "false")
           << " reset_monitor=" << reset_monitor_state
           << " xy_reset_counter=" << inferred_xy_reset_counter_
           << " z_reset_counter=" << inferred_z_reset_counter_
           << " heading_reset_counter=" << inferred_heading_reset_counter_
           << " vision_enabled=" << (vision_enabled_ ? "true" : "false")
           << " vision_ready=" << (vision_ready_ ? "true" : "false")
           << " target_grid=" << (latest_target_valid_ ?
      std::to_string(static_cast<int>(latest_target_.grid_id)) : "invalid")
           << " target_age_s=" << finite_age(stamp, last_valid_target_time_);
    std_msgs::msg::String message;
    message.data = stream.str();
    mission_status_pub_->publish(message);
  }

  rclcpp::Time zero_time() const
  {
    return rclcpp::Time(0, 0, get_clock()->get_clock_type());
  }

  double control_rate_hz_{20.0};
  double status_rate_hz_{2.0};
  double flight_height_m_{1.20};
  double height_tolerance_m_{0.10};
  double hover_stable_time_s_{3.0};
  double takeoff_climb_rate_mps_{0.40};
  double offboard_prestream_s_{2.0};
  double takeoff_timeout_s_{25.0};
  double search_forward_m_{1.625};
  double search_right_m_{0.375};
  double cruise_reference_speed_mps_{0.50};
  double waypoint_tolerance_m_{0.15};
  double waypoint_stable_time_s_{0.50};
  int target_confirm_frames_{5};
  double min_target_confidence_{0.50};
  double target_message_timeout_s_{0.20};
  double center_stable_time_s_{1.0};
  double reacquire_hold_time_s_{2.0};
  double low_grid_speed_mps_{0.10};
  double high_grid_speed_mps_{0.20};
  double image_row_direction_sign_{-1.0};
  double image_column_direction_sign_{1.0};
  std::string return_policy_{"after_drop"};
  double return_delay_s_{0.0};
  bool drop_enabled_{false};
  std::string drop_service_name_{"/servo/big_90"};
  int drop_max_attempts_{2};
  double drop_timeout_s_{3.0};
  double pose_timeout_s_{0.50};
  double local_pose_min_rate_hz_{8.0};
  double local_pose_rate_window_s_{1.0};
  double state_timeout_s_{1.0};
  double mavros_disconnect_grace_s_{2.0};
  double vision_start_timeout_s_{10.0};
  double vision_runtime_loss_timeout_s_{10.0};
  double mission_timeout_s_{90.0};
  double service_retry_period_s_{1.0};
  bool require_vision_node_{true};
  bool require_radar_health_{true};
  double radar_health_timeout_s_{0.25};
  bool require_estimator_status_{true};
  bool require_local_reset_monitor_{true};
  double pose_quaternion_norm_tolerance_{0.05};
  double estimator_status_timeout_s_{1.0};
  double estimator_stable_time_s_{3.0};
  bool request_estimator_status_stream_{true};
  std::uint32_t estimator_status_message_id_{230};
  double estimator_status_rate_hz_{10.0};
  double estimator_stream_retry_period_s_{2.0};
  double reset_stable_time_s_{3.0};
  double reset_xy_threshold_m_{0.50};
  double reset_z_threshold_m_{0.30};
  double reset_heading_threshold_rad_{0.35};

  std::string target_topic_;
  std::string vision_enable_topic_;
  std::string vision_ready_topic_;
  std::string mavros_state_topic_;
  std::string local_pose_topic_;
  std::string radar_diagnostics_topic_;
  std::string estimator_status_topic_;
  std::string message_interval_service_;
  std::string status_text_topic_;
  std::string setpoint_topic_;
  std::string local_frame_id_{"map"};
  std::string radar_state_{"unknown"};
  std::string radar_diagnostic_message_{"尚未收到雷达定位诊断"};

  MissionState mission_state_{MissionState::WAITING};
  std::string last_reason_{"等待显式起飞命令"};
  std::string mission_fault_reason_;
  bool has_mavros_state_{false};
  bool has_local_pose_{false};
  bool has_vision_ready_{false};
  bool has_radar_diagnostics_{false};
  bool vision_ready_{false};
  bool offboard_established_{false};
  bool armed_once_{false};
  bool pilot_override_{false};
  bool vision_enabled_{false};
  bool latest_target_valid_{false};
  bool acquire_from_loss_{false};
  bool payload_released_{false};
  bool drop_request_pending_{false};
  bool return_climb_first_{false};
  bool pending_mode_request_{false};
  bool pending_arm_request_{false};
  bool has_position_target_{false};
  bool local_pose_rate_window_complete_{false};
  bool radar_stamp_monotonic_{true};
  bool radar_quaternion_valid_{false};
  bool has_estimator_status_{false};
  bool pending_estimator_stream_request_{false};
  bool estimator_stream_configured_{false};
  bool ev_position_fused_{false};
  bool ev_height_fused_{false};
  bool ev_yaw_fused_{false};
  bool inertial_dead_reckoning_{false};
  bool heading_good_for_control_{false};
  bool local_position_valid_{false};
  bool local_reset_monitor_initialized_{false};
  int target_confirm_count_{0};
  int drop_attempts_{0};
  std::uint64_t drop_generation_{0};
  std::uint8_t radar_diagnostic_level_{diagnostic_msgs::msg::DiagnosticStatus::STALE};
  std::size_t radar_publisher_count_{0};
  std::uint64_t radar_stamp_backwards_count_{0};
  std::uint64_t radar_duplicate_stamp_count_{0};
  std::uint64_t radar_receive_clock_jump_count_{0};
  std::uint64_t inferred_xy_reset_counter_{0};
  std::uint64_t inferred_z_reset_counter_{0};
  std::uint64_t inferred_heading_reset_counter_{0};
  std::uint64_t mission_xy_reset_counter_{0};
  std::uint64_t mission_z_reset_counter_{0};
  std::uint64_t mission_heading_reset_counter_{0};

  double locked_yaw_rad_{0.0};
  double flight_z_{1.20};
  double search_x_{0.0};
  double search_y_{0.0};
  double position_reference_x_{0.0};
  double position_reference_y_{0.0};
  double position_reference_z_{0.0};
  double acquire_hold_x_{0.0};
  double acquire_hold_y_{0.0};
  double vision_outage_hold_x_{0.0};
  double vision_outage_hold_y_{0.0};
  double last_position_target_x_{0.0};
  double last_position_target_y_{0.0};
  double last_position_target_z_{0.0};
  double local_pose_rate_hz_{0.0};
  double mavros_hold_x_{0.0};
  double mavros_hold_y_{0.0};
  double mavros_hold_z_{0.0};
  double return_hold_x_{0.0};
  double return_hold_y_{0.0};
  double landing_hold_x_{0.0};
  double landing_hold_y_{0.0};
  double landing_hold_z_{0.0};
  double landing_hold_yaw_rad_{0.0};
  double last_follow_east_mps_{0.0};
  double last_follow_north_mps_{0.0};
  double radar_odom_rate_hz_{0.0};
  double radar_stamp_rate_hz_{0.0};
  double radar_odom_max_gap_s_{0.0};
  double radar_message_age_s_{std::numeric_limits<double>::infinity()};

  mavros_msgs::msg::State mavros_state_;
  geometry_msgs::msg::PoseStamped local_pose_;
  geometry_msgs::msg::PoseStamped home_pose_;
  car_vision_msgs::msg::CarTarget latest_target_;

  rclcpp::Time phase_started_at_;
  rclcpp::Time mission_started_at_;
  rclcpp::Time mavros_disconnect_started_at_;
  rclcpp::Time last_state_time_;
  rclcpp::Time last_pose_time_;
  rclcpp::Time vision_outage_started_at_;
  rclcpp::Time last_target_message_time_;
  rclcpp::Time last_valid_target_time_;
  rclcpp::Time hover_stable_since_;
  rclcpp::Time waypoint_stable_since_;
  rclcpp::Time center_stable_since_;
  rclcpp::Time drop_completed_at_;
  rclcpp::Time last_mode_request_time_;
  rclcpp::Time last_arm_request_time_;
  rclcpp::Time last_status_time_;
  rclcpp::Time last_graph_check_time_;
  rclcpp::Time last_radar_diagnostics_time_;
  rclcpp::Time last_estimator_status_time_;
  rclcpp::Time last_estimator_stream_request_time_;
  rclcpp::Time estimator_continuous_since_;
  rclcpp::Time last_ekf_reset_time_;
  rclcpp::Time last_estimator_fault_time_;
  rclcpp::Time last_control_tick_;
  std::deque<rclcpp::Time> local_pose_sample_times_;

  rclcpp::Subscription<car_vision_msgs::msg::CarTarget>::SharedPtr target_sub_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr mavros_state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr local_pose_sub_;
  rclcpp::Subscription<mavros_msgs::msg::EstimatorStatus>::SharedPtr estimator_status_sub_;
  rclcpp::Subscription<mavros_msgs::msg::StatusText>::SharedPtr status_text_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr vision_ready_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
    radar_diagnostics_sub_;
  rclcpp::Publisher<mavros_msgs::msg::PositionTarget>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr vision_enable_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mission_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mission_status_pub_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr set_mode_client_;
  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arm_client_;
  rclcpp::Client<mavros_msgs::srv::MessageInterval>::SharedPtr message_interval_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr drop_client_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr return_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr land_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace d_task_follow_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<d_task_follow_control::DTaskFollowControlNode>());
  } catch (const std::exception & error) {
    fprintf(stderr, "d_task_follow_control 启动失败：%s\n", error.what());
  }
  rclcpp::shutdown();
  return 0;
}
