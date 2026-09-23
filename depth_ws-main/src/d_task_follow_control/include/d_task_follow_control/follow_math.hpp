#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace d_task_follow_control
{

struct BodyVelocity
{
  double forward{0.0};
  double right{0.0};
};

struct EnuVelocity
{
  double east{0.0};
  double north{0.0};
};

inline BodyVelocity grid_velocity(
  int grid_id, double low_speed, double high_speed,
  double row_direction_sign, double column_direction_sign)
{
  if (grid_id < 0 || grid_id > 24) {
    return {};
  }
  const int row_error = grid_id / 5 - 2;
  const int column_error = grid_id % 5 - 2;
  const int distance = std::max(std::abs(row_error), std::abs(column_error));
  if (distance == 0) {
    return {};
  }

  const double speed = distance == 1 ? low_speed : high_speed;
  double forward = row_direction_sign * static_cast<double>(row_error);
  double right = column_direction_sign * static_cast<double>(column_error);
  const double norm = std::hypot(forward, right);
  if (norm <= 0.0) {
    return {};
  }
  return {speed * forward / norm, speed * right / norm};
}

inline EnuVelocity body_to_enu(const BodyVelocity & body, double yaw_rad)
{
  return {
    body.forward * std::cos(yaw_rad) + body.right * std::sin(yaw_rad),
    body.forward * std::sin(yaw_rad) - body.right * std::cos(yaw_rad)};
}

inline double loss_velocity_scale(double age_s)
{
  if (age_s <= 0.20) {
    return 1.0;
  }
  if (age_s < 0.50) {
    return std::clamp((0.50 - age_s) / 0.30, 0.0, 1.0);
  }
  return 0.0;
}

inline bool valid_return_policy(const std::string & policy)
{
  return policy == "after_drop" || policy == "manual_only";
}

inline bool drop_timed_out(bool payload_released, double elapsed_s, double timeout_s)
{
  return !payload_released && std::isfinite(elapsed_s) && elapsed_s >= timeout_s;
}

inline bool drop_response_is_current(
  std::uint64_t response_generation, std::uint64_t current_generation,
  bool in_drop_state, double elapsed_s, double timeout_s)
{
  return response_generation == current_generation && in_drop_state &&
         std::isfinite(elapsed_s) && elapsed_s < timeout_s;
}

}  // namespace d_task_follow_control
