#include <cmath>

#include "gtest/gtest.h"

#include "d_task_follow_control/follow_math.hpp"

using d_task_follow_control::body_to_enu;
using d_task_follow_control::drop_response_is_current;
using d_task_follow_control::drop_timed_out;
using d_task_follow_control::grid_velocity;
using d_task_follow_control::loss_velocity_scale;
using d_task_follow_control::valid_return_policy;

TEST(FollowMath, CenterGridStops)
{
  const auto command = grid_velocity(12, 0.10, 0.20, -1.0, 1.0);
  EXPECT_DOUBLE_EQ(command.forward, 0.0);
  EXPECT_DOUBLE_EQ(command.right, 0.0);
}

TEST(FollowMath, GridDirectionAndSpeedAreCorrect)
{
  const auto top = grid_velocity(7, 0.10, 0.20, -1.0, 1.0);
  EXPECT_NEAR(top.forward, 0.10, 1.0e-9);
  EXPECT_NEAR(top.right, 0.0, 1.0e-9);

  const auto far_right = grid_velocity(14, 0.10, 0.20, -1.0, 1.0);
  EXPECT_NEAR(far_right.forward, 0.0, 1.0e-9);
  EXPECT_NEAR(far_right.right, 0.20, 1.0e-9);
}

TEST(FollowMath, DiagonalMagnitudeIsCapped)
{
  const auto near = grid_velocity(6, 0.10, 0.20, -1.0, 1.0);
  EXPECT_NEAR(std::hypot(near.forward, near.right), 0.10, 1.0e-9);
  const auto far = grid_velocity(24, 0.10, 0.20, -1.0, 1.0);
  EXPECT_NEAR(std::hypot(far.forward, far.right), 0.20, 1.0e-9);
}

TEST(FollowMath, BodyVelocityUsesLockedYaw)
{
  constexpr double half_pi = 1.5707963267948966;
  const auto enu = body_to_enu({1.0, 0.5}, half_pi);
  EXPECT_NEAR(enu.east, 0.5, 1.0e-9);
  EXPECT_NEAR(enu.north, 1.0, 1.0e-9);
}

TEST(FollowMath, LossScaleImplementsRequiredStages)
{
  EXPECT_DOUBLE_EQ(loss_velocity_scale(0.10), 1.0);
  EXPECT_NEAR(loss_velocity_scale(0.35), 0.5, 1.0e-9);
  EXPECT_DOUBLE_EQ(loss_velocity_scale(0.50), 0.0);
  EXPECT_DOUBLE_EQ(loss_velocity_scale(2.0), 0.0);
}

TEST(FollowMath, ReturnPolicyValidationIsStrict)
{
  EXPECT_TRUE(valid_return_policy("after_drop"));
  EXPECT_TRUE(valid_return_policy("manual_only"));
  EXPECT_FALSE(valid_return_policy("after_return"));
}

TEST(FollowMath, DropTimeoutRequiresAnUnreleasedPayloadAndElapsedDeadline)
{
  EXPECT_FALSE(drop_timed_out(false, 2.99, 3.0));
  EXPECT_TRUE(drop_timed_out(false, 3.0, 3.0));
  EXPECT_TRUE(drop_timed_out(false, 4.0, 3.0));
  EXPECT_FALSE(drop_timed_out(true, 4.0, 3.0));
}

TEST(FollowMath, DropResponseMustBelongToTheCurrentUnexpiredDrop)
{
  EXPECT_TRUE(drop_response_is_current(4, 4, true, 2.99, 3.0));
  EXPECT_FALSE(drop_response_is_current(4, 4, true, 3.0, 3.0));
  EXPECT_FALSE(drop_response_is_current(3, 4, true, 1.0, 3.0));
  EXPECT_FALSE(drop_response_is_current(4, 4, false, 1.0, 3.0));
}
