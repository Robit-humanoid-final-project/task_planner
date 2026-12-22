#include "task_planner/ball_search_controller.hpp"

#include <cmath>

namespace task_planner
{

void BallSearchController::reset()
{
    accumulated_rotation_ = 0.0;
    last_theta_ = 0.0;
    theta_initialized_ = false;
    kick_camera_active_ = false;
}

BallSearchOutput BallSearchController::update(const BallSearchInput &in)
{
    BallSearchOutput out;
    out.kick_camera_active = kick_camera_active_;
    if (!std::isfinite(in.robot_theta))
    {
        theta_initialized_ = false;
        return out;
    }

    if (!theta_initialized_)
    {
        last_theta_ = in.robot_theta;
        theta_initialized_ = true;
        return out;
    }

    const double full_turn = 2.0 * std::acos(-1.0);
    const double yaw_delta = std::remainder(in.robot_theta - last_theta_, full_turn);
    accumulated_rotation_ = std::max(0.0, accumulated_rotation_ + yaw_delta);
    last_theta_ = in.robot_theta;

    if (accumulated_rotation_ >= full_turn)
    {
        accumulated_rotation_ = 0.0;
        kick_camera_active_ = !kick_camera_active_;
        out.full_turn = true;
        out.kick_camera_active = kick_camera_active_;
    }
    return out;
}

} // namespace task_planner
