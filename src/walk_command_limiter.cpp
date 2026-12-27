#include "task_planner/walk_command_limiter.hpp"

#include <cmath>

namespace task_planner
{

WalkCommandLimiter::WalkCommandLimiter(double max_translation_change_per_second, double max_yaw_change_per_second)
    : max_translation_change_per_second_(max_translation_change_per_second),
      max_yaw_change_per_second_(max_yaw_change_per_second)
{
}

void WalkCommandLimiter::reset()
{
    stop_translation();
    last_vyaw_ = 0.0;
}

void WalkCommandLimiter::stop_translation()
{
    last_vx_ = 0.0;
    last_vy_ = 0.0;
}

double WalkCommandLimiter::preview_yaw(double vyaw, double elapsed_seconds) const
{
    const double delta_vyaw = vyaw - last_vyaw_;
    const double max_yaw_change = max_yaw_change_per_second_ * elapsed_seconds;
    if (std::abs(delta_vyaw) > max_yaw_change)
    {
        return last_vyaw_ + std::copysign(max_yaw_change, delta_vyaw);
    }
    return vyaw;
}

LimitedWalkCommand WalkCommandLimiter::limit(double vx, double vy, double vyaw, double elapsed_seconds)
{
    LimitedWalkCommand out{vx, vy, vyaw};
    const double delta_vx = out.vx - last_vx_;
    const double delta_vy = out.vy - last_vy_;
    const double delta_speed = std::hypot(delta_vx, delta_vy);
    const double max_translation_change = max_translation_change_per_second_ * elapsed_seconds;
    if (delta_speed > max_translation_change && delta_speed > 0.0)
    {
        const double scale = max_translation_change / delta_speed;
        out.vx = last_vx_ + delta_vx * scale;
        out.vy = last_vy_ + delta_vy * scale;
    }

    out.vyaw = preview_yaw(out.vyaw, elapsed_seconds);
    last_vx_ = out.vx;
    last_vy_ = out.vy;
    last_vyaw_ = out.vyaw;
    return out;
}

} // namespace task_planner
