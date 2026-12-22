#include "task_planner/pass_receive_controller.hpp"

#include <cmath>

namespace task_planner
{

void PassReceiveController::reset()
{
    wait_started_at_ = -1.0;
    timed_out_ = false;
    target_frozen_ = false;
    ball_confirmed_ = false;
    target_x_ = 0.0;
    target_y_ = 0.0;
    target_theta_ = 0.0;
    candidate_x_ = 0.0;
    candidate_y_ = 0.0;
    candidate_theta_ = 0.0;
    stable_frames_ = 0;
}

void PassReceiveController::freeze_target()
{
    target_frozen_ = false;
    stable_frames_ = 0;
}

PassReceiveOutput PassReceiveController::update(const PassReceiveInput &in)
{
    PassReceiveOutput out;

    if (in.teammate_is_passing && in.valid_ball_position)
    {
        ball_confirmed_ = true;
    }
    if (in.pass_complete && wait_started_at_ < 0.0)
    {
        wait_started_at_ = in.now_seconds;
    }

    if (in.pass_complete && ball_confirmed_)
    {
        ball_confirmed_ = false;
        wait_started_at_ = -1.0;
        timed_out_ = false;
        target_frozen_ = false;
        stable_frames_ = 0;
        out.pass_received = true;
        out.timed_out = false;
        return out;
    }

    if (wait_started_at_ >= 0.0 && in.now_seconds - wait_started_at_ >= in.receive_timeout)
    {
        ball_confirmed_ = false;
        wait_started_at_ = -1.0;
        timed_out_ = true;
        target_frozen_ = false;
        stable_frames_ = 0;
        out.timed_out = true;
        return out;
    }

    if (in.teammate_is_passing && !target_frozen_ && in.receive_target_valid)
    {
        const bool finite_target =
            std::isfinite(in.receive_x) && std::isfinite(in.receive_y) && std::isfinite(in.receive_heading);
        const bool inside_field = finite_target && std::abs(in.receive_x) <= in.field_length * 0.5 &&
                                  std::abs(in.receive_y) <= in.field_width * 0.5;
        if (inside_field)
        {
            const double target_dx = in.receive_x - candidate_x_;
            const double target_dy = in.receive_y - candidate_y_;
            const bool same_target =
                stable_frames_ == 0 || std::hypot(target_dx, target_dy) <= in.target_stable_distance;
            if (same_target)
            {
                candidate_x_ = in.receive_x;
                candidate_y_ = in.receive_y;
                candidate_theta_ = in.receive_heading;
                stable_frames_++;
            }
            else
            {
                candidate_x_ = in.receive_x;
                candidate_y_ = in.receive_y;
                candidate_theta_ = in.receive_heading;
                stable_frames_ = 1;
            }
            if (in.pass_complete && stable_frames_ >= in.target_stable_frames)
            {
                target_x_ = candidate_x_;
                target_y_ = candidate_y_;
                target_theta_ = candidate_theta_;
                target_frozen_ = true;
            }
        }
        else
        {
            stable_frames_ = 0;
        }
    }

    const bool use_frozen_target = in.teammate_is_passing && target_frozen_;
    const bool receive_target_valid = use_frozen_target || in.receive_target_valid;
    const double receive_x = use_frozen_target ? target_x_ : in.receive_x;
    const double receive_y = use_frozen_target ? target_y_ : in.receive_y;
    const double receive_theta = use_frozen_target ? target_theta_ : in.receive_heading;
    if (receive_target_valid)
    {
        out.navigation_valid = true;
        out.navigation_x = receive_x;
        out.navigation_y = receive_y;
        out.navigation_theta = receive_theta;
        return out;
    }

    double fallback_x = 0.0;
    double fallback_y = 0.0;
    bool fallback_valid = false;
    if (in.valid_ball_position)
    {
        const double cos_theta = std::cos(in.robot_global_theta);
        const double sin_theta = std::sin(in.robot_global_theta);
        const double ball_dx = cos_theta * in.ball_rel_x - sin_theta * in.ball_rel_y;
        const double ball_dy = sin_theta * in.ball_rel_x + cos_theta * in.ball_rel_y;
        fallback_x = in.robot_global_x + ball_dx;
        fallback_y = in.robot_global_y + ball_dy;
        fallback_valid = std::isfinite(fallback_x) && std::isfinite(fallback_y);
    }
    else if (in.ball_available && std::isfinite(in.kick_origin_x) && std::isfinite(in.kick_origin_y))
    {
        fallback_x = in.kick_origin_x;
        fallback_y = in.kick_origin_y;
        fallback_valid = true;
    }
    else if (in.teammate_data_usable && in.teammate_ball_detected && std::isfinite(in.teammate_ball_global_x) &&
             std::isfinite(in.teammate_ball_global_y))
    {
        fallback_x = in.teammate_ball_global_x;
        fallback_y = in.teammate_ball_global_y;
        fallback_valid = true;
    }

    const double ball_dx = fallback_x - in.robot_global_x;
    const double ball_dy = fallback_y - in.robot_global_y;
    const double ball_distance = std::hypot(ball_dx, ball_dy);
    if (fallback_valid && in.valid_global_robot_pose && in.pass_count == 0 && ball_distance > in.approach_standoff)
    {
        const double heading = std::atan2(ball_dy, ball_dx);
        out.navigation_valid = true;
        out.navigation_x = fallback_x - in.approach_standoff * std::cos(heading);
        out.navigation_y = fallback_y - in.approach_standoff * std::sin(heading);
        out.navigation_theta = heading;
    }
    return out;
}

} // namespace task_planner
