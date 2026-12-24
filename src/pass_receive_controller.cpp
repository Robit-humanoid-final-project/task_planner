#include "task_planner/pass_receive_controller.hpp"

#include <cmath>

#include "task_planner/kick_coordinator.hpp"

namespace task_planner
{

bool valid_shared_ball_position(bool teammate_data_usable, bool teammate_ball_detected, double x, double y,
                                double teammate_robot_x, double teammate_robot_y, double field_length,
                                double field_width)
{
    return teammate_data_usable && teammate_ball_detected && std::isfinite(x) && std::isfinite(y) &&
           std::abs(x) <= field_length * 0.5 && std::abs(y) <= field_width * 0.5 &&
           ball_far_from_kicker(x, y, teammate_robot_x, teammate_robot_y);
}

bool ball_approach_target(double ball_x, double ball_y, double robot_x, double robot_y, double standoff,
                          double &target_x, double &target_y, double &heading)
{
    const double dx = ball_x - robot_x;
    const double dy = ball_y - robot_y;
    const double distance = std::hypot(dx, dy);
    if (!std::isfinite(distance) || distance <= standoff)
    {
        return false;
    }
    heading = std::atan2(dy, dx);
    target_x = ball_x - standoff * std::cos(heading);
    target_y = ball_y - standoff * std::sin(heading);
    return true;
}

bool heading_to_point(double robot_x, double robot_y, double x, double y, double &heading)
{
    if (!std::isfinite(robot_x) || !std::isfinite(robot_y) || !std::isfinite(x) || !std::isfinite(y))
    {
        return false;
    }
    const double dx = x - robot_x;
    const double dy = y - robot_y;
    if (!std::isfinite(dx) || !std::isfinite(dy) || std::hypot(dx, dy) <= 1e-6)
    {
        return false;
    }
    heading = std::atan2(dy, dx);
    return true;
}

bool receiver_target_heading(const KickDecision &target, double robot_x, double robot_y, double &heading)
{
    if (target.pass_landing_valid &&
        heading_to_point(robot_x, robot_y, target.pass_landing_x, target.pass_landing_y, heading))
    {
        return true;
    }
    if (heading_to_point(robot_x, robot_y, target.kick_origin_x, target.kick_origin_y, heading))
    {
        return true;
    }
    if (std::isfinite(target.receive_heading))
    {
        heading = target.receive_heading;
        return true;
    }
    return false;
}

void PassReceiveController::reset()
{
    timed_out_ = false;
    pass_attempt_seen_ = false;
    fallback_kick_started_at_ = -1.0;
    passing_started_at_ = -1.0;
    fallback_wait_seen_ = false;
    shared_ball_observed_ = false;
    shared_ball_x_ = 0.0;
    shared_ball_y_ = 0.0;

    target_filter_.reset();
}

void PassReceiveController::freeze_target()
{
    target_filter_.freeze();
}

PassReceiveOutput PassReceiveController::update(const PassReceiveInput &in)
{
    PassReceiveOutput out;

    const bool teammate_ball_valid = valid_shared_ball_position(
        in.teammate_data_usable, in.teammate_ball_detected, in.teammate_ball_global_x, in.teammate_ball_global_y,
        in.teammate_robot_global_x, in.teammate_robot_global_y, in.field_length, in.field_width);
    if (!in.teammate_is_passing)
    {
        if (pass_attempt_seen_ && in.teammate_data_usable && in.pass_count == 0 && in.teammate_pass_count == 0)
        {
            timed_out_ = true;
            out.timed_out = true;
            return out;
        }
        passing_started_at_ = -1.0;
        fallback_kick_started_at_ = -1.0;
        fallback_wait_seen_ = false;
    }
    else if (passing_started_at_ < 0.0)
    {
        passing_started_at_ = in.now_seconds;
        fallback_kick_started_at_ = in.pass_complete ? in.now_seconds : in.now_seconds + in.kick_delay_seconds;
    }
    if (in.teammate_is_passing && in.pass_complete && !fallback_wait_seen_)
    {
        fallback_wait_seen_ = true;
        if (fallback_kick_started_at_ < 0.0 || in.now_seconds < fallback_kick_started_at_)
        {
            fallback_kick_started_at_ = in.now_seconds;
        }
    }

    double kick_elapsed = -1.0;
    if (in.teammate_is_passing && std::isfinite(in.teammate_pass_kick_elapsed) && in.teammate_pass_kick_elapsed >= 0.0)
    {
        kick_elapsed = in.teammate_pass_kick_elapsed;
    }
    else if (in.teammate_is_passing && fallback_kick_started_at_ >= 0.0 && in.now_seconds >= fallback_kick_started_at_)
    {
        kick_elapsed = in.now_seconds - fallback_kick_started_at_;
    }
    const bool kick_announced =
        in.teammate_is_passing && (in.teammate_pass_count > 0 || kick_elapsed >= 0.0 || in.pass_complete);
    if (kick_announced)
    {
        pass_attempt_seen_ = true;
    }
    const bool pass_active = kick_announced || in.pass_complete || shared_ball_observed_ ||
                             (in.teammate_data_usable && in.teammate_pass_count > 0);
    const bool confirmed = in.pass_count > 0 || in.teammate_pass_count > 0;
    const bool within_deadline = kick_elapsed >= 0.0 && kick_elapsed < in.receive_timeout;
    if ((kick_announced || in.pass_complete || (in.teammate_data_usable && in.teammate_pass_count > 0)) &&
        teammate_ball_valid)
    {
        shared_ball_observed_ = true;
        shared_ball_x_ = in.teammate_ball_global_x;
        shared_ball_y_ = in.teammate_ball_global_y;
    }
    const bool shared_ball_near =
        shared_ball_observed_ && in.valid_global_robot_pose &&
        std::hypot(shared_ball_x_ - in.robot_global_x, shared_ball_y_ - in.robot_global_y) <= in.nav_pos_tolerance;
    if (pass_active && in.valid_ball_position && in.local_ball_detected && (confirmed || within_deadline))
    {
        shared_ball_observed_ = false;
        timed_out_ = false;
        target_filter_.reset();
        out.pass_received = true;
        out.pass_confirmed = true;
        return out;
    }

    if (teammate_ball_valid && kick_announced && !confirmed && within_deadline)
    {
        out.pass_confirmed = true;
    }
    if (pass_active && !confirmed && !out.pass_confirmed && kick_elapsed >= in.receive_timeout && kick_elapsed >= 0.0)
    {
        shared_ball_observed_ = false;
        timed_out_ = true;
        out.timed_out = true;
        return out;
    }

    if (shared_ball_observed_ && in.valid_global_robot_pose)
    {
        if (shared_ball_near)
        {
            out.search = true;
        }
        else if (ball_approach_target(shared_ball_x_, shared_ball_y_, in.robot_global_x, in.robot_global_y, 0.0,
                                      out.navigation_x, out.navigation_y, out.navigation_theta))
        {
            out.navigation_valid = true;
        }
        else
        {
            out.search = true;
        }
        return out;
    }

    if (in.receive_target_valid)
    {
        const bool finite_target =
            std::isfinite(in.receive_x) && std::isfinite(in.receive_y) && std::isfinite(in.receive_heading);
        const bool inside_field = finite_target && std::abs(in.receive_x) <= in.field_length * 0.5 &&
                                  std::abs(in.receive_y) <= in.field_width * 0.5;
        if (inside_field)
        {
            KickDecision target;
            target.receive_target_valid = true;
            target.receive_x = in.receive_x;
            target.receive_y = in.receive_y;
            target.receive_heading = in.receive_heading;
            target.kick_origin_x = in.kick_origin_x;
            target.kick_origin_y = in.kick_origin_y;
            target.pass_heading = in.pass_heading;
            target.pass_landing_valid = in.pass_landing_valid;
            target.pass_landing_x = in.pass_landing_x;
            target.pass_landing_y = in.pass_landing_y;
            target_filter_.update(target, in.target_stable_distance, in.target_stable_frames, in.robot_global_x,
                                  in.robot_global_y, in.receive_target_stabilized);
        }
        else
        {
            target_filter_.update({}, in.target_stable_distance, in.target_stable_frames, in.robot_global_x,
                                  in.robot_global_y);
        }
    }
    else
    {
        target_filter_.update({}, in.target_stable_distance, in.target_stable_frames, in.robot_global_x,
                              in.robot_global_y);
    }

    if (in.teammate_is_passing && in.pass_complete)
    {
        target_filter_.freeze();
    }

    if (target_filter_.valid())
    {
        out.navigation_valid = true;
        out.navigation_x = target_filter_.target().receive_x;
        out.navigation_y = target_filter_.target().receive_y;
        receiver_target_heading(target_filter_.target(), in.robot_global_x, in.robot_global_y,
                                out.navigation_theta);
        return out;
    }

    double fallback_x = 0.0;
    double fallback_y = 0.0;
    bool fallback_valid = false;
    if (in.valid_ball_position && in.local_ball_detected)
    {
        const double cos_theta = std::cos(in.robot_global_theta);
        const double sin_theta = std::sin(in.robot_global_theta);
        const double ball_dx = cos_theta * in.ball_rel_x - sin_theta * in.ball_rel_y;
        const double ball_dy = sin_theta * in.ball_rel_x + cos_theta * in.ball_rel_y;
        fallback_x = in.robot_global_x + ball_dx;
        fallback_y = in.robot_global_y + ball_dy;
        fallback_valid = std::isfinite(fallback_x) && std::isfinite(fallback_y);
    }
    else if (teammate_ball_valid)
    {
        fallback_x = in.teammate_ball_global_x;
        fallback_y = in.teammate_ball_global_y;
        fallback_valid = true;
    }
    else if (!pass_active && in.ball_available && std::isfinite(in.kick_origin_x) && std::isfinite(in.kick_origin_y))
    {
        fallback_x = in.kick_origin_x;
        fallback_y = in.kick_origin_y;
        fallback_valid = true;
    }

    if (fallback_valid && in.valid_global_robot_pose && in.pass_count == 0 &&
        ball_approach_target(fallback_x, fallback_y, in.robot_global_x, in.robot_global_y, in.approach_standoff,
                             out.navigation_x, out.navigation_y, out.navigation_theta))
    {
        out.navigation_valid = true;
    }
    out.search = pass_active && !out.navigation_valid;
    return out;
}

} // namespace task_planner
