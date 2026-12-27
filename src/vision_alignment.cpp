#include "task_planner/vision_alignment.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace task_planner
{
namespace
{

double segment_distance(double x, double y, double end_x, double end_y, double obstacle_x, double obstacle_y)
{
    const double dx = end_x - x;
    const double dy = end_y - y;
    const double length_squared = dx * dx + dy * dy;
    const double t = length_squared > 0.0
                         ? std::clamp(((obstacle_x - x) * dx + (obstacle_y - y) * dy) / length_squared, 0.0, 1.0)
                         : 0.0;
    return std::hypot(obstacle_x - (x + t * dx), obstacle_y - (y + t * dy));
}

double path_projection(double x, double y, double end_x, double end_y, double obstacle_x, double obstacle_y)
{
    const double dx = end_x - x;
    const double dy = end_y - y;
    const double length_squared = dx * dx + dy * dy;
    return length_squared > 0.0 ? ((obstacle_x - x) * dx + (obstacle_y - y) * dy) / length_squared : 0.0;
}

bool path_clear(double x, double y, double end_x, double end_y, const std::vector<AlignObstacle> &obstacles,
                const ShootTargetParams &params)
{
    return std::all_of(obstacles.begin(), obstacles.end(), [&](const AlignObstacle &obstacle) {
        if (!std::isfinite(obstacle.x) || !std::isfinite(obstacle.y))
        {
            return true;
        }
        const double projection = path_projection(x, y, end_x, end_y, obstacle.x, obstacle.y);
        if (projection < 0.0)
        {
            return true;
        }
        const double near_ball = std::hypot(obstacle.x - x, obstacle.y - y) <= params.near_ball_distance;
        const double clearance = near_ball ? params.near_ball_clearance : params.obstacle_clearance;
        return segment_distance(x, y, end_x, end_y, obstacle.x, obstacle.y) >= clearance;
    });
}

} // namespace

ShootTarget choose_shoot_target(double ball_x, double ball_y, const std::vector<AlignObstacle> &obstacles,
                                const ShootTargetParams &params, bool has_previous_heading, double previous_heading)
{
    ShootTarget out;
    if (!std::isfinite(ball_x) || !std::isfinite(ball_y) || !std::isfinite(params.goal_x1) ||
        !std::isfinite(params.goal_x2) || !std::isfinite(params.goal_y) || !std::isfinite(params.goal_width) ||
        !std::isfinite(params.goal_margin) || !std::isfinite(params.obstacle_clearance) ||
        !std::isfinite(params.heading_hysteresis) || params.goal_x1 >= params.goal_x2 || params.goal_width <= 0.0 ||
        params.goal_margin < 0.0 || params.goal_width <= 2.0 * params.goal_margin || params.obstacle_clearance < 0.0 ||
        params.heading_hysteresis < 0.0 || !std::isfinite(params.near_ball_distance) ||
        params.near_ball_distance < 0.0 || !std::isfinite(params.near_ball_clearance) ||
        params.near_ball_clearance < 0.0)
    {
        return out;
    }
    const double goal_line = (params.goal_x1 + params.goal_x2) / 2.0;
    if (ball_x >= goal_line)
    {
        return out;
    }
    const double half_opening = params.goal_width / 2.0 - params.goal_margin;
    const double center_heading = std::atan2(params.goal_y - ball_y, goal_line - ball_x);
    const auto crossing = [&](double heading, double &y) {
        if (!std::isfinite(heading) || std::cos(heading) <= 1e-6)
        {
            return false;
        }
        y = ball_y + (goal_line - ball_x) * std::tan(heading);
        return std::isfinite(y) && std::abs(y - params.goal_y) <= half_opening + 1e-6;
    };
    const auto clear = [&](double y) { return path_clear(ball_x, ball_y, goal_line, y, obstacles, params); };
    double best_deviation = std::numeric_limits<double>::infinity();
    double best_aim_distance = std::numeric_limits<double>::infinity();
    double best_y = 0.0;
    double best_heading = 0.0;
    bool found = false;
    for (const double aim_x : {params.goal_x1, goal_line, params.goal_x2})
    {
        if (aim_x <= ball_x)
        {
            continue;
        }
        for (int i = -8; i <= 8; ++i)
        {
            const double aim_y = params.goal_y + half_opening * i / 8.0;
            const double heading = std::atan2(aim_y - ball_y, aim_x - ball_x);
            double y = 0.0;
            if (!crossing(heading, y) || !clear(y))
            {
                continue;
            }
            const double deviation = std::abs(std::remainder(heading - center_heading, 2.0 * std::acos(-1.0)));
            const double aim_distance = std::abs(aim_x - goal_line);
            if (!found || deviation < best_deviation - 1e-9 ||
                (std::abs(deviation - best_deviation) <= 1e-9 && aim_distance < best_aim_distance - 1e-9))
            {
                found = true;
                best_deviation = deviation;
                best_aim_distance = aim_distance;
                best_y = y;
                best_heading = heading;
            }
        }
    }
    if (!found)
    {
        return out;
    }
    double previous_y = 0.0;
    if (has_previous_heading && crossing(previous_heading, previous_y) && clear(previous_y) &&
        std::abs(std::remainder(previous_heading - center_heading, 2.0 * std::acos(-1.0))) <=
            best_deviation + params.heading_hysteresis)
    {
        return {true, goal_line, previous_y, previous_heading};
    }
    return {true, goal_line, best_y, best_heading};
}

ShootTarget choose_escape_target(double ball_x, double ball_y, double robot_heading,
                                 const std::vector<AlignObstacle> &obstacles, const ShootTargetParams &params,
                                 bool has_previous_heading, double previous_heading)
{
    ShootTarget out;
    if (!std::isfinite(ball_x) || !std::isfinite(ball_y) || !std::isfinite(robot_heading) ||
        !std::isfinite(params.escape_distance) || params.escape_distance <= 0.0 ||
        !std::isfinite(params.escape_field_margin) || params.escape_field_margin < 0.0 ||
        !std::isfinite(params.escape_robot_standoff) || params.escape_robot_standoff < 0.0 ||
        !std::isfinite(params.field_length) || !std::isfinite(params.field_width) ||
        params.field_length <= 2.0 * params.escape_field_margin ||
        params.field_width <= 2.0 * params.escape_field_margin || !std::isfinite(params.obstacle_clearance) ||
        params.obstacle_clearance < 0.0 || !std::isfinite(params.near_ball_distance) ||
        params.near_ball_distance < 0.0 || !std::isfinite(params.near_ball_clearance) ||
        params.near_ball_clearance < 0.0 || !std::isfinite(params.goal_x1) || !std::isfinite(params.goal_x2) ||
        !std::isfinite(params.goal_y) || params.goal_x1 >= params.goal_x2 ||
        std::abs(ball_x) > params.field_length / 2.0 || std::abs(ball_y) > params.field_width / 2.0)
    {
        return out;
    }

    const double goal_x = (params.goal_x1 + params.goal_x2) / 2.0;
    const double goal_heading = std::atan2(params.goal_y - ball_y, goal_x - ball_x);
    const double limit_x = params.field_length / 2.0 - params.escape_field_margin;
    const double limit_y = params.field_width / 2.0 - params.escape_field_margin;
    const auto inside = [&](double x, double y) { return std::abs(x) <= limit_x && std::abs(y) <= limit_y; };
    const auto safe = [&](double heading) {
        if (!std::isfinite(heading))
        {
            return false;
        }
        const double dx = std::cos(heading);
        const double dy = std::sin(heading);
        const double end_x = ball_x + params.escape_distance * dx;
        const double end_y = ball_y + params.escape_distance * dy;
        const double robot_x = ball_x - params.escape_robot_standoff * dx;
        const double robot_y = ball_y - params.escape_robot_standoff * dy;
        return inside(end_x, end_y) && inside(robot_x, robot_y) &&
               path_clear(ball_x, ball_y, end_x, end_y, obstacles, params);
    };
    const auto target = [&](double heading) {
        return ShootTarget{true, ball_x + params.escape_distance * std::cos(heading),
                           ball_y + params.escape_distance * std::sin(heading), heading};
    };
    if (has_previous_heading && safe(previous_heading))
    {
        return target(previous_heading);
    }

    double best_score = -std::numeric_limits<double>::infinity();
    for (int degrees = 0; degrees < 360; degrees += 15)
    {
        const double heading = degrees * std::acos(-1.0) / 180.0;
        if (!safe(heading))
        {
            continue;
        }
        const double score = std::cos(heading - goal_heading) + 0.25 * std::cos(heading - robot_heading);
        if (score > best_score + 1e-9)
        {
            best_score = score;
            out = target(heading);
        }
    }
    return out;
}

double apply_minimum_speed(double speed, double minimum_translation_speed)
{
    if (speed > 0.0 && speed < minimum_translation_speed)
    {
        return minimum_translation_speed;
    }
    if (speed < 0.0 && speed > -minimum_translation_speed)
    {
        return -minimum_translation_speed;
    }
    return speed;
}

VisionAlignment::VisionAlignment(const VisionAlignmentParams &params)
{
    if (!std::isfinite(params.align_exit_margin_x) || params.align_exit_margin_x < 0.0 ||
        !std::isfinite(params.align_exit_margin_y) || params.align_exit_margin_y < 0.0 ||
        !std::isfinite(params.align_exit_margin_yaw) || params.align_exit_margin_yaw < 0.0 ||
        !std::isfinite(params.translation_yaw_limit) || params.translation_yaw_limit <= 0.0 ||
        params.align_exit_frames <= 0 || !std::isfinite(params.obstacle_clearance) || params.obstacle_clearance < 0.0 ||
        !std::isfinite(params.obstacle_avoid_distance) || params.obstacle_avoid_distance < params.obstacle_clearance ||
        !std::isfinite(params.obstacle_ball_clearance) || params.obstacle_ball_clearance < 0.0 ||
        !std::isfinite(params.obstacle_kick_half_width) || params.obstacle_kick_half_width < 0.0 ||
        !std::isfinite(params.obstacle_kick_reach) || params.obstacle_kick_reach < 0.0 ||
        !std::isfinite(params.obstacle_avoid_speed) || params.obstacle_avoid_speed < 0.0)
    {
        throw std::invalid_argument(
            "vision alignment exit margins must be finite and non-negative, and exit frames positive");
    }

    left_kick_ = {params.left_kick_x, params.left_kick_y};
    right_kick_ = {params.right_kick_x, params.right_kick_y};
    foot_switch_hysteresis_ = params.foot_switch_hysteresis;
    tol_x_ = params.tol_x;
    tol_y_ = params.tol_y;
    tol_yaw_ = params.tol_yaw;
    align_exit_margin_x_ = params.align_exit_margin_x;
    align_exit_margin_y_ = params.align_exit_margin_y;
    align_exit_margin_yaw_ = params.align_exit_margin_yaw;
    align_exit_frames_ = params.align_exit_frames;
    kp_x_ = params.kp_x;
    kp_y_ = params.kp_y;
    kp_yaw_ = params.kp_yaw;
    max_vx_ = params.max_vx;
    max_vy_ = params.max_vy;
    max_vyaw_ = params.max_vyaw;
    yaw_align_threshold_ = params.yaw_align_threshold;
    translation_yaw_limit_ = params.translation_yaw_limit;
    yaw_center_x_ = params.yaw_center_x;
    yaw_center_y_ = params.yaw_center_y;
    yaw_center_tol_x_ = params.yaw_center_tol_x;
    yaw_center_tol_y_ = params.yaw_center_tol_y;
    yaw_center_exit_margin_ = params.yaw_center_exit_margin;
    minimum_translation_speed_ = params.minimum_translation_speed;
    camera_edge_recovery_speed_ = params.camera_edge_recovery_speed;
    obstacle_clearance_ = params.obstacle_clearance;
    obstacle_avoid_distance_ = params.obstacle_avoid_distance;
    obstacle_ball_clearance_ = params.obstacle_ball_clearance;
    obstacle_kick_half_width_ = params.obstacle_kick_half_width;
    obstacle_kick_reach_ = params.obstacle_kick_reach;
    obstacle_avoid_speed_ = params.obstacle_avoid_speed;
}

void VisionAlignment::reset()
{
    selected_foot_ = KickFoot::NONE;
    yaw_centered_ = false;
    clear_alignment();
}

void VisionAlignment::clear_alignment()
{
    aligned_ = false;
    aligned_foot_ = KickFoot::NONE;
    align_exit_count_ = 0;
}

AlignOutput VisionAlignment::compute(const AlignInput &in)
{
    AlignOutput out;
    out.foot = selectFoot(in.ball_y);
    const FootOffset &target = (out.foot == KickFoot::LEFT) ? left_kick_ : right_kick_;

    const double err_x = in.ball_x - target.x;
    const double err_y = in.ball_y - target.y;

    const bool x_ok = err_x >= 0.0 && err_x <= tol_x_;
    const bool y_ok = std::abs(err_y) <= tol_y_;
    const bool yaw_ok = std::abs(in.yaw_err) <= tol_yaw_;
    const bool within_tolerance = x_ok && y_ok && yaw_ok;
    const bool x_retained = err_x >= -align_exit_margin_x_ && err_x <= tol_x_ + align_exit_margin_x_;
    const bool y_retained = std::abs(err_y) <= tol_y_ + align_exit_margin_y_;
    const bool yaw_retained = std::abs(in.yaw_err) <= tol_yaw_ + align_exit_margin_yaw_;
    out.within_exit_tolerance = x_retained && y_retained && yaw_retained;
    if (aligned_ && aligned_foot_ != out.foot)
    {
        clear_alignment();
    }
    if (within_tolerance)
    {
        aligned_ = true;
        aligned_foot_ = out.foot;
        align_exit_count_ = 0;
    }
    else if (aligned_)
    {
        if (out.within_exit_tolerance)
        {
            align_exit_count_ = 0;
        }
        else if (++align_exit_count_ >= align_exit_frames_)
        {
            clear_alignment();
        }
    }

    const double center_err_x = in.ball_x - yaw_center_x_;
    const double center_err_y = in.ball_y - yaw_center_y_;
    const bool center_x_ok = std::abs(center_err_x) <= yaw_center_tol_x_;
    const bool center_y_ok = std::abs(center_err_y) <= yaw_center_tol_y_;

    if (center_x_ok && center_y_ok)
    {
        yaw_centered_ = true;
    }
    else if (std::abs(center_err_x) > yaw_center_tol_x_ + yaw_center_exit_margin_ ||
             std::abs(center_err_y) > yaw_center_tol_y_ + yaw_center_exit_margin_)
    {
        yaw_centered_ = false;
    }

    if (aligned_)
    {
        // 히스테리시스 내에서 aligned = true
        out.is_aligned = true;
        avoid_obstacles(in, out);
        if (within_tolerance && out.is_aligned)
        {
            for (const auto &obstacle : in.obstacles)
            {
                if (std::isfinite(obstacle.x) && std::isfinite(obstacle.y) && obstacle.x >= 0.0 &&
                    obstacle.x <= std::max(obstacle_kick_reach_, in.ball_x + obstacle_ball_clearance_) &&
                    std::abs(obstacle.y - target.y) <= obstacle_kick_half_width_)
                {
                    clear_alignment();
                    out.is_aligned = false;
                    out.within_exit_tolerance = false;
                    out.obstacle_blocked = true;
                    break;
                }
            }
        }
        return out;
    }

    if (!yaw_ok && std::abs(in.yaw_err) > yaw_align_threshold_)
    {
        const double raw_vx = center_x_ok ? 0.0 : kp_x_ * center_err_x;
        const double raw_vy = center_y_ok ? 0.0 : kp_y_ * center_err_y;
        out.vx = std::clamp(apply_minimum_speed(raw_vx, minimum_translation_speed_), -max_vx_, max_vx_);
        out.vy = std::clamp(apply_minimum_speed(raw_vy, minimum_translation_speed_), -max_vy_, max_vy_);
        if (yaw_centered_ || in.escape_alignment)
        {
            out.vyaw = std::clamp(kp_yaw_ * in.yaw_err, -max_vyaw_, max_vyaw_);
        }
    }
    else if (!within_tolerance)
    {
        const double raw_vx = x_ok ? 0.0 : (kp_x_ * err_x);
        const double raw_vy = y_ok ? 0.0 : (kp_y_ * err_y);
        const double raw_vyaw = yaw_ok ? 0.0 : (kp_yaw_ * in.yaw_err);
        // clamp(v, min, max): min <= v <= max 범위 제한
        out.vx = apply_minimum_speed(std::clamp(raw_vx, -max_vx_, max_vx_), minimum_translation_speed_);
        out.vy = apply_minimum_speed(std::clamp(raw_vy, -max_vy_, max_vy_), minimum_translation_speed_);
        const double final_yaw_limit = std::min(max_vyaw_, translation_yaw_limit_);
        out.vyaw = std::clamp(raw_vyaw, -final_yaw_limit, final_yaw_limit);
    }

    avoid_obstacles(in, out);
    return out;
}

void VisionAlignment::avoid_obstacles(const AlignInput &in, AlignOutput &out)
{
    double avoid_x = 0.0;
    double avoid_y = 0.0;
    bool close = false;
    bool moving_toward = false;
    for (const auto &obstacle : in.obstacles)
    {
        if (!std::isfinite(obstacle.x) || !std::isfinite(obstacle.y))
        {
            continue;
        }
        const double distance = std::hypot(obstacle.x, obstacle.y);
        if (distance <= 1e-6)
        {
            clear_alignment();
            out.is_aligned = false;
            out.within_exit_tolerance = false;
            out.obstacle_blocked = true;
            out.vx = 0.0;
            out.vy = 0.0;
            out.vyaw = 0.0;
            return;
        }
        if (distance >= obstacle_avoid_distance_)
        {
            continue;
        }
        const double ux = obstacle.x / distance;
        const double uy = obstacle.y / distance;
        const double toward = out.vx * ux + out.vy * uy;
        if (distance < obstacle_clearance_)
        {
            close = true;
            avoid_x -= ux;
            avoid_y -= uy;
        }
        else if (toward > 0.0)
        {
            moving_toward = true;
            out.vx -= toward * ux;
            out.vy -= toward * uy;
            const double side =
                std::abs(uy) > 1e-6 ? (uy > 0.0 ? -1.0 : 1.0) : (out.vy != 0.0 ? (out.vy > 0.0 ? 1.0 : -1.0) : -1.0);
            avoid_x -= side * uy;
            avoid_y += side * ux;
        }
    }
    if (!close && !moving_toward)
    {
        return;
    }
    clear_alignment();
    out.is_aligned = false;
    out.within_exit_tolerance = false;
    if (!in.escape_alignment)
    {
        out.vyaw = 0.0;
    }
    const double magnitude = std::hypot(avoid_x, avoid_y);
    if (magnitude <= 1e-6)
    {
        out.vx = 0.0;
        out.vy = 0.0;
        out.obstacle_blocked = close;
        return;
    }
    out.obstacle_avoidance = true;
    if (close)
    {
        out.vx = 0.0;
        out.vy = 0.0;
    }
    out.vx += obstacle_avoid_speed_ * avoid_x / magnitude;
    out.vy += obstacle_avoid_speed_ * avoid_y / magnitude;
    out.vx = std::clamp(out.vx, -max_vx_, max_vx_);
    out.vy = std::clamp(out.vy, -max_vy_, max_vy_);
}

AlignOutput VisionAlignment::recover_from_camera_edge(const BallCameraEdges &edges) const
{
    AlignOutput out;
    const double direction_x = edges.top == edges.bottom ? 0.0 : (edges.top ? 1.0 : -1.0);
    const double direction_y = edges.left == edges.right ? 0.0 : (edges.left ? 1.0 : -1.0);
    const double direction_magnitude = std::hypot(direction_x, direction_y);

    // 공이 중앙 쪽으로 오도록
    if (direction_magnitude > 0.0)
    {
        out.vx = camera_edge_recovery_speed_ * direction_x / direction_magnitude;
        out.vy = camera_edge_recovery_speed_ * direction_y / direction_magnitude;
    }
    return out;
}

KickFoot VisionAlignment::selectFoot(double ball_y)
{
    // 찰 발 선택
    if (selected_foot_ == KickFoot::NONE)
    {
        selected_foot_ = (ball_y >= 0.0) ? KickFoot::LEFT : KickFoot::RIGHT;
        return selected_foot_;
    }

    // 발이 정해진 상태에서는 임계값 이상 넘어갈 때만 전환
    if (selected_foot_ == KickFoot::LEFT && ball_y < -foot_switch_hysteresis_)
    {
        selected_foot_ = KickFoot::RIGHT;
    }
    else if (selected_foot_ == KickFoot::RIGHT && ball_y > foot_switch_hysteresis_)
    {
        selected_foot_ = KickFoot::LEFT;
    }

    return selected_foot_;
}

} // namespace task_planner