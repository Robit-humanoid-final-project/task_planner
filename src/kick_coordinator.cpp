#include "task_planner/kick_coordinator.hpp"

#include <algorithm>
#include <cmath>

namespace task_planner
{
namespace
{
// 점과 선분 사이 최단 거리
double distance_to_segment(const FieldPoint &point, const FieldPoint &start, const FieldPoint &end)
{
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double length_squared = dx * dx + dy * dy;
    const double projection =
        length_squared > 0.0
            ? std::clamp(((point.x - start.x) * dx + (point.y - start.y) * dy) / length_squared, 0.0, 1.0)
            : 0.0;
    const double closest_x = start.x + projection * dx;
    const double closest_y = start.y + projection * dy;
    return std::hypot(point.x - closest_x, point.y - closest_y);
}
// 경기장(안전마진 포함) 내 좌표인지 여부
bool inside_field(const FieldPoint &point, const KickCoordinationInput &in)
{
    const double half_length = in.field_length / 2.0 - in.obstacle_clearance;
    const double half_width = in.field_width / 2.0 - in.obstacle_clearance;
    return half_length > 0.0 && half_width > 0.0 && std::abs(point.x) <= half_length && std::abs(point.y) <= half_width;
}
// 경로에 장애물이 있는지 없는지 여부
bool clear_of_obstacles(const FieldPoint &start, const FieldPoint &end, const KickCoordinationInput &in)
{
    return std::all_of(in.obstacles.begin(), in.obstacles.end(), [&](const FieldPoint &obstacle) {
        return distance_to_segment(obstacle, start, end) >= in.obstacle_clearance;
    });
}
bool safe_pass_lane(const FieldPoint &ball, const FieldPoint &target, const FieldPoint &approach,
                    const KickCoordinationInput &in)
{
    return inside_field(target, in) && inside_field(approach, in) && clear_of_obstacles(ball, target, in) &&
           clear_of_obstacles(approach, approach, in);
}
// 패스 목표 탐색
bool choose_pass_target(const KickCoordinationInput &in, double receiver_x, double receiver_y, double ball_x,
                        double ball_y, double kick_distance, double &heading, double &target_x, double &target_y)
{
    if (!std::isfinite(ball_x) || !std::isfinite(ball_y) || !std::isfinite(kick_distance) ||
        !std::isfinite(in.opponent_goal_x) || !std::isfinite(in.opponent_goal_y) || !std::isfinite(in.field_length) ||
        !std::isfinite(in.field_width) || !std::isfinite(in.obstacle_clearance) ||
        !std::isfinite(in.approach_standoff) || !std::isfinite(receiver_x) || !std::isfinite(receiver_y) ||
        !std::isfinite(in.teammate_robot_x) ||
        !std::isfinite(in.teammate_robot_y) || in.field_length <= 0.0 || in.field_width <= 0.0 ||
        in.obstacle_clearance < 0.0 || in.approach_standoff < 0.0)
    {
        return false;
    }

    const double goal_dx = in.opponent_goal_x - ball_x;
    const double goal_dy = in.opponent_goal_y - ball_y;
    const double goal_distance = std::hypot(goal_dx, goal_dy);
    if (goal_distance <= 1e-6 || kick_distance <= 0.0)
    {
        return false;
    } // --- 유효성 검사

    const double goal_heading = std::atan2(goal_dy, goal_dx);
    const FieldPoint ball{ball_x, ball_y};
    const double radians_per_degree = std::acos(-1.0) / 180.0;
    const auto find_target = [&](bool forward) {
        double best_progress = -1.0;
        double best_receiver_distance = 0.0;
        bool found_target = false;
        const double base_heading = goal_heading + (forward ? 0.0 : std::acos(-1.0));
        for (int offset_degrees = -85; offset_degrees <= 85; offset_degrees += 5)
        {
            const double candidate_heading = base_heading + offset_degrees * radians_per_degree;
            const FieldPoint approach{ball_x - in.approach_standoff * std::cos(candidate_heading),
                                      ball_y - in.approach_standoff * std::sin(candidate_heading)};
            const FieldPoint target{ball_x + kick_distance * std::cos(candidate_heading),
                                    ball_y + kick_distance * std::sin(candidate_heading)};
            const double forward_progress =
                (target.x - ball_x) * (goal_dx / goal_distance) + (target.y - ball_y) * (goal_dy / goal_distance);
            const double receiver_distance = std::hypot(target.x - receiver_x, target.y - receiver_y);
            if ((forward ? forward_progress <= 0.0 : forward_progress >= 0.0) ||
                !safe_pass_lane(ball, target, approach, in))
            {
                continue;
            }

            const double progress = forward ? forward_progress : -forward_progress;
            if (!found_target || progress > best_progress + 1e-6 ||
                (std::abs(progress - best_progress) <= 1e-6 && receiver_distance < best_receiver_distance))
            {
                found_target = true;
                best_progress = progress;
                best_receiver_distance = receiver_distance;
                heading = candidate_heading;
                target_x = target.x;
                target_y = target.y;
            }
        }

        return found_target;
    };

    // 전방 패스 불가능한 경우 후방 패스
    if (find_target(true))
    {
        return true;
    }

    return find_target(false);
}

} // namespace

KickDecision KickCoordinator::decide(const KickCoordinationInput &in, double kick_distance)
{
    KickDecision out;
    const bool teammate_available = in.teammate_data_fresh && in.teammate_playing;
    const bool local_ball_available = in.ball_detected;
    const bool teammate_ball_available = teammate_available && in.teammate_ball_detected;
    if (!local_ball_available && !teammate_ball_available)
    {
        return out;
    }

    out.ball_available = true;
    // 공 좌표 추정
    if (local_ball_available && teammate_ball_available)
    {
        out.kick_origin_x = (in.ball_x + in.teammate_ball_x) / 2.0;
        out.kick_origin_y = (in.ball_y + in.teammate_ball_y) / 2.0;
    }
    else if (local_ball_available)
    {
        out.kick_origin_x = in.ball_x;
        out.kick_origin_y = in.ball_y;
    }
    else
    {
        out.kick_origin_x = in.teammate_ball_x;
        out.kick_origin_y = in.teammate_ball_y;
    }

    // 로봇과 공 사이 거리를 비교하여 가까운 로봇이 kicker가 되도록 함
    if (!teammate_available)
    {
        out.kicker_id = in.robot_id;
    }
    else
    {
        const double local_distance = std::hypot(out.kick_origin_x - in.robot_x, out.kick_origin_y - in.robot_y);
        const double teammate_distance =
            std::hypot(out.kick_origin_x - in.teammate_robot_x, out.kick_origin_y - in.teammate_robot_y);
        const double distance_delta = local_distance - teammate_distance;
        if (std::abs(distance_delta) <= 0.2) // 거리가 비슷한 경우 id가 낮은(1번) 로봇이 kicker
        {
            out.kicker_id = std::min(in.robot_id, in.teammate_robot_id);
        }
        else
        {
            out.kicker_id = distance_delta < 0.0 ? in.robot_id : in.teammate_robot_id;
        }

        if (last_kicker_id_ == in.robot_id || last_kicker_id_ == in.teammate_robot_id)
        {
            const double previous_distance = last_kicker_id_ == in.robot_id ? local_distance : teammate_distance;
            const double alternative_distance = last_kicker_id_ == in.robot_id ? teammate_distance : local_distance;
            if (previous_distance - alternative_distance <= in.kicker_switch_hysteresis)
            {
                out.kicker_id = last_kicker_id_;
            }
        }
    }

    last_kicker_id_ = out.kicker_id;
    out.is_kicker = in.robot_id == out.kicker_id;
    if (teammate_available)
    {
        const double receiver_x = out.is_kicker ? in.teammate_robot_x : in.robot_x;
        const double receiver_y = out.is_kicker ? in.teammate_robot_y : in.robot_y;
        out.receive_target_valid = choose_pass_target(in, receiver_x, receiver_y, out.kick_origin_x, out.kick_origin_y,
                                                      kick_distance, out.pass_heading, out.receive_x, out.receive_y);
    }
    if (!out.receive_target_valid && out.ball_available && std::isfinite(out.kick_origin_x) &&
        std::isfinite(out.kick_origin_y) && std::isfinite(kick_distance) && kick_distance > 0.0 &&
        std::isfinite(in.opponent_goal_x) && std::isfinite(in.opponent_goal_y) &&
        std::isfinite(in.field_length) && std::isfinite(in.field_width) && in.field_length > 0.0 &&
        in.field_width > 0.0 && std::isfinite(in.obstacle_clearance) && in.obstacle_clearance >= 0.0 &&
        std::isfinite(in.approach_standoff) && in.approach_standoff >= 0.0)
    {
        const double goal_dx = in.opponent_goal_x - out.kick_origin_x;
        const double goal_dy = in.opponent_goal_y - out.kick_origin_y;
        const double goal_distance = std::hypot(goal_dx, goal_dy);
        if (goal_distance > 1e-6)
        {
            const double heading = std::atan2(goal_dy, goal_dx);
            const FieldPoint ball{out.kick_origin_x, out.kick_origin_y};
            const FieldPoint target{ball.x + kick_distance * std::cos(heading),
                                    ball.y + kick_distance * std::sin(heading)};
            const FieldPoint approach{ball.x - in.approach_standoff * std::cos(heading),
                                      ball.y - in.approach_standoff * std::sin(heading)};
            if (safe_pass_lane(ball, target, approach, in))
            {
                out.receive_target_valid = true;
                out.pass_heading = heading;
                out.receive_x = target.x;
                out.receive_y = target.y;
            }
        }
    }
    return out;
}

} // namespace task_planner
