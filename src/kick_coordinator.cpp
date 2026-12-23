#include "task_planner/kick_coordinator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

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
bool choose_receiver_position(const KickCoordinationInput &in, const FieldPoint &ball, const FieldPoint &landing,
                              double pass_heading, double current_receiver_x, double current_receiver_y,
                              int preferred_lane_side, FieldPoint &receiver_position, int &chosen_lane_side)
{
    const double receiver_goal_heading = std::atan2(in.opponent_goal_y - landing.y, in.opponent_goal_x - landing.x);
    const double goal_forward_x = std::cos(receiver_goal_heading);
    const double goal_forward_y = std::sin(receiver_goal_heading);
    const double pass_normal_x = -std::sin(pass_heading);
    const double pass_normal_y = std::cos(pass_heading);
    bool found_minus = false;
    bool found_plus = false;
    double minus_distance = std::numeric_limits<double>::infinity();
    double plus_distance = std::numeric_limits<double>::infinity();
    FieldPoint minus_position;
    FieldPoint plus_position;

    for (const int side : {-1, 1})
    {
        const FieldPoint candidate{
            landing.x - in.receiver_front_offset * goal_forward_x + side * in.receiver_lane_offset * pass_normal_x,
            landing.y - in.receiver_front_offset * goal_forward_y + side * in.receiver_lane_offset * pass_normal_y};
        const double candidate_goal_heading =
            std::atan2(in.opponent_goal_y - candidate.y, in.opponent_goal_x - candidate.x);
        const double front_projection = (landing.x - candidate.x) * std::cos(candidate_goal_heading) +
                                        (landing.y - candidate.y) * std::sin(candidate_goal_heading);
        const double lane_distance = distance_to_segment(candidate, ball, landing);
        const double receiver_distance = std::hypot(candidate.x - current_receiver_x, candidate.y - current_receiver_y);
        if (front_projection <= 0.0 || lane_distance + 1e-6 < in.receiver_lane_offset || !inside_field(candidate, in) ||
            !clear_of_obstacles(candidate, candidate, in))
        {
            continue;
        }

        if (side < 0)
        {
            found_minus = true;
            minus_distance = receiver_distance;
            minus_position = candidate;
        }
        else
        {
            found_plus = true;
            plus_distance = receiver_distance;
            plus_position = candidate;
        }
    }

    if (preferred_lane_side == 0)
    {
        if (found_minus && (!found_plus || minus_distance <= plus_distance))
        {
            chosen_lane_side = -1;
            receiver_position = minus_position;
        }
        else if (found_plus)
        {
            chosen_lane_side = 1;
            receiver_position = plus_position;
        }
        else
        {
            chosen_lane_side = 0;
            return false;
        }
        return true;
    }

    const bool preferred_minus = preferred_lane_side < 0;
    const bool preferred_found = preferred_minus ? found_minus : found_plus;
    const bool alternate_found = preferred_minus ? found_plus : found_minus;
    const double preferred_distance = preferred_minus ? minus_distance : plus_distance;
    const double alternate_distance = preferred_minus ? plus_distance : minus_distance;
    const bool switch_lane =
        alternate_found && (!preferred_found || alternate_distance + in.receiver_lane_switch_threshold < preferred_distance);
    if (switch_lane)
    {
        chosen_lane_side = preferred_minus ? 1 : -1;
        receiver_position = preferred_minus ? plus_position : minus_position;
    }
    else if (preferred_found)
    {
        chosen_lane_side = preferred_lane_side;
        receiver_position = preferred_minus ? minus_position : plus_position;
    }
    else if (alternate_found)
    {
        chosen_lane_side = preferred_minus ? 1 : -1;
        receiver_position = preferred_minus ? plus_position : minus_position;
    }
    else
    {
        chosen_lane_side = 0;
        return false;
    }
    return true;
}
// 패스 목표 탐색
bool choose_pass_target(const KickCoordinationInput &in, double receiver_x, double receiver_y, double ball_x,
                        double ball_y, double kick_distance, int preferred_lane_side, int &chosen_lane_side,
                        double &heading, double &target_x, double &target_y)
{
    if (!std::isfinite(ball_x) || !std::isfinite(ball_y) || !std::isfinite(kick_distance) ||
        !std::isfinite(in.opponent_goal_x) || !std::isfinite(in.opponent_goal_y) || !std::isfinite(in.field_length) ||
        !std::isfinite(in.field_width) || !std::isfinite(in.obstacle_clearance) ||
        !std::isfinite(in.approach_standoff) || !std::isfinite(in.first_pass_goal_clearance) ||
        !std::isfinite(receiver_x) || !std::isfinite(receiver_y) || !std::isfinite(in.teammate_robot_x) ||
        !std::isfinite(in.teammate_robot_y) || !std::isfinite(in.receiver_front_offset) ||
        !std::isfinite(in.receiver_lane_offset) || in.field_length <= 0.0 || in.field_width <= 0.0 ||
        !std::isfinite(in.receiver_lane_switch_threshold) || in.receiver_lane_switch_threshold < 0.0 ||
        in.obstacle_clearance < 0.0 || in.approach_standoff < 0.0 || in.first_pass_goal_clearance < 0.0 ||
        in.receiver_front_offset < 0.0 || in.receiver_lane_offset < 0.0)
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
    const bool first_pass_receiver_near_goal =
        in.pass_count == 0 &&
        std::hypot(receiver_x - in.opponent_goal_x, receiver_y - in.opponent_goal_y) <= in.first_pass_goal_clearance;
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
            const FieldPoint landing{ball_x + kick_distance * std::cos(candidate_heading),
                                     ball_y + kick_distance * std::sin(candidate_heading)};
            FieldPoint receiver_position;
            int candidate_lane_side = 0;
            const double forward_progress =
                (landing.x - ball_x) * (goal_dx / goal_distance) + (landing.y - ball_y) * (goal_dy / goal_distance);
            if ((forward ? forward_progress <= 0.0 : forward_progress >= 0.0) ||
                !safe_pass_lane(ball, landing, approach, in) ||
                !choose_receiver_position(in, ball, landing, candidate_heading, receiver_x, receiver_y,
                                          preferred_lane_side, receiver_position, candidate_lane_side))
            {
                continue;
            }

            const double progress = forward ? forward_progress : -forward_progress;
            const double receiver_distance =
                std::hypot(receiver_position.x - receiver_x, receiver_position.y - receiver_y);
            if (!found_target || progress > best_progress + 1e-6 ||
                (std::abs(progress - best_progress) <= 1e-6 && receiver_distance < best_receiver_distance))
            {
                found_target = true;
                best_progress = progress;
                best_receiver_distance = receiver_distance;
                heading = candidate_heading;
                target_x = receiver_position.x;
                target_y = receiver_position.y;
                chosen_lane_side = candidate_lane_side;
            }
        }

        return found_target;
    };

    const auto find_side_target = [&]() {
        double best_receiver_distance = std::numeric_limits<double>::infinity();
        bool found_target = false;
        const double half_turn = std::acos(-1.0) / 2.0;
        for (const int side : {-1, 1})
        {
            for (int offset_degrees = -10; offset_degrees <= 10; offset_degrees += 5)
            {
                const double candidate_heading =
                    goal_heading + side * (half_turn + offset_degrees * radians_per_degree);
                const FieldPoint approach{ball_x - in.approach_standoff * std::cos(candidate_heading),
                                          ball_y - in.approach_standoff * std::sin(candidate_heading)};
                const FieldPoint landing{ball_x + kick_distance * std::cos(candidate_heading),
                                         ball_y + kick_distance * std::sin(candidate_heading)};
                FieldPoint receiver_position;
                int candidate_lane_side = 0;
                if (!safe_pass_lane(ball, landing, approach, in) ||
                    !choose_receiver_position(in, ball, landing, candidate_heading, receiver_x, receiver_y,
                                              preferred_lane_side, receiver_position, candidate_lane_side))
                {
                    continue;
                }

                const double receiver_distance =
                    std::hypot(receiver_position.x - receiver_x, receiver_position.y - receiver_y);
                if (!found_target || receiver_distance < best_receiver_distance)
                {
                    found_target = true;
                    best_receiver_distance = receiver_distance;
                    heading = candidate_heading;
                    target_x = receiver_position.x;
                    target_y = receiver_position.y;
                    chosen_lane_side = candidate_lane_side;
                }
            }
        }

        return found_target;
    };

    if (first_pass_receiver_near_goal)
    {
        // Avoid a goalward first pass near goal; prefer a side lane, then a backward lane.
        return find_side_target() || find_target(false);
    }

    if (find_target(true))
    {
        return true;
    }

    return find_target(false);
}

bool valid_goal_pass_configuration(const KickCoordinationInput &in, const KickDecision &decision, double kick_distance)
{
    return std::isfinite(decision.kick_origin_x) && std::isfinite(decision.kick_origin_y) &&
           std::isfinite(kick_distance) && kick_distance > 0.0 && std::isfinite(in.opponent_goal_x) &&
           std::isfinite(in.opponent_goal_y) && std::isfinite(in.field_length) && std::isfinite(in.field_width) &&
           in.field_length > 0.0 && in.field_width > 0.0 && std::isfinite(in.obstacle_clearance) &&
           in.obstacle_clearance >= 0.0 && std::isfinite(in.approach_standoff) && in.approach_standoff >= 0.0 &&
           std::isfinite(in.receiver_front_offset) && in.receiver_front_offset >= 0.0 &&
           std::isfinite(in.receiver_lane_offset) && in.receiver_lane_offset >= 0.0;
}

void estimate_ball_position(const KickCoordinationInput &in, bool local_ball_available, bool teammate_ball_available,
                            double &ball_x, double &ball_y)
{
    ball_x = local_ball_available ? in.ball_x : in.teammate_ball_x;
    ball_y = local_ball_available ? in.ball_y : in.teammate_ball_y;
    if (local_ball_available && teammate_ball_available)
    {
        ball_x = (in.ball_x + in.teammate_ball_x) / 2.0;
        ball_y = (in.ball_y + in.teammate_ball_y) / 2.0;
    }
}

void update_locked_kicker(int &locked_kicker_id, int &last_pass_count, const KickCoordinationInput &in)
{
    if (last_pass_count < 0)
    {
        last_pass_count = in.pass_count;
    }
    else if (in.pass_count != last_pass_count)
    {
        if (in.pass_count > last_pass_count && locked_kicker_id != 0)
        {
            const int pass_count_delta = in.pass_count - last_pass_count;
            if (pass_count_delta % 2 != 0)
            {
                if (locked_kicker_id == in.robot_id)
                {
                    locked_kicker_id = in.teammate_robot_id;
                }
                else if (locked_kicker_id == in.teammate_robot_id)
                {
                    locked_kicker_id = in.robot_id;
                }
                else
                {
                    locked_kicker_id = 0;
                }
            }
        }
        else
        {
            locked_kicker_id = 0;
        }
        last_pass_count = in.pass_count;
    }
}

void choose_locked_kicker(int &locked_kicker_id, const KickCoordinationInput &in, bool teammate_available,
                          double estimated_ball_x, double estimated_ball_y)
{
    if (locked_kicker_id == in.robot_id || locked_kicker_id == in.teammate_robot_id)
    {
        return;
    }
    if (!teammate_available)
    {
        locked_kicker_id = in.robot_id;
        return;
    }

    const double local_distance = std::hypot(estimated_ball_x - in.robot_x, estimated_ball_y - in.robot_y);
    const double teammate_distance =
        std::hypot(estimated_ball_x - in.teammate_robot_x, estimated_ball_y - in.teammate_robot_y);
    if (std::abs(local_distance - teammate_distance) <= 0.2)
    {
        locked_kicker_id = std::min(in.robot_id, in.teammate_robot_id);
    }
    else
    {
        locked_kicker_id = local_distance < teammate_distance ? in.robot_id : in.teammate_robot_id;
    }
}

} // namespace

KickDecision KickCoordinator::decide(const KickCoordinationInput &in, double kick_distance)
{
    KickDecision out;
    const bool teammate_available = in.teammate_data_fresh && in.teammate_playing;
    const bool local_ball_available = in.ball_detected;
    const bool teammate_ball_available = teammate_available && in.teammate_ball_detected;

    if (last_pass_count_ >= 0 && in.pass_count != last_pass_count_)
    {
        receiver_lane_side_ = 0;
    }
    update_locked_kicker(locked_kicker_id_, last_pass_count_, in);

    if (!local_ball_available && !teammate_ball_available)
    {
        return out;
    }

    double estimated_ball_x = 0.0;
    double estimated_ball_y = 0.0;
    estimate_ball_position(in, local_ball_available, teammate_ball_available, estimated_ball_x, estimated_ball_y);
    choose_locked_kicker(locked_kicker_id_, in, teammate_available, estimated_ball_x, estimated_ball_y);

    out.ball_available = true;
    out.kicker_id = locked_kicker_id_;
    out.is_kicker = in.robot_id == out.kicker_id;
    if (out.kicker_id == in.robot_id && local_ball_available)
    {
        out.kick_origin_x = in.ball_x;
        out.kick_origin_y = in.ball_y;
    }
    else if (out.kicker_id == in.teammate_robot_id && teammate_ball_available)
    {
        out.kick_origin_x = in.teammate_ball_x;
        out.kick_origin_y = in.teammate_ball_y;
    }
    else
    {
        out.kick_origin_x = estimated_ball_x;
        out.kick_origin_y = estimated_ball_y;
    }

    const double receiver_x = out.is_kicker ? in.teammate_robot_x : in.robot_x;
    const double receiver_y = out.is_kicker ? in.teammate_robot_y : in.robot_y;
    if (teammate_available)
    {
        out.receive_target_valid = choose_pass_target(in, receiver_x, receiver_y, out.kick_origin_x, out.kick_origin_y,
                                                      kick_distance, receiver_lane_side_, receiver_lane_side_,
                                                      out.pass_heading, out.receive_x, out.receive_y);
    }
    const bool first_pass_receiver_near_goal =
        teammate_available && in.pass_count == 0 && std::isfinite(in.first_pass_goal_clearance) &&
        in.first_pass_goal_clearance >= 0.0 && std::isfinite(receiver_x) && std::isfinite(receiver_y) &&
        std::hypot(receiver_x - in.opponent_goal_x, receiver_y - in.opponent_goal_y) <= in.first_pass_goal_clearance;
    if (!out.receive_target_valid && !first_pass_receiver_near_goal && out.ball_available &&
        valid_goal_pass_configuration(in, out, kick_distance))
    {
        const double goal_dx = in.opponent_goal_x - out.kick_origin_x;
        const double goal_dy = in.opponent_goal_y - out.kick_origin_y;
        const double goal_distance = std::hypot(goal_dx, goal_dy);
        if (goal_distance > 1e-6)
        {
            const double heading = std::atan2(goal_dy, goal_dx);
            const FieldPoint ball{out.kick_origin_x, out.kick_origin_y};
            const FieldPoint landing{ball.x + kick_distance * std::cos(heading),
                                     ball.y + kick_distance * std::sin(heading)};
            const FieldPoint approach{ball.x - in.approach_standoff * std::cos(heading),
                                      ball.y - in.approach_standoff * std::sin(heading)};
            FieldPoint receiver_position;
            int chosen_lane_side = receiver_lane_side_;
            if (safe_pass_lane(ball, landing, approach, in) &&
                choose_receiver_position(in, ball, landing, heading, receiver_x, receiver_y, receiver_lane_side_,
                                         receiver_position, chosen_lane_side))
            {
                out.receive_target_valid = true;
                out.pass_heading = heading;
                out.receive_x = receiver_position.x;
                out.receive_y = receiver_position.y;
                receiver_lane_side_ = chosen_lane_side;
            }
        }
    }
    return out;
}

} // namespace task_planner
