#include "task_planner/kick_coordinator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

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

bool pass_geometry(const FieldPoint &reference, const FieldPoint &ball, double kick_distance, double candidate_heading,
                   const KickCoordinationInput &in, FieldPoint &landing, FieldPoint &approach, double &pass_heading)
{
    landing = {reference.x + kick_distance * std::cos(candidate_heading),
               reference.y + kick_distance * std::sin(candidate_heading)};
    const double dx = landing.x - ball.x;
    const double dy = landing.y - ball.y;
    const double distance = std::hypot(dx, dy);
    if (!std::isfinite(distance) || distance <= 1e-6)
    {
        return false;
    }
    pass_heading = std::atan2(dy, dx);
    approach = {ball.x - in.approach_standoff * std::cos(pass_heading),
                ball.y - in.approach_standoff * std::sin(pass_heading)};
    return safe_pass_lane(ball, landing, approach, in);
}

bool choose_receiver_position(const KickCoordinationInput &in, const FieldPoint &landing, double pass_heading,
                              double current_receiver_x, double current_receiver_y, FieldPoint &receiver_position)
{
    const double pi = std::acos(-1.0);
    const double radius = in.receiver_distance;
    const double lane = in.receiver_lane_offset;
    if (!std::isfinite(radius) || radius <= 0.0 || !std::isfinite(lane) || lane < 0.0 || lane > radius)
    {
        return false;
    }

    const FieldPoint receiver{current_receiver_x, current_receiver_y};
    const double to_receiver = std::atan2(receiver.y - landing.y, receiver.x - landing.x);
    std::vector<double> angles{to_receiver};
    std::vector<FieldPoint> points;

    const double half_length = in.field_length / 2.0 - in.obstacle_clearance;
    const double half_width = in.field_width / 2.0 - in.obstacle_clearance;
    const auto add_circle_intersections = [&](double x, double y, double other_radius) {
        const double dx = x - landing.x;
        const double dy = y - landing.y;
        const double distance = std::hypot(dx, dy);
        if (distance == 0.0 || distance > radius + other_radius || distance < std::abs(radius - other_radius))
        {
            return;
        }
        const double center_angle = std::atan2(dy, dx);
        const double offset = std::acos(std::clamp(
            (radius * radius + distance * distance - other_radius * other_radius) / (2.0 * radius * distance), -1.0,
            1.0));
        angles.push_back(center_angle - offset);
        angles.push_back(center_angle + offset);
    };
    for (const double x : {-half_length, half_length})
    {
        const double dx = x - landing.x;
        if (std::abs(dx) <= radius)
        {
            const double angle = std::acos(std::clamp(dx / radius, -1.0, 1.0));
            angles.push_back(angle);
            angles.push_back(-angle);
            const double dy = std::sqrt(radius * radius - dx * dx);
            points.push_back({x, landing.y - dy});
            points.push_back({x, landing.y + dy});
        }
    }
    for (const double y : {-half_width, half_width})
    {
        const double dy = y - landing.y;
        if (std::abs(dy) <= radius)
        {
            const double angle = std::asin(std::clamp(dy / radius, -1.0, 1.0));
            angles.push_back(angle);
            angles.push_back(pi - angle);
            const double dx = std::sqrt(radius * radius - dy * dy);
            points.push_back({landing.x - dx, y});
            points.push_back({landing.x + dx, y});
        }
    }
    for (const auto &obstacle : in.obstacles)
    {
        add_circle_intersections(obstacle.x, obstacle.y, in.obstacle_clearance);
        const double dx = obstacle.x - receiver.x;
        const double dy = obstacle.y - receiver.y;
        const double distance = std::hypot(dx, dy);
        if (distance <= in.obstacle_clearance)
        {
            continue;
        }
        const double direction = std::atan2(dy, dx);
        const double tangent = std::acos(std::clamp(in.obstacle_clearance / distance, 0.0, 1.0));
        for (const double angle : {direction - tangent, direction + tangent})
        {
            const double ux = std::cos(angle);
            const double uy = std::sin(angle);
            const double lx = landing.x - receiver.x;
            const double ly = landing.y - receiver.y;
            const double projection = lx * ux + ly * uy;
            const double discriminant = radius * radius - lx * lx - ly * ly + projection * projection;
            if (discriminant < 0.0)
            {
                continue;
            }
            for (const double offset : {-std::sqrt(discriminant), std::sqrt(discriminant)})
            {
                const double x = receiver.x + (projection + offset) * ux - landing.x;
                const double y = receiver.y + (projection + offset) * uy - landing.y;
                angles.push_back(std::atan2(y, x));
            }
        }
    }
    for (int i = 0; i < 360; ++i)
    {
        angles.push_back(i * pi / 180.0);
    }

    double best_distance = std::numeric_limits<double>::infinity();
    const double pass_sin = std::sin(pass_heading);
    const double pass_cos = std::cos(pass_heading);
    const auto consider = [&](const FieldPoint &candidate, bool lane_boundary = false) {
        const double lane_distance =
            std::abs(-(candidate.x - landing.x) * pass_sin + (candidate.y - landing.y) * pass_cos);
        if ((!lane_boundary && lane_distance < lane) || lane_distance == 0.0 || !inside_field(candidate, in) ||
            !clear_of_obstacles(candidate, candidate, in) || !clear_of_obstacles(receiver, candidate, in))
        {
            return;
        }
        const double distance = std::hypot(candidate.x - receiver.x, candidate.y - receiver.y);
        if (distance < best_distance)
        {
            best_distance = distance;
            receiver_position = candidate;
        }
    };
    const double along_lane = std::sqrt(radius * radius - lane * lane);
    for (const double side : {-1.0, 1.0})
    {
        for (const double direction : {-1.0, 1.0})
        {
            const FieldPoint candidate{landing.x + direction * along_lane * pass_cos - side * lane * pass_sin,
                                       landing.y + direction * along_lane * pass_sin + side * lane * pass_cos};
            consider(candidate, lane > 0.0);
        }
    }
    for (const auto &point : points)
    {
        consider(point);
    }
    for (const double angle : angles)
    {
        consider({landing.x + radius * std::cos(angle), landing.y + radius * std::sin(angle)});
    }
    return std::isfinite(best_distance);
}

// 패스 목표 탐색
bool choose_pass_target(const KickCoordinationInput &in, double receiver_x, double receiver_y, const FieldPoint &reference,
                        const FieldPoint &ball, double kick_distance, double &heading, double &target_x,
                        double &target_y, FieldPoint &landing)
{
    if (!std::isfinite(reference.x) || !std::isfinite(reference.y) || !std::isfinite(ball.x) || !std::isfinite(ball.y) ||
        !std::isfinite(kick_distance) || !std::isfinite(in.opponent_goal_x) || !std::isfinite(in.opponent_goal_y) ||
        !std::isfinite(in.field_length) || !std::isfinite(in.field_width) || !std::isfinite(in.obstacle_clearance) ||
        !std::isfinite(in.approach_standoff) || !std::isfinite(in.first_pass_goal_clearance) ||
        !std::isfinite(receiver_x) || !std::isfinite(receiver_y) || !std::isfinite(in.receiver_distance) ||
        !std::isfinite(in.receiver_lane_offset) || in.field_length <= 0.0 || in.field_width <= 0.0 ||
        in.receiver_distance <= 0.0 || in.receiver_lane_offset > in.receiver_distance || in.obstacle_clearance < 0.0 ||
        in.approach_standoff < 0.0 || in.first_pass_goal_clearance < 0.0 || in.receiver_lane_offset < 0.0)
    {
        return false;
    }

    const double goal_dx = in.opponent_goal_x - reference.x;
    const double goal_dy = in.opponent_goal_y - reference.y;
    const double goal_distance = std::hypot(goal_dx, goal_dy);
    if (goal_distance <= 1e-6 || kick_distance <= 0.0)
    {
        return false;
    } // --- 유효성 검사

    const double goal_heading = std::atan2(goal_dy, goal_dx);
    const bool first_pass_receiver_near_goal =
        in.pass_count == 0 &&
        std::hypot(receiver_x - in.opponent_goal_x, receiver_y - in.opponent_goal_y) <= in.first_pass_goal_clearance;
    const double radians_per_degree = std::acos(-1.0) / 180.0;
    const auto find_target = [&](bool forward) {
        double best_progress = -1.0;
        double best_receiver_distance = 0.0;
        bool found_target = false;
        const double base_heading = goal_heading + (forward ? 0.0 : std::acos(-1.0));
        for (int offset_degrees = -85; offset_degrees <= 85; offset_degrees += 5)
        {
            const double candidate_heading = base_heading + offset_degrees * radians_per_degree;
            FieldPoint candidate_landing;
            FieldPoint approach;
            double candidate_pass_heading = 0.0;
            FieldPoint receiver_position;
            const double forward_progress = kick_distance * std::cos(candidate_heading - goal_heading);
            if ((forward ? forward_progress <= 0.0 : forward_progress >= 0.0) ||
                !pass_geometry(reference, ball, kick_distance, candidate_heading, in, candidate_landing, approach,
                               candidate_pass_heading) ||
                !choose_receiver_position(in, candidate_landing, candidate_pass_heading, receiver_x, receiver_y,
                                          receiver_position))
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
                heading = candidate_pass_heading;
                target_x = receiver_position.x;
                target_y = receiver_position.y;
                landing = candidate_landing;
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
                FieldPoint candidate_landing;
                FieldPoint approach;
                double candidate_pass_heading = 0.0;
                FieldPoint receiver_position;
                if (!pass_geometry(reference, ball, kick_distance, candidate_heading, in, candidate_landing, approach,
                                   candidate_pass_heading) ||
                    !choose_receiver_position(in, candidate_landing, candidate_pass_heading, receiver_x, receiver_y,
                                              receiver_position))
                {
                    continue;
                }

                const double receiver_distance =
                    std::hypot(receiver_position.x - receiver_x, receiver_position.y - receiver_y);
                if (!found_target || receiver_distance < best_receiver_distance)
                {
                    found_target = true;
                    best_receiver_distance = receiver_distance;
                    heading = candidate_pass_heading;
                    target_x = receiver_position.x;
                    target_y = receiver_position.y;
                    landing = candidate_landing;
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

bool valid_goal_pass_configuration(const KickCoordinationInput &in, const KickDecision &decision,
                                   const FieldPoint &reference, double kick_distance)
{
    return std::isfinite(reference.x) && std::isfinite(reference.y) && std::isfinite(decision.kick_origin_x) &&
           std::isfinite(decision.kick_origin_y) && std::isfinite(kick_distance) && kick_distance > 0.0 &&
           std::isfinite(in.opponent_goal_x) && std::isfinite(in.opponent_goal_y) && std::isfinite(in.field_length) &&
           std::isfinite(in.field_width) && in.field_length > 0.0 && in.field_width > 0.0 &&
           std::isfinite(in.obstacle_clearance) && in.obstacle_clearance >= 0.0 &&
           std::isfinite(in.approach_standoff) && in.approach_standoff >= 0.0 && std::isfinite(in.receiver_distance) &&
           in.receiver_distance > 0.0 && std::isfinite(in.receiver_lane_offset) && in.receiver_lane_offset >= 0.0 &&
           in.receiver_lane_offset <= in.receiver_distance;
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
        if (in.allow_solo_kicker)
        {
            locked_kicker_id = in.robot_id;
        }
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

bool ball_far_from_kicker(double ball_x, double ball_y, double kicker_x, double kicker_y)
{
    const double distance = std::hypot(ball_x - kicker_x, ball_y - kicker_y);
    return std::isfinite(distance) && distance >= minimum_pass_handoff_distance - 1e-6;
}

KickDecision KickCoordinator::decide(const KickCoordinationInput &in, double kick_distance)
{
    KickDecision out;
    const bool teammate_ball_available =
        in.teammate_data_fresh &&
        in.teammate_ball_detected &&
        std::isfinite(in.teammate_ball_x) &&
        std::isfinite(in.teammate_ball_y) &&
        !in.teammate_penalty_recovery;
    const bool teammate_available =
        in.teammate_data_fresh &&
        (in.teammate_playing || teammate_ball_available);
    const bool local_ball_available = in.ball_detected;

    const int previous_pass_count = last_pass_count_;
    update_locked_kicker(locked_kicker_id_, last_pass_count_, in);
    if (in.teammate_penalty_recovery && (locked_kicker_id_ == 0 || locked_kicker_id_ == in.teammate_robot_id))
    {
        locked_kicker_id_ = in.robot_id;
        last_decision_ = {};
        receive_target_filter_.reset();
    }
    if (previous_pass_count >= 0 && in.pass_count < previous_pass_count)
    {
        last_decision_ = {};
        receive_target_filter_.reset();
    }

    if (!local_ball_available && !teammate_ball_available)
    {
        receive_target_filter_.update({}, in.receive_target_stable_distance, in.receive_target_stable_frames,
                                      in.robot_x, in.robot_y);
        if (last_decision_.receive_target_valid && locked_kicker_id_ != 0)
        {
            out = last_decision_;
            out.ball_available = false;
        }
        out.kicker_id = locked_kicker_id_;
        out.is_kicker = out.kicker_id != 0 && in.robot_id == out.kicker_id;
        return out;
    }
    if (previous_pass_count >= 0 && previous_pass_count != in.pass_count)
    {
        last_decision_ = {};
        receive_target_filter_.reset();
    }

    double estimated_ball_x = 0.0;
    double estimated_ball_y = 0.0;
    estimate_ball_position(in, local_ball_available, teammate_ball_available, estimated_ball_x, estimated_ball_y);
    choose_locked_kicker(locked_kicker_id_, in, teammate_available, estimated_ball_x, estimated_ball_y);

    out.ball_available = true;
    out.kicker_id = locked_kicker_id_;
    out.is_kicker = out.kicker_id != 0 && in.robot_id == out.kicker_id;
    if (out.kicker_id == 0)
    {
        receiver_uses_kicker_position_ = false;
        return out;
    }
    if (last_decision_.kicker_id != 0 && last_decision_.kicker_id != out.kicker_id)
    {
        last_decision_ = {};
        receive_target_filter_.reset();
    }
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

    const FieldPoint kicker =
        out.is_kicker ? FieldPoint{in.robot_x, in.robot_y} : FieldPoint{in.teammate_robot_x, in.teammate_robot_y};
    const double receiver_x = out.is_kicker ? in.teammate_robot_x : in.robot_x;
    const double receiver_y = out.is_kicker ? in.teammate_robot_y : in.robot_y;
    const FieldPoint ball{out.kick_origin_x, out.kick_origin_y};
    const bool use_kicker_position = out.is_kicker ? in.robot_pass_alignment_active
                                                   : in.teammate_pass_alignment_active;
    if (receiver_uses_kicker_position_ != use_kicker_position)
    {
        receiver_uses_kicker_position_ = use_kicker_position;
    }
    const FieldPoint reference = use_kicker_position ? kicker : ball;
    FieldPoint landing;
    if (teammate_available && !in.teammate_penalty_recovery)
    {
        out.receive_target_valid = choose_pass_target(in, receiver_x, receiver_y, reference, ball, kick_distance,
                                                      out.pass_heading, out.receive_x, out.receive_y, landing);
    }
    const bool first_pass_receiver_near_goal =
        teammate_available && in.pass_count == 0 && std::isfinite(in.first_pass_goal_clearance) &&
        in.first_pass_goal_clearance >= 0.0 && std::isfinite(receiver_x) && std::isfinite(receiver_y) &&
        std::hypot(receiver_x - in.opponent_goal_x, receiver_y - in.opponent_goal_y) <= in.first_pass_goal_clearance;
    if (!out.receive_target_valid && !first_pass_receiver_near_goal && !in.teammate_penalty_recovery &&
        out.ball_available && valid_goal_pass_configuration(in, out, reference, kick_distance))
    {
        const double goal_dx = in.opponent_goal_x - reference.x;
        const double goal_dy = in.opponent_goal_y - reference.y;
        const double goal_distance = std::hypot(goal_dx, goal_dy);
        if (goal_distance > 1e-6)
        {
            const double heading = std::atan2(goal_dy, goal_dx);
            FieldPoint approach;
            double pass_heading = 0.0;
            FieldPoint receiver_position;
            if (pass_geometry(reference, ball, kick_distance, heading, in, landing, approach, pass_heading) &&
                choose_receiver_position(in, landing, pass_heading, receiver_x, receiver_y, receiver_position))
            {
                out.receive_target_valid = true;
                out.pass_heading = pass_heading;
                out.receive_x = receiver_position.x;
                out.receive_y = receiver_position.y;
            }
        }
    }
    if (out.receive_target_valid && std::isfinite(out.pass_heading))
    {
        out.pass_landing_x = landing.x;
        out.pass_landing_y = landing.y;
        out.pass_landing_valid = std::isfinite(out.pass_landing_x) && std::isfinite(out.pass_landing_y);
        if (out.pass_landing_valid)
        {
            out.receive_heading = std::atan2(out.pass_landing_y - out.receive_y, out.pass_landing_x - out.receive_x);
        }
    }
    if (out.receive_target_valid)
    {
        receive_target_filter_.update(out, in.receive_target_stable_distance, in.receive_target_stable_frames,
                                      receiver_x, receiver_y);
        const KickDecision &target = receive_target_filter_.target();
        out.receive_x = target.receive_x;
        out.receive_y = target.receive_y;
        out.receive_heading = target.receive_heading;
        out.pass_heading = target.pass_heading;
        out.pass_landing_valid = target.pass_landing_valid;
        if (out.pass_landing_valid)
        {
            out.pass_landing_x = target.pass_landing_x;
            out.pass_landing_y = target.pass_landing_y;
            out.pass_heading =
                std::atan2(out.pass_landing_y - out.kick_origin_y, out.pass_landing_x - out.kick_origin_x);
            out.receive_heading = std::atan2(out.pass_landing_y - out.receive_y, out.pass_landing_x - out.receive_x);
        }
        last_decision_ = out;
    }
    return out;
}

} // namespace task_planner
