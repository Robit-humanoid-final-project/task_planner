#pragma once

#include <vector>

#include "task_planner/receive_target_filter.hpp"

namespace task_planner
{

struct FieldPoint
{
    double x{0.0};
    double y{0.0};
};

inline constexpr double minimum_pass_handoff_distance = 0.7;

bool ball_far_from_kicker(double ball_x, double ball_y, double kicker_x, double kicker_y);

struct KickCoordinationInput
{
    int robot_id{1};
    int pass_count{0};

    bool ball_detected{false};
    double ball_x{0.0};
    double ball_y{0.0};
    double robot_x{0.0};
    double robot_y{0.0};
    double robot_theta{0.0};

    bool teammate_data_fresh{false};
    bool teammate_playing{false};
    bool teammate_penalty_recovery{false};
    bool allow_solo_kicker{false};
    bool robot_pass_alignment_active{false};
    bool teammate_pass_alignment_active{false};
    int teammate_robot_id{2};
    double teammate_robot_x{0.0};
    double teammate_robot_y{0.0};
    double teammate_robot_theta{0.0};
    bool teammate_ball_detected{false};
    double teammate_ball_x{0.0};
    double teammate_ball_y{0.0};

    double opponent_goal_x{4.5};
    double opponent_goal_y{0.0};
    double first_pass_goal_clearance{1.3};

    double receiver_distance{0.6};
    double receiver_front_offset{0.2};
    double receiver_lane_offset{0.5};
    double receiver_lane_switch_threshold{0.25};
    double receive_target_stable_distance{0.25};
    int receive_target_stable_frames{3};

    double field_length{9.0};
    double field_width{6.0};
    double obstacle_clearance{0.25};
    double approach_standoff{0.30};
    std::vector<FieldPoint> obstacles;
};

class KickCoordinator
{
  public:
    void reset()
    {
        locked_kicker_id_ = 0;
        last_pass_count_ = -1;
        receiver_uses_kicker_position_ = false;
        last_decision_ = {};
        receive_target_filter_.reset();
    }

    KickDecision decide(const KickCoordinationInput &in, double kick_distance);

  private:
    int locked_kicker_id_{0};
    int last_pass_count_{-1};
    bool receiver_uses_kicker_position_{false};
    KickDecision last_decision_;
    ReceiveTargetFilter receive_target_filter_;
};

} // namespace task_planner
