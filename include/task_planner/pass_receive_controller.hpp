#pragma once

#include "task_planner/kick_coordinator.hpp"

namespace task_planner
{

struct PassReceiveInput
{
    double now_seconds{0.0};
    bool teammate_is_passing{false};
    bool pass_complete{false};
    bool valid_ball_position{false};
    bool local_ball_detected{false};
    bool valid_global_robot_pose{false};
    bool local_ball_far_from_kicker{false};
    bool nav_arrived{false};

    double ball_rel_x{0.0};
    double ball_rel_y{0.0};
    double robot_global_x{0.0};
    double robot_global_y{0.0};
    double robot_global_theta{0.0};

    bool ball_available{false};
    double kick_origin_x{0.0};
    double kick_origin_y{0.0};

    bool teammate_data_usable{false};
    bool teammate_ball_detected{false};
    double teammate_ball_global_x{0.0};
    double teammate_ball_global_y{0.0};
    double teammate_robot_global_x{0.0};
    double teammate_robot_global_y{0.0};
    int teammate_pass_count{0};
    double teammate_pass_kick_elapsed{-1.0};

    int pass_count{0};
    bool receive_target_valid{false};
    double receive_x{0.0};
    double receive_y{0.0};
    double receive_heading{0.0};

    double receive_timeout{5.0};
    double kick_delay_seconds{2.0};
    double approach_standoff{0.30};
    double nav_pos_tolerance{0.15};
    double field_length{9.0};
    double field_width{6.0};

    double target_stable_distance{0.25};
    int target_stable_frames{3};
};

struct PassReceiveOutput
{
    bool pass_received{false};
    bool pass_confirmed{false};
    bool timed_out{false};
    bool search{false};

    bool navigation_valid{false};
    double navigation_x{0.0};
    double navigation_y{0.0};
    double navigation_theta{0.0};
};

bool valid_shared_ball_position(bool teammate_data_usable, bool teammate_ball_detected, double x, double y,
                                double teammate_robot_x, double teammate_robot_y, double field_length,
                                double field_width);

bool ball_approach_target(double ball_x, double ball_y, double robot_x, double robot_y, double standoff,
                          double &target_x, double &target_y, double &heading);

class PassReceiveController
{
  public:
    void reset();
    void freeze_target();
    PassReceiveOutput update(const PassReceiveInput &in);

    void clear_timed_out()
    {
        timed_out_ = false;
    }
    bool is_timed_out() const
    {
        return timed_out_;
    }
    bool has_shared_ball() const
    {
        return shared_ball_observed_;
    }
    bool has_pass_attempt() const
    {
        return pass_attempt_seen_;
    }

  private:
    bool timed_out_{false};
    bool pass_attempt_seen_{false};
    double fallback_kick_started_at_{-1.0};
    double passing_started_at_{-1.0};
    bool fallback_wait_seen_{false};

    bool shared_ball_observed_{false};
    double shared_ball_x_{0.0};
    double shared_ball_y_{0.0};

    bool target_frozen_{false};
    bool target_initialized_{false};
    double target_x_{0.0};
    double target_y_{0.0};
    double target_theta_{0.0};

    double candidate_x_{0.0};
    double candidate_y_{0.0};
    double candidate_theta_{0.0};
    int stable_frames_{0};
};

} // namespace task_planner
