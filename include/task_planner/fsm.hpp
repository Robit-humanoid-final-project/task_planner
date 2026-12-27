#pragma once

#include <vector>

#include "task_planner/ball_search_controller.hpp"
#include "task_planner/kick_coordinator.hpp"
#include "task_planner/kick_motion_controller.hpp"
#include "task_planner/pass_receive_controller.hpp"
#include "task_planner/vision_alignment.hpp"
#include "task_planner/walk_command_limiter.hpp"

namespace task_planner
{

inline constexpr float default_nav_pos_tolerance = 0.15f;
inline constexpr float default_nav_theta_tolerance = 0.20f;

enum class MainState : int
{
    INITIAL = 0,
    READY = 1,
    SET = 2,
    PLAYING = 3,
    FINISHED = 4,
};

enum class PlaySubState : int
{
    SEARCH = 0,
    APPROACH = 1,
    ALIGN = 2,
    PASS_KICK = 3,
    SHOOT_KICK = 4,
    RECEIVE = 5,
    PASS_WAIT = 6,
    SUPPORT = 7
};

struct FsmParams
{
    struct ReadyTarget
    {
        float x;
        float y;
        float theta;
    };

    bool single_robot_mode = false;

    float nav_pos_tolerance = default_nav_pos_tolerance;          // m
    float nav_theta_tolerance = default_nav_theta_tolerance;      // rad
    float receiver_pos_tolerance = default_nav_pos_tolerance;     // m
    float receiver_theta_tolerance = default_nav_theta_tolerance; // rad
    float receiver_ready_hysteresis = 2.0f;
    float ready_nav_pos_tolerance = 0.10f;   // m
    float ready_nav_theta_tolerance = 0.15f; // rad
    ReadyTarget ready_target_robot1{-1.0f, 1.0f, 0.0f};
    ReadyTarget ready_target_robot2{-1.0f, -1.0f, 0.0f};

    double opponent_goal_x1 = 4.0;
    double opponent_goal_x2 = 5.0;
    double opponent_goal_y = 0.0;
    double opponent_goal_width = 1.8;
    double opponent_goal_margin = 0.10;
    double shoot_obstacle_clearance = 0.35;
    double shoot_heading_hysteresis = 0.05;
    double shoot_obstacle_near_ball_distance = 0.30;
    double shoot_obstacle_near_ball_clearance = 0.15;
    double shoot_escape_distance = 1.0;
    double shoot_escape_field_margin = 0.35;
    double shoot_escape_robot_standoff = 0.30;
    double field_length = 9.0;
    double field_width = 6.0;

    double opponent_goal_center_x() const
    {
        return (opponent_goal_x1 + opponent_goal_x2) / 2.0;
    }

    double pass_kick_distance = 1.3;                   // m
    double pass_receiver_distance = 0.6;               // m
    double pass_receiver_front_offset = 0.2;           // m
    double pass_receiver_lane_offset = 0.5;            // m
    double pass_receiver_lane_switch_threshold = 0.25; // m
    double pass_receive_timeout = 5.0;                 // s from the kick command
    double first_pass_goal_clearance = 1.3;            // m
    double pass_obstacle_clearance = 0.25;
    double pass_approach_standoff = 0.30;

    double d_enter = 0.45; // APPROACH -> ALIGN 진입 거리 (m) (히스테리시스 적용)
    double d_exit = 0.60;  // ALIGN -> APPROACH 이탈 거리 (m)
    int min_detect_frames = 3;
    int max_lost_frames = 15;
    int min_align_frames = 5;
    int align_walk_resume_frames = 4;
    double align_translation_yaw_limit = 1.0;
    double align_carry_seconds = 0.4;
    double align_carry_scale = 0.5;
    double align_carry_max_speed = 10.0;

    double kick_delay_seconds = 2.0;
    double kick_end_timeout_seconds = 5.0;
    double kick_entry_yaw_tolerance = 0.0052;

    double receive_target_stable_distance = 0.25;
    int receive_target_stable_frames = 3;

    double walk_max_translation_change_per_second = 10.0;
    double walk_max_yaw_change_per_second = 4.0;
    double walk_zero_yaw_command = 0.0051;

    VisionAlignmentParams vision_alignment;
};

struct NavCmdOut
{
    bool enable = false;
    float x = 0.0f;
    float y = 0.0f;
    float theta = 0.0f;
    float pos_tol = default_nav_pos_tolerance;     // m
    float theta_tol = default_nav_theta_tolerance; // rad
    bool forbid_right_half = false;
    bool avoid_ball = false;
};

struct FsmInput
{
    int robot_id = 1;
    double now_seconds = 0.0;

    int gc_state = 0;   // INITIAL: 0, READY: 1, SET: 2, PLAYING: 3, FINISHED: 4
    int gc_penalty = 0; // 0: NONE, 1: obstacle contact, 2: leaving field, 3: fallen
    bool nav_arrived = false;
    bool motion_done = false;
    double navigation_walk_x = 0.0;
    double navigation_walk_y = 0.0;
    double navigation_walk_yaw = 0.0;
    double navigation_walk_seconds = -1.0;

    bool is_vision_fresh = false;
    bool ball_detected = false;
    bool ball_rel_detected = false;
    BallCameraEdges ball_camera_edges;
    double ball_rel_x = 0.0;
    double ball_rel_y = 0.0;
    bool vision_obstacles_fresh = false;
    std::vector<AlignObstacle> vision_obstacles;

    float robot_global_x = 0.0f;
    float robot_global_y = 0.0f;
    float robot_global_theta = 0.0f;
    float ball_global_x = 0.0f;
    float ball_global_y = 0.0f;
    std::vector<FieldPoint> obstacles;
    std::vector<FieldPoint> nav_obstacles;

    bool teammate_data_fresh = false;
    int teammate_robot_id = 2;
    int teammate_main_state = 0;
    int teammate_sub_state = 0;
    bool teammate_penalty_active = false;
    int teammate_pass_count = 0;
    double teammate_pass_kick_elapsed = -1.0;
    float teammate_global_theta = 0.0f;
    float teammate_robot_global_x = 0.0f;
    float teammate_robot_global_y = 0.0f;
    bool teammate_ball_detected = false;
    double teammate_ball_global_x = 0.0;
    double teammate_ball_global_y = 0.0;

    bool teammate_coordination_valid = false;
    int teammate_kicker_id = 0;
    double teammate_kick_origin_x = 0.0;
    double teammate_kick_origin_y = 0.0;
    bool teammate_receive_target_valid = false;
    double teammate_receive_target_x = 0.0;
    double teammate_receive_target_y = 0.0;
    bool teammate_pass_landing_valid = false;
    double teammate_pass_landing_x = 0.0;
    double teammate_pass_landing_y = 0.0;

    bool ball_position(double &x, double &y) const;
};

struct FsmOutput
{
    bool send_nav = false;
    NavCmdOut nav;

    bool send_walk = false;
    double vx = 0.0;
    double vy = 0.0;
    double vyaw = 0.0;
    double flag = 0.0;

    bool send_kick = false;
    bool is_shoot = false;
    KickFoot kick_foot = KickFoot::RIGHT;
    bool reset_motion_done = false;

    bool send_vision_cmd = false;
    int vision_mode = 0; // 1: vision search, 2: vision align

    bool send_set_yaw = false;

    bool coordination_valid = false;
    int kicker_id = 0;
    double kick_origin_x = 0.0;
    double kick_origin_y = 0.0;

    bool receive_target_valid = false;
    double receive_target_x = 0.0;
    double receive_target_y = 0.0;

    bool pass_landing_valid = false;
    double pass_landing_x = 0.0;
    double pass_landing_y = 0.0;
    double pass_kick_elapsed = -1.0;

    // 상태 전이 이벤트 플래그 (로깅/디버깅용)
    bool kick_end_timed_out = false;
    bool entered_penalty_obstacle = false;
    bool entered_penalty_out = false;
    bool entered_penalty_fallen = false;
};

class TaskFsm
{
  public:
    explicit TaskFsm(const FsmParams &params = FsmParams{});

    FsmOutput update(const FsmInput &in);

    MainState main_state() const
    {
        return main_state_;
    }
    PlaySubState play_sub_state() const
    {
        return play_sub_state_;
    }
    int pass_count() const
    {
        return pass_count_;
    }

    bool penalty_active() const
    {
        return has_game_started_ && main_state_ == MainState::SET && current_penalty_ != 0;
    }

  private:
    struct PlayingContext
    {
        bool ball_detected{false};
        double ball_dist{0.0};
        bool valid_ball_position{false};
        bool valid_local_ball_position{false};
        bool valid_ball_for_navigation{false};
        bool valid_ball_for_tracking{false};
        bool valid_global_robot_pose{false};
        bool teammate_ball_far_from_kicker{false};
        bool local_ball_far_from_kicker{false};

        bool teammate_data_usable{false};
        bool teammate_is_playing{false};
        bool teammate_is_passing{false};
        bool teammate_penalty_recovery{false};
        bool backup_coordinator{false};

        KickDecision kick_decision;
    };

    void change_main_state(MainState next_main, const FsmInput &in, FsmOutput &out);
    void change_play_sub_state(PlaySubState next_sub, const FsmInput &in, FsmOutput &out);
    bool update_kick_motion(const FsmInput &in, FsmOutput &out, bool is_shoot);

    void handle_playing(const FsmInput &in, FsmOutput &out);
    PlayingContext make_playing_context(const FsmInput &in, FsmOutput &out);
    bool handle_camera_edge(const FsmInput &in, FsmOutput &out, const PlayingContext &context);
    void update_ball_tracking(const FsmInput &in, FsmOutput &out, const PlayingContext &context);
    bool handle_play_transitions(const FsmInput &in, FsmOutput &out, const PlayingContext &context);
    void handle_play_sub_state(const FsmInput &in, FsmOutput &out, const PlayingContext &context);
    void handle_pass_wait(const FsmInput &in, FsmOutput &out, const PlayingContext &context);
    bool handle_support(const FsmInput &in, FsmOutput &out, const PlayingContext &context);
    bool teammate_pass_count_stale(const FsmInput &in) const;

    void set_approach_command(FsmOutput &out, const KickDecision &kick_decision);
    bool approach_shared_ball(const FsmInput &in, FsmOutput &out, const PlayingContext &context);
    void search_for_ball(const FsmInput &in, FsmOutput &out);
    void handle_search(const FsmInput &in, FsmOutput &out, const PlayingContext &context);
    void handle_approach(const FsmInput &in, FsmOutput &out, const PlayingContext &context);
    void handle_align(const FsmInput &in, FsmOutput &out, const PlayingContext &context);
    void handle_pass_kick(const FsmInput &in, FsmOutput &out, const PlayingContext &context);
    void handle_shoot_kick(const FsmInput &in, FsmOutput &out, const PlayingContext &context);
    void handle_receive(const FsmInput &in, FsmOutput &out, const PlayingContext &context);

    double walk_elapsed_seconds(const FsmInput &in) const;
    void limit_walk_command(FsmOutput &out, const FsmInput &in);
    void reset_align_walk();
    void stop_align_walk(FsmOutput &out);
    bool set_align_entry_walk(FsmOutput &out, const FsmInput &in);

    FsmParams params_;
    KickCoordinator kick_coordinator_;
    VisionAlignment vision_aligner_;
    KickMotionController kick_motion_;
    BallSearchController ball_search_;
    WalkCommandLimiter walk_limiter_;
    PassReceiveController pass_receiver_;

    MainState main_state_{MainState::INITIAL};
    PlaySubState play_sub_state_{PlaySubState::SEARCH};

    bool has_game_started_{false};
    int current_penalty_{0};
    int previous_penalty_{0};

    int pass_count_{0};
    // A teammate can still report the pre-penalty count after local recovery.
    bool teammate_pass_reset_pending_{false};
    int teammate_pass_reset_count_{0};
    KickFoot active_kick_foot_{KickFoot::RIGHT};

    int detect_count_{0};
    int lost_count_{0};
    int align_count_{0};
    bool align_walk_stopped_{false};
    int align_walk_resume_count_{0};
    bool shared_ball_search_active_{false};
    bool receiver_ready_{false};
    bool teammate_data_seen_{false};
    bool teammate_playing_seen_{false};
    bool teammate_penalty_recovery_{false};
    bool has_shoot_heading_{false};
    double shoot_heading_{0.0};
    bool shoot_escape_active_{false};
    bool has_shoot_escape_heading_{false};
    double shoot_escape_heading_{0.0};

    bool has_nav_target_{false};
    NavCmdOut last_nav_target_;
    double pass_kick_started_at_{-1.0};
    bool pass_kick_sent_{false};
    bool pass_kick_confirmed_{false};
    bool pass_kick_vision_raised_{false};
    double last_walk_update_seconds_{0.0};
    bool has_last_walk_update_{false};
};

} // namespace task_planner