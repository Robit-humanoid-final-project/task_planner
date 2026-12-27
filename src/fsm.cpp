#include "task_planner/fsm.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace task_planner
{
namespace
{

constexpr int coordination_leader_robot_id = 1;

std::vector<AlignObstacle> vision_obstacles_in_field(const FsmInput &in)
{
    std::vector<AlignObstacle> obstacles;
    if (!in.vision_obstacles_fresh || !std::isfinite(in.robot_global_x) || !std::isfinite(in.robot_global_y) ||
        !std::isfinite(in.robot_global_theta))
    {
        return obstacles;
    }
    const double c = std::cos(in.robot_global_theta);
    const double s = std::sin(in.robot_global_theta);
    for (const auto &obstacle : in.vision_obstacles)
    {
        if (std::isfinite(obstacle.x) && std::isfinite(obstacle.y))
        {
            obstacles.push_back({in.robot_global_x + c * obstacle.x - s * obstacle.y,
                                 in.robot_global_y + s * obstacle.x + c * obstacle.y});
        }
    }
    return obstacles;
} // 장애물 좌표를 로봇 기준 좌표 -> 전역 좌표

std::vector<FieldPoint> coordination_obstacles(const FsmInput &in)
{
    std::vector<FieldPoint> obstacles = in.obstacles;
    for (const auto &obstacle : in.nav_obstacles)
    {
        if (std::isfinite(obstacle.x) && std::isfinite(obstacle.y))
        {
            obstacles.push_back({obstacle.x, obstacle.y});
        }
    }
    for (const auto &obstacle : vision_obstacles_in_field(in))
    {
        obstacles.push_back({obstacle.x, obstacle.y});
    }
    return obstacles;
} // 장애물 저장

// 출력 헬퍼
NavCmdOut ready_nav_command(const FsmParams &params, int robot_id)
{
    const FsmParams::ReadyTarget &target = robot_id == 2 ? params.ready_target_robot2 : params.ready_target_robot1;
    return {true, target.x, target.y, target.theta, params.ready_nav_pos_tolerance, params.ready_nav_theta_tolerance,
            true, true};
}

void stop_output(FsmOutput &out)
{
    out.send_nav = true;
    out.nav.enable = false;
    out.send_walk = true;
    out.vx = 0.0;
    out.vy = 0.0;
    out.vyaw = 0.0;
}

void set_walk_output(FsmOutput &out, double vx, double vy, double vyaw, double flag = 0.0)
{
    out.send_walk = true;
    out.vx = vx;
    out.vy = vy;
    out.vyaw = vyaw;
    out.flag = flag;
}

void set_navigation_output(FsmOutput &out, const FsmParams &params, double x, double y, double theta)
{
    out.send_nav = true;
    out.nav = {true,
               static_cast<float>(x),
               static_cast<float>(y),
               static_cast<float>(theta),
               params.nav_pos_tolerance,
               params.nav_theta_tolerance,
               /*forbid_right_half=*/false,
               /*avoid_ball=*/false};
} // navi tolerance 설정

// 상태 및 패스 판정
bool is_teammate_passing(bool teammate_playing, int teammate_sub_state)
{
    return teammate_playing && (teammate_sub_state == static_cast<int>(PlaySubState::PASS_KICK) ||
                                teammate_sub_state == static_cast<int>(PlaySubState::PASS_WAIT));
} // true = pass, false = pass 아님(kick 등)

bool is_main_state(int state, MainState expected)
{
    return state == static_cast<int>(expected);
}

bool is_play_sub_state(int state, PlaySubState expected)
{
    return state == static_cast<int>(expected);
}

bool pass_alignment_active(int state)
{
    return is_play_sub_state(state, PlaySubState::ALIGN) || is_play_sub_state(state, PlaySubState::PASS_KICK) ||
           is_play_sub_state(state, PlaySubState::PASS_WAIT);
}

bool is_in_kick_motion(PlaySubState state)
{
    return state == PlaySubState::PASS_KICK || state == PlaySubState::SHOOT_KICK;
}

bool ball_camera_edge_visible(const FsmInput &in)
{
    const auto &edges = in.ball_camera_edges;
    return in.is_vision_fresh && (edges.top || edges.bottom || edges.left || edges.right);
} // ball이 camera 경계에 닿은 경우 true

double pass_kick_edge_yaw(const FsmInput &in, double max_yaw)
{
    const auto &edges = in.ball_camera_edges;
    if (edges.left != edges.right)
    {
        return edges.left ? max_yaw : -max_yaw;
    }
    // 상/하단만 걸린 경우 좌우 오차가 있을 때만 yaw로 복구할 수 있다.
    if ((edges.top || edges.bottom) && in.ball_rel_detected && std::isfinite(in.ball_rel_y) &&
        std::abs(in.ball_rel_y) > 1e-6)
    {
        return std::copysign(max_yaw, in.ball_rel_y);
    }
    return 0.0;
}

bool receiver_at_target(const FsmInput &in, const KickDecision &decision, float position_tolerance,
                        float theta_tolerance, float hysteresis, bool &ready)
{
    if (!decision.receive_target_valid || !std::isfinite(decision.receive_x) || !std::isfinite(decision.receive_y) ||
        !std::isfinite(in.teammate_robot_global_x) || !std::isfinite(in.teammate_robot_global_y) ||
        !std::isfinite(in.teammate_global_theta))
    {
        ready = false;
        return false;
    }

    double heading = 0.0;
    if (!receiver_target_heading(decision, in.teammate_robot_global_x, in.teammate_robot_global_y, heading))
    {
        ready = false;
        return false;
    }

    const double position_error =
        std::hypot(in.teammate_robot_global_x - decision.receive_x, in.teammate_robot_global_y - decision.receive_y);
    const double theta_error = std::abs(std::remainder(in.teammate_global_theta - heading, 2.0 * std::acos(-1.0)));
    if (position_error <= position_tolerance && theta_error <= theta_tolerance)
    {
        ready = true;
    }
    else if (position_error > position_tolerance * hysteresis || theta_error > theta_tolerance * hysteresis)
    {
        ready = false;
    }
    return ready;
}

// 컨트롤러 입력 변환
KickCoordinationInput make_kick_coordination_input(const FsmInput &in, const FsmParams &params,
                                                   bool teammate_data_usable, bool teammate_is_playing,
                                                   bool teammate_penalty_recovery, int coordinated_pass_count,
                                                   bool robot_pass_alignment_active)
{
    KickCoordinationInput kick_input;
    kick_input.robot_id = in.robot_id;
    kick_input.pass_count = coordinated_pass_count;

    kick_input.ball_detected = in.ball_position(kick_input.ball_x, kick_input.ball_y);
    kick_input.robot_x = in.robot_global_x;
    kick_input.robot_y = in.robot_global_y;
    kick_input.robot_theta = in.robot_global_theta;

    kick_input.teammate_data_fresh = teammate_data_usable;
    kick_input.teammate_playing = teammate_is_playing;
    kick_input.teammate_penalty_recovery = teammate_penalty_recovery;
    kick_input.robot_pass_alignment_active = robot_pass_alignment_active;
    kick_input.teammate_pass_alignment_active = teammate_is_playing && pass_alignment_active(in.teammate_sub_state);
    kick_input.allow_solo_kicker =
        params.single_robot_mode || teammate_penalty_recovery ||
        (in.robot_id == 2 && in.teammate_robot_id == coordination_leader_robot_id && !teammate_data_usable);
    kick_input.teammate_robot_id = in.teammate_robot_id;
    kick_input.teammate_robot_x = in.teammate_robot_global_x;
    kick_input.teammate_robot_y = in.teammate_robot_global_y;
    kick_input.teammate_ball_detected = teammate_data_usable && in.teammate_ball_detected;
    kick_input.teammate_ball_x = in.teammate_ball_global_x;
    kick_input.teammate_ball_y = in.teammate_ball_global_y;
    kick_input.teammate_robot_theta = in.teammate_global_theta;

    kick_input.opponent_goal_x = params.opponent_goal_center_x();
    kick_input.opponent_goal_y = params.opponent_goal_y;
    kick_input.first_pass_goal_clearance = params.first_pass_goal_clearance;
    kick_input.receiver_distance = params.pass_receiver_distance;
    kick_input.receiver_front_offset = params.pass_receiver_front_offset;
    kick_input.receiver_lane_offset = params.pass_receiver_lane_offset;
    kick_input.receiver_lane_switch_threshold = params.pass_receiver_lane_switch_threshold;
    kick_input.receive_target_stable_distance = params.receive_target_stable_distance;
    kick_input.receive_target_stable_frames = params.receive_target_stable_frames;
    kick_input.field_length = params.field_length;
    kick_input.field_width = params.field_width;
    kick_input.obstacle_clearance = params.pass_obstacle_clearance;
    kick_input.approach_standoff = params.pass_approach_standoff;
    kick_input.obstacles = coordination_obstacles(in);

    return kick_input;
}

KickDecision teammate_kick_decision(const FsmInput &in)
{
    KickDecision kick_decision;
    kick_decision.ball_available = true;
    kick_decision.kicker_id = in.teammate_kicker_id;
    kick_decision.is_kicker = in.robot_id == in.teammate_kicker_id;
    kick_decision.receive_target_valid = in.teammate_receive_target_valid;
    kick_decision.kick_origin_x = in.teammate_kick_origin_x;
    kick_decision.kick_origin_y = in.teammate_kick_origin_y;
    kick_decision.receive_x = in.teammate_receive_target_x;
    kick_decision.receive_y = in.teammate_receive_target_y;

    kick_decision.pass_landing_valid = in.teammate_pass_landing_valid && std::isfinite(in.teammate_pass_landing_x) &&
                                       std::isfinite(in.teammate_pass_landing_y);
    kick_decision.pass_landing_x = in.teammate_pass_landing_x;
    kick_decision.pass_landing_y = in.teammate_pass_landing_y;
    if (kick_decision.pass_landing_valid)
    {
        kick_decision.pass_heading = std::atan2(kick_decision.pass_landing_y - kick_decision.kick_origin_y,
                                                kick_decision.pass_landing_x - kick_decision.kick_origin_x);
        kick_decision.receive_heading = std::atan2(kick_decision.pass_landing_y - kick_decision.receive_y,
                                                   kick_decision.pass_landing_x - kick_decision.receive_x);
    }
    else
    {
        kick_decision.pass_heading = std::atan2(kick_decision.receive_y - kick_decision.kick_origin_y,
                                                kick_decision.receive_x - kick_decision.kick_origin_x);
        kick_decision.receive_heading = std::atan2(kick_decision.kick_origin_y - kick_decision.receive_y,
                                                   kick_decision.kick_origin_x - kick_decision.receive_x);
    }
    return kick_decision;
}

void set_coordination_output(FsmOutput &out, const KickDecision &decision)
{
    out.coordination_valid = decision.kicker_id > 0 && (decision.ball_available || decision.receive_target_valid);
    out.kicker_id = decision.kicker_id;
    out.kick_origin_x = decision.kick_origin_x;
    out.kick_origin_y = decision.kick_origin_y;
    out.receive_target_valid = decision.receive_target_valid;
    out.receive_target_x = decision.receive_x;
    out.receive_target_y = decision.receive_y;
    out.pass_landing_valid = decision.pass_landing_valid;
    out.pass_landing_x = decision.pass_landing_x;
    out.pass_landing_y = decision.pass_landing_y;
}

PassReceiveInput make_pass_receive_input(const FsmInput &in, const FsmParams &params, const KickDecision &kick_decision,
                                         bool teammate_is_passing, bool pass_complete, bool valid_ball_position,
                                         bool valid_global_robot_pose, bool teammate_data_usable, int pass_count)
{
    PassReceiveInput receive_in;
    receive_in.now_seconds = in.now_seconds;
    receive_in.teammate_is_passing = teammate_is_passing;
    receive_in.pass_complete = pass_complete;
    receive_in.valid_ball_position = valid_ball_position;
    receive_in.local_ball_detected = in.ball_rel_detected;
    receive_in.valid_global_robot_pose = valid_global_robot_pose;
    receive_in.nav_arrived = in.nav_arrived;
    double ball_x = 0.0;
    double ball_y = 0.0;
    const bool ball_available = in.ball_position(ball_x, ball_y);
    receive_in.local_ball_far_from_kicker = valid_shared_ball_position(
        teammate_data_usable && in.is_vision_fresh, ball_available, ball_x, ball_y, in.teammate_robot_global_x,
        in.teammate_robot_global_y, params.field_length, params.field_width);

    receive_in.ball_rel_x = in.ball_rel_x;
    receive_in.ball_rel_y = in.ball_rel_y;
    receive_in.robot_global_x = in.robot_global_x;
    receive_in.robot_global_y = in.robot_global_y;
    receive_in.robot_global_theta = in.robot_global_theta;

    receive_in.ball_available = kick_decision.ball_available;
    receive_in.kick_origin_x = kick_decision.kick_origin_x;
    receive_in.kick_origin_y = kick_decision.kick_origin_y;

    receive_in.teammate_ball_detected = in.teammate_ball_detected;
    receive_in.teammate_ball_global_x = in.teammate_ball_global_x;
    receive_in.teammate_ball_global_y = in.teammate_ball_global_y;
    receive_in.teammate_robot_global_x = in.teammate_robot_global_x;
    receive_in.teammate_robot_global_y = in.teammate_robot_global_y;
    receive_in.teammate_data_usable = teammate_data_usable;
    receive_in.teammate_pass_kick_elapsed = in.teammate_pass_kick_elapsed;

    receive_in.receive_target_valid = kick_decision.receive_target_valid;
    receive_in.receive_target_stabilized = true;
    receive_in.receive_x = kick_decision.receive_x;
    receive_in.receive_y = kick_decision.receive_y;
    receive_in.receive_heading = kick_decision.receive_heading;
    receive_in.pass_heading = kick_decision.pass_heading;
    receive_in.pass_landing_valid = kick_decision.pass_landing_valid;
    receive_in.pass_landing_x = kick_decision.pass_landing_x;
    receive_in.pass_landing_y = kick_decision.pass_landing_y;
    receive_in.pass_count = pass_count;
    receive_in.teammate_pass_count = in.teammate_pass_count;

    receive_in.receive_timeout = params.pass_receive_timeout;
    receive_in.kick_delay_seconds = params.kick_delay_seconds;
    receive_in.approach_standoff = params.pass_approach_standoff;
    receive_in.nav_pos_tolerance = params.receiver_pos_tolerance;
    receive_in.field_length = params.field_length;
    receive_in.field_width = params.field_width;
    receive_in.target_stable_distance = params.receive_target_stable_distance;
    receive_in.target_stable_frames = params.receive_target_stable_frames;

    return receive_in;
}

} // namespace

bool FsmInput::ball_position(double &x, double &y) const
{
    if (ball_rel_detected && is_vision_fresh && std::isfinite(ball_rel_x) && std::isfinite(ball_rel_y) &&
        std::isfinite(robot_global_x) && std::isfinite(robot_global_y) && std::isfinite(robot_global_theta))
    {
        const double cos_theta = std::cos(robot_global_theta);
        const double sin_theta = std::sin(robot_global_theta);
        x = robot_global_x + cos_theta * ball_rel_x - sin_theta * ball_rel_y;
        y = robot_global_y + sin_theta * ball_rel_x + cos_theta * ball_rel_y;
        return true;
    }
    if (ball_detected && std::isfinite(ball_global_x) && std::isfinite(ball_global_y))
    {
        x = ball_global_x;
        y = ball_global_y;
        return true;
    }
    return false;
}

TaskFsm::TaskFsm(const FsmParams &params)
    : params_(params), vision_aligner_(params_.vision_alignment),
      walk_limiter_(params_.walk_max_translation_change_per_second, params_.walk_max_yaw_change_per_second)
{
    if (!std::isfinite(params_.pass_kick_distance) || params_.pass_kick_distance <= 0.0 ||
        !std::isfinite(params_.pass_receive_timeout) || params_.pass_receive_timeout < 0.0 ||
        !std::isfinite(params_.kick_delay_seconds) || params_.kick_delay_seconds < 0.0 ||
        !std::isfinite(params_.kick_end_timeout_seconds) || params_.kick_end_timeout_seconds < 0.0 ||
        !std::isfinite(params_.walk_zero_yaw_command) || params_.walk_zero_yaw_command < 0.0 ||
        !std::isfinite(params_.kick_entry_yaw_tolerance) ||
        params_.kick_entry_yaw_tolerance < params_.walk_zero_yaw_command ||
        !std::isfinite(params_.first_pass_goal_clearance) || params_.first_pass_goal_clearance < 0.0 ||
        !std::isfinite(params_.pass_receiver_distance) || params_.pass_receiver_distance <= 0.0 ||
        !std::isfinite(params_.pass_receiver_lane_offset) || params_.pass_receiver_lane_offset < 0.0 ||
        params_.pass_receiver_lane_offset > params_.pass_receiver_distance ||
        !std::isfinite(params_.opponent_goal_x1) || !std::isfinite(params_.opponent_goal_x2) ||
        params_.opponent_goal_x1 >= params_.opponent_goal_x2 || !std::isfinite(params_.opponent_goal_y) ||
        !std::isfinite(params_.opponent_goal_width) || !std::isfinite(params_.opponent_goal_margin) ||
        params_.opponent_goal_margin < 0.0 || params_.opponent_goal_width <= 2.0 * params_.opponent_goal_margin ||
        !std::isfinite(params_.shoot_obstacle_clearance) || params_.shoot_obstacle_clearance < 0.0 ||
        !std::isfinite(params_.shoot_heading_hysteresis) || params_.shoot_heading_hysteresis < 0.0 ||
        !std::isfinite(params_.shoot_obstacle_near_ball_distance) || params_.shoot_obstacle_near_ball_distance < 0.0 ||
        !std::isfinite(params_.shoot_obstacle_near_ball_clearance) ||
        params_.shoot_obstacle_near_ball_clearance < 0.0 || !std::isfinite(params_.shoot_escape_distance) ||
        params_.shoot_escape_distance <= 0.0 || !std::isfinite(params_.shoot_escape_field_margin) ||
        params_.shoot_escape_field_margin < 0.0 || !std::isfinite(params_.shoot_escape_robot_standoff) ||
        params_.shoot_escape_robot_standoff < 0.0 || !std::isfinite(params_.field_length) ||
        !std::isfinite(params_.field_width) || params_.field_length <= 2.0 * params_.shoot_escape_field_margin ||
        params_.field_width <= 2.0 * params_.shoot_escape_field_margin ||
        !std::isfinite(params_.pass_obstacle_clearance) || params_.pass_obstacle_clearance < 0.0 ||
        !std::isfinite(params_.pass_approach_standoff) || params_.pass_approach_standoff < 0.0 ||
        !std::isfinite(params_.nav_pos_tolerance) || params_.nav_pos_tolerance < 0.0f ||
        !std::isfinite(params_.nav_theta_tolerance) || params_.nav_theta_tolerance < 0.0f ||
        !std::isfinite(params_.receiver_pos_tolerance) || params_.receiver_pos_tolerance <= 0.0f ||
        !std::isfinite(params_.receiver_theta_tolerance) || params_.receiver_theta_tolerance <= 0.0f ||
        !std::isfinite(params_.receiver_ready_hysteresis) || params_.receiver_ready_hysteresis < 1.0f ||
        !std::isfinite(params_.ready_nav_pos_tolerance) || params_.ready_nav_pos_tolerance < 0.0f ||
        !std::isfinite(params_.ready_nav_theta_tolerance) || params_.ready_nav_theta_tolerance < 0.0f ||
        !std::isfinite(params_.receive_target_stable_distance) || params_.receive_target_stable_distance < 0.0 ||
        params_.receive_target_stable_frames < 1 || params_.align_walk_resume_frames < 1 ||
        !std::isfinite(params_.align_translation_yaw_limit) || params_.align_translation_yaw_limit < 0.0 ||
        !std::isfinite(params_.align_carry_seconds) || params_.align_carry_seconds < 0.0 ||
        !std::isfinite(params_.align_carry_scale) || params_.align_carry_scale < 0.0 ||
        params_.align_carry_scale > 1.0 || !std::isfinite(params_.align_carry_max_speed) ||
        params_.align_carry_max_speed <= 0.0)
    {
        throw std::invalid_argument("invalid pass-planning parameters");
    }
}

FsmOutput TaskFsm::update(const FsmInput &in)
{
    FsmOutput out;
    out.nav.pos_tol = params_.nav_pos_tolerance;
    out.nav.theta_tol = params_.nav_theta_tolerance;

    if (in.gc_state >= 0 && in.gc_state <= 4)
    {
        change_main_state(static_cast<MainState>(in.gc_state), in, out);
    }

    if (pass_kick_sent_ && (play_sub_state_ == PlaySubState::PASS_KICK || play_sub_state_ == PlaySubState::PASS_WAIT))
    {
        out.pass_kick_elapsed = std::max(0.0, in.now_seconds - pass_kick_started_at_);
    }

    current_penalty_ = in.gc_penalty;
    if (main_state_ == MainState::SET && current_penalty_ != 0)
    {
        const int observed_pass_count = in.teammate_data_fresh ? in.teammate_pass_count : 0;
        const int latest_pass_count = std::max(pass_count_, observed_pass_count);
        if (latest_pass_count > 0)
        {
            teammate_pass_reset_pending_ = true;
            teammate_pass_reset_count_ = std::max(teammate_pass_reset_count_, latest_pass_count);
        }
        pass_count_ = 0;
    }
    if (main_state_ == MainState::SET && has_game_started_ && current_penalty_ != previous_penalty_)
    {
        switch (current_penalty_)
        {
        case 1:
            out.entered_penalty_obstacle = true;
            break;
        case 2:
            out.entered_penalty_out = true;
            break;
        case 3:
            out.entered_penalty_fallen = true;
            break;
        default:
            break;
        }
        previous_penalty_ = current_penalty_;
    }
    else
    {
        previous_penalty_ = current_penalty_;
    }

    switch (main_state_)
    {
    case MainState::INITIAL:
        stop_output(out);
        break;

    case MainState::SET:
    case MainState::FINISHED:
        stop_output(out);
        out.send_vision_cmd = true;
        out.vision_mode = 1;
        break;

    case MainState::READY:
        if (out.send_nav && out.nav.enable)
        {
            break;
        }
        out.send_nav = true;
        out.nav = ready_nav_command(params_, in.robot_id);
        break;

    case MainState::PLAYING:
        handle_playing(in, out);
        break;
    }

    if (out.send_nav)
    {
        if (out.nav.enable)
        {
            if (std::isfinite(out.nav.x) && std::isfinite(out.nav.y) && std::isfinite(out.nav.theta))
            {
                last_nav_target_ = out.nav;
                has_nav_target_ = true;
            }
        }
        else if (main_state_ == MainState::PLAYING && play_sub_state_ == PlaySubState::ALIGN && has_nav_target_)
        {
            out.nav.x = last_nav_target_.x;
            out.nav.y = last_nav_target_.y;
            out.nav.theta = last_nav_target_.theta;
        }
    }

    limit_walk_command(out, in);
    return out;
}

// 메인 상태 및 서브 상태 전이
void TaskFsm::change_main_state(MainState next_main, const FsmInput &in, FsmOutput &out)
{
    if (main_state_ == next_main)
    {
        return;
    }

    main_state_ = next_main;
    align_count_ = 0;
    reset_align_walk();
    shared_ball_search_active_ = false;
    receiver_ready_ = false;
    if (next_main == MainState::INITIAL)
    {
        kick_coordinator_.reset();
        teammate_pass_reset_pending_ = false;
        teammate_pass_reset_count_ = 0;
        has_shoot_escape_heading_ = false;
        shoot_escape_active_ = false;
    }
    pass_kick_started_at_ = -1.0;
    pass_kick_sent_ = false;
    pass_kick_confirmed_ = false;
    pass_kick_vision_raised_ = false;
    pass_receiver_.reset();

    switch (main_state_)
    {
    case MainState::INITIAL:
        pass_count_ = 0;
        stop_output(out);
        break;

    case MainState::READY:
        out.send_set_yaw = true;
        out.send_nav = true;
        out.nav = ready_nav_command(params_, in.robot_id);
        break;

    case MainState::SET:
        stop_output(out);
        out.send_vision_cmd = true;
        out.vision_mode = 1;
        break;

    case MainState::PLAYING: {
        has_game_started_ = true;
        FsmInput dummy{}; // agument 맞추기
        change_play_sub_state(PlaySubState::SEARCH, dummy, out);
        break;
    }

    case MainState::FINISHED:
        has_game_started_ = false;
        stop_output(out);
        break;
    }
}

void TaskFsm::change_play_sub_state(PlaySubState next_sub, const FsmInput &in, FsmOutput &out)
{
    const PlaySubState previous_sub = play_sub_state_;
    if (next_sub != PlaySubState::SEARCH && next_sub != PlaySubState::APPROACH)
    {
        shared_ball_search_active_ = false;
    }
    if (next_sub != PlaySubState::PASS_KICK && next_sub != PlaySubState::PASS_WAIT)
    {
        pass_kick_vision_raised_ = false;
    }
    if (play_sub_state_ == PlaySubState::ALIGN && next_sub != PlaySubState::ALIGN)
    {
        vision_aligner_.clear_alignment();
        reset_align_walk();
        has_shoot_heading_ = false;
        shoot_escape_active_ = false;
        has_shoot_escape_heading_ = false;
    }
    play_sub_state_ = next_sub;
    align_count_ = 0;

    switch (play_sub_state_)
    {
    case PlaySubState::SEARCH:
        out.send_nav = true;
        out.nav.enable = false;
        out.send_vision_cmd = true;
        out.vision_mode = 1;
        ball_search_.reset();
        break;

    case PlaySubState::APPROACH: {
        const float target_theta = static_cast<float>(std::atan2(params_.opponent_goal_y - in.ball_global_y,
                                                                 params_.opponent_goal_center_x() - in.ball_global_x));
        set_navigation_output(out, params_, in.ball_global_x, in.ball_global_y, target_theta);
        break;
    }

    case PlaySubState::ALIGN: {
        out.send_nav = true;
        out.nav.enable = false;
        vision_aligner_.reset();
        if (previous_sub != PlaySubState::APPROACH || !set_align_entry_walk(out, in))
        {
            stop_align_walk(out);
        }
        out.send_vision_cmd = true;
        out.vision_mode = 2;
        break;
    }

    case PlaySubState::PASS_KICK:
        stop_output(out);
        pass_kick_started_at_ = -1.0;
        pass_kick_sent_ = false;
        pass_kick_confirmed_ = false;
        pass_kick_vision_raised_ = false;
        receiver_ready_ = false;
        kick_motion_.reset(in.now_seconds);
        break;

    case PlaySubState::SHOOT_KICK:
        stop_output(out);
        kick_motion_.reset(in.now_seconds);
        break;

    case PlaySubState::RECEIVE:
        out.send_nav = true;
        out.nav.enable = false;
        pass_receiver_.reset();
        break;

    case PlaySubState::PASS_WAIT:
    case PlaySubState::SUPPORT:
        stop_output(out);
        break;
    }
}

// PLAYING 처리 흐름
bool TaskFsm::teammate_pass_count_stale(const FsmInput &in) const
{
    return teammate_pass_reset_pending_ && in.teammate_data_fresh && in.teammate_pass_count > 0 &&
           in.teammate_pass_count <= teammate_pass_reset_count_;
}

void TaskFsm::handle_playing(const FsmInput &in, FsmOutput &out)
{
    const bool teammate_is_playing = !params_.single_robot_mode && in.teammate_data_fresh &&
                                     is_main_state(in.teammate_main_state, MainState::PLAYING);
    if (!params_.single_robot_mode &&
        (in.teammate_penalty_active || teammate_penalty_recovery_))
    {
        pass_count_ = 0;
    }
    if (teammate_pass_reset_pending_ && in.teammate_data_fresh &&
        (in.teammate_pass_count == 0 || in.teammate_pass_count > teammate_pass_reset_count_))
    {
        teammate_pass_reset_pending_ = false;
        teammate_pass_reset_count_ = 0;
    }
    if (teammate_is_playing &&
        (is_teammate_passing(true, in.teammate_sub_state) ||
         is_play_sub_state(in.teammate_sub_state, PlaySubState::SUPPORT)) &&
        !in.teammate_penalty_active && !teammate_penalty_recovery_ &&
        !teammate_pass_count_stale(in) && in.teammate_pass_count > pass_count_ &&
        play_sub_state_ != PlaySubState::PASS_KICK && play_sub_state_ != PlaySubState::PASS_WAIT)
    {
        pass_count_ = in.teammate_pass_count;
    }
    const int previous_pass_count = pass_count_;
    const bool previous_alignment_active = pass_alignment_active(static_cast<int>(play_sub_state_));
    const PlayingContext context = make_playing_context(in, out);
    if (!params_.single_robot_mode && !context.backup_coordinator && !context.teammate_is_playing &&
        !context.teammate_penalty_recovery && pass_count_ == 0 && play_sub_state_ == PlaySubState::SEARCH &&
        context.kick_decision.kicker_id == 0)
    {
        stop_output(out);
        return;
    }
    if (pass_count_ == 0 && context.teammate_is_playing && context.kick_decision.is_kicker &&
        is_play_sub_state(in.teammate_sub_state, PlaySubState::RECEIVE))
    {
        receiver_at_target(in, context.kick_decision, params_.receiver_pos_tolerance, params_.receiver_theta_tolerance,
                           params_.receiver_ready_hysteresis, receiver_ready_);
    }
    else
    {
        receiver_ready_ = false;
    }
    if (handle_camera_edge(in, out, context))
    {
        return;
    }
    update_ball_tracking(in, out, context);
    const bool handled_transition = handle_play_transitions(in, out, context);
    if (!handled_transition)
    {
        handle_play_sub_state(in, out, context);
    }
    if ((pass_count_ != previous_pass_count ||
         previous_alignment_active != pass_alignment_active(static_cast<int>(play_sub_state_))) &&
        !params_.single_robot_mode && (in.robot_id == coordination_leader_robot_id || context.backup_coordinator))
    {
        const KickCoordinationInput kick_input = make_kick_coordination_input(
            in, params_, context.teammate_data_usable, context.teammate_is_playing, context.teammate_penalty_recovery,
            pass_count_, pass_alignment_active(static_cast<int>(play_sub_state_)));
        set_coordination_output(out, kick_coordinator_.decide(kick_input, params_.pass_kick_distance));
    }
    if (pass_kick_sent_ && (play_sub_state_ == PlaySubState::PASS_KICK || play_sub_state_ == PlaySubState::PASS_WAIT))
    {
        out.pass_kick_elapsed = std::max(0.0, in.now_seconds - pass_kick_started_at_);
    }
    else
    {
        out.pass_kick_elapsed = -1.0;
    }
}

TaskFsm::PlayingContext TaskFsm::make_playing_context(const FsmInput &in, FsmOutput &out)
{
    PlayingContext context;
    context.ball_detected = in.ball_detected;
    const bool fresh_ball_observation = in.is_vision_fresh && context.ball_detected;
    context.ball_dist = std::hypot(in.ball_rel_x, in.ball_rel_y);
    const bool has_valid_rel_ball = std::isfinite(in.ball_rel_x) && std::isfinite(in.ball_rel_y) &&
                                    std::isfinite(context.ball_dist) && context.ball_dist > 1e-4;
    context.valid_ball_position = fresh_ball_observation && has_valid_rel_ball;
    context.valid_local_ball_position = in.is_vision_fresh && in.ball_rel_detected && has_valid_rel_ball;
    context.valid_global_robot_pose = in.is_vision_fresh && std::isfinite(in.robot_global_x) &&
                                      std::isfinite(in.robot_global_y) && std::isfinite(in.robot_global_theta);

    context.teammate_data_usable = !params_.single_robot_mode && in.teammate_data_fresh;
    if (context.teammate_data_usable && in.teammate_robot_id == coordination_leader_robot_id)
    {
        teammate_data_seen_ = true;
    }
    context.teammate_is_playing =
        context.teammate_data_usable && is_main_state(in.teammate_main_state, MainState::PLAYING);
    if (context.teammate_data_usable)
    {
        if (in.teammate_penalty_active ||
            (teammate_playing_seen_ && (is_main_state(in.teammate_main_state, MainState::INITIAL) ||
                                        is_main_state(in.teammate_main_state, MainState::READY))))
        {
            teammate_penalty_recovery_ = true;
        }
        if (context.teammate_is_playing)
        {
            teammate_playing_seen_ = true;
            teammate_penalty_recovery_ = false;
        }
    }
    context.teammate_penalty_recovery = teammate_penalty_recovery_;
    context.teammate_is_passing =
        is_teammate_passing(context.teammate_is_playing, in.teammate_sub_state) && !teammate_pass_count_stale(in);
    context.teammate_ball_far_from_kicker = valid_shared_ball_position(
        context.teammate_data_usable, in.teammate_ball_detected, in.teammate_ball_global_x, in.teammate_ball_global_y,
        in.teammate_robot_global_x, in.teammate_robot_global_y, params_.field_length, params_.field_width);
    double ball_x = 0.0;
    double ball_y = 0.0;
    context.local_ball_far_from_kicker =
        context.valid_local_ball_position && in.ball_position(ball_x, ball_y) &&
        valid_shared_ball_position(true, true, ball_x, ball_y, in.robot_global_x, in.robot_global_y,
                                   params_.field_length, params_.field_width);
    context.backup_coordinator =
        !params_.single_robot_mode && in.robot_id == 2 && in.teammate_robot_id == coordination_leader_robot_id &&
        (context.teammate_penalty_recovery || (teammate_data_seen_ && !context.teammate_data_usable));

    const bool teammate_pass_reset_active =
        in.teammate_penalty_active || teammate_penalty_recovery_ || teammate_pass_count_stale(in);
    const int coordinated_pass_count =
        std::max(pass_count_, context.teammate_data_usable && !teammate_pass_reset_active ? in.teammate_pass_count
                                                                                          : 0);
    const KickCoordinationInput kick_input = make_kick_coordination_input(
        in, params_, context.teammate_data_usable, context.teammate_is_playing, context.teammate_penalty_recovery,
        coordinated_pass_count, pass_alignment_active(static_cast<int>(play_sub_state_)));
    if (params_.single_robot_mode || in.robot_id == coordination_leader_robot_id || context.backup_coordinator)
    {
        context.kick_decision = kick_coordinator_.decide(kick_input, params_.pass_kick_distance);
        if (!params_.single_robot_mode && (in.robot_id == coordination_leader_robot_id || context.backup_coordinator))
        {
            set_coordination_output(out, context.kick_decision);
        }
    }
    else if (context.teammate_data_usable && in.teammate_robot_id == coordination_leader_robot_id &&
             is_main_state(in.teammate_main_state, MainState::PLAYING) && in.teammate_coordination_valid)
    {
        context.kick_decision = teammate_kick_decision(in);
        set_coordination_output(out, context.kick_decision);
    }

    const bool can_track_ball = (context.kick_decision.ball_available && context.kick_decision.is_kicker) ||
                                play_sub_state_ == PlaySubState::RECEIVE ||
                                (pass_count_ > 0 && context.teammate_is_passing);
    context.valid_ball_for_navigation = context.ball_detected && can_track_ball;
    context.valid_ball_for_tracking = context.valid_ball_position && can_track_ball;
    return context;
}

bool TaskFsm::handle_camera_edge(const FsmInput &in, FsmOutput &out, const PlayingContext &context)
{
    const auto &camera_edges = in.ball_camera_edges;
    if (ball_camera_edge_visible(in) && play_sub_state_ == PlaySubState::ALIGN && context.kick_decision.is_kicker)
    {
        vision_aligner_.clear_alignment();
        align_count_ = 0;
        const AlignOutput recovery = vision_aligner_.recover_from_camera_edge(camera_edges);
        out.send_nav = true;
        out.nav.enable = false;
        if (recovery.vx != 0.0 || recovery.vy != 0.0)
        {
            reset_align_walk();
            set_walk_output(out, recovery.vx, recovery.vy, 0.0, 1.0);
        }
        else
        {
            stop_align_walk(out);
        }
        return true;
    }
    return false;
}

void TaskFsm::update_ball_tracking(const FsmInput &in, FsmOutput &out, const PlayingContext &context)
{
    if (context.valid_ball_for_navigation)
    {
        detect_count_++;
        lost_count_ = 0;
    }
    else
    {
        lost_count_++;
        detect_count_ = 0;
        align_count_ = 0;
    }

    const bool teammate_pass_active = context.teammate_is_playing && in.teammate_pass_count > 0;
    const bool pass_in_progress = play_sub_state_ == PlaySubState::PASS_KICK ||
                                  play_sub_state_ == PlaySubState::PASS_WAIT ||
                                  play_sub_state_ == PlaySubState::SHOOT_KICK || pass_count_ > 0 ||
                                  teammate_pass_active || context.teammate_is_passing;
    if (!context.kick_decision.ball_available && !context.kick_decision.receive_target_valid && !pass_in_progress &&
        lost_count_ > params_.max_lost_frames)
    {
        pass_receiver_.reset();
        if (play_sub_state_ != PlaySubState::SEARCH)
        {
            change_play_sub_state(PlaySubState::SEARCH, in, out);
        }
    }
}

bool TaskFsm::handle_play_transitions(const FsmInput &in, FsmOutput &out, const PlayingContext &context)
{
    const KickDecision &kick_decision = context.kick_decision;
    if (!context.teammate_data_usable || (!is_play_sub_state(in.teammate_sub_state, PlaySubState::PASS_WAIT) &&
                                          !is_play_sub_state(in.teammate_sub_state, PlaySubState::SEARCH)))
    {
        pass_receiver_.clear_timed_out();
    }

    if (play_sub_state_ == PlaySubState::PASS_WAIT)
    {
        handle_pass_wait(in, out, context);
        return true;
    }

    if (play_sub_state_ == PlaySubState::SUPPORT && pass_count_ == 0)
    {
        change_play_sub_state(PlaySubState::SEARCH, in, out);
    }

    if (play_sub_state_ == PlaySubState::SUPPORT && handle_support(in, out, context))
    {
        return true;
    }

    const bool in_kick_motion = is_in_kick_motion(play_sub_state_);
    if (kick_decision.ball_available && kick_decision.kicker_id > 0 && !in_kick_motion &&
        play_sub_state_ != PlaySubState::RECEIVE && !kick_decision.is_kicker && !pass_receiver_.is_timed_out() &&
        pass_count_ == 0)
    {
        change_play_sub_state(PlaySubState::RECEIVE, in, out);
    }
    else if (kick_decision.ball_available && kick_decision.kicker_id > 0 && !in_kick_motion &&
             play_sub_state_ != PlaySubState::RECEIVE && !kick_decision.is_kicker && !pass_receiver_.is_timed_out() &&
             pass_count_ > 0 && !context.teammate_is_passing)
    {
        change_play_sub_state(PlaySubState::SUPPORT, in, out);
        return true;
    }
    else if (play_sub_state_ == PlaySubState::RECEIVE &&
             (context.backup_coordinator ||
              (kick_decision.is_kicker && (!context.teammate_data_usable ||
                                           (!context.teammate_is_passing && !pass_receiver_.has_shared_ball() &&
                                            !(context.teammate_ball_far_from_kicker && in.teammate_pass_count > 0)))) ||
              (context.teammate_data_usable && is_play_sub_state(in.teammate_sub_state, PlaySubState::SEARCH) &&
               pass_receiver_.has_pass_attempt() && in.teammate_pass_count == 0 && pass_count_ == 0)))
    {
        if (context.backup_coordinator && !context.teammate_penalty_recovery &&
            is_main_state(in.teammate_main_state, MainState::INITIAL))
        {
            pass_count_ = 0;
        }
        pass_receiver_.reset();
        change_play_sub_state(PlaySubState::SEARCH, in, out);
    }
    return false;
}

void TaskFsm::handle_pass_wait(const FsmInput &in, FsmOutput &out, const PlayingContext &context)
{
    stop_output(out);
    if (context.backup_coordinator)
    {
        if (!context.teammate_penalty_recovery && is_main_state(in.teammate_main_state, MainState::INITIAL))
        {
            pass_count_ = 0;
        }
        pass_kick_sent_ = false;
        change_play_sub_state(PlaySubState::SEARCH, in, out);
        return;
    }

    if (context.teammate_data_usable && in.teammate_pass_count > pass_count_)
    {
        pass_count_ = in.teammate_pass_count;
        pass_kick_confirmed_ = true;
    }
    if (!pass_kick_confirmed_ && pass_kick_sent_ && context.local_ball_far_from_kicker &&
        !ball_camera_edge_visible(in) && in.now_seconds - pass_kick_started_at_ < params_.pass_receive_timeout)
    {
        pass_count_ = std::max(pass_count_, context.teammate_data_usable ? in.teammate_pass_count : 0) + 1;
        pass_kick_confirmed_ = true;
    }
    if (pass_kick_confirmed_)
    {
        change_play_sub_state(PlaySubState::SUPPORT, in, out);
    }
    else if (pass_kick_sent_ && in.now_seconds - pass_kick_started_at_ >= params_.pass_receive_timeout)
    {
        pass_count_ = 0;
        pass_kick_sent_ = false;
        change_play_sub_state(PlaySubState::SEARCH, in, out);
    }
    else if (pass_kick_vision_raised_ && ball_camera_edge_visible(in))
    {
        const double yaw = pass_kick_edge_yaw(in, params_.vision_alignment.max_vyaw);
        if (yaw != 0.0)
        {
            set_walk_output(out, 0.0, 0.0, yaw, 1.0);
        }
    }
}

bool TaskFsm::handle_support(const FsmInput &in, FsmOutput &out, const PlayingContext &context)
{
    const KickDecision &kick_decision = context.kick_decision;
    const bool became_kicker = kick_decision.ball_available && kick_decision.is_kicker && pass_count_ > 0;
    const bool teammate_needs_receiver = kick_decision.ball_available && kick_decision.kicker_id > 0 &&
                                         !kick_decision.is_kicker && kick_decision.receive_target_valid &&
                                         pass_count_ == 0 && in.teammate_pass_count == 0;

    if (became_kicker)
    {
        change_play_sub_state(PlaySubState::SEARCH, in, out);
    }
    else if (teammate_needs_receiver)
    {
        change_play_sub_state(PlaySubState::RECEIVE, in, out);
    }
    else if (context.backup_coordinator)
    {
        if (!context.teammate_penalty_recovery && is_main_state(in.teammate_main_state, MainState::INITIAL))
        {
            pass_count_ = 0;
        }
        change_play_sub_state(PlaySubState::SEARCH, in, out);
    }
    else
    {
        stop_output(out);
        return true;
    }
    return false;
}

// 서브 상태별 처리
void TaskFsm::handle_play_sub_state(const FsmInput &in, FsmOutput &out, const PlayingContext &context)
{
    switch (play_sub_state_)
    {
    case PlaySubState::SEARCH:
        handle_search(in, out, context);
        break;
    case PlaySubState::APPROACH:
        handle_approach(in, out, context);
        break;
    case PlaySubState::ALIGN:
        handle_align(in, out, context);
        break;
    case PlaySubState::PASS_KICK:
        handle_pass_kick(in, out, context);
        break;
    case PlaySubState::SHOOT_KICK:
        handle_shoot_kick(in, out, context);
        break;
    case PlaySubState::RECEIVE:
        handle_receive(in, out, context);
        break;
    case PlaySubState::PASS_WAIT:
    case PlaySubState::SUPPORT:
        break;
    }
}

void TaskFsm::set_approach_command(FsmOutput &out, const KickDecision &kick_decision)
{
    const double goal_heading = std::atan2(params_.opponent_goal_y - kick_decision.kick_origin_y,
                                           params_.opponent_goal_center_x() - kick_decision.kick_origin_x);
    const double target_theta =
        pass_count_ == 0 && kick_decision.receive_target_valid ? kick_decision.pass_heading : goal_heading;
    const double approach_x = kick_decision.kick_origin_x - params_.pass_approach_standoff * std::cos(target_theta);
    const double approach_y = kick_decision.kick_origin_y - params_.pass_approach_standoff * std::sin(target_theta);
    set_navigation_output(out, params_, approach_x, approach_y, target_theta);
}

bool TaskFsm::approach_shared_ball(const FsmInput &in, FsmOutput &out, const PlayingContext &context)
{
    if (!context.teammate_ball_far_from_kicker || in.teammate_pass_count == 0 || in.teammate_pass_count < pass_count_ ||
        in.ball_rel_detected)
    {
        shared_ball_search_active_ = false;
        return false;
    }
    if (!context.valid_global_robot_pose)
    {
        if (shared_ball_search_active_)
        {
            search_for_ball(in, out);
            return true;
        }
        return false;
    }
    double x = 0.0;
    double y = 0.0;
    double heading = 0.0;
    const double distance =
        std::hypot(in.teammate_ball_global_x - in.robot_global_x, in.teammate_ball_global_y - in.robot_global_y);
    if (distance <= params_.receiver_pos_tolerance &&
        (shared_ball_search_active_ || in.nav_arrived || distance <= 1e-6))
    {
        shared_ball_search_active_ = true;
        search_for_ball(in, out);
    }
    else
    {
        shared_ball_search_active_ = false;
        if (ball_approach_target(in.teammate_ball_global_x, in.teammate_ball_global_y, in.robot_global_x,
                                 in.robot_global_y, 0.0, x, y, heading))
        {
            set_navigation_output(out, params_, x, y, heading);
            out.nav.pos_tol = params_.receiver_pos_tolerance;
            out.nav.theta_tol = params_.receiver_theta_tolerance;
        }
        else
        {
            search_for_ball(in, out);
        }
    }
    return true;
}

void TaskFsm::search_for_ball(const FsmInput &in, FsmOutput &out)
{
    const BallSearchOutput search = ball_search_.update({in.robot_global_theta});
    if (search.full_turn)
    {
        out.send_vision_cmd = true;
        out.vision_mode = search.kick_camera_active ? 3 : 1;
    }

    out.send_nav = true;
    out.nav.enable = false;
    set_walk_output(out, 0.0, 0.0, 4.0, 1.0);
}

void TaskFsm::handle_search(const FsmInput &in, FsmOutput &out, const PlayingContext &context)
{
    if (approach_shared_ball(in, out, context))
    {
        return;
    }
    if (context.kick_decision.ball_available && context.kick_decision.is_kicker && !context.ball_detected)
    {
        change_play_sub_state(PlaySubState::APPROACH, in, out);
        set_approach_command(out, context.kick_decision);
        return;
    }
    if (context.valid_ball_for_navigation && detect_count_ >= params_.min_detect_frames)
    {
        if (context.valid_ball_for_tracking && context.ball_dist <= params_.d_enter)
        {
            change_play_sub_state(PlaySubState::ALIGN, in, out);
        }
        else
        {
            change_play_sub_state(PlaySubState::APPROACH, in, out);
            set_approach_command(out, context.kick_decision);
        }
        return;
    }

    search_for_ball(in, out);
}

void TaskFsm::handle_approach(const FsmInput &in, FsmOutput &out, const PlayingContext &context)
{
    if (approach_shared_ball(in, out, context))
    {
        return;
    }
    if (lost_count_ > params_.max_lost_frames && !context.kick_decision.ball_available)
    {
        change_play_sub_state(PlaySubState::SEARCH, in, out);
        return;
    }
    if ((context.valid_ball_for_tracking && context.ball_dist <= params_.d_enter) ||
        (context.valid_ball_for_navigation && in.nav_arrived))
    {
        change_play_sub_state(PlaySubState::ALIGN, in, out);
        return;
    }

    set_approach_command(out, context.kick_decision);
}

void TaskFsm::handle_align(const FsmInput &in, FsmOutput &out, const PlayingContext &context)
{
    if (lost_count_ > params_.max_lost_frames)
    {
        change_play_sub_state(PlaySubState::SEARCH, in, out);
        return;
    }
    if (context.valid_ball_for_tracking && context.ball_dist > params_.d_exit)
    {
        change_play_sub_state(PlaySubState::APPROACH, in, out);
        set_approach_command(out, context.kick_decision);
        return;
    }

    out.send_nav = true;
    out.nav.enable = false;

    if (!context.valid_ball_for_tracking)
    {
        vision_aligner_.clear_alignment();
        align_count_ = 0;
        stop_align_walk(out);
        return;
    }

    AlignInput align_in;
    align_in.ball_x = in.ball_rel_x;
    align_in.ball_y = in.ball_rel_y;
    align_in.now_seconds = in.now_seconds;
    if (in.vision_obstacles_fresh)
    {
        align_in.obstacles = in.vision_obstacles;
    }
    if (std::isfinite(in.robot_global_x) && std::isfinite(in.robot_global_y) &&
        std::isfinite(in.robot_global_theta))
    {
        const double c = std::cos(in.robot_global_theta);
        const double s = std::sin(in.robot_global_theta);
        for (const auto &obstacle : in.nav_obstacles)
        {
            if (std::isfinite(obstacle.x) && std::isfinite(obstacle.y))
            {
                const double dx = obstacle.x - in.robot_global_x;
                const double dy = obstacle.y - in.robot_global_y;
                align_in.obstacles.push_back({c * dx + s * dy, -s * dx + c * dy});
            }
        }
    }
    const KickDecision &kick_decision = context.kick_decision;
    const bool shooting = pass_count_ > 0 || params_.single_robot_mode || context.teammate_penalty_recovery;
    if (!shooting && shoot_escape_active_)
    {
        shoot_escape_active_ = false;
        has_shoot_escape_heading_ = false;
    }
    if (pass_count_ == 0 && !kick_decision.receive_target_valid && !shooting)
    {
        vision_aligner_.clear_alignment();
        align_count_ = 0;
        stop_align_walk(out);
        return;
    }
    double ball_x = in.ball_global_x;
    double ball_y = in.ball_global_y;
    in.ball_position(ball_x, ball_y);
    double target_heading = kick_decision.pass_heading;
    if (shooting)
    {
        std::vector<AlignObstacle> obstacles = vision_obstacles_in_field(in);
        for (const auto &obstacle : in.obstacles)
        {
            obstacles.push_back({obstacle.x, obstacle.y});
        }
        for (const auto &obstacle : in.nav_obstacles)
        {
            obstacles.push_back({obstacle.x, obstacle.y});
        }
        const ShootTargetParams shoot_params{params_.opponent_goal_x1,
                                             params_.opponent_goal_x2,
                                             params_.opponent_goal_y,
                                             params_.opponent_goal_width,
                                             params_.opponent_goal_margin,
                                             params_.shoot_obstacle_clearance,
                                             params_.shoot_heading_hysteresis,
                                             params_.shoot_obstacle_near_ball_distance,
                                             params_.shoot_obstacle_near_ball_clearance,
                                             params_.shoot_escape_distance,
                                             params_.shoot_escape_field_margin,
                                             params_.shoot_escape_robot_standoff,
                                             params_.field_length,
                                             params_.field_width};
        const ShootTarget shot =
            choose_shoot_target(ball_x, ball_y, obstacles, shoot_params, has_shoot_heading_, shoot_heading_);
        if (shot.valid)
        {
            if (shoot_escape_active_)
            {
                vision_aligner_.clear_alignment();
                align_count_ = 0;
            }
            shoot_escape_active_ = false;
            has_shoot_escape_heading_ = false;
            target_heading = shot.heading;
            shoot_heading_ = target_heading;
            has_shoot_heading_ = true;
        }
        else
        {
            const ShootTarget escape = choose_escape_target(ball_x, ball_y, in.robot_global_theta, obstacles,
                                                            shoot_params, has_shoot_escape_heading_,
                                                            shoot_escape_heading_);
            if (!escape.valid)
            {
                vision_aligner_.clear_alignment();
                align_count_ = 0;
                shoot_escape_active_ = false;
                has_shoot_escape_heading_ = false;
                stop_align_walk(out);
                return;
            }
            if (!shoot_escape_active_)
            {
                vision_aligner_.clear_alignment();
                align_count_ = 0;
            }
            shoot_escape_active_ = true;
            has_shoot_escape_heading_ = true;
            shoot_escape_heading_ = escape.heading;
            target_heading = escape.heading;
            has_shoot_heading_ = false;
        }
    }
    align_in.yaw_err = std::remainder(target_heading - in.robot_global_theta, 2.0 * std::acos(-1.0));
    align_in.escape_alignment = shoot_escape_active_;

    AlignOutput align_out = vision_aligner_.compute(align_in);

    if (align_out.obstacle_blocked)
    {
        align_count_ = 0;
        stop_align_walk(out);
        return;
    }
    if (!align_out.obstacle_avoidance &&
        std::abs(walk_limiter_.preview_yaw(align_out.vyaw, walk_elapsed_seconds(in))) >
            params_.align_translation_yaw_limit)
    {
        align_out.vx = 0.0;
        align_out.vy = 0.0;
        walk_limiter_.stop_translation();
    }
    if (align_walk_stopped_ && !align_out.obstacle_avoidance)
    {
        if (align_out.within_exit_tolerance)
        {
            align_walk_resume_count_ = 0;
        }
        else if (align_walk_resume_count_ < params_.align_walk_resume_frames)
        {
            ++align_walk_resume_count_;
        }
    }
    if (align_out.is_aligned)
    {
        align_walk_stopped_ = true;
        set_walk_output(out, 0.0, 0.0, 0.0);
        if (align_out.within_exit_tolerance)
        {
            align_count_++;
        }
        active_kick_foot_ = align_out.foot;

        if (align_out.within_exit_tolerance && align_count_ >= params_.min_align_frames &&
            std::abs(walk_limiter_.last_vx()) <= 1e-6 && std::abs(walk_limiter_.last_vy()) <= 1e-6 &&
            std::abs(walk_limiter_.last_vyaw()) <= params_.kick_entry_yaw_tolerance)
        {
            if (pass_count_ == 0 && !context.teammate_penalty_recovery && !shoot_escape_active_)
            {
                if (params_.single_robot_mode ||
                    (context.teammate_is_playing && is_play_sub_state(in.teammate_sub_state, PlaySubState::RECEIVE) &&
                     receiver_ready_))
                {
                    change_play_sub_state(PlaySubState::PASS_KICK, in, out);
                }
            }
            else
            {
                change_play_sub_state(PlaySubState::SHOOT_KICK, in, out);
            }
        }
    }
    else
    {
        align_count_ = 0;
        if (align_out.obstacle_avoidance)
        {
            reset_align_walk();
            set_walk_output(out, align_out.vx, align_out.vy, align_out.vyaw, 1.0);
        }
        else if (align_walk_stopped_)
        {
            if (align_walk_resume_count_ < params_.align_walk_resume_frames)
            {
                set_walk_output(out, 0.0, 0.0, 0.0);
                return;
            }
            reset_align_walk();
            set_walk_output(out, align_out.vx, align_out.vy, align_out.vyaw, 1.0);
        }
        else
        {
            set_walk_output(out, align_out.vx, align_out.vy, align_out.vyaw, 1.0);
        }
    }
}

void TaskFsm::reset_align_walk()
{
    align_walk_stopped_ = false;
    align_walk_resume_count_ = 0;
}

void TaskFsm::stop_align_walk(FsmOutput &out)
{
    align_walk_stopped_ = true;
    align_walk_resume_count_ = 0;
    set_walk_output(out, 0.0, 0.0, 0.0);
}

bool TaskFsm::set_align_entry_walk(FsmOutput &out, const FsmInput &in)
{
    if (main_state_ != MainState::PLAYING)
    {
        return false;
    }
    const double age = in.now_seconds - in.navigation_walk_seconds;
    if (!std::isfinite(age) || in.navigation_walk_seconds < 0.0 || age < 0.0 ||
        age > params_.align_carry_seconds || params_.align_carry_seconds == 0.0 ||
        params_.align_carry_scale == 0.0 || !std::isfinite(in.navigation_walk_x) ||
        !std::isfinite(in.navigation_walk_y) || !std::isfinite(in.navigation_walk_yaw) ||
        (in.navigation_walk_x == 0.0 && in.navigation_walk_y == 0.0 && in.navigation_walk_yaw == 0.0))
    {
        return false;
    }
    const double speed = std::hypot(in.navigation_walk_x, in.navigation_walk_y);
    const double cap = speed > 0.0 && speed > params_.align_carry_max_speed ? params_.align_carry_max_speed / speed
                                                                           : 1.0;
    reset_align_walk();
    set_walk_output(out, in.navigation_walk_x * cap * params_.align_carry_scale,
                    in.navigation_walk_y * cap * params_.align_carry_scale,
                    in.navigation_walk_yaw * params_.align_carry_scale, 1.0);
    return true;
}

bool TaskFsm::update_kick_motion(const FsmInput &in, FsmOutput &out, bool is_shoot)
{
    stop_output(out);

    const KickMotionOutput motion = kick_motion_.update({in.now_seconds, in.motion_done}, is_shoot, active_kick_foot_,
                                                        params_.kick_delay_seconds, params_.kick_end_timeout_seconds);
    out.reset_motion_done = motion.reset_motion_done;
    out.send_kick = motion.send_kick;
    out.is_shoot = motion.is_shoot;
    out.kick_foot = motion.kick_foot;
    out.kick_end_timed_out = motion.end_timed_out;
    if (motion.raise_vision)
    {
        if (!is_shoot)
        {
            pass_kick_vision_raised_ = true;
        }
        out.send_vision_cmd = true;
        out.vision_mode = 1;
    }
    return motion.completed;
}

void TaskFsm::handle_pass_kick(const FsmInput &in, FsmOutput &out, const PlayingContext &context)
{
    const bool completed = update_kick_motion(in, out, false);
    if (out.send_kick && !params_.single_robot_mode)
    {
        pass_kick_sent_ = true;
        pass_kick_started_at_ = in.now_seconds;
    }
    if (pass_kick_sent_ && !pass_kick_confirmed_ && !params_.single_robot_mode)
    {
        if (context.teammate_data_usable && in.teammate_pass_count > pass_count_)
        {
            pass_count_ = in.teammate_pass_count;
            pass_kick_confirmed_ = true;
        }
        else if (context.local_ball_far_from_kicker && !ball_camera_edge_visible(in) &&
                 in.now_seconds - pass_kick_started_at_ < params_.pass_receive_timeout)
        {
            pass_count_ = std::max(pass_count_, context.teammate_data_usable ? in.teammate_pass_count : 0) + 1;
            pass_kick_confirmed_ = true;
        }
    }
    if (completed)
    {
        if (!params_.single_robot_mode)
        {
            change_play_sub_state(PlaySubState::PASS_WAIT, in, out);
            handle_pass_wait(in, out, context);
        }
        else
        {
            pass_count_ = 0;
            change_play_sub_state(PlaySubState::SEARCH, in, out);
            out.send_walk = false;
            handle_search(in, out, context);
        }
    }
    if (play_sub_state_ == PlaySubState::PASS_KICK && pass_kick_vision_raised_ && ball_camera_edge_visible(in))
    {
        const double yaw = pass_kick_edge_yaw(in, params_.vision_alignment.max_vyaw);
        if (yaw != 0.0)
        {
            set_walk_output(out, 0.0, 0.0, yaw, 1.0);
        }
    }
}

void TaskFsm::handle_shoot_kick(const FsmInput &in, FsmOutput &out, const PlayingContext &context)
{
    if (update_kick_motion(in, out, true))
    {
        change_play_sub_state(PlaySubState::SEARCH, in, out);
        out.send_walk = false;
        handle_search(in, out, context);
    }
}

void TaskFsm::handle_receive(const FsmInput &in, FsmOutput &out, const PlayingContext &context)
{
    const bool pass_complete =
        context.teammate_is_passing && is_play_sub_state(in.teammate_sub_state, PlaySubState::PASS_WAIT);
    PassReceiveInput receive_in = make_pass_receive_input(
        in, params_, context.kick_decision, context.teammate_is_passing, pass_complete,
        context.valid_local_ball_position, context.valid_global_robot_pose, context.teammate_data_usable, pass_count_);
    if (teammate_pass_count_stale(in))
    {
        receive_in.teammate_pass_count = 0;
    }
    const PassReceiveOutput receive_out = pass_receiver_.update(receive_in);

    if (receive_out.pass_confirmed && pass_count_ == 0)
    {
        pass_count_ = std::max(1, receive_in.teammate_pass_count);
    }
    if (receive_out.pass_received)
    {
        change_play_sub_state(PlaySubState::SEARCH, in, out);
        stop_output(out);
        return;
    }
    if (receive_out.timed_out)
    {
        pass_count_ = 0;
        change_play_sub_state(PlaySubState::SEARCH, in, out);
        stop_output(out);
        return;
    }
    if (receive_out.navigation_valid)
    {
        set_navigation_output(out, params_, receive_out.navigation_x, receive_out.navigation_y,
                              receive_out.navigation_theta);
        out.nav.pos_tol = params_.receiver_pos_tolerance;
        out.nav.theta_tol = params_.receiver_theta_tolerance;
    }
    else if (receive_out.search)
    {
        search_for_ball(in, out);
    }
    else
    {
        stop_output(out);
    }
}

// 보행 출력 제한
double TaskFsm::walk_elapsed_seconds(const FsmInput &in) const
{
    if (std::isfinite(in.now_seconds) && has_last_walk_update_)
    {
        const double elapsed = in.now_seconds - last_walk_update_seconds_;
        if (std::isfinite(elapsed) && elapsed > 0.0)
        {
            return elapsed;
        }
    }
    return 0.0;
}

void TaskFsm::limit_walk_command(FsmOutput &out, const FsmInput &in)
{
    const double elapsed_seconds = walk_elapsed_seconds(in);
    if (std::isfinite(in.now_seconds))
    {
        last_walk_update_seconds_ = in.now_seconds;
        has_last_walk_update_ = true;
    }

    if (!out.send_walk && out.send_nav && !out.nav.enable)
    {
        out.send_walk = true;
    }
    if (!out.send_walk)
    {
        walk_limiter_.reset();
        return;
    }
    const bool zero_yaw_requested = out.vyaw == 0.0;
    const LimitedWalkCommand limited = walk_limiter_.limit(out.vx, out.vy, out.vyaw, elapsed_seconds);
    out.vx = limited.vx;
    out.vy = limited.vy;
    out.vyaw = zero_yaw_requested && std::abs(limited.vyaw) <= params_.walk_zero_yaw_command
                   ? params_.walk_zero_yaw_command
                   : limited.vyaw;
}

} // namespace task_planner