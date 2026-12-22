#include "task_planner/fsm.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace task_planner
{
constexpr double kick_preparation_delay_seconds = 2.0;
constexpr double kick_end_timeout_seconds = 5.0;

namespace
{

constexpr int coordination_leader_robot_id = 1;
constexpr double max_translation_change_per_second = 10.0;
constexpr double max_yaw_change_per_second = 4.0;

NavCmdOut ready_nav_command(const FsmParams &params, int robot_id)
{
    const FsmParams::ReadyTarget &target = robot_id == 2 ? params.ready_target_robot2 : params.ready_target_robot1;
    return {true, target.x, target.y, target.theta, 0.10f, 0.15f, true, true};
}

} // namespace

TaskFsm::TaskFsm(const FsmParams &params) : params_(params)
{
    if (!std::isfinite(params_.pass_kick_distance) || params_.pass_kick_distance <= 0.0 ||
        !std::isfinite(params_.pass_receive_timeout) || params_.pass_receive_timeout < 0.0 ||
        !std::isfinite(params_.first_pass_goal_clearance) || params_.first_pass_goal_clearance < 0.0 ||
        !std::isfinite(params_.pass_receiver_front_offset) || params_.pass_receiver_front_offset < 0.0 ||
        !std::isfinite(params_.pass_receiver_lane_offset) || params_.pass_receiver_lane_offset < 0.0 ||
        !std::isfinite(params_.opponent_goal_x) || !std::isfinite(params_.opponent_goal_y) ||
        !std::isfinite(params_.field_length) || !std::isfinite(params_.field_width) || params_.field_length <= 0.0 ||
        params_.field_width <= 0.0 || !std::isfinite(params_.pass_obstacle_clearance) ||
        params_.pass_obstacle_clearance < 0.0 || !std::isfinite(params_.pass_approach_standoff) ||
        params_.pass_approach_standoff < 0.0)
    {
        throw std::invalid_argument("invalid pass-planning parameters");
    }
}

FsmOutput TaskFsm::update(const FsmInput &in)
{
    FsmOutput out;

    if (in.gc_state >= 0 && in.gc_state <= 4)
    {
        change_main_state(static_cast<MainState>(in.gc_state), in, out);
    }

    current_penalty_ = in.gc_penalty;
    if (main_state_ == MainState::SET && has_game_started_ && current_penalty_ != previous_penalty_)
    {
        switch (current_penalty_)
        {
        case 1:
            out.entered_penalty_obstacle = true;
            pass_count_ = 0;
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
        out.send_nav = true;
        out.nav.enable = false;
        out.send_walk = true;
        out.vx = 0.0;
        out.vy = 0.0;
        out.vyaw = 0.0;
        break;

    case MainState::SET:
    case MainState::FINISHED: // 정지
        out.send_nav = true;
        out.nav.enable = false;
        out.send_walk = true;
        out.vx = 0.0;
        out.vy = 0.0;
        out.vyaw = 0.0;
        break;

    case MainState::READY:
        if (has_game_started_)
        {
            out.send_nav = true;
            out.nav.enable = false;
            out.send_walk = true;
            out.vx = 0.0;
            out.vy = 0.0;
            out.vyaw = 0.0;
            break;
        }
        if (out.send_nav && out.nav.enable)
        {
            break;
        }
        if (in.nav_arrived)
        {
            out.send_nav = true;
            out.nav.enable = false;
            out.send_walk = true;
            out.vx = 0.0;
            out.vy = 0.0;
            out.vyaw = 0.0;
        }
        else // left 진영 내 지정된 위치로 이동
        {
            out.send_nav = true;
            out.nav = ready_nav_command(params_, in.robot_id);
        }
        break;

    case MainState::PLAYING:
        handle_playing(in, out);
        break;
    }

    limit_walk_command(out, in);
    return out;
}

void TaskFsm::limit_walk_command(FsmOutput &out, const FsmInput &in)
{
    double elapsed_seconds = 0.0;
    if (std::isfinite(in.now_seconds))
    {
        if (has_last_walk_update_)
        {
            const double elapsed = in.now_seconds - last_walk_update_seconds_;
            if (std::isfinite(elapsed) && elapsed > 0.0)
            {
                elapsed_seconds = elapsed;
            }
        }
        last_walk_update_seconds_ = in.now_seconds;
        has_last_walk_update_ = true;
    }

    if (!out.send_walk && out.send_nav && !out.nav.enable)
    {
        out.send_walk = true;
    }
    if (!out.send_walk)
    {
        last_walk_vx_ = 0.0;
        last_walk_vy_ = 0.0;
        last_walk_vyaw_ = 0.0;
        return;
    }

    const double delta_vx = out.vx - last_walk_vx_;
    const double delta_vy = out.vy - last_walk_vy_;
    const double delta_speed = std::hypot(delta_vx, delta_vy);
    const double max_translation_change = max_translation_change_per_second * elapsed_seconds;
    if (delta_speed > max_translation_change && delta_speed > 0.0)
    {
        const double scale = max_translation_change / delta_speed;
        out.vx = last_walk_vx_ + delta_vx * scale;
        out.vy = last_walk_vy_ + delta_vy * scale;
    }

    const double delta_vyaw = out.vyaw - last_walk_vyaw_;
    const double max_yaw_change = max_yaw_change_per_second * elapsed_seconds;
    if (std::abs(delta_vyaw) > max_yaw_change)
    {
        out.vyaw = last_walk_vyaw_ + std::copysign(max_yaw_change, delta_vyaw);
    }

    last_walk_vx_ = out.vx;
    last_walk_vy_ = out.vy;
    last_walk_vyaw_ = out.vyaw;
}

void TaskFsm::change_main_state(MainState next_main, const FsmInput &in, FsmOutput &out)
{
    if (main_state_ == next_main)
    {
        return;
    }

    main_state_ = next_main;
    align_count_ = 0;
    if (next_main == MainState::INITIAL)
    {
        kick_coordinator_.reset();
    }
    receive_wait_started_at_ = -1.0;
    pass_wait_started_at_ = -1.0;
    receive_timed_out_ = false;
    receive_target_frozen_ = false;
    receive_ball_confirmed_ = false;
    receive_target_stable_frames_ = 0;

    switch (main_state_)
    {
    case MainState::INITIAL:
        pass_count_ = 0;
        out.send_nav = true;
        out.nav.enable = false;
        out.send_walk = true;
        out.vx = 0.0;
        out.vy = 0.0;
        out.vyaw = 0.0;

        if (!has_game_started_)
        {
            out.entered_first_initial = true;
        }
        break;

    case MainState::READY:
        if (has_game_started_)
        {
            out.send_nav = true;
            out.nav.enable = false;
            out.send_walk = true;
            out.vx = 0.0;
            out.vy = 0.0;
            out.vyaw = 0.0;
            break;
        }
        out.send_set_yaw = true;
        out.send_nav = true;
        out.nav = ready_nav_command(params_, in.robot_id);
        break;

    case MainState::SET:
        out.send_nav = true;
        out.nav.enable = false;
        out.send_walk = true;
        out.vx = 0.0;
        out.vy = 0.0;
        out.vyaw = 0.0;
        break;

    case MainState::PLAYING: {
        has_game_started_ = true;
        FsmInput dummy{}; // agument 맞추기
        change_play_sub_state(PlaySubState::SEARCH, dummy, out);
        break;
    }

    case MainState::FINISHED:
        has_game_started_ = false;
        out.send_nav = true;
        out.nav.enable = false;
        out.send_walk = true;
        out.vx = 0.0;
        out.vy = 0.0;
        out.vyaw = 0.0;
        break;
    }
}

void TaskFsm::change_play_sub_state(PlaySubState next_sub, const FsmInput &in, FsmOutput &out)
{
    play_sub_state_ = next_sub;
    align_count_ = 0;

    switch (play_sub_state_)
    {
    case PlaySubState::SEARCH:
        out.send_nav = true;
        out.nav.enable = false;
        out.send_vision_cmd = true;
        out.vision_mode = 1;
        search_rotation_radians_ = 0.0;
        search_theta_initialized_ = false;
        search_kick_camera_active_ = false;
        break;

    case PlaySubState::APPROACH: {
        const float target_theta = static_cast<float>(
            std::atan2(params_.opponent_goal_y - in.ball_global_y, params_.opponent_goal_x - in.ball_global_x));
        out.send_nav = true;
        out.nav = {true,
                   in.ball_global_x,
                   in.ball_global_y,
                   target_theta,
                   0.15f,
                   0.20f,
                   /*forbid_right_half=*/false,
                   /*avoid_ball=*/false};
        break;
    }

    case PlaySubState::ALIGN:
        out.send_nav = true;
        out.nav.enable = false;
        vision_aligner_.reset();
        out.send_vision_cmd = true;
        out.vision_mode = 2;
        break;

    case PlaySubState::PASS_KICK:
        out.send_nav = true;
        out.nav.enable = false;
        out.send_walk = true;
        out.vx = 0.0;
        out.vy = 0.0;
        out.vyaw = 0.0;
        kick_prepare_started_at_ = in.now_seconds;
        kick_started_at_ = -1.0;
        kick_command_sent_ = false;
        break;

    case PlaySubState::SHOOT_KICK:
        out.send_nav = true;
        out.nav.enable = false;
        out.send_walk = true;
        out.vx = 0.0;
        out.vy = 0.0;
        out.vyaw = 0.0;
        kick_prepare_started_at_ = in.now_seconds;
        kick_started_at_ = -1.0;
        kick_command_sent_ = false;
        break;

    case PlaySubState::RECEIVE:
        out.send_nav = true;
        out.nav.enable = false;
        receive_target_frozen_ = false;
        receive_ball_confirmed_ = false;
        receive_target_stable_frames_ = 0;
        break;

    case PlaySubState::PASS_WAIT:
    case PlaySubState::SUPPORT:
        out.send_nav = true;
        out.nav.enable = false;
        out.send_walk = true;
        out.vx = 0.0;
        out.vy = 0.0;
        out.vyaw = 0.0;
        break;
    }
}

bool TaskFsm::update_kick_motion(const FsmInput &in, FsmOutput &out, bool is_shoot)
{
    if (!kick_command_sent_)
    {
        out.send_nav = true;
        out.nav.enable = false;
        out.send_walk = true;
        out.vx = 0.0;
        out.vy = 0.0;
        out.vyaw = 0.0;

        if (in.now_seconds - kick_prepare_started_at_ >= kick_preparation_delay_seconds)
        {
            out.reset_motion_done = true;
            out.send_kick = true;
            out.is_shoot = is_shoot;
            out.kick_foot = active_kick_foot_;
            kick_command_sent_ = true;
            kick_started_at_ = in.now_seconds;
        }
        return false;
    }

    if (in.motion_done)
    {
        return true;
    }
    if (in.now_seconds - kick_started_at_ >= kick_end_timeout_seconds)
    {
        out.kick_end_timed_out = true;
        return true;
    }
    return false;
}

void TaskFsm::handle_playing(const FsmInput &in, FsmOutput &out)
{
    const bool ball_detected = in.ball_detected;
    const bool fresh_ball_observation = in.is_vision_fresh && ball_detected;
    const double ball_dist = std::hypot(in.ball_rel_x, in.ball_rel_y);
    const bool has_valid_rel_ball =
        std::isfinite(in.ball_rel_x) && std::isfinite(in.ball_rel_y) && std::isfinite(ball_dist) && ball_dist > 1e-4;
    const bool valid_ball_position = fresh_ball_observation && has_valid_rel_ball;
    const bool teammate_data_usable = !params_.single_robot_mode && in.teammate_data_fresh;
    const bool teammate_is_playing =
        teammate_data_usable && in.teammate_main_state == static_cast<int>(MainState::PLAYING);
    const int coordinated_pass_count = std::max(pass_count_, teammate_data_usable ? in.teammate_pass_count : 0);
    const bool valid_global_robot_pose = in.is_vision_fresh && std::isfinite(in.robot_global_x) &&
                                         std::isfinite(in.robot_global_y) && std::isfinite(in.robot_global_theta);
    KickCoordinationInput kick_input;
    kick_input.robot_id = in.robot_id;
    kick_input.pass_count = coordinated_pass_count;
    kick_input.ball_detected = ball_detected;
    kick_input.ball_x = in.ball_global_x;
    kick_input.ball_y = in.ball_global_y;
    kick_input.robot_x = in.robot_global_x;
    kick_input.robot_y = in.robot_global_y;
    kick_input.robot_theta = in.robot_global_theta;
    const bool backup_coordinator = !params_.single_robot_mode && in.robot_id == 2 &&
                                    in.teammate_robot_id == coordination_leader_robot_id &&
                                    (!teammate_data_usable || in.teammate_penalty_active);
    kick_input.teammate_data_fresh = teammate_data_usable;
    kick_input.teammate_playing = teammate_is_playing;
    kick_input.teammate_robot_id = in.teammate_robot_id;
    kick_input.teammate_robot_x = in.teammate_robot_global_x;
    kick_input.teammate_robot_y = in.teammate_robot_global_y;
    kick_input.teammate_ball_detected = teammate_data_usable && in.teammate_ball_detected;
    kick_input.teammate_ball_x = in.teammate_ball_global_x;
    kick_input.teammate_ball_y = in.teammate_ball_global_y;
    kick_input.teammate_robot_theta = in.teammate_global_theta;
    kick_input.opponent_goal_x = params_.opponent_goal_x;
    kick_input.opponent_goal_y = params_.opponent_goal_y;
    kick_input.first_pass_goal_clearance = params_.first_pass_goal_clearance;
    kick_input.receiver_front_offset = params_.pass_receiver_front_offset;
    kick_input.receiver_lane_offset = params_.pass_receiver_lane_offset;
    kick_input.field_length = params_.field_length;
    kick_input.field_width = params_.field_width;
    kick_input.obstacle_clearance = params_.pass_obstacle_clearance;
    kick_input.approach_standoff = params_.pass_approach_standoff;
    kick_input.obstacles = in.obstacles;
    KickDecision kick_decision;
    if (params_.single_robot_mode || in.robot_id == coordination_leader_robot_id || backup_coordinator)
    {
        kick_decision = kick_coordinator_.decide(kick_input, params_.pass_kick_distance);
        if (!params_.single_robot_mode && (in.robot_id == coordination_leader_robot_id || backup_coordinator))
        {
            out.coordination_valid = kick_decision.ball_available && kick_decision.kicker_id > 0;
            out.kicker_id = kick_decision.kicker_id;
            out.kick_origin_x = kick_decision.kick_origin_x;
            out.kick_origin_y = kick_decision.kick_origin_y;
            out.receive_target_valid = kick_decision.receive_target_valid;
            out.receive_target_x = kick_decision.receive_x;
            out.receive_target_y = kick_decision.receive_y;
        }
    }
    else if (teammate_data_usable && in.teammate_robot_id == coordination_leader_robot_id &&
             in.teammate_main_state == static_cast<int>(MainState::PLAYING) && in.teammate_coordination_valid)
    {
        kick_decision.ball_available = true;
        kick_decision.kicker_id = in.teammate_kicker_id;
        kick_decision.is_kicker = in.robot_id == in.teammate_kicker_id;
        kick_decision.receive_target_valid = in.teammate_receive_target_valid;
        kick_decision.kick_origin_x = in.teammate_kick_origin_x;
        kick_decision.kick_origin_y = in.teammate_kick_origin_y;
        kick_decision.receive_x = in.teammate_receive_target_x;
        kick_decision.receive_y = in.teammate_receive_target_y;
        kick_decision.pass_heading = std::atan2(kick_decision.receive_y - kick_decision.kick_origin_y,
                                                kick_decision.receive_x - kick_decision.kick_origin_x);
    }
    const auto &camera_edges = in.ball_camera_edges;
    const bool camera_edge_visible =
        in.is_vision_fresh && (camera_edges.top || camera_edges.bottom || camera_edges.left || camera_edges.right);
    if (camera_edge_visible && play_sub_state_ == PlaySubState::ALIGN && kick_decision.is_kicker)
    {
        const AlignOutput recovery = vision_aligner_.recover_from_camera_edge(camera_edges);
        out.send_nav = true;
        out.nav.enable = false;
        out.send_walk = true;
        out.vx = recovery.vx;
        out.vy = recovery.vy;
        out.vyaw = 0.0;
        out.flag = 1.0;
        return;
    }

    const bool teammate_is_passing =
        teammate_is_playing && (in.teammate_sub_state == static_cast<int>(PlaySubState::PASS_KICK) ||
                                in.teammate_sub_state == static_cast<int>(PlaySubState::PASS_WAIT));

    const auto set_approach_command = [&]() {
        const double goal_heading = std::atan2(params_.opponent_goal_y - kick_decision.kick_origin_y,
                                               params_.opponent_goal_x - kick_decision.kick_origin_x);
        const double target_theta =
            pass_count_ == 0 && kick_decision.receive_target_valid ? kick_decision.pass_heading : goal_heading;
        const double approach_x = kick_decision.kick_origin_x - params_.pass_approach_standoff * std::cos(target_theta);
        const double approach_y = kick_decision.kick_origin_y - params_.pass_approach_standoff * std::sin(target_theta);
        out.send_nav = true;
        out.nav = {true,
                   static_cast<float>(approach_x),
                   static_cast<float>(approach_y),
                   static_cast<float>(target_theta),
                   0.15f,
                   0.20f,
                   /*forbid_right_half=*/false,
                   /*avoid_ball=*/false};
    };

    const bool can_track_ball =
        (kick_decision.ball_available && kick_decision.is_kicker) || play_sub_state_ == PlaySubState::RECEIVE;
    const bool valid_ball_for_navigation = ball_detected && can_track_ball;
    const bool valid_ball_for_tracking = valid_ball_position && can_track_ball;
    if (valid_ball_for_navigation)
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

    const bool teammate_pass_active = teammate_is_playing && in.teammate_pass_count > 0;
    const bool pass_in_progress =
        play_sub_state_ == PlaySubState::PASS_KICK || play_sub_state_ == PlaySubState::PASS_WAIT ||
        play_sub_state_ == PlaySubState::SHOOT_KICK || pass_count_ > 0 || teammate_pass_active || teammate_is_passing;
    if (!kick_decision.ball_available && !pass_in_progress && lost_count_ > params_.max_lost_frames)
    {
        receive_wait_started_at_ = -1.0;
        receive_target_frozen_ = false;
        receive_timed_out_ = false;
        if (play_sub_state_ != PlaySubState::SEARCH)
        {
            change_play_sub_state(PlaySubState::SEARCH, in, out);
        }
    }

    if (!teammate_data_usable || in.teammate_sub_state != static_cast<int>(PlaySubState::PASS_WAIT))
    {
        receive_timed_out_ = false;
    }

    if (play_sub_state_ == PlaySubState::PASS_WAIT)
    {
        if (backup_coordinator)
        {
            if (in.teammate_main_state == static_cast<int>(MainState::INITIAL))
            {
                pass_count_ = 0;
            }
            pass_wait_started_at_ = -1.0;
            change_play_sub_state(PlaySubState::SEARCH, in, out);
            return;
        }

        const bool receiver_started_attack = teammate_data_usable && in.teammate_pass_count >= pass_count_ &&
                                             in.teammate_pass_count > 0 &&
                                             in.teammate_sub_state != static_cast<int>(PlaySubState::RECEIVE);
        const bool receiver_aborted = teammate_data_usable &&
                                      in.teammate_sub_state != static_cast<int>(PlaySubState::RECEIVE) &&
                                      in.teammate_pass_count == 0;
        const bool timed_out =
            pass_wait_started_at_ >= 0.0 && in.now_seconds - pass_wait_started_at_ >= params_.pass_receive_timeout;

        if (receiver_started_attack)
        {
            pass_count_ = std::max(pass_count_, in.teammate_pass_count);
            change_play_sub_state(PlaySubState::SUPPORT, in, out);
        }
        else if (receiver_aborted || timed_out)
        {
            pass_count_ = 0;
            pass_wait_started_at_ = -1.0;
            change_play_sub_state(PlaySubState::SEARCH, in, out);
        }
        return;
    }

    if (play_sub_state_ == PlaySubState::SUPPORT && pass_count_ == 0)
    {
        change_play_sub_state(PlaySubState::SEARCH, in, out);
    }

    if (play_sub_state_ == PlaySubState::SUPPORT)
    {
        const bool became_kicker = kick_decision.ball_available && kick_decision.is_kicker && pass_count_ > 0;
        const bool teammate_needs_receiver = kick_decision.ball_available && !kick_decision.is_kicker &&
                                             kick_decision.receive_target_valid && pass_count_ == 0 &&
                                             in.teammate_pass_count == 0;
        const bool teammate_ready_for_new_play = teammate_is_playing && in.teammate_pass_count == 0 &&
                                                 in.teammate_sub_state == static_cast<int>(PlaySubState::SEARCH) &&
                                                 (kick_decision.is_kicker || pass_count_ > in.teammate_pass_count);

        if (became_kicker)
        {
            change_play_sub_state(PlaySubState::SEARCH, in, out);
        }
        else if (teammate_needs_receiver)
        {
            change_play_sub_state(PlaySubState::RECEIVE, in, out);
        }
        else if (teammate_ready_for_new_play)
        {
            pass_count_ = 0;
            change_play_sub_state(PlaySubState::SEARCH, in, out);
        }
        else if (backup_coordinator)
        {
            if (in.teammate_main_state == static_cast<int>(MainState::INITIAL))
            {
                pass_count_ = 0;
            }
            change_play_sub_state(PlaySubState::SEARCH, in, out);
        }
        else
        {
            out.send_nav = true;
            out.nav.enable = false;
            out.send_walk = true;
            out.vx = 0.0;
            out.vy = 0.0;
            out.vyaw = 0.0;
            return;
        }
    }

    const bool in_kick_motion =
        play_sub_state_ == PlaySubState::PASS_KICK || play_sub_state_ == PlaySubState::SHOOT_KICK;
    if (kick_decision.ball_available && !in_kick_motion && play_sub_state_ != PlaySubState::RECEIVE &&
        !kick_decision.is_kicker && !receive_timed_out_ && pass_count_ == 0)
    {
        change_play_sub_state(PlaySubState::RECEIVE, in, out);
    }
    else if (kick_decision.ball_available && !in_kick_motion && play_sub_state_ != PlaySubState::RECEIVE &&
             !kick_decision.is_kicker && !receive_timed_out_ && pass_count_ > 0)
    {
        change_play_sub_state(PlaySubState::SUPPORT, in, out);
        return;
    }
    else if (play_sub_state_ == PlaySubState::RECEIVE &&
             (backup_coordinator ||
              (kick_decision.is_kicker &&
               (!teammate_data_usable || (in.teammate_sub_state != static_cast<int>(PlaySubState::PASS_KICK) &&
                                          in.teammate_sub_state != static_cast<int>(PlaySubState::PASS_WAIT))))))
    {
        if (backup_coordinator && in.teammate_main_state == static_cast<int>(MainState::INITIAL))
        {
            pass_count_ = 0;
        }
        receive_wait_started_at_ = -1.0;
        receive_target_frozen_ = false;
        receive_target_stable_frames_ = 0;
        change_play_sub_state(PlaySubState::SEARCH, in, out);
    }

    switch (play_sub_state_)
    {
    case PlaySubState::SEARCH:
        if (kick_decision.ball_available && kick_decision.is_kicker && !ball_detected)
        {
            change_play_sub_state(PlaySubState::APPROACH, in, out);
            set_approach_command();
            return;
        }
        if (valid_ball_for_navigation && detect_count_ >= params_.min_detect_frames)
        {
            if (valid_ball_for_tracking && ball_dist <= params_.d_enter)
            {
                change_play_sub_state(PlaySubState::ALIGN, in, out);
            }
            else
            {
                change_play_sub_state(PlaySubState::APPROACH, in, out);
                set_approach_command();
            }
            return;
        }

        if (std::isfinite(in.robot_global_theta))
        {
            if (!search_theta_initialized_)
            {
                search_last_theta_ = in.robot_global_theta;
                search_theta_initialized_ = true;
            }
            else
            {
                const double full_turn = 2.0 * std::acos(-1.0);
                const double yaw_delta = std::remainder(in.robot_global_theta - search_last_theta_, full_turn);
                search_rotation_radians_ = std::max(0.0, search_rotation_radians_ + yaw_delta);
                search_last_theta_ = in.robot_global_theta;

                if (search_rotation_radians_ >= full_turn)
                {
                    search_rotation_radians_ = 0.0;
                    search_kick_camera_active_ = !search_kick_camera_active_;
                    out.send_vision_cmd = true;
                    out.vision_mode = search_kick_camera_active_ ? 3 : 1;
                }
            }
        }
        else
        {
            search_theta_initialized_ = false;
        }

        out.send_nav = true;
        out.nav.enable = false;
        out.send_walk = true;
        out.vx = 0.0;
        out.vy = 0.0;
        out.vyaw = 4.0;
        out.flag = 1.0;
        break;

    case PlaySubState::APPROACH: {
        if (lost_count_ > params_.max_lost_frames && !kick_decision.ball_available)
        {
            change_play_sub_state(PlaySubState::SEARCH, in, out);
            return;
        }
        if (valid_ball_for_tracking && (ball_dist <= params_.d_enter || in.nav_arrived))
        {
            change_play_sub_state(PlaySubState::ALIGN, in, out);
            return;
        }

        set_approach_command();
        break;
    }

    case PlaySubState::ALIGN: {
        if (lost_count_ > params_.max_lost_frames)
        {
            change_play_sub_state(PlaySubState::SEARCH, in, out);
            return;
        }
        if (valid_ball_for_tracking && ball_dist > params_.d_exit)
        {
            change_play_sub_state(PlaySubState::APPROACH, in, out);
            set_approach_command();
            return;
        }

        out.send_nav = true;
        out.nav.enable = false;

        if (!valid_ball_for_tracking)
        {
            out.send_walk = true;
            out.vx = 0.0;
            out.vy = 0.0;
            out.vyaw = 0.0;
            return;
        }

        AlignInput align_in;
        align_in.ball_x = in.ball_rel_x;
        align_in.ball_y = in.ball_rel_y;
        align_in.now_seconds = in.now_seconds;
        if (pass_count_ == 0 && !kick_decision.receive_target_valid && !params_.single_robot_mode)
        {
            out.send_walk = true;
            out.vx = 0.0;
            out.vy = 0.0;
            out.vyaw = 0.0;
            return;
        }
        const double target_heading =
            pass_count_ == 0 && kick_decision.receive_target_valid
                ? kick_decision.pass_heading
                : std::atan2(params_.opponent_goal_y - in.ball_global_y, params_.opponent_goal_x - in.ball_global_x);
        align_in.yaw_err = std::remainder(target_heading - in.robot_global_theta, 2.0 * std::acos(-1.0));

        const AlignOutput align_out = vision_aligner_.compute(align_in);

        if (align_out.is_aligned)
        {
            align_count_++;
            active_kick_foot_ = align_out.foot;
            out.send_walk = true;
            out.vx = align_out.vx;
            out.vy = align_out.vy;
            out.vyaw = align_out.vyaw;

            if (align_count_ >= params_.min_align_frames && std::abs(last_walk_vx_) <= 1e-6 &&
                std::abs(last_walk_vy_) <= 1e-6 && std::abs(last_walk_vyaw_) <= 1e-6)
            {
                if (pass_count_ == 0)
                {
                    if (params_.single_robot_mode ||
                        (teammate_is_playing && in.teammate_sub_state == static_cast<int>(PlaySubState::RECEIVE)))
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
            out.send_walk = true;
            out.vx = align_out.vx;
            out.vy = align_out.vy;
            out.vyaw = align_out.vyaw;
            out.flag = 1.0;
        }
        break;
    }

    case PlaySubState::PASS_KICK:
        if (update_kick_motion(in, out, false))
        {
            if (!params_.single_robot_mode)
            {
                pass_wait_started_at_ = in.now_seconds;
                change_play_sub_state(PlaySubState::PASS_WAIT, in, out);
            }
            else
            {
                pass_count_ = 0;
                change_play_sub_state(PlaySubState::SEARCH, in, out);
            }
        }
        break;

    case PlaySubState::SHOOT_KICK:
        if (update_kick_motion(in, out, true))
        {
            change_play_sub_state(PlaySubState::SEARCH, in, out);
        }
        break;

    case PlaySubState::RECEIVE: {
        const bool teammate_is_passing =
            teammate_is_playing && (in.teammate_sub_state == static_cast<int>(PlaySubState::PASS_KICK) ||
                                    in.teammate_sub_state == static_cast<int>(PlaySubState::PASS_WAIT));
        if (teammate_is_passing && valid_ball_position)
        {
            receive_ball_confirmed_ = true;
        }
        const bool pass_complete =
            teammate_is_playing && in.teammate_sub_state == static_cast<int>(PlaySubState::PASS_WAIT);
        if (pass_complete && receive_wait_started_at_ < 0.0)
        {
            receive_wait_started_at_ = in.now_seconds;
        }

        if (pass_complete && receive_ball_confirmed_)
        {
            pass_count_ = std::max(pass_count_ + 1, in.teammate_pass_count + 1);
            receive_ball_confirmed_ = false;
            receive_wait_started_at_ = -1.0;
            receive_timed_out_ = false;
            receive_target_frozen_ = false;
            receive_target_stable_frames_ = 0;
            change_play_sub_state(PlaySubState::SEARCH, in, out);
            out.send_nav = true;
            out.nav.enable = false;
            out.send_walk = true;
            out.vx = 0.0;
            out.vy = 0.0;
            out.vyaw = 0.0;
            return;
        }

        const bool receive_timed_out = receive_wait_started_at_ >= 0.0 &&
                                       in.now_seconds - receive_wait_started_at_ >= params_.pass_receive_timeout;
        if (receive_timed_out)
        {
            pass_count_ = 0;
            receive_ball_confirmed_ = false;
            receive_wait_started_at_ = -1.0;
            receive_timed_out_ = true;
            receive_target_frozen_ = false;
            receive_target_stable_frames_ = 0;
            change_play_sub_state(PlaySubState::SEARCH, in, out);
            out.send_nav = true;
            out.nav.enable = false;
            out.send_walk = true;
            out.vx = 0.0;
            out.vy = 0.0;
            out.vyaw = 0.0;
            return;
        }

        if (teammate_is_passing && !receive_target_frozen_ && kick_decision.receive_target_valid)
        {
            const bool finite_target =
                std::isfinite(kick_decision.receive_x) &&
                std::isfinite(kick_decision.receive_y) &&
                std::isfinite(kick_decision.pass_heading);
            const bool inside_field =
                finite_target &&
                std::abs(kick_decision.receive_x) <= params_.field_length * 0.5 &&
                std::abs(kick_decision.receive_y) <= params_.field_width * 0.5;

            if (inside_field)
            {
                const double target_dx = kick_decision.receive_x - receive_target_candidate_x_;
                const double target_dy = kick_decision.receive_y - receive_target_candidate_y_;
                const bool same_target =
                    receive_target_stable_frames_ == 0 ||
                    std::hypot(target_dx, target_dy) <= 0.25;

                if (same_target)
                {
                    receive_target_candidate_x_ = kick_decision.receive_x;
                    receive_target_candidate_y_ = kick_decision.receive_y;
                    receive_target_candidate_theta_ = kick_decision.pass_heading;
                    receive_target_stable_frames_++;
                }
                else
                {
                    receive_target_candidate_x_ = kick_decision.receive_x;
                    receive_target_candidate_y_ = kick_decision.receive_y;
                    receive_target_candidate_theta_ = kick_decision.pass_heading;
                    receive_target_stable_frames_ = 1;
                }

                if (pass_complete && receive_target_stable_frames_ >= 3)
                {
                    receive_target_x_ = receive_target_candidate_x_;
                    receive_target_y_ = receive_target_candidate_y_;
                    receive_target_theta_ = receive_target_candidate_theta_;
                    receive_target_frozen_ = true;
                }
            }
            else
            {
                receive_target_stable_frames_ = 0;
            }
        }
        const bool use_frozen_target = teammate_is_passing && receive_target_frozen_;
        const bool receive_target_valid = use_frozen_target || kick_decision.receive_target_valid;
        const double receive_x = use_frozen_target ? receive_target_x_ : kick_decision.receive_x;
        const double receive_y = use_frozen_target ? receive_target_y_ : kick_decision.receive_y;
        const double receive_theta =
            use_frozen_target ? receive_target_theta_ : kick_decision.pass_heading;
        if (receive_target_valid)
        {
            out.send_nav = true;
            out.nav = {true,
                       static_cast<float>(receive_x),
                       static_cast<float>(receive_y),
                       static_cast<float>(receive_theta),
                       0.15f,
                       0.20f,
                       /*forbid_right_half=*/false,
                       /*avoid_ball=*/false};
        }
        else
        {
            double fallback_ball_x = 0.0;
            double fallback_ball_y = 0.0;
            bool fallback_ball_valid = false;
            if (valid_ball_position)
            {
                const double robot_theta = in.robot_global_theta;
                const double cos_theta = std::cos(robot_theta);
                const double sin_theta = std::sin(robot_theta);
                const double ball_dx = cos_theta * in.ball_rel_x - sin_theta * in.ball_rel_y;
                const double ball_dy = sin_theta * in.ball_rel_x + cos_theta * in.ball_rel_y;
                fallback_ball_x = in.robot_global_x + ball_dx;
                fallback_ball_y = in.robot_global_y + ball_dy;
                fallback_ball_valid = std::isfinite(fallback_ball_x) && std::isfinite(fallback_ball_y);
            }
            else if (kick_decision.ball_available && std::isfinite(kick_decision.kick_origin_x) &&
                     std::isfinite(kick_decision.kick_origin_y))
            {
                fallback_ball_x = kick_decision.kick_origin_x;
                fallback_ball_y = kick_decision.kick_origin_y;
                fallback_ball_valid = true;
            }
            else if (teammate_data_usable && in.teammate_ball_detected && std::isfinite(in.teammate_ball_global_x) &&
                     std::isfinite(in.teammate_ball_global_y))
            {
                fallback_ball_x = in.teammate_ball_global_x;
                fallback_ball_y = in.teammate_ball_global_y;
                fallback_ball_valid = true;
            }

            const double ball_dx = fallback_ball_x - in.robot_global_x;
            const double ball_dy = fallback_ball_y - in.robot_global_y;
            const double ball_distance = std::hypot(ball_dx, ball_dy);
            if (fallback_ball_valid && valid_global_robot_pose && pass_count_ == 0 &&
                ball_distance > params_.pass_approach_standoff)
            {
                const double heading = std::atan2(ball_dy, ball_dx);
                const double target_x = fallback_ball_x - params_.pass_approach_standoff * std::cos(heading);
                const double target_y = fallback_ball_y - params_.pass_approach_standoff * std::sin(heading);
                out.send_nav = true;
                out.nav = {true,
                           static_cast<float>(target_x),
                           static_cast<float>(target_y),
                           static_cast<float>(heading),
                           0.15f,
                           0.20f,
                           /*forbid_right_half=*/false,
                           /*avoid_ball=*/false};
            }
            else
            {
                out.send_nav = true;
                out.nav.enable = false;
                out.send_walk = true;
                out.vx = 0.0;
                out.vy = 0.0;
                out.vyaw = 0.0;
            }
        }
        break;
    }

    case PlaySubState::PASS_WAIT:
    case PlaySubState::SUPPORT:
        break;
    }
}

} // namespace task_planner