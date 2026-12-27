#include "task_planner/task_planner.hpp"

#include <cmath>
#include <cstring>

namespace task_planner
{

TaskPlanner::TaskPlanner() : Node("task_planner")
{
    // yaml 받아오기
    gamecontroller2master_topic_name =
        declare_parameter<std::string>("gamecontroller2master_topic_name", "gamecontroldata");
    master2ik_topic_name = declare_parameter<std::string>("master2ik_topic_name", "master2ik");
    navCommand_topic_name = declare_parameter<std::string>("navCommand_topic_name", "nav_command");
    navFeedback_topic_name = declare_parameter<std::string>("navFeedback_topic_name", "nav_feedback");
    visionCommand_topic_name = declare_parameter<std::string>("visionCommand_topic_name", "vision_command");
    visionFeedback_topic_name = declare_parameter<std::string>("visionFeedback_topic_name", "vision_feedback");
    vision_observ_topic_name = declare_parameter<std::string>("vision_observ_topic_name", "/vision_packages");
    worldModel_topic_name = declare_parameter<std::string>("worldModel_topic_name", "world_model");
    ik_kick_topic_name = declare_parameter<std::string>("ik_kick_topic_name", "kick_flag");
    ik_kick_end_topic_name = declare_parameter<std::string>("ik_kick_end_topic_name", "kick_flag_end");
    Motion_kick_topic_name = declare_parameter<std::string>("motion_kick_topic_name", "/motion_operator");
    Motion_kick_end_topic_name = declare_parameter<std::string>("motion_kick_topic_end_name", "/motion_end");
    set_yaw_zero_topic_name = declare_parameter<std::string>("set_yaw_zero_topic_name", "/imu/set_yaw_0");
    set_yaw_90_topic_name = declare_parameter<std::string>("set_yaw_90_topic_name", "/imu/set_yaw_90");
    set_yaw_m90_topic_name = declare_parameter<std::string>("set_yaw_m90_topic_name", "/imu/set_yaw_m90");
    set_roll_pitch_topic_name = declare_parameter<std::string>("set_roll_pitch_topic_name", "/imu/set_pitch_roll");
    teamDataTx_topic_name = declare_parameter<std::string>("teamDataTx_topic_name", "/TeamData");
    teamDataRx_topic_name = declare_parameter<std::string>("teamDataRx_topic_name", "/Team2Data");

    robot_id_ = declare_parameter<int>("robot_id", 1);

    vision_timeout_ = declare_parameter<double>("vision_timeout", 0.12);
    teammate_data_timeout_seconds_ = declare_parameter<double>("teammate_data_timeout_seconds", 1.0);
    yaw_settle_delay_seconds_ = declare_parameter<double>("yaw_settle_delay_seconds", 0.2);
    left_motion_kick_number_ = declare_parameter<int>("left_motion_kick_number", 6);
    right_motion_kick_number_ = declare_parameter<int>("right_motion_kick_number", 3);

    FsmParams fsm_params;
    fsm_params.single_robot_mode = declare_parameter<bool>("single_robot_mode", false);
    fsm_params.nav_pos_tolerance = declare_parameter<double>("nav_pos_tolerance", 0.15);
    fsm_params.nav_theta_tolerance = declare_parameter<double>("nav_theta_tolerance", 0.20);
    fsm_params.receiver_pos_tolerance = declare_parameter<double>("receiver_pos_tolerance", 0.15);
    fsm_params.receiver_theta_tolerance = declare_parameter<double>("receiver_theta_tolerance", 0.20);
    fsm_params.receiver_ready_hysteresis = declare_parameter<double>("receiver_ready_hysteresis", 2.0);
    fsm_params.ready_nav_pos_tolerance = declare_parameter<double>("ready_nav_pos_tolerance", 0.10);
    fsm_params.ready_nav_theta_tolerance = declare_parameter<double>("ready_nav_theta_tolerance", 0.15);
    fsm_params.ready_target_robot1.x = declare_parameter<double>("ready_target_robot1_x", -1.0);
    fsm_params.ready_target_robot1.y = declare_parameter<double>("ready_target_robot1_y", 1.0);
    fsm_params.ready_target_robot1.theta = declare_parameter<double>("ready_target_robot1_theta", 0.0);
    fsm_params.ready_target_robot2.x = declare_parameter<double>("ready_target_robot2_x", -1.0);
    fsm_params.ready_target_robot2.y = declare_parameter<double>("ready_target_robot2_y", -1.0);
    fsm_params.ready_target_robot2.theta = declare_parameter<double>("ready_target_robot2_theta", 0.0);
    fsm_params.pass_kick_distance = declare_parameter<double>("pass_kick_distance", 2.0);
    fsm_params.pass_receiver_distance = declare_parameter<double>("pass_receiver_distance", 0.6);
    fsm_params.pass_receiver_front_offset = declare_parameter<double>("pass_receiver_front_offset", 0.2);
    fsm_params.pass_receiver_lane_offset = declare_parameter<double>("pass_receiver_lane_offset", 0.5);
    fsm_params.pass_receiver_lane_switch_threshold =
        declare_parameter<double>("pass_receiver_lane_switch_threshold", 0.25);
    fsm_params.pass_receive_timeout = declare_parameter<double>("pass_receive_timeout", 3.0);
    fsm_params.first_pass_goal_clearance = declare_parameter<double>("first_pass_goal_clearance", 1.4);
    fsm_params.d_enter = declare_parameter<double>("d_enter", 0.45);
    fsm_params.d_exit = declare_parameter<double>("d_exit", 0.60);
    fsm_params.min_detect_frames = declare_parameter<int>("min_detect_frames", 3);
    fsm_params.max_lost_frames = declare_parameter<int>("max_lost_frames", 15);
    fsm_params.min_align_frames = declare_parameter<int>("min_align_frames", 5);
    fsm_params.align_walk_resume_frames = declare_parameter<int>("vision_align_walk_resume_frames", 4);
    fsm_params.align_carry_seconds = declare_parameter<double>("vision_align_carry_seconds", 0.4);
    fsm_params.align_carry_scale = declare_parameter<double>("vision_align_carry_scale", 0.5);
    fsm_params.align_carry_max_speed = declare_parameter<double>("vision_align_carry_max_speed", 10.0);
    fsm_params.kick_delay_seconds = declare_parameter<double>("kick_delay_seconds", 2.0);
    fsm_params.kick_end_timeout_seconds = declare_parameter<double>("kick_end_timeout_seconds", 5.0);
    fsm_params.receive_target_stable_distance = declare_parameter<double>("receive_target_stable_distance", 0.25);
    fsm_params.receive_target_stable_frames = declare_parameter<int>("receive_target_stable_frames", 3);
    fsm_params.walk_max_translation_change_per_second =
        declare_parameter<double>("walk_max_translation_change_per_second", 10.0);
    fsm_params.walk_max_yaw_change_per_second = declare_parameter<double>("walk_max_yaw_change_per_second", 4.0);
    walk_zero_yaw_command_ = declare_parameter<double>("walk_zero_yaw_command", 0.0);
    fsm_params.walk_zero_yaw_command = walk_zero_yaw_command_;
    fsm_params.kick_entry_yaw_tolerance = declare_parameter<double>("kick_entry_yaw_tolerance", 0.0);
    fsm_params.opponent_goal_x1 = declare_parameter<double>("opponent_goal_x1", 4.0);
    fsm_params.opponent_goal_x2 = declare_parameter<double>("opponent_goal_x2", 5.0);
    fsm_params.opponent_goal_y = declare_parameter<double>("opponent_goal_y", 0.0);
    fsm_params.opponent_goal_width = declare_parameter<double>("opponent_goal_width", 1.8);
    fsm_params.opponent_goal_margin = declare_parameter<double>("opponent_goal_margin", 0.10);
    fsm_params.shoot_obstacle_clearance = declare_parameter<double>("shoot_obstacle_clearance", 0.35);
    fsm_params.shoot_heading_hysteresis = declare_parameter<double>("shoot_heading_hysteresis", 0.05);
    fsm_params.shoot_obstacle_near_ball_distance = declare_parameter<double>("shoot_obstacle_near_ball_distance", 0.30);
    fsm_params.shoot_obstacle_near_ball_clearance =
        declare_parameter<double>("shoot_obstacle_near_ball_clearance", 0.15);
    fsm_params.shoot_escape_distance = declare_parameter<double>("shoot_escape_distance", 1.0);
    fsm_params.shoot_escape_field_margin = declare_parameter<double>("shoot_escape_field_margin", 0.35);
    fsm_params.shoot_escape_robot_standoff = declare_parameter<double>("shoot_escape_robot_standoff", 0.30);
    fsm_params.field_length = declare_parameter<double>("field_length", 9.0);
    fsm_params.field_width = declare_parameter<double>("field_width", 6.0);
    fsm_params.pass_obstacle_clearance = declare_parameter<double>("pass_obstacle_clearance", 0.35);
    fsm_params.pass_approach_standoff = declare_parameter<double>("pass_approach_standoff", 0.30);
    fsm_params.vision_alignment.left_kick_x = declare_parameter<double>("vision_left_kick_x", 0.060);
    fsm_params.vision_alignment.left_kick_y = declare_parameter<double>("vision_left_kick_y", 0.065);
    fsm_params.vision_alignment.right_kick_x = declare_parameter<double>("vision_right_kick_x", 0.060);
    fsm_params.vision_alignment.right_kick_y = declare_parameter<double>("vision_right_kick_y", -0.095);
    fsm_params.vision_alignment.foot_switch_hysteresis =
        declare_parameter<double>("vision_foot_switch_hysteresis", 0.04);
    fsm_params.vision_alignment.tol_x = declare_parameter<double>("vision_tol_x", 0.075);
    fsm_params.vision_alignment.tol_y = declare_parameter<double>("vision_tol_y", 0.035);
    fsm_params.vision_alignment.tol_yaw = declare_parameter<double>("vision_tol_yaw", 0.1);
    fsm_params.vision_alignment.align_exit_margin_x = declare_parameter<double>("vision_align_exit_margin_x", 0.01);
    fsm_params.vision_alignment.align_exit_margin_y = declare_parameter<double>("vision_align_exit_margin_y", 0.01);
    fsm_params.vision_alignment.align_exit_margin_yaw = declare_parameter<double>("vision_align_exit_margin_yaw", 0.02);
    fsm_params.vision_alignment.align_exit_frames = declare_parameter<int>("vision_align_exit_frames", 3);
    fsm_params.vision_alignment.kp_x = declare_parameter<double>("vision_kp_x", 40.0);
    fsm_params.vision_alignment.kp_y = declare_parameter<double>("vision_kp_y", 40.0);
    fsm_params.vision_alignment.kp_yaw = declare_parameter<double>("vision_kp_yaw", 10.0);
    fsm_params.vision_alignment.max_vx = declare_parameter<double>("vision_max_vx", 40.0);
    fsm_params.vision_alignment.max_vy = declare_parameter<double>("vision_max_vy", 40.0);
    fsm_params.vision_alignment.max_vyaw = declare_parameter<double>("vision_max_vyaw", 4.0);
    fsm_params.vision_alignment.yaw_align_threshold = declare_parameter<double>("vision_yaw_align_threshold", 0.18);
    fsm_params.vision_alignment.translation_yaw_limit =
        declare_parameter<double>("vision_align_translation_yaw_limit", 1.0);
    fsm_params.vision_alignment.yaw_center_x = declare_parameter<double>("vision_yaw_center_x", 0.14);
    fsm_params.vision_alignment.yaw_center_y = declare_parameter<double>("vision_yaw_center_y", 0.0);
    fsm_params.vision_alignment.yaw_center_tol_x = declare_parameter<double>("vision_yaw_center_tol_x", 0.04);
    fsm_params.vision_alignment.yaw_center_tol_y = declare_parameter<double>("vision_yaw_center_tol_y", 0.075);
    fsm_params.vision_alignment.yaw_center_exit_margin =
        declare_parameter<double>("vision_yaw_center_exit_margin", 0.02);
    fsm_params.vision_alignment.minimum_translation_speed =
        declare_parameter<double>("vision_minimum_translation_speed", 6.0);
    fsm_params.vision_alignment.camera_edge_recovery_speed =
        declare_parameter<double>("vision_camera_edge_recovery_speed", 20.0);
    fsm_params.vision_alignment.obstacle_clearance = declare_parameter<double>("vision_obstacle_clearance", 0.18);
    fsm_params.vision_alignment.obstacle_avoid_distance =
        declare_parameter<double>("vision_obstacle_avoid_distance", 0.60);
    fsm_params.vision_alignment.obstacle_ball_clearance =
        declare_parameter<double>("vision_obstacle_ball_clearance", 0.18);
    fsm_params.vision_alignment.obstacle_kick_half_width =
        declare_parameter<double>("vision_obstacle_kick_half_width", 0.10);
    fsm_params.vision_alignment.obstacle_kick_reach = declare_parameter<double>("vision_obstacle_kick_reach", 0.15);
    fsm_params.vision_alignment.obstacle_avoid_speed = declare_parameter<double>("vision_obstacle_avoid_speed", 15.0);
    fsm_ = TaskFsm(fsm_params);

    // topic pub, sub, QoS 추후 변경
    ControlData_sub = this->create_subscription<controlData>(
        gamecontroller2master_topic_name, 10,
        std::bind(&TaskPlanner::control_data_callback, this, std::placeholders::_1));
    Master2Ik_pub = this->create_publisher<M2Ik>(master2ik_topic_name, 10);
    Master2Ik_sub = this->create_subscription<M2Ik>(
        master2ik_topic_name, 10,
        [this](const M2Ik::SharedPtr msg, const rclcpp::MessageInfo &message_info) {
            navigation_walk_callback(msg, message_info);
        });
    NavCommand_pub = this->create_publisher<navComm>(navCommand_topic_name, 10);
    NavFeedback_sub = this->create_subscription<navFeedback>(
        navFeedback_topic_name, 10, std::bind(&TaskPlanner::navigation_feedback_callback, this, std::placeholders::_1));
    VisionCommand_pub = this->create_publisher<VSComm>(visionCommand_topic_name, 10);
    VisionFeedback_sub = this->create_subscription<VSFeedback>(
        visionFeedback_topic_name, 10, std::bind(&TaskPlanner::vision_feedback_callback, this, std::placeholders::_1));
    VisionObserv_sub = this->create_subscription<VSObserv>(
        vision_observ_topic_name, 10, std::bind(&TaskPlanner::vision_observ_callback, this, std::placeholders::_1));
    WorldModel_sub = this->create_subscription<worldModel>(
        worldModel_topic_name, 10, std::bind(&TaskPlanner::world_model_callback, this, std::placeholders::_1));
    IK_Kick_pub = this->create_publisher<std_msgs::msg::String>(ik_kick_topic_name, 10);
    IK_Kick_end_sub = this->create_subscription<std_msgs::msg::Bool>(
        ik_kick_end_topic_name, 10, std::bind(&TaskPlanner::ik_kick_end_callback, this, std::placeholders::_1));
    Motion_Kick_pub = this->create_publisher<motionKick>(Motion_kick_topic_name, 10);
    Motion_Kick_end_sub = this->create_subscription<motionKick>(
        Motion_kick_end_topic_name, 10, std::bind(&TaskPlanner::motion_kick_end_callback, this, std::placeholders::_1));
    set_yaw_zero_pub = this->create_publisher<std_msgs::msg::Empty>(set_yaw_zero_topic_name, 10);
    set_yaw_90_pub = this->create_publisher<std_msgs::msg::Empty>(set_yaw_90_topic_name, 10);
    set_yaw_m90_pub = this->create_publisher<std_msgs::msg::Empty>(set_yaw_m90_topic_name, 10);
    set_roll_pitch_pub = this->create_publisher<std_msgs::msg::Empty>(set_roll_pitch_topic_name, 10);
    teamDataTx_pub = this->create_publisher<teamData>(teamDataTx_topic_name, 10);
    teamDataRx_sub = this->create_subscription<teamData>(
        teamDataRx_topic_name, 10, std::bind(&TaskPlanner::team_data_callback, this, std::placeholders::_1));

    control_timer_ =
        this->create_wall_timer(std::chrono::milliseconds(1000 / 20), std::bind(&TaskPlanner::control_loop, this));
}

TaskPlanner::~TaskPlanner()
{
}

// subscribe callback & publish
void TaskPlanner::control_data_callback(const controlData::SharedPtr msg)
{
    state = msg->state;
    input_.gc_state = msg->state;
    input_.gc_penalty = msg->penalty;
}
void TaskPlanner::navigation_feedback_callback(const navFeedback::SharedPtr msg)
{
    input_.nav_arrived = msg->status == 2 ? 1 : 0;
    input_.nav_obstacles.clear();
    input_.nav_obstacles.reserve(msg->obstacles.size());
    for (const auto &obstacle : msg->obstacles)
    {
        if (std::isfinite(obstacle.x) && std::isfinite(obstacle.y))
        {
            input_.nav_obstacles.push_back(FieldPoint{obstacle.x, obstacle.y});
        }
    }
}
void TaskPlanner::navigation_walk_callback(const M2Ik::SharedPtr msg, const rclcpp::MessageInfo &message_info)
{
    const auto &publisher = message_info.get_rmw_message_info().publisher_gid;
    const auto &own_publisher = Master2Ik_pub->get_gid();
    if (!navigation_walk_active_ || fsm_.main_state() != MainState::PLAYING ||
        fsm_.play_sub_state() != PlaySubState::APPROACH ||
        std::memcmp(publisher.data, own_publisher.data, sizeof(publisher.data)) == 0 ||
        !std::isfinite(msg->x_length) || !std::isfinite(msg->y_length) || !std::isfinite(msg->yaw) ||
        !std::isfinite(msg->flag) || msg->flag == 0.0 ||
        (msg->x_length == 0.0 && msg->y_length == 0.0 && msg->yaw == 0.0))
    {
        return;
    }
    input_.navigation_walk_x = msg->x_length;
    input_.navigation_walk_y = msg->y_length;
    input_.navigation_walk_yaw = msg->yaw;
    input_.navigation_walk_seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
void TaskPlanner::vision_feedback_callback(const VSFeedback::SharedPtr msg)
{
    input_.ball_camera_edges.top = (msg->ball_edge_flags & VSFeedback::BALL_EDGE_TOP) != 0;
    input_.ball_camera_edges.bottom = (msg->ball_edge_flags & VSFeedback::BALL_EDGE_BOTTOM) != 0;
    input_.ball_camera_edges.left = (msg->ball_edge_flags & VSFeedback::BALL_EDGE_LEFT) != 0;
    input_.ball_camera_edges.right = (msg->ball_edge_flags & VSFeedback::BALL_EDGE_RIGHT) != 0;
}
void TaskPlanner::vision_observ_callback(const VSObserv::SharedPtr msg)
{
    input_.ball_rel_x = msg->ball[0]; // x
    input_.ball_rel_y = msg->ball[1]; // y
    ball_rel_detected_ = msg->status == 0 && std::isfinite(input_.ball_rel_x) && std::isfinite(input_.ball_rel_y) &&
                         std::hypot(input_.ball_rel_x, input_.ball_rel_y) > 1e-4;
    last_ball_observation_time_ = this->now();
    vision_obstacles_available_ = msg->status == 0 || msg->status == 1 || msg->status == 4;
    input_.vision_obstacles.clear();
    if (vision_obstacles_available_)
    {
        for (const auto &obstacle : msg->obstacles)
        {
            if (std::isfinite(obstacle.x) && std::isfinite(obstacle.y) && std::isfinite(obstacle.confidence) &&
                obstacle.confidence > 0.0f)
            {
                input_.vision_obstacles.push_back({obstacle.x, obstacle.y});
            }
        }
    }
}
void TaskPlanner::world_model_callback(const worldModel::SharedPtr msg)
{
    last_vision_time_ = this->now();

    has_world_model_ = true;
    input_.robot_global_x = msg->robot_pose.x;
    input_.robot_global_y = msg->robot_pose.y;
    input_.robot_global_theta = msg->robot_pose.theta;
    input_.ball_detected = msg->ball_detected;
    input_.ball_global_x = msg->ball_pose.x;
    input_.ball_global_y = msg->ball_pose.y;
    input_.obstacles.clear();
    input_.obstacles.reserve(msg->obstacles.size());
    for (const auto &obstacle : msg->obstacles)
    {
        input_.obstacles.push_back({obstacle.x, obstacle.y});
    }
}
void TaskPlanner::ik_kick_end_callback(const std_msgs::msg::Bool msg)
{
    if (msg.data)
        input_.motion_done = true;
}
void TaskPlanner::motion_kick_end_callback(const motionKick msg)
{
    if (msg.motion_end)
        input_.motion_done = true;
}
void TaskPlanner::team_data_callback(const teamData &msg)
{
    if ((msg.robot_id != 1 && msg.robot_id != 2) || msg.robot_id == robot_id_)
    {
        return;
    }

    input_.teammate_global_theta = msg.robot_theta;
    input_.teammate_main_state = msg.main_state;
    input_.teammate_sub_state = msg.sub_state;
    input_.teammate_penalty_active = msg.penalty_active;
    input_.teammate_robot_id = msg.robot_id;
    input_.teammate_pass_count = msg.pass_count;
    input_.teammate_pass_kick_elapsed = msg.pass_kick_elapsed;
    input_.teammate_coordination_valid = msg.coordination_valid;
    input_.teammate_kicker_id = msg.kicker_id;
    input_.teammate_kick_origin_x = msg.kick_origin_x;
    input_.teammate_kick_origin_y = msg.kick_origin_y;
    input_.teammate_receive_target_valid = msg.receive_target_valid;
    input_.teammate_receive_target_x = msg.receive_target_x;
    input_.teammate_receive_target_y = msg.receive_target_y;
    input_.teammate_pass_landing_valid = msg.pass_landing_valid;
    input_.teammate_pass_landing_x = msg.pass_landing_x;
    input_.teammate_pass_landing_y = msg.pass_landing_y;
    input_.teammate_robot_global_x = msg.robot_x;
    input_.teammate_robot_global_y = msg.robot_y;
    input_.teammate_ball_detected = msg.ball_detected;
    input_.teammate_ball_global_x = msg.ball_x;
    input_.teammate_ball_global_y = msg.ball_y;
    last_teammate_data_time_ = std::chrono::steady_clock::now();
    has_teammate_pose_ = true;
}
TaskPlanner::teamData TaskPlanner::build_team_data(const FsmOutput &out) const
{
    teamData team_data;
    team_data.robot_id = robot_id_;
    team_data.main_state = static_cast<uint8_t>(fsm_.main_state());
    team_data.sub_state = static_cast<uint8_t>(fsm_.play_sub_state());
    team_data.pass_count = fsm_.pass_count();
    team_data.pass_kick_elapsed = out.pass_kick_elapsed;
    team_data.robot_x = input_.robot_global_x;
    team_data.robot_y = input_.robot_global_y;
    team_data.robot_theta = input_.robot_global_theta;
    double ball_x = 0.0;
    double ball_y = 0.0;
    team_data.ball_detected = input_.is_vision_fresh && input_.ball_position(ball_x, ball_y);
    team_data.ball_x = team_data.ball_detected ? ball_x : 0.0;
    team_data.ball_y = team_data.ball_detected ? ball_y : 0.0;
    team_data.ball_dist =
        team_data.ball_detected ? std::hypot(ball_x - input_.robot_global_x, ball_y - input_.robot_global_y) : 0.0;
    team_data.coordination_valid = out.coordination_valid;
    team_data.kicker_id = out.kicker_id;
    team_data.kick_origin_x = out.kick_origin_x;
    team_data.kick_origin_y = out.kick_origin_y;
    team_data.receive_target_valid = out.receive_target_valid;
    team_data.receive_target_x = out.receive_target_x;
    team_data.receive_target_y = out.receive_target_y;
    team_data.pass_landing_valid = out.pass_landing_valid;
    team_data.pass_landing_x = out.pass_landing_x;
    team_data.pass_landing_y = out.pass_landing_y;
    team_data.penalty_active = fsm_.penalty_active();
    return team_data;
}
void TaskPlanner::publish_team_data(const FsmOutput &out)
{
    if (has_world_model_)
    {
        teamDataTx_pub->publish(build_team_data(out));
    }
}
void TaskPlanner::publish_nav_command(const NavCmdOut &nav)
{
    navComm msg;
    msg.nav_enable = nav.enable;
    msg.x = nav.x;
    msg.y = nav.y;
    msg.theta = nav.theta;
    msg.pos_tolerance = nav.pos_tol;
    msg.theta_tolerance = nav.theta_tol;
    msg.forbid_right_half = nav.forbid_right_half;
    msg.avoid_ball = nav.avoid_ball;
    NavCommand_pub->publish(msg);
}
void TaskPlanner::publish_walk(double vx, double vy, double vyaw, double flag)
{
    M2Ik msg;
    msg.x_length = vx;
    msg.y_length = vy;
    msg.yaw = vyaw == 0.0 ? walk_zero_yaw_command_ : vyaw;
    msg.flag = flag;
    Master2Ik_pub->publish(msg);
}
void TaskPlanner::publish_ik_kick(const KickFoot &foot)
{
    std_msgs::msg::String msg;
    msg.data = (foot == KickFoot::LEFT) ? "left" : "right";
    IK_Kick_pub->publish(msg);
}
void TaskPlanner::publish_motion_kick(const KickFoot &foot)
{
    motionKick msg;
    msg.motion_num = (foot == KickFoot::LEFT) ? left_motion_kick_number_ : right_motion_kick_number_;
    msg.motion_end = 0;
    Motion_Kick_pub->publish(msg);
}
void TaskPlanner::publish_vision_command(int comm)
{
    VSComm msg;
    msg.vision_mode = comm;
    VisionCommand_pub->publish(msg);
}
void TaskPlanner::publish_set_yaw(int degree)
{
    std_msgs::msg::Empty msg;
    // publish_set_roll_pitch();
    if (degree == 0)
        set_yaw_zero_pub->publish(msg);
    else if (degree == 90)
        set_yaw_90_pub->publish(msg);
    else if (degree == -90)
        set_yaw_m90_pub->publish(msg);
}
void TaskPlanner::publish_set_roll_pitch()
{
    std_msgs::msg::Empty msg;
    set_roll_pitch_pub->publish(msg);
}

bool TaskPlanner::is_vision_fresh() const
{
    if (last_vision_time_.nanoseconds() == 0) // 호출되지 않았을 경우
    {
        return false;
    }
    // 너무 delay된 데이터는 쓰지 않음
    return (this->now() - last_vision_time_).seconds() <= vision_timeout_;
}
void TaskPlanner::refresh_fsm_input()
{
    input_.is_vision_fresh = is_vision_fresh();
    input_.ball_rel_detected = ball_rel_detected_ && last_ball_observation_time_.nanoseconds() != 0 &&
                               (this->now() - last_ball_observation_time_).seconds() <= vision_timeout_;
    input_.vision_obstacles_fresh = vision_obstacles_available_ && last_ball_observation_time_.nanoseconds() != 0 &&
                                    (this->now() - last_ball_observation_time_).seconds() <= vision_timeout_;
    input_.robot_id = robot_id_;
    const auto now = std::chrono::steady_clock::now();
    input_.now_seconds = std::chrono::duration<double>(now.time_since_epoch()).count();
    input_.teammate_data_fresh =
        has_teammate_pose_ &&
        now - last_teammate_data_time_ <= std::chrono::duration_cast<std::chrono::milliseconds>(
                                              std::chrono::duration<double>(teammate_data_timeout_seconds_));
}

void TaskPlanner::handle_fsm_events(const FsmOutput &out)
{
    if (out.kick_end_timed_out)
    {
        RCLCPP_WARN(this->get_logger(), "킥 종료 신호 시간 초과(5sec)");
    }
    if (out.entered_penalty_obstacle)
    {
        RCLCPP_WARN(this->get_logger(), "장애물 접촉: 세팅 위치로 이동(30초), pass count 리셋");
    }
    if (out.entered_penalty_out)
    {
        RCLCPP_WARN(this->get_logger(), "필드 이탈: 세팅 위치로 이동(30초)");
    }
    if (out.entered_penalty_fallen)
    {
        RCLCPP_WARN(this->get_logger(), "넘어짐: 현재 위치 10초 대기");
    }
    if (out.send_set_yaw)
    {
        switch (robot_id_)
        {
        case 1: // 상단
            publish_set_yaw(-90);
            break;

        case 2: // 하단 (id: 2)
            publish_set_yaw(90);
            break;
        }
        yaw_settle_deadline_ =
            std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::milliseconds>(
                                                   std::chrono::duration<double>(yaw_settle_delay_seconds_));
        yaw_settle_pending_ = true;
    }
}

void TaskPlanner::publish_fsm_output(const FsmOutput &out)
{
    const bool yaw_settle_delay_active = yaw_settle_pending_ && std::chrono::steady_clock::now() < yaw_settle_deadline_;
    if (yaw_settle_pending_ && !yaw_settle_delay_active)
    {
        yaw_settle_pending_ = false;
    }

    if (out.reset_motion_done) // kick end
    {
        input_.motion_done = false;
    }
    if (out.send_nav && out.nav.enable && out.send_walk)
    {
        RCLCPP_ERROR(this->get_logger(), "nav.active와 send_walk가 동시에 활성화됨");
        return;
    }
    if (out.send_nav)
    {
        const bool active = out.nav.enable && fsm_.main_state() == MainState::PLAYING &&
                            fsm_.play_sub_state() == PlaySubState::APPROACH;
        if (!active)
        {
            input_.navigation_walk_x = 0.0;
            input_.navigation_walk_y = 0.0;
            input_.navigation_walk_yaw = 0.0;
            input_.navigation_walk_seconds = -1.0;
        }
        else if (!navigation_walk_active_)
        {
            input_.navigation_walk_seconds = -1.0;
        }
        navigation_walk_active_ = active;
    }
    if (out.send_nav) // send_nav가 false일 경우 nav에서 보행 topic 발행 X
    {
        if (!out.nav.enable || !yaw_settle_delay_active)
        {
            publish_nav_command(out.nav);
        }
    }
    if (out.send_walk) // 직접 전달 시
    {
        publish_walk(out.vx, out.vy, out.vyaw, out.flag);
    }
    else if (out.send_nav && !out.nav.enable)
    {
        publish_walk(0.0, 0.0, 0.0, out.flag);
    }
    if (out.send_vision_cmd)
    {
        publish_vision_command(out.vision_mode);
    }
    if (out.send_kick) // kick foot
    {
        if (robot_id_ == 1)
            publish_ik_kick(out.kick_foot);
        else if (robot_id_ == 2)
            publish_motion_kick(out.kick_foot);
    }
}

void TaskPlanner::control_loop()
{
    refresh_fsm_input();
    const FsmOutput out = fsm_.update(input_);
    publish_team_data(out);
    handle_fsm_events(out);
    publish_fsm_output(out);
}

} // namespace task_planner

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<task_planner::TaskPlanner>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
