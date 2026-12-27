#pragma once

#include <vector>

namespace task_planner
{

enum class KickFoot
{
    NONE,
    LEFT,
    RIGHT
};

struct FootOffset
{
    double x{0.0};
    double y{0.0};
};

struct BallCameraEdges
{
    bool top{false};
    bool bottom{false};
    bool left{false};
    bool right{false};
};

struct AlignObstacle
{
    double x{0.0};
    double y{0.0};
};

struct AlignInput
{
    double ball_x{0.0};
    double ball_y{0.0};
    double yaw_err{0.0};
    double now_seconds{0.0};
    bool escape_alignment{false};
    std::vector<AlignObstacle> obstacles;
};

struct AlignOutput
{
    double vx{0.0};
    double vy{0.0};
    double vyaw{0.0};
    KickFoot foot{KickFoot::NONE}; // 정렬 기준 발
    bool is_aligned{false};
    bool within_exit_tolerance{false};
    bool obstacle_blocked{false};
    bool obstacle_avoidance{false};
};

struct ShootTargetParams
{
    double goal_x1{4.0};
    double goal_x2{5.0};
    double goal_y{0.0};
    double goal_width{1.8};
    double goal_margin{0.10};
    double obstacle_clearance{0.35};
    double heading_hysteresis{0.05};
    double near_ball_distance{0.30};
    double near_ball_clearance{0.15};
    double escape_distance{1.0};
    double escape_field_margin{0.35};
    double escape_robot_standoff{0.30};
    double field_length{9.0};
    double field_width{6.0};
};

struct ShootTarget
{
    bool valid{false};
    double x{0.0};
    double y{0.0};
    double heading{0.0};
};

ShootTarget choose_shoot_target(double ball_x, double ball_y, const std::vector<AlignObstacle> &obstacles,
                                const ShootTargetParams &params, bool has_previous_heading = false,
                                double previous_heading = 0.0);
ShootTarget choose_escape_target(double ball_x, double ball_y, double robot_heading,
                                 const std::vector<AlignObstacle> &obstacles, const ShootTargetParams &params,
                                 bool has_previous_heading = false, double previous_heading = 0.0);

struct VisionAlignmentParams
{
    double left_kick_x{0.060};
    double left_kick_y{0.065};
    double right_kick_x{0.060};
    double right_kick_y{-0.095};
    double foot_switch_hysteresis{0.04};

    double tol_x{0.075};
    double tol_y{0.035};
    double tol_yaw{0.1};
    double align_exit_margin_x{0.01};
    double align_exit_margin_y{0.01};
    double align_exit_margin_yaw{0.02};
    int align_exit_frames{3};

    double kp_x{40.0};
    double kp_y{40.0};
    double kp_yaw{8.0};

    double max_vx{40.0};
    double max_vy{40.0};
    double max_vyaw{4.0};
    double yaw_align_threshold{0.12};
    double translation_yaw_limit{1.0};

    double yaw_center_x{0.012};
    double yaw_center_y{0.0};
    double yaw_center_tol_x{0.04};
    double yaw_center_tol_y{0.04};
    double yaw_center_exit_margin{0.02};

    double minimum_translation_speed{4.0};
    double camera_edge_recovery_speed{20.0};
    double obstacle_clearance{0.18};
    double obstacle_avoid_distance{0.60};
    double obstacle_ball_clearance{0.18};
    double obstacle_kick_half_width{0.10};
    double obstacle_kick_reach{0.15};
    double obstacle_avoid_speed{15.0};
};

class VisionAlignment
{
  public:
    VisionAlignment() = default;
    explicit VisionAlignment(const VisionAlignmentParams &params);

    // ALIGN 상태 진입 시 호출
    void reset();
    void clear_alignment();
    // 보행 속도 계산
    AlignOutput compute(const AlignInput &in);
    // 공이 화면 경계에 있을 때 화면 안쪽으로 오도록 보행 속도 계산
    AlignOutput recover_from_camera_edge(const BallCameraEdges &edges) const;

  private:
    KickFoot selectFoot(double ball_y);
    void avoid_obstacles(const AlignInput &in, AlignOutput &out);
    KickFoot selected_foot_{KickFoot::NONE};
    bool yaw_centered_{false};
    bool aligned_{false};
    KickFoot aligned_foot_{KickFoot::NONE};
    int align_exit_count_{0};

    // 킥 목표 오프셋
    FootOffset left_kick_{0.060, 0.065}; // m
    FootOffset right_kick_{0.060, -0.095};
    double foot_switch_hysteresis_{0.04}; // 진동 방지

    // 킥존 허용 오차 (m)
    double tol_x_{0.075};
    double tol_y_{0.035};
    double tol_yaw_{0.1}; // rad
    double align_exit_margin_x_{0.01};
    double align_exit_margin_y_{0.01};
    double align_exit_margin_yaw_{0.02};
    int align_exit_frames_{3};

    // Proportional
    double kp_x_{40.0};
    double kp_y_{40.0};
    double kp_yaw_{8.0};

    double max_vx_{40.0};
    double max_vy_{40.0};
    double max_vyaw_{4.0};
    double yaw_align_threshold_{0.12};
    double translation_yaw_limit_{1.0};

    double yaw_center_x_{0.012};
    double yaw_center_y_{0.0};
    double yaw_center_tol_x_{0.04};
    double yaw_center_tol_y_{0.04};
    double yaw_center_exit_margin_{0.02};

    double minimum_translation_speed_{4.0};
    double camera_edge_recovery_speed_{20.0};
    double obstacle_clearance_{0.18};
    double obstacle_avoid_distance_{0.60};
    double obstacle_ball_clearance_{0.18};
    double obstacle_kick_half_width_{0.10};
    double obstacle_kick_reach_{0.15};
    double obstacle_avoid_speed_{15.0};
};

} // namespace task_planner