#include "task_planner/vision_alignment.hpp"
#include <algorithm>
#include <cmath>

namespace task_planner
{
namespace
{

constexpr double minimum_translation_speed = 4.0;
constexpr double camera_edge_recovery_speed = 20.0;

double apply_minimum_speed(double speed)
{
    if (speed > 0.0 && speed < minimum_translation_speed)
    {
        return minimum_translation_speed;
    }
    if (speed < 0.0 && speed > -minimum_translation_speed)
    {
        return -minimum_translation_speed;
    }
    return speed;
}

} // namespace

void VisionAlignment::reset()
{
    selected_foot_ = KickFoot::NONE;
}

KickFoot VisionAlignment::selectFoot(double ball_y)
{
    // 찰 발 선택
    if (selected_foot_ == KickFoot::NONE)
    {
        // TODO: 경기장 좌표, 장애물 위치 고려해서 상위 조건으로
        selected_foot_ = (ball_y >= 0.0) ? KickFoot::LEFT : KickFoot::RIGHT;
        return selected_foot_;
    }

    // 발이 정해진 상태에서는 임계값 이상 넘어갈 때만 전환
    if (selected_foot_ == KickFoot::LEFT && ball_y < -foot_switch_hysteresis_)
    {
        selected_foot_ = KickFoot::RIGHT;
    }
    else if (selected_foot_ == KickFoot::RIGHT && ball_y > foot_switch_hysteresis_)
    {
        selected_foot_ = KickFoot::LEFT;
    }

    return selected_foot_;
}

AlignOutput VisionAlignment::compute(const AlignInput &in)
{
    AlignOutput out;
    out.foot = selectFoot(in.ball_y);

    const FootOffset &target = (out.foot == KickFoot::LEFT) ? left_kick_ : right_kick_;

    const double err_x = in.ball_x - target.x;
    const double err_y = in.ball_y - target.y;

    const bool x_ok = err_x >= 0.0 && err_x <= tol_x_;
    const bool y_ok = std::abs(err_y) <= tol_y_;
    const bool yaw_ok = std::abs(in.yaw_err) <= tol_yaw_;
    const bool within_tolerance = x_ok && y_ok && yaw_ok;

    if (!within_tolerance)
    {
        const double raw_vx = x_ok ? 0.0 : (kp_x_ * err_x);
        const double raw_vy = y_ok ? 0.0 : (kp_y_ * err_y);
        const double raw_vyaw = yaw_ok ? 0.0 : (kp_yaw_ * in.yaw_err);
        // clamp(v, min, max): min <= v <= max 범위 제한
        out.vx = apply_minimum_speed(std::clamp(raw_vx, -max_vx_, max_vx_));
        out.vy = apply_minimum_speed(std::clamp(raw_vy, -max_vy_, max_vy_));
        out.vyaw = std::clamp(raw_vyaw, -max_vyaw_, max_vyaw_);
    }

    out.is_aligned = within_tolerance && std::abs(out.vx) <= 1e-6 && std::abs(out.vy) <= 1e-6 &&
                     std::abs(out.vyaw) <= 1e-6;

    return out;
}

AlignOutput VisionAlignment::recover_from_camera_edge(const BallCameraEdges &edges) const
{
    AlignOutput out;
    const double direction_x = edges.top == edges.bottom ? 0.0 : (edges.top ? 1.0 : -1.0);
    const double direction_y = edges.left == edges.right ? 0.0 : (edges.left ? 1.0 : -1.0);
    const double direction_magnitude = std::hypot(direction_x, direction_y);

    // 공이 중앙 쪽으로 오도록
    if (direction_magnitude > 0.0)
    {
        out.vx = camera_edge_recovery_speed * direction_x / direction_magnitude;
        out.vy = camera_edge_recovery_speed * direction_y / direction_magnitude;
    }
    return out;
}

} // namespace task_planner