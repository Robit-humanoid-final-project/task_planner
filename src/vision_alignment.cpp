#include "task_planner/vision_alignment.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace task_planner
{

double apply_minimum_speed(double speed, double minimum_translation_speed)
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

VisionAlignment::VisionAlignment(const VisionAlignmentParams &params)
{
    if (!std::isfinite(params.align_exit_margin_x) || params.align_exit_margin_x < 0.0 ||
        !std::isfinite(params.align_exit_margin_y) || params.align_exit_margin_y < 0.0 ||
        !std::isfinite(params.align_exit_margin_yaw) || params.align_exit_margin_yaw < 0.0 ||
        params.align_exit_frames <= 0)
    {
        throw std::invalid_argument(
            "vision alignment exit margins must be finite and non-negative, and exit frames positive");
    }

    left_kick_ = {params.left_kick_x, params.left_kick_y};
    right_kick_ = {params.right_kick_x, params.right_kick_y};
    foot_switch_hysteresis_ = params.foot_switch_hysteresis;
    tol_x_ = params.tol_x;
    tol_y_ = params.tol_y;
    tol_yaw_ = params.tol_yaw;
    align_exit_margin_x_ = params.align_exit_margin_x;
    align_exit_margin_y_ = params.align_exit_margin_y;
    align_exit_margin_yaw_ = params.align_exit_margin_yaw;
    align_exit_frames_ = params.align_exit_frames;
    kp_x_ = params.kp_x;
    kp_y_ = params.kp_y;
    kp_yaw_ = params.kp_yaw;
    max_vx_ = params.max_vx;
    max_vy_ = params.max_vy;
    max_vyaw_ = params.max_vyaw;
    yaw_align_threshold_ = params.yaw_align_threshold;
    yaw_center_x_ = params.yaw_center_x;
    yaw_center_y_ = params.yaw_center_y;
    yaw_center_tol_x_ = params.yaw_center_tol_x;
    yaw_center_tol_y_ = params.yaw_center_tol_y;
    yaw_center_exit_margin_ = params.yaw_center_exit_margin;
    minimum_translation_speed_ = params.minimum_translation_speed;
    camera_edge_recovery_speed_ = params.camera_edge_recovery_speed;
}

void VisionAlignment::reset()
{
    selected_foot_ = KickFoot::NONE;
    yaw_centered_ = false;
    clear_alignment();
}

void VisionAlignment::clear_alignment()
{
    aligned_ = false;
    aligned_foot_ = KickFoot::NONE;
    align_exit_count_ = 0;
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
    const bool x_retained = err_x >= -align_exit_margin_x_ && err_x <= tol_x_ + align_exit_margin_x_;
    const bool y_retained = std::abs(err_y) <= tol_y_ + align_exit_margin_y_;
    const bool yaw_retained = std::abs(in.yaw_err) <= tol_yaw_ + align_exit_margin_yaw_;
    out.within_exit_tolerance = x_retained && y_retained && yaw_retained;
    if (aligned_ && aligned_foot_ != out.foot)
    {
        clear_alignment();
    }
    if (within_tolerance)
    {
        aligned_ = true;
        aligned_foot_ = out.foot;
        align_exit_count_ = 0;
    }
    else if (aligned_)
    {
        if (out.within_exit_tolerance)
        {
            align_exit_count_ = 0;
        }
        else if (++align_exit_count_ >= align_exit_frames_)
        {
            clear_alignment();
        }
    }

    const double center_err_x = in.ball_x - yaw_center_x_;
    const double center_err_y = in.ball_y - yaw_center_y_;
    const bool center_x_ok = std::abs(center_err_x) <= yaw_center_tol_x_;
    const bool center_y_ok = std::abs(center_err_y) <= yaw_center_tol_y_;

    if (center_x_ok && center_y_ok)
    {
        yaw_centered_ = true;
    }
    else if (std::abs(center_err_x) > yaw_center_tol_x_ + yaw_center_exit_margin_ ||
             std::abs(center_err_y) > yaw_center_tol_y_ + yaw_center_exit_margin_)
    {
        yaw_centered_ = false;
    }

    if (aligned_)
    {
        // 히스테리시스 내에서 aligned = true
        out.is_aligned = true;
        return out;
    }

    if (!yaw_ok && std::abs(in.yaw_err) > yaw_align_threshold_)
    {
        const double raw_vx = center_x_ok ? 0.0 : kp_x_ * center_err_x;
        const double raw_vy = center_y_ok ? 0.0 : kp_y_ * center_err_y;
        out.vx = std::clamp(apply_minimum_speed(raw_vx, minimum_translation_speed_), -max_vx_, max_vx_);
        out.vy = std::clamp(apply_minimum_speed(raw_vy, minimum_translation_speed_), -max_vy_, max_vy_);
        if (yaw_centered_)
        {
            out.vyaw = std::clamp(kp_yaw_ * in.yaw_err, -max_vyaw_, max_vyaw_);
        }
    }
    else if (!within_tolerance)
    {
        const double raw_vx = x_ok ? 0.0 : (kp_x_ * err_x);
        const double raw_vy = y_ok ? 0.0 : (kp_y_ * err_y);
        const double raw_vyaw = yaw_ok ? 0.0 : (kp_yaw_ * in.yaw_err);
        // clamp(v, min, max): min <= v <= max 범위 제한
        out.vx = apply_minimum_speed(std::clamp(raw_vx, -max_vx_, max_vx_), minimum_translation_speed_);
        out.vy = apply_minimum_speed(std::clamp(raw_vy, -max_vy_, max_vy_), minimum_translation_speed_);
        out.vyaw = std::clamp(raw_vyaw, -max_vyaw_, max_vyaw_);
    }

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
        out.vx = camera_edge_recovery_speed_ * direction_x / direction_magnitude;
        out.vy = camera_edge_recovery_speed_ * direction_y / direction_magnitude;
    }
    return out;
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

} // namespace task_planner