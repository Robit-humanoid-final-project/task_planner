#include "task_planner/receive_target_filter.hpp"

#include <cmath>

namespace task_planner
{
namespace
{

int receive_lane_side(const KickDecision &decision)
{
    if (!decision.pass_landing_valid || !std::isfinite(decision.pass_heading) ||
        !std::isfinite(decision.pass_landing_x) || !std::isfinite(decision.pass_landing_y) ||
        !std::isfinite(decision.receive_x) || !std::isfinite(decision.receive_y))
    {
        return 0;
    }
    const double side = -(decision.receive_x - decision.pass_landing_x) * std::sin(decision.pass_heading) +
                        (decision.receive_y - decision.pass_landing_y) * std::cos(decision.pass_heading);
    return std::abs(side) <= 1e-6 ? 0 : (side > 0.0 ? 1 : -1);
}

} // namespace

void ReceiveTargetFilter::reset()
{
    target_ = {};
    candidate_ = {};
    stable_frames_ = 0;
    frozen_ = false;
}

void ReceiveTargetFilter::freeze()
{
    if (valid())
    {
        frozen_ = true;
    }
}

bool ReceiveTargetFilter::update(const KickDecision &decision, double stable_distance, int stable_frames,
                                 double receiver_x, double receiver_y, bool already_stabilized)
{
    if (frozen_)
    {
        return valid();
    }
    if (!decision.receive_target_valid || !std::isfinite(decision.receive_x) || !std::isfinite(decision.receive_y) ||
        !std::isfinite(decision.receive_heading))
    {
        stable_frames_ = 0;
        return valid();
    }
    if (!valid())
    {
        target_ = decision;
        candidate_ = decision;
        return true;
    }
    const double target_distance =
        std::hypot(decision.receive_x - target_.receive_x, decision.receive_y - target_.receive_y);
    if (stable_distance > 0.0 && target_distance <= stable_distance)
    {
        const double target_x = target_.receive_x;
        const double target_y = target_.receive_y;
        target_ = decision;
        target_.receive_x = target_x;
        target_.receive_y = target_y;
        candidate_ = target_;
        stable_frames_ = 0;
        return true;
    }
    if (already_stabilized)
    {
        target_ = decision;
        candidate_ = decision;
        stable_frames_ = 0;
        return true;
    }
    const int target_side = receive_lane_side(target_);
    const int decision_side = receive_lane_side(decision);
    const bool same_lane = target_side != 0 && target_side == decision_side;
    if (!same_lane)
    {
        if (!std::isfinite(receiver_x) || !std::isfinite(receiver_y))
        {
            stable_frames_ = 0;
            return true;
        }
        const double previous_distance = std::hypot(receiver_x - target_.receive_x, receiver_y - target_.receive_y);
        const double current_distance = std::hypot(receiver_x - decision.receive_x, receiver_y - decision.receive_y);
        if (current_distance + stable_distance > previous_distance)
        {
            stable_frames_ = 0;
            return true;
        }
    }
    const double candidate_distance =
        std::hypot(decision.receive_x - candidate_.receive_x, decision.receive_y - candidate_.receive_y);
    bool same_candidate = candidate_distance <= stable_distance;
    const int candidate_side = receive_lane_side(candidate_);
    if (decision_side != 0 && candidate_side != 0)
    {
        if (decision_side != candidate_side)
        {
            same_candidate = false;
        }
        else if (stable_distance == 0.0)
        {
            same_candidate = true;
        }
    }
    if (stable_frames_ == 0 || same_candidate)
    {
        ++stable_frames_;
    }
    else
    {
        stable_frames_ = 1;
    }
    candidate_ = decision;
    if (stable_frames_ >= stable_frames)
    {
        target_ = candidate_;
        stable_frames_ = 0;
    }
    return true;
}

} // namespace task_planner
