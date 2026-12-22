#include "task_planner/kick_motion_controller.hpp"

namespace task_planner
{

void KickMotionController::reset(double now_seconds)
{
    prepare_started_at_ = now_seconds;
    kick_started_at_ = -1.0;
    command_sent_ = false;
}

KickMotionOutput KickMotionController::update(const KickMotionInput &in, bool is_shoot, KickFoot foot,
                                              double preparation_delay_seconds, double end_timeout_seconds)
{
    KickMotionOutput out;
    out.is_shoot = is_shoot;
    out.kick_foot = foot;

    if (!command_sent_)
    {
        if (in.now_seconds - prepare_started_at_ >= preparation_delay_seconds)
        {
            out.reset_motion_done = true;
            out.send_kick = true;
            command_sent_ = true;
            kick_started_at_ = in.now_seconds;
        }
        return out;
    }

    if (in.motion_done)
    {
        out.completed = true;
    }
    else if (in.now_seconds - kick_started_at_ >= end_timeout_seconds)
    {
        out.end_timed_out = true;
        out.completed = true;
    }
    return out;
}

} // namespace task_planner
