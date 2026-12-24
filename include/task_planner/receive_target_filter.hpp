#pragma once

#include "task_planner/kick_decision.hpp"

namespace task_planner
{

class ReceiveTargetFilter
{
  public:
    void reset();
    void freeze();
    bool update(const KickDecision &decision, double stable_distance, int stable_frames, double receiver_x,
                double receiver_y, bool already_stabilized = false);
    bool valid() const
    {
        return target_.receive_target_valid;
    }
    const KickDecision &target() const
    {
        return target_;
    }

  private:
    KickDecision target_;
    KickDecision candidate_;
    int stable_frames_{0};
    bool frozen_{false};
};

} // namespace task_planner
