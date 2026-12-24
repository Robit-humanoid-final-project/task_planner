#pragma once

#include "task_planner/vision_alignment.hpp"

namespace task_planner
{

struct KickMotionInput
{
    double now_seconds{0.0};
    bool motion_done{false};
};

struct KickMotionOutput
{
    bool reset_motion_done{false};
    bool send_kick{false};
    bool is_shoot{false};
    KickFoot kick_foot{KickFoot::RIGHT};
    bool completed{false};
    bool end_timed_out{false};
    bool raise_vision{false};
};

class KickMotionController
{
  public:
    void reset(double now_seconds);
    KickMotionOutput update(const KickMotionInput &in, bool is_shoot, KickFoot foot, double kick_delay_seconds = 2.0,
                            double end_timeout_seconds = 5.0);

  private:
    double prepare_started_at_{-1.0};
    double kick_started_at_{-1.0};
    double finished_at_{-1.0};
    bool command_sent_{false};
};

} // namespace task_planner
