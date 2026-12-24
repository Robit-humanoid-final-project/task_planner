#pragma once

namespace task_planner
{

struct KickDecision
{
    bool ball_available{false};
    int kicker_id{0};
    bool is_kicker{false};
    double kick_origin_x{0.0};
    double kick_origin_y{0.0};
    double pass_heading{0.0};

    bool pass_landing_valid{false};
    double pass_landing_x{0.0};
    double pass_landing_y{0.0};

    bool receive_target_valid{false};
    double receive_x{0.0};
    double receive_y{0.0};
    double receive_heading{0.0};
};

} // namespace task_planner
