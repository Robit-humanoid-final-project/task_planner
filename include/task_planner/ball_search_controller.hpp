#pragma once

namespace task_planner
{

struct BallSearchInput
{
    double robot_theta{0.0};
};

struct BallSearchOutput
{
    bool full_turn{false};
    bool kick_camera_active{false};
};

class BallSearchController
{
  public:
    void reset();
    BallSearchOutput update(const BallSearchInput &in);

  private:
    double accumulated_rotation_{0.0};
    double last_theta_{0.0};
    bool theta_initialized_{false};
    bool kick_camera_active_{false};
};

} // namespace task_planner
