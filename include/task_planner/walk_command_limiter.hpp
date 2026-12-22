#pragma once

namespace task_planner
{

struct LimitedWalkCommand
{
    double vx{0.0};
    double vy{0.0};
    double vyaw{0.0};
};

class WalkCommandLimiter
{
  public:
    void reset();
    LimitedWalkCommand limit(double vx, double vy, double vyaw, double elapsed_seconds);
    double last_vx() const
    {
        return last_vx_;
    }
    double last_vy() const
    {
        return last_vy_;
    }
    double last_vyaw() const
    {
        return last_vyaw_;
    }

  private:
    double last_vx_{0.0};
    double last_vy_{0.0};
    double last_vyaw_{0.0};
};

} // namespace task_planner
