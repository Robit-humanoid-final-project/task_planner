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
    explicit WalkCommandLimiter(double max_translation_change_per_second = 10.0,
                                double max_yaw_change_per_second = 4.0);
    void reset();
    void stop_translation();
    LimitedWalkCommand limit(double vx, double vy, double vyaw, double elapsed_seconds);
    double preview_yaw(double vyaw, double elapsed_seconds) const;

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
    double max_translation_change_per_second_;
    double max_yaw_change_per_second_;

    double last_vx_{0.0};
    double last_vy_{0.0};
    double last_vyaw_{0.0};
};

} // namespace task_planner
