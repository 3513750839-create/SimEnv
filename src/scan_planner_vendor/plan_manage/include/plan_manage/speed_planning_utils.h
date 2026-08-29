#ifndef SCAN_PLANNER_SPEED_PLANNING_UTILS_H_
#define SCAN_PLANNER_SPEED_PLANNING_UTILS_H_

#include <cmath>

namespace scan_planner
{
  inline bool validInitialTimeScale(const double value)
  {
    return std::isfinite(value) && value >= 1.0 && value <= 2.0;
  }

  inline double initialTrajectoryInterval(const double control_point_distance,
                                          const double maximum_velocity,
                                          const double initial_time_scale)
  {
    return control_point_distance / maximum_velocity * initial_time_scale;
  }
} // namespace scan_planner

#endif
