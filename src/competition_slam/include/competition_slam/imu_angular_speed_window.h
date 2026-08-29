#pragma once

#include <geometry_msgs/Vector3.h>
#include <ros/time.h>

#include <cstddef>
#include <deque>

namespace competition_slam {

enum class ImuSampleResult {
  kAccepted,
  kTimeRollback,
  kInvalid,
};

class ImuAngularSpeedWindow {
 public:
  ImuAngularSpeedWindow(double cache_duration,
                        double maximum_latest_sample_age);

  ImuSampleResult addSample(const ros::Time& stamp,
                            const geometry_msgs::Vector3& angular_velocity);
  bool calculateRms(const ros::Time& end_stamp, double window_duration,
                    double* rms) const;
  void clear();
  std::size_t sampleCount() const;

 private:
  struct Sample {
    ros::Time stamp;
    double angular_speed_squared;
  };

  double cache_duration_;
  double maximum_latest_sample_age_;
  std::deque<Sample> samples_;
};

}  // namespace competition_slam
