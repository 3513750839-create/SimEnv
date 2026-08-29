#include <competition_slam/imu_angular_speed_window.h>

#include <cmath>
#include <stdexcept>

namespace competition_slam {

ImuAngularSpeedWindow::ImuAngularSpeedWindow(
    const double cache_duration, const double maximum_latest_sample_age)
    : cache_duration_(cache_duration),
      maximum_latest_sample_age_(maximum_latest_sample_age) {
  if (!std::isfinite(cache_duration_) || cache_duration_ <= 0.0 ||
      !std::isfinite(maximum_latest_sample_age_) ||
      maximum_latest_sample_age_ < 0.0) {
    throw std::invalid_argument("invalid IMU angular-speed window parameters");
  }
}

ImuSampleResult ImuAngularSpeedWindow::addSample(
    const ros::Time& stamp,
    const geometry_msgs::Vector3& angular_velocity) {
  const double speed_squared =
      angular_velocity.x * angular_velocity.x +
      angular_velocity.y * angular_velocity.y +
      angular_velocity.z * angular_velocity.z;
  if (stamp.isZero() || !std::isfinite(speed_squared)) {
    return ImuSampleResult::kInvalid;
  }

  ImuSampleResult result = ImuSampleResult::kAccepted;
  if (!samples_.empty() && stamp < samples_.back().stamp) {
    samples_.clear();
    result = ImuSampleResult::kTimeRollback;
  }
  samples_.push_back({stamp, speed_squared});
  while (!samples_.empty() &&
         (stamp - samples_.front().stamp).toSec() > cache_duration_) {
    samples_.pop_front();
  }
  return result;
}

bool ImuAngularSpeedWindow::calculateRms(const ros::Time& end_stamp,
                                         const double window_duration,
                                         double* const rms) const {
  if (rms == nullptr || end_stamp.isZero() ||
      !std::isfinite(window_duration) || window_duration <= 0.0) {
    return false;
  }

  double sum = 0.0;
  std::size_t count = 0;
  ros::Time latest_stamp;
  for (const Sample& sample : samples_) {
    const double age = (end_stamp - sample.stamp).toSec();
    if (age < 0.0 || age > window_duration) {
      continue;
    }
    sum += sample.angular_speed_squared;
    ++count;
    latest_stamp = sample.stamp;
  }
  if (count == 0 || latest_stamp.isZero() ||
      (end_stamp - latest_stamp).toSec() > maximum_latest_sample_age_) {
    return false;
  }
  *rms = std::sqrt(sum / static_cast<double>(count));
  return std::isfinite(*rms);
}

void ImuAngularSpeedWindow::clear() { samples_.clear(); }

std::size_t ImuAngularSpeedWindow::sampleCount() const {
  return samples_.size();
}

}  // namespace competition_slam
