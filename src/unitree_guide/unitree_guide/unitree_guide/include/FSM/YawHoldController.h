#ifndef YAW_HOLD_CONTROLLER_H
#define YAW_HOLD_CONTROLLER_H

#include <cmath>

class YawHoldController {
public:
    YawHoldController(float kp, float kd, float turn_deadband,
                      float motion_deadband, float max_correction)
        : kp_(kp), kd_(kd), turn_deadband_(turn_deadband),
          motion_deadband_(motion_deadband), max_correction_(max_correction)
    {
    }

    void reset(float yaw)
    {
        reference_yaw_ = yaw;
        has_reference_ = true;
    }

    float update(float requested_yaw_rate, float translational_speed,
                 float current_yaw, float current_yaw_rate)
    {
        if (!std::isfinite(requested_yaw_rate) ||
            !std::isfinite(translational_speed) ||
            !std::isfinite(current_yaw) ||
            !std::isfinite(current_yaw_rate)) {
            reset(0.0f);
            return 0.0f;
        }

        const bool is_turning = std::fabs(requested_yaw_rate) > turn_deadband_;
        const bool is_moving = std::fabs(translational_speed) > motion_deadband_;
        if (!is_moving || is_turning) {
            reset(current_yaw);
            return requested_yaw_rate;
        }

        if (!has_reference_) {
            reset(current_yaw);
        }

        const float correction = clamp(kp_ * wrapAngle(reference_yaw_ - current_yaw)
                                       - kd_ * current_yaw_rate,
                                       -max_correction_, max_correction_);
        return requested_yaw_rate + correction;
    }

private:
    static float wrapAngle(float angle)
    {
        constexpr float kPi = 3.14159265358979323846f;
        constexpr float kTwoPi = 2.0f * kPi;
        while (angle > kPi) {
            angle -= kTwoPi;
        }
        while (angle < -kPi) {
            angle += kTwoPi;
        }
        return angle;
    }

    static float clamp(float value, float lower, float upper)
    {
        return value < lower ? lower : (value > upper ? upper : value);
    }

    float kp_;
    float kd_;
    float turn_deadband_;
    float motion_deadband_;
    float max_correction_;
    float reference_yaw_ = 0.0f;
    bool has_reference_ = false;
};

#endif  // YAW_HOLD_CONTROLLER_H
