#include "unitree_joint_control_tool.h"

namespace {
constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kJointLimitTolerance = 1e-4;
}

float clamp(float &val, float min_val, float max_val)
{
    val = std::min(std::max(val, min_val), max_val);
    return val;
}

double clamp(double &val, double min_val, double max_val)
{
    val = std::min(std::max(val, min_val), max_val);
    return val;
}

double normalizePositionToLimits(double position, double lower_limit, double upper_limit)
{
    if(!std::isfinite(position) || !std::isfinite(lower_limit) ||
       !std::isfinite(upper_limit) || lower_limit > upper_limit){
        return position;
    }
    if(position >= lower_limit && position <= upper_limit){
        return position;
    }

    double candidate = position;
    if(position > upper_limit){
        candidate -= std::ceil((position - upper_limit) / kTwoPi) * kTwoPi;
    }
    else{
        candidate += std::ceil((lower_limit - position) / kTwoPi) * kTwoPi;
    }

    if(candidate >= lower_limit && candidate <= upper_limit){
        return candidate;
    }
    if(candidate < lower_limit && lower_limit - candidate <= kJointLimitTolerance){
        return lower_limit;
    }
    if(candidate > upper_limit && candidate - upper_limit <= kJointLimitTolerance){
        return upper_limit;
    }
    return position;
}

double computeVel(double currentPos, double lastPos, double lastVel, double period)
{
    return lastVel*0.35f + 0.65f*(currentPos-lastPos)/period;
}

double computeTorque(double currentPos, double currentVel, ServoCmd &cmd)
{
    double targetPos, targetVel, targetTorque, posStiffness, velStiffness, calcTorque;
    targetPos = cmd.pos;
    targetVel = cmd.vel;
    targetTorque = cmd.torque;
    posStiffness = cmd.posStiffness;
    velStiffness = cmd.velStiffness;
    if(fabs(targetPos-posStopF) < 1e-6) posStiffness = 0;
    if(fabs(targetVel-velStopF) < 1e-6) velStiffness = 0;
    calcTorque = posStiffness*(targetPos-currentPos) + velStiffness*(targetVel-currentVel) + targetTorque;
    return calcTorque;
}
