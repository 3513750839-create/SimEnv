/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#include "FSM/FSMState.h"

FSMState::FSMState(CtrlComponents *ctrlComp, FSMStateName stateName, std::string stateNameString)
            :_ctrlComp(ctrlComp), _stateName(stateName), _stateNameString(stateNameString){
    _lowCmd = _ctrlComp->lowCmd;
    _lowState = _ctrlComp->lowState;
}

long long FSMState::getRosTime()
{
    // All controller timing follows ROS time, which is Gazebo /clock in
    // simulation and therefore stays aligned with sensor timestamps.
    return getSystemTime();
}

long long  FSMState::getTime()
{
    // Keep inference and state transitions on the same ROS time source.
    return getSystemTime();
}

void FSMState::wait(long long startTime, long long waitTime){
    // A paused Gazebo intentionally pauses policy scheduling as well.
    absoluteWait(startTime, waitTime);
}

void FSMState::rosAbsoluteWait(long long startTime, long long waitTime){
    // Preserve the old API while keeping it on ROS simulation time.
    absoluteWait(startTime, waitTime);
}

//设置cmd_vel的回调函数，将move_base转化为
void FSMState::cmdVelCallback(const geometry_msgs::Twist::ConstPtr& msg){
   if (msg) {
        std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
        current_cmd_vel_.linear_x = msg->linear.x;
        current_cmd_vel_.linear_y = msg->linear.y;
        current_cmd_vel_.angular_z = msg->angular.z;
        current_cmd_vel_.valid = true;
        current_cmd_vel_.stamp = ros::Time::now();
    }
    // std::cout << "cmd_vel_linear_x"<< this->current_cmd_vel_.linear_x<< std::endl;
    // std::cout << "cmd_vel_linear_y"<< this->current_cmd_vel_.linear_y<< std::endl;
    // std::cout << "cmd_vel_angular_z"<< this->current_cmd_vel_.angular_z<< std::endl;
}

FSMState::CmdVel FSMState::getCmdVelSnapshot() const{
    std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
    return current_cmd_vel_;
}

void FSMState::resetCmdVel(){
    std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
    current_cmd_vel_ = CmdVel{};
}
