 /**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#ifndef STATE_RL_TEST_H
#define STATE_RL_TEST_H

#include "FSM/FSMState.h"
#include "FSM/CommandSnapshotBuffer.h"
#include "FSM/YawHoldController.h"
#include <atomic>
#include <fstream>  // 包含文件流的头文件
#include <mutex>
#include <thread>
#include <string>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <torch/torch.h>
#include <torch/script.h>
#define HISTORY_LEN 5
class State_RL : public FSMState{

public:
    State_RL(CtrlComponents *ctrlComp);
    ~State_RL(){}
    void enter();
    void run();
    void exit();
    FSMStateName checkChange();
    void refresh_rl_obs();
    void refresh_rl_obs_real_robot();
    void refresh_amp_obs();
    void infer_thread_callback();
    void save_amp_obs_thread();
    void open_amp_save_file();
    void close_amp_save_file();
    void load_policy();
    void printSegments(const torch::Tensor& tensor, int segment_size, const std::vector<int>& sub_sizes);
    void printTensorHorizontal(const torch::Tensor& tensor, const std::string& name);
    torch::Tensor quat_rotate_inverse(const torch::Tensor& q, const torch::Tensor& v);
    std::ofstream outfile;
private:
    void updateCommandTensor();
    void resetNavigationCommand();
    float slewCommand(float current, float target, float max_delta) const;
    void localPlanCallback(const nav_msgs::Path::ConstPtr& message);
    void navigationOdomCallback(const nav_msgs::Odometry::ConstPtr& message);
    bool getNavigationHeadingError(float& heading_error,
                                   float& goal_distance) const;

    int debug = false;
    at::string model_path;
    torch::DeviceType device;
    torch::jit::script::Module model;
    enum Color {
        STOP,
        RUNNING,
        OVER,
    };
    int _cnt = 0;
    int _last_cmd = 0;
    float _startPos[12];
    uint32_t _duration = 1e6;   //us
    float _percent = 0;       //%
    float _targetPos_map[5][12] = {{0.0,0.9,-1.8,0.0,0.9,-1.8,0.0,0.9,-1.8,0.0,0.9,-1.8},
                                    {0.5,0.9,-1.8,0.2,0.5,-1.5,0.5,0.9,-1.8,0.2,0.5,-1.5},
                                    {-0.2,0.5,-1.5,-0.5,0.9,-1.8,-0.2,0.5,-1.5,-0.5,0.9,-1.8},
                                    {0.0,0.6,-1.5,0.0,0.6,-1.5,0.0,0.9,-1.8,0.0,0.9,-1.8},
                                    {0.0,0.9,-1.8,0.0,0.9,-1.8,0.0,0.6,-1.5,0.0,0.6,-1.5}
    };
    std::string angle_names[5] = {"stand","right","left","back","front"};
    int reindex[12] = {3,4,5,0,1,2,9,10,11,6,7,8};
    int reindex_orien[4] = {4,1,2,3};
    RotMat _B2G_RotMat, _G2B_RotMat;
    std::array<float, 3> command = {0.0, 0.0, 0.0};
    std::array<float, 12> last_actions = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::array<float, 3> base_w_linear_vel = {0.0, 0.0, 0.0};
    std::array<float, 3> base_w_angular_vel = {0.0, 0.0, 0.0};

    std::array<float, 3> base_w_pos = {0.0, 0.0, 0.0};
    std::array<float, 4> base_w_orientation = {1.0, 0.0, 0.0, 0.0};
    std::array<float, 12> joint_pos = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::array<float, 12> foot_pos = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::array<float, 3> base_linear_vel = {0.0, 0.0, 0.0};
    std::array<float, 3> base_angular_vel = {0.0, 0.0, 0.0};
    std::array<float, 12> joint_vel = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::array<float, 12> foot_vel = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    Vec3 gravity = {0.0, 0.0, -1.0};
    // auto opts = torch::TensorOptions();
    torch::Tensor gravity_tensor = torch::tensor({0.0f, 0.0f, -1.0f});
    torch::Tensor base_ang_vel_tensor = torch::zeros({3});  // 角速度
    torch::Tensor projected_gravity_tensor = torch::zeros({3});  // 投影重力
    torch::Tensor commands_tensor = torch::zeros({3});  // 控制命令
    torch::Tensor dof_pos_tensor = torch::zeros({12});  // 自由度位置
    torch::Tensor default_dof_pos_tensor = torch::tensor({-0.15f, 0.55f, -1.5f,0.15f, 0.55f, -1.5f,-0.15f, 0.7f, -1.5f,0.15f, 0.7f, -1.5f});  // 默认自由度位置
    torch::Tensor dof_vel_tensor = torch::zeros({12});  // 自由度速度
    torch::Tensor actions_tensor = torch::zeros({12});  // 动作
    torch::Tensor actions_tensor_scaled = torch::zeros({12});  // 缩放后的动作
    torch::Tensor obs_scales_lin_vel = torch::tensor({2.0f, 2.0f, 2.0f});  // 线性速度缩放
    torch::Tensor obs_scales_ang_vel = torch::tensor({0.25f, 0.25f, 0.25f});  // 角速度缩放
    torch::Tensor obs_scales_dof_pos = torch::ones({12});  // 自由度位置缩放
    torch::Tensor obs_scales_dof_vel = torch::ones({12})* 0.05;  // 自由度速度缩放
    torch::Tensor commands_scale = torch::tensor({2.0f, 2.0f, 0.25f});  // 命令缩放
    torch::Tensor obs_tensor = torch::zeros({45});
    torch::Tensor obs_history_tensor = torch::zeros({HISTORY_LEN, 45});
    long long dofPosSwitBeginTime = 0.0;//关节位置切换开始时间
    float motion_time = 0.0;
    std::thread* infer_thread = nullptr;
    std::thread* amp_obs_thread = nullptr;
    std::atomic_bool _keyboardMode{false};
    std::atomic_bool _navigationResetRequested{false};
    float _keyboardVxScale = 0.6f;
    float _keyboardVyScale = 0.35f;
    float _keyboardWzScale = 0.9f;
    // The stair policy remains in its standing attractor for very small
    // translational commands.  Navigation commands in the active band are
    // raised to this minimum, then acceleration-limited before inference.
    float _navigationMinSpeed = 0.25f;
    float _navigationBoostThreshold = 0.03f;
    float _navigationStopThreshold = 0.02f;
    float _navigationMaxYawForBoost = 0.20f;
    float _navigationAccelLimit = 0.80f;
    bool _navigationRejectReverse = true;
    float _navigationReverseThreshold = 0.001f;
    float _navigationTurnBoostThreshold = 0.05f;
    float _navigationMinTurnRate = 0.60f;
    float _navigationPathLookahead = 0.35f;
    float _navigationAlignmentEnterAngle = 0.35f;
    float _navigationAlignmentExitAngle = 0.12f;
    float _navigationFinalHeadingDistance = 0.30f;
    double _navigationCmdTimeout = 0.35;
    float _filteredNavigationVx = 0.0f;
    float _filteredNavigationVy = 0.0f;
    bool _reverseTurnActive = false;
    bool _alignmentTurnActive = false;
    mutable std::mutex _navigationPathMutex;
    nav_msgs::Path _navigationPath;
    nav_msgs::Odometry _navigationOdom;
    bool _navigationPathValid = false;
    bool _navigationOdomValid = false;
    ros::Subscriber _localPlanSub;
    ros::Subscriber _navigationOdomSub;
    ros::Publisher _effectiveCommandPub;
    ros::Publisher _alignmentActivePub;
    ros::Publisher _headingErrorPub;
    // Keep the heading selected at the start of translation.  This operates
    // above the joint PID and only changes the yaw-rate input to the policy.
    YawHoldController _yawHold{0.8f, 0.1f, 0.02f, 0.03f, 0.25f};
    uint8_t infer_thread_runnning = State_RL::STOP;
    uint8_t ampthreadRunning = State_RL::STOP;
    float infer_duration = 0.02;
    float amp_duration = 0.005;
    CommandSnapshotBuffer pending_command_;
};

#endif
