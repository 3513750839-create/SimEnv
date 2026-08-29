#ifndef _PLANNER_MANAGER_H_
#define _PLANNER_MANAGER_H_

#include <stdlib.h>

#include <bspline_opt/bspline_optimizer.h>
#include <bspline_opt/uniform_bspline.h>
#include <scan_planner/DataDisp.h>
#include <plan_env/grid_map.h>
#include <plan_manage/plan_container.hpp>
#include <ros/ros.h>
#include <traj_utils/planning_visualization.h>

namespace scan_planner
{

  // Fast Planner Manager
  // Key algorithms of mapping and planning are called

  class SCANPlannerManager
  {
    // SECTION stable
  public:
    SCANPlannerManager();
    ~SCANPlannerManager();

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /* main planning interface */
    bool reboundReplan(
        Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
        Eigen::Vector3d start_acc, Eigen::Vector3d end_pt,
        Eigen::Vector3d end_vel, bool flag_polyInit,
        bool flag_randomPolyTraj,
        const std::vector<Eigen::Vector3d> &reference_guide = {});
    bool EmergencyStop(Eigen::Vector3d stop_pos);
    bool planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                        const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc);
    bool planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                 const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc);
    bool generateReferencePathFallback(
        const Eigen::Vector3d &start_position,
        const Eigen::Vector3d &start_velocity,
        const std::vector<Eigen::Vector3d> &reference_guide,
        const Eigen::Vector3d &target_velocity,
        bool fallback_mode = true);
    // Drop the executable spline while keeping the publisher sequence
    // monotonic.  The controller rejects any B-spline whose traj_id is not
    // newer than the one it already owns, including across alignment handoff.
    void clearLocalTrajectoryPreserveSequence();

    void initPlanModules(ros::NodeHandle &nh, PlanningVisualization::Ptr vis = NULL);

    PlanParameters pp_;
    LocalTrajData local_data_;
    GlobalTrajData global_data_;
    GridMap::Ptr grid_map_;

  private:
    /* main planning algorithms & modules */
    PlanningVisualization::Ptr visualization_;

    BsplineOptimizer::Ptr bspline_optimizer_rebound_;

    int continuous_failures_count_{0};
    double initial_time_scale_{1.0};
    bool low_speed_fallback_enabled_{true};
    int low_speed_fallback_after_failures_{3};
    double low_speed_fallback_speed_{0.15};
    bool trajectory_quality_check_enabled_{true};
    double trajectory_max_curvature_{4.0};
    double trajectory_quality_grace_distance_{0.25};
    bool trajectory_quality_repair_enabled_{true};
    double trajectory_soft_repair_limit_{0.22};
    double trajectory_curvature_repair_limit_{4.5};
    int trajectory_repair_control_points_{5};
    double trajectory_repair_push_distance_{0.06};
    double soft_inflation_block_threshold_{0.05};
    double soft_escape_max_distance_{0.60};
    double straight_reference_tolerance_{0.10};
    double reference_corridor_width_{0.18};
    double reference_max_backtrack_{0.06};

    enum class TrajectoryQualityFailure
    {
      NONE,
      INVALID,
      HARD_COLLISION,
      SOFT_ESCAPE,
      SOFT_REENTRY,
      CURVATURE
    };

    struct TrajectoryQualityReport
    {
      TrajectoryQualityFailure failure{TrajectoryQualityFailure::NONE};
      double time{0.0};
      double value{0.0};
      double travelled{0.0};
      double yaw{0.0};
      Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    };

    void updateTrajInfo(const UniformBspline &position_traj, const ros::Time time_now);
    bool checkDynamicFeasibility(UniformBspline position_traj);
    bool checkTrajectoryQuality(const UniformBspline &position_traj,
                                bool enforce_soft_avoidance,
                                TrajectoryQualityReport *report = nullptr) const;
    bool tryRepairTrajectoryQuality(
        UniformBspline &position_traj,
        bool enforce_soft_avoidance,
        const TrajectoryQualityReport &report);
    void sampleTrajectoryDynamics(const UniformBspline &position_traj,
                                  double &maximum_planar_speed,
                                  double &maximum_planar_acceleration) const;
    bool buildUnobstructedStraightReferenceGuide(
        const Eigen::Vector3d &start_position,
        const Eigen::Vector3d &target_position,
        const std::vector<Eigen::Vector3d> &reference_guide,
        std::vector<Eigen::Vector3d> &guide);
    bool checkTrajectoryGuideAdherence(
        const UniformBspline &position_traj,
        const std::vector<Eigen::Vector3d> &guide) const;
    bool tryLowSpeedAStarFallback(
        const Eigen::Vector3d &start_position,
        const Eigen::Vector3d &start_velocity,
        const Eigen::Vector3d &start_acceleration,
        const Eigen::Vector3d &target_position,
        const Eigen::Vector3d &target_velocity);

    void reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio, Eigen::MatrixXd &ctrl_pts, double &dt,
                        double &time_inc);

    bool refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points);

    // !SECTION stable

    // SECTION developing

  public:
    typedef unique_ptr<SCANPlannerManager> Ptr;

    // !SECTION
  };
} // namespace scan_planner

#endif
