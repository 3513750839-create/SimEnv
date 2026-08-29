// #include <fstream>
#include <plan_manage/planner_manager.h>
#include <plan_manage/speed_planning_utils.h>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>

namespace scan_planner
{
  namespace
  {
    struct PolylineProjection
    {
      double arc_length{0.0};
      double distance{std::numeric_limits<double>::infinity()};
    };

    double planarPolylineLength(
        const std::vector<Eigen::Vector3d> &polyline)
    {
      double length = 0.0;
      for (size_t i = 1; i < polyline.size(); ++i)
        length += (polyline[i].head<2>() -
                   polyline[i - 1].head<2>()).norm();
      return length;
    }

    std::vector<Eigen::Vector3d> resamplePlanarPolyline(
        const std::vector<Eigen::Vector3d> &polyline,
        const double requested_spacing)
    {
      std::vector<Eigen::Vector3d> result;
      if (polyline.size() < 2)
        return result;

      std::vector<double> accumulated(polyline.size(), 0.0);
      for (size_t i = 1; i < polyline.size(); ++i)
      {
        accumulated[i] = accumulated[i - 1] +
                         (polyline[i].head<2>() -
                          polyline[i - 1].head<2>()).norm();
      }

      const double total_length = accumulated.back();
      if (total_length <= 1e-5)
        return result;

      // A cubic B-spline needs enough interpolation points to preserve its
      // endpoint derivatives.  Extra points also keep obstacle corners from
      // being rounded through the wall.
      const int segment_count = std::max(
          6, static_cast<int>(std::ceil(
                 total_length / std::max(0.03, requested_spacing))));
      result.reserve(segment_count + 1);
      size_t source_segment = 0;
      for (int i = 0; i <= segment_count; ++i)
      {
        const double query = total_length *
                             static_cast<double>(i) / segment_count;
        while (source_segment + 1 < accumulated.size() &&
               accumulated[source_segment + 1] < query)
          ++source_segment;

        const size_t next = std::min(
            source_segment + 1, polyline.size() - 1);
        const double denominator =
            accumulated[next] - accumulated[source_segment];
        const double ratio = denominator > 1e-8
                                 ? (query - accumulated[source_segment]) /
                                       denominator
                                 : 0.0;
        result.push_back(
            (1.0 - ratio) * polyline[source_segment] +
            ratio * polyline[next]);
      }

      result.front() = polyline.front();
      result.back() = polyline.back();
      return result;
    }

    PolylineProjection projectOntoPlanarPolyline(
        const Eigen::Vector3d &point,
        const std::vector<Eigen::Vector3d> &polyline)
    {
      PolylineProjection best;
      double accumulated = 0.0;
      for (size_t i = 1; i < polyline.size(); ++i)
      {
        const Eigen::Vector2d from = polyline[i - 1].head<2>();
        const Eigen::Vector2d segment =
            polyline[i].head<2>() - from;
        const double squared_length = segment.squaredNorm();
        if (squared_length <= 1e-10)
          continue;

        double ratio = (point.head<2>() - from).dot(segment) /
                       squared_length;
        ratio = std::max(0.0, std::min(1.0, ratio));
        const Eigen::Vector2d projection = from + ratio * segment;
        const double distance =
            (point.head<2>() - projection).norm();
        if (distance < best.distance)
        {
          best.distance = distance;
          best.arc_length =
              accumulated + ratio * std::sqrt(squared_length);
        }
        accumulated += std::sqrt(squared_length);
      }
      return best;
    }

    // Ground navigation is strictly planar.  The 3-D occupancy map is still
    // queried at the A1 body-centre height, but geometry generation must not
    // interpolate between the incoming path height and the odometry height:
    // doing so creates a fictitious ramp which the vx/vy/yaw controller can
    // never execute.
    void applyPlanarZReference(std::vector<Eigen::Vector3d> &points,
                               const double planar_z)
    {
      for (Eigen::Vector3d &point : points)
        point.z() = planar_z;
    }
  } // namespace

  // SECTION interfaces for setup and query

  SCANPlannerManager::SCANPlannerManager() {}

  SCANPlannerManager::~SCANPlannerManager() { std::cout << "des manager" << std::endl; }

  void SCANPlannerManager::initPlanModules(ros::NodeHandle &nh, PlanningVisualization::Ptr vis)
  {
    /* read algorithm parameters */

    nh.param("manager/max_vel", pp_.max_vel_, -1.0);
    nh.param("manager/max_acc", pp_.max_acc_, -1.0);
    nh.param("manager/max_jerk", pp_.max_jerk_, -1.0);
    nh.param("optimization/vel_tolerance", pp_.vel_tolerance_, 1.0);
    nh.param("optimization/acc_tolerance", pp_.acc_tolerance_, 1.0);
    nh.param("manager/feasibility_tolerance", pp_.feasibility_tolerance_, 0.0);
    nh.param("manager/control_points_distance", pp_.ctrl_pt_dist, -1.0);
    nh.param("manager/planning_horizon", pp_.planning_horizon_, 5.0);
    nh.param("manager/initial_time_scale", initial_time_scale_, 1.0);
    nh.param("manager/low_speed_fallback_enabled",
             low_speed_fallback_enabled_, true);
    nh.param("manager/low_speed_fallback_after_failures",
             low_speed_fallback_after_failures_, 3);
    nh.param("manager/low_speed_fallback_speed",
             low_speed_fallback_speed_, 0.15);
    nh.param("manager/trajectory_quality_check_enabled",
             trajectory_quality_check_enabled_, true);
    nh.param("manager/trajectory_max_curvature",
             trajectory_max_curvature_, 4.0);
    nh.param("manager/trajectory_quality_grace_distance",
             trajectory_quality_grace_distance_, 0.25);
    nh.param("manager/trajectory_quality_repair_enabled",
             trajectory_quality_repair_enabled_, true);
    nh.param("manager/trajectory_soft_repair_limit",
             trajectory_soft_repair_limit_, 0.22);
    nh.param("manager/trajectory_curvature_repair_limit",
             trajectory_curvature_repair_limit_, 4.5);
    nh.param("manager/trajectory_repair_control_points",
             trajectory_repair_control_points_, 5);
    nh.param("manager/trajectory_repair_push_distance",
             trajectory_repair_push_distance_, 0.06);
    nh.param("manager/soft_escape_max_distance",
             soft_escape_max_distance_, 0.60);
    nh.param("manager/straight_reference_tolerance",
             straight_reference_tolerance_, 0.10);
    nh.param("manager/reference_corridor_width",
             reference_corridor_width_, 0.18);
    nh.param("manager/reference_max_backtrack",
             reference_max_backtrack_, 0.06);
    nh.param("search/soft_inflation_block_threshold",
             soft_inflation_block_threshold_, 0.05);
    low_speed_fallback_after_failures_ =
        std::max(1, low_speed_fallback_after_failures_);
    low_speed_fallback_speed_ = std::max(0.05, std::min(
        low_speed_fallback_speed_, std::max(0.05, pp_.max_vel_)));
    trajectory_max_curvature_ = std::max(0.1, trajectory_max_curvature_);
    trajectory_quality_grace_distance_ =
        std::max(0.0, trajectory_quality_grace_distance_);
    trajectory_soft_repair_limit_ = std::max(
        soft_inflation_block_threshold_,
        std::min(1.0, trajectory_soft_repair_limit_));
    trajectory_curvature_repair_limit_ = std::max(
        trajectory_max_curvature_, trajectory_curvature_repair_limit_);
    trajectory_repair_control_points_ = std::max(
        3, std::min(7, trajectory_repair_control_points_));
    if (trajectory_repair_control_points_ % 2 == 0)
      ++trajectory_repair_control_points_;
    trajectory_repair_push_distance_ = std::max(
        0.01, std::min(0.15, trajectory_repair_push_distance_));
    soft_escape_max_distance_ = std::max(
        trajectory_quality_grace_distance_, soft_escape_max_distance_);
    straight_reference_tolerance_ = std::max(
        0.02, straight_reference_tolerance_);
    reference_corridor_width_ = std::max(
        0.05, reference_corridor_width_);
    reference_max_backtrack_ = std::max(
        0.0, reference_max_backtrack_);
    soft_inflation_block_threshold_ = std::max(
        0.0, std::min(1.0, soft_inflation_block_threshold_));
    if (!validInitialTimeScale(initial_time_scale_))
    {
      ROS_FATAL("manager/initial_time_scale must be finite and within [1.0, 2.0], got %.6f.",
                initial_time_scale_);
      throw std::invalid_argument("invalid manager/initial_time_scale");
    }
    ROS_INFO("[SCAN speed] max_vel=%.3f, control_point_distance=%.3f, initial_time_scale=%.3f.",
             pp_.max_vel_, pp_.ctrl_pt_dist, initial_time_scale_);

    local_data_.traj_id_ = 0;
    grid_map_.reset(new GridMap);
    grid_map_->initMap(nh);

    bspline_optimizer_rebound_.reset(new BsplineOptimizer);
    bspline_optimizer_rebound_->setParam(nh);
    bspline_optimizer_rebound_->setEnvironment(grid_map_);
    bspline_optimizer_rebound_->a_star_.reset(new AStar);
    double soft_inflation_search_weight = 0.0;
    double soft_inflation_turning_weight = 0.0;
    bool strict_soft_avoidance = false;
    bool allow_soft_relaxation = true;
    nh.param("search/soft_inflation_weight",
             soft_inflation_search_weight, 0.0);
    nh.param("search/turning_weight",
             soft_inflation_turning_weight, 0.0);
    nh.param("search/strict_soft_avoidance",
             strict_soft_avoidance, false);
    nh.param("search/allow_soft_relaxation",
             allow_soft_relaxation, true);
    bspline_optimizer_rebound_->a_star_->initGridMap(
        grid_map_, Eigen::Vector3i(100, 100, 100),
        soft_inflation_search_weight,
        soft_inflation_block_threshold_,
        soft_inflation_turning_weight,
        strict_soft_avoidance,
        allow_soft_relaxation);

    visualization_ = vis;
  }

  // !SECTION

  // SECTION rebond replanning

  bool SCANPlannerManager::reboundReplan(
      Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
      Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
      Eigen::Vector3d local_target_vel, bool flag_polyInit,
      bool flag_randomPolyTraj,
      const std::vector<Eigen::Vector3d> &reference_guide)
  {

    // Anchor every local trajectory to one horizontal body-centre slice.
    // Incoming/global path Z is floor metadata, not a commanded degree of
    // freedom.  Vertical odometry motion (body bobbing or stairs) is handled
    // by the locomotion policy and is re-anchored on the next local replan.
    const double planar_z = start_pt.z();
    local_target_pt.z() = planar_z;
    start_vel.z() = 0.0;
    start_acc.z() = 0.0;
    local_target_vel.z() = 0.0;

    static int count = 0;
    std::cout << endl
              << "[rebo replan]: -------------------------------------" << count++ << std::endl;
    cout.precision(3);
    cout << "start: " << start_pt.transpose() << ", " << start_vel.transpose() << "\ngoal:" << local_target_pt.transpose() << ", " << local_target_vel.transpose()
         << endl;

    if ((start_pt - local_target_pt).norm() < 0.2)
    {
      cout << "Close to goal" << endl;
      continuous_failures_count_++;
      return false;
    }

    ros::Time t_start = ros::Time::now();
    ros::Duration t_init, t_opt, t_refine;

    /*** STEP 1: INIT ***/
    // Start from the configured physical speed. Dynamic feasibility checks
    // below are responsible for lengthening only trajectories which actually
    // need more time; do not impose an unconditional hidden 20% slowdown.
    double ts = initialTrajectoryInterval(
        pp_.ctrl_pt_dist, pp_.max_vel_, initial_time_scale_);
    vector<Eigen::Vector3d> point_set, start_end_derivatives;
    std::vector<Eigen::Vector3d> straight_reference_guide;
    const bool use_straight_reference_guide =
        buildUnobstructedStraightReferenceGuide(
            start_pt, local_target_pt, reference_guide,
            straight_reference_guide);

    // A collision-free straight global-reference segment has a unique useful
    // geometry.  Publishing its dynamically validated reference spline
    // directly avoids letting soft-map gradients or a curved previous spline
    // create an unnecessary S bend before returning to the same line.
    if (use_straight_reference_guide &&
        generateReferencePathFallback(
            start_pt, start_vel, straight_reference_guide,
            local_target_vel, false))
    {
      continuous_failures_count_ = 0;
      return true;
    }
    static bool flag_first_call = true, flag_force_polynomial = false;
    bool flag_regenerate = false;
    do
    {
      point_set.clear();
      start_end_derivatives.clear();
      flag_regenerate = false;

      if (use_straight_reference_guide)
      {
        // In a free, straight global corridor there is no geometric reason
        // for min-snap to leave the reference and return later.  Seed the
        // optimizer directly on the truth-pose-to-target chord and project
        // boundary derivatives onto that chord.  This removes the lateral
        // loop at its source instead of merely rejecting it after LBFGS.
        flag_first_call = false;
        flag_force_polynomial = false;
        point_set = straight_reference_guide;

        const Eigen::Vector2d tangent =
            (local_target_pt.head<2>() - start_pt.head<2>()).normalized();
        const double inherited_speed = std::max(
            0.0, std::min(pp_.max_vel_,
                          start_vel.head<2>().dot(tangent)));
        Eigen::Vector3d guided_start_velocity = Eigen::Vector3d::Zero();
        guided_start_velocity.head<2>() = inherited_speed * tangent;

        const double target_speed = std::max(
            0.0, std::min(pp_.max_vel_,
                          local_target_vel.head<2>().dot(tangent)));
        Eigen::Vector3d guided_target_velocity = Eigen::Vector3d::Zero();
        guided_target_velocity.head<2>() = target_speed * tangent;

        start_end_derivatives.push_back(guided_start_velocity);
        start_end_derivatives.push_back(guided_target_velocity);
        start_end_derivatives.push_back(Eigen::Vector3d::Zero());
        start_end_derivatives.push_back(Eigen::Vector3d::Zero());
      }
      else if (flag_first_call || flag_polyInit || flag_force_polynomial /*|| ( start_pt - local_target_pt ).norm() < 1.0*/) // Initial path generated from a min-snap traj by order.
      {
        flag_first_call = false;
        flag_force_polynomial = false;

        PolynomialTraj gl_traj;

        double dist = (start_pt - local_target_pt).norm();
        double time = pow(pp_.max_vel_, 2) / pp_.max_acc_ > dist ? sqrt(dist / pp_.max_acc_) : (dist - pow(pp_.max_vel_, 2) / pp_.max_acc_) / pp_.max_vel_ + 2 * pp_.max_vel_ / pp_.max_acc_;

        if (!flag_randomPolyTraj)
        {
          gl_traj = PolynomialTraj::one_segment_traj_gen(start_pt, start_vel, start_acc, local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), time);
        }
        else
        {
          Eigen::Vector3d horizon_dir = ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).normalized();
          Eigen::Vector3d vertical_dir = ((start_pt - local_target_pt).cross(horizon_dir)).normalized();
          Eigen::Vector3d random_inserted_pt = (start_pt + local_target_pt) / 2 +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * horizon_dir * 0.8 * (-0.978 / (continuous_failures_count_ + 0.989) + 0.989) +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * vertical_dir * 0.4 * (-0.978 / (continuous_failures_count_ + 0.989) + 0.989);
          Eigen::MatrixXd pos(3, 3);
          pos.col(0) = start_pt;
          pos.col(1) = random_inserted_pt;
          pos.col(2) = local_target_pt;
          Eigen::VectorXd t(2);
          t(0) = t(1) = time / 2;
          gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero(), t);
        }

        double t;
        bool flag_too_far;
        ts *= 1.5; // ts will be divided by 1.5 in the next
        do
        {
          ts /= 1.5;
          point_set.clear();
          flag_too_far = false;
          Eigen::Vector3d last_pt = gl_traj.evaluate(0);
          for (t = 0; t < time; t += ts)
          {
            Eigen::Vector3d pt = gl_traj.evaluate(t);
            if ((last_pt - pt).norm() > pp_.ctrl_pt_dist * 1.5)
            {
              flag_too_far = true;
              break;
            }
            last_pt = pt;
            point_set.push_back(pt);
          }
        } while (flag_too_far || point_set.size() < 7); // To make sure the initial path has enough points.
        t -= ts;
        start_end_derivatives.push_back(gl_traj.evaluateVel(0));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(gl_traj.evaluateAcc(0));
        start_end_derivatives.push_back(gl_traj.evaluateAcc(t));
      }
      else // Initial path generated from previous trajectory.
      {

        double t;
        double t_cur = (ros::Time::now() - local_data_.start_time_).toSec();

        vector<double> pseudo_arc_length;
        vector<Eigen::Vector3d> segment_point;
        pseudo_arc_length.push_back(0.0);
        for (t = t_cur; t < local_data_.duration_ + 1e-3; t += ts)
        {
          segment_point.push_back(local_data_.position_traj_.evaluateDeBoorT(t));
          if (t > t_cur)
          {
            pseudo_arc_length.push_back((segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.back());
          }
        }
        t -= ts;

        double poly_time = (local_data_.position_traj_.evaluateDeBoorT(t) - local_target_pt).norm() / pp_.max_vel_ * 2;
        if (poly_time > ts)
        {
          PolynomialTraj gl_traj = PolynomialTraj::one_segment_traj_gen(local_data_.position_traj_.evaluateDeBoorT(t),
                                                                        local_data_.velocity_traj_.evaluateDeBoorT(t),
                                                                        local_data_.acceleration_traj_.evaluateDeBoorT(t),
                                                                        local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), poly_time);

          for (t = ts; t < poly_time; t += ts)
          {
            if (!pseudo_arc_length.empty())
            {
              segment_point.push_back(gl_traj.evaluate(t));
              pseudo_arc_length.push_back((segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.back());
            }
            else
            {
              ROS_ERROR("pseudo_arc_length is empty, return!");
              continuous_failures_count_++;
              return false;
            }
          }
        }

        double sample_length = 0;
        double cps_dist = pp_.ctrl_pt_dist * 1.5; // cps_dist will be divided by 1.5 in the next
        size_t id = 0;
        do
        {
          cps_dist /= 1.5;
          point_set.clear();
          sample_length = 0;
          id = 0;
          while ((id <= pseudo_arc_length.size() - 2) && sample_length <= pseudo_arc_length.back())
          {
            if (sample_length >= pseudo_arc_length[id] && sample_length < pseudo_arc_length[id + 1])
            {
              point_set.push_back((sample_length - pseudo_arc_length[id]) / (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id + 1] +
                                  (pseudo_arc_length[id + 1] - sample_length) / (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id]);
              sample_length += cps_dist;
            }
            else
              id++;
          }
          point_set.push_back(local_target_pt);
        } while (point_set.size() < 7); // If the start point is very close to end point, this will help

        start_end_derivatives.push_back(local_data_.velocity_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(local_data_.acceleration_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(Eigen::Vector3d::Zero());

        if (point_set.size() > pp_.planning_horizon_ / pp_.ctrl_pt_dist * 3) // The initial path is abnormally too long!
        {
          flag_force_polynomial = true;
          flag_regenerate = true;
        }
      }
    } while (flag_regenerate);

    applyPlanarZReference(point_set, planar_z);
    for (Eigen::Vector3d &derivative : start_end_derivatives)
      derivative.z() = 0.0;

    Eigen::MatrixXd ctrl_pts;
    UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);
    const double parameterized_interval = ts;

    vector<vector<Eigen::Vector3d>> a_star_paths;
    a_star_paths = bspline_optimizer_rebound_->initControlPoints(ctrl_pts, true);

    t_init = ros::Time::now() - t_start;

    static int vis_id = 0;
    visualization_->displayInitPathList(point_set, 0.2, 0);
    visualization_->displayAStarList(a_star_paths, vis_id);

    t_start = ros::Time::now();

    /*** STEP 2: OPTIMIZE ***/
    bool flag_step_1_success = bspline_optimizer_rebound_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
    if (ctrl_pts.rows() >= 3)
      ctrl_pts.row(2).setConstant(planar_z);
    cout << "first_optimize_step_success=" << flag_step_1_success << endl;
    if (!flag_step_1_success)
    {
      continuous_failures_count_++;
      // LBFGS -1008 means that the numerical optimizer could not find a
      // line-search step.  The control points it returns are nevertheless
      // already guided by the preceding A* rebound search.  After repeated
      // failures, validate that geometric curve against the inflated map and
      // execute it at a deliberately low speed instead of freezing forever.
      if (low_speed_fallback_enabled_ &&
          continuous_failures_count_ >= low_speed_fallback_after_failures_ &&
          tryLowSpeedAStarFallback(start_pt, start_vel, start_acc,
                                   local_target_pt, local_target_vel))
      {
        ROS_WARN("B-spline optimization failed repeatedly; using validated low-speed A*-guided fallback.");
        continuous_failures_count_ = 0;
        return true;
      }
      return false;
    }
    //visualization_->displayOptimalList( ctrl_pts, vis_id );

    t_opt = ros::Time::now() - t_start;
    t_start = ros::Time::now();

    /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
    UniformBspline pos = UniformBspline(ctrl_pts, 3, ts);
    pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
    const double duration_before_feasibility = pos.getTimeSum();

    double ratio;
    bool flag_step_2_success = true;
    if (!pos.checkFeasibility(ratio, false))
    {
      cout << "Need to reallocate time." << endl;

      Eigen::MatrixXd optimal_control_points;
      flag_step_2_success = refineTrajAlgo(pos, start_end_derivatives, ratio, ts, optimal_control_points);
      if (flag_step_2_success)
      {
        if (optimal_control_points.rows() >= 3)
          optimal_control_points.row(2).setConstant(planar_z);
        pos = UniformBspline(optimal_control_points, 3, ts);
      }
    }

    // The refine optimizer can reintroduce a velocity/acceleration excess, and
    // constructing the refined spline also drops the physical-limit metadata.
    // A single time stretch is not sufficient for a sharp corner: the
    // sampled (vector-norm) acceleration check can still reject the spline
    // after the component-wise feasibility check has passed.  Retry the time
    // stretch and the dynamic check together so a valid geometric path is not
    // discarded merely because the first scaling was too small.
    if (flag_step_2_success)
    {
      pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_,
                            pp_.feasibility_tolerance_);
      bool dynamic_ok = false;
      for (int attempt = 0; attempt < 5; ++attempt)
      {
        double final_ratio = 1.0;
        double maximum_planar_speed = 0.0;
        double maximum_planar_acceleration = 0.0;
        // The final acceptance test uses the vector-norm limits below.  Do
        // not require the older component-wise check to pass as well: it uses
        // a tighter, different tolerance and would keep stretching an
        // otherwise executable A1 trajectory for all five attempts.
        pos.checkFeasibility(final_ratio, false);
        sampleTrajectoryDynamics(pos, maximum_planar_speed,
                                 maximum_planar_acceleration);

        // UniformBspline::checkFeasibility() limits every Cartesian component
        // independently.  A diagonal segment can therefore satisfy
        // |vx|<=max_vel and |vy|<=max_vel while its planar speed is as high as
        // sqrt(2)*max_vel.  The A1 forward-speed contract is a planar norm, so
        // enforce that contract before publishing the trajectory.
        const double planar_velocity_ratio =
            maximum_planar_speed / std::max(1e-3, pp_.max_vel_);
        const double allowed_planar_acceleration =
            std::max(1e-3, pp_.max_acc_ + pp_.acc_tolerance_);
        const double planar_acceleration_ratio =
            maximum_planar_acceleration / allowed_planar_acceleration;
        const bool sampled_planar_dynamics_ok =
            planar_velocity_ratio <= 1.001 &&
            planar_acceleration_ratio <= 1.001;

        if (checkDynamicFeasibility(pos) && sampled_planar_dynamics_ok)
        {
          dynamic_ok = true;
          break;
        }

        // Use a conservative minimum stretch when the component check is
        // already feasible but the vector-norm check is not.  The latter is
        // stricter and is the check that previously left /scan/cmd_vel at 0.
        double safe_ratio = std::max(1.02, final_ratio * 1.03);
        safe_ratio = std::max(safe_ratio,
                              planar_velocity_ratio * 1.02);
        // Uniform time stretching reduces acceleration quadratically.
        safe_ratio = std::max(
            safe_ratio,
            std::sqrt(std::max(1.0, planar_acceleration_ratio)) * 1.02);
        if (!std::isfinite(safe_ratio))
          safe_ratio = 1.20;
        safe_ratio = std::min(safe_ratio, 2.0);
        ROS_WARN_STREAM_THROTTLE(
            1.0,
            "Final refined B-spline remains dynamically tight; lengthen time by "
                << safe_ratio << " (attempt " << (attempt + 1) << "/5, max_v_xy="
                << maximum_planar_speed << ", max_a_xy="
                << maximum_planar_acceleration << ").");
        pos.lengthenTime(safe_ratio);
      }

      if (!dynamic_ok)
        ROS_WARN("Final refined B-spline still exceeds dynamic limits after time scaling retries.");
    }

    double final_planar_speed = 0.0;
    double final_planar_acceleration = 0.0;
    sampleTrajectoryDynamics(pos, final_planar_speed,
                             final_planar_acceleration);
    if (!flag_step_2_success || !checkDynamicFeasibility(pos) ||
        final_planar_speed > pp_.max_vel_ * 1.001)
    {
      printf("\033[34mThis refined trajectory is unsafe or dynamically infeasible. Skip publishing it.\n\033[0m");
      continuous_failures_count_++;
      return false;
    }

    const bool enforce_soft_avoidance =
        !bspline_optimizer_rebound_->usedSoftRelaxation();
    TrajectoryQualityReport quality_report;
    if (!checkTrajectoryQuality(pos, enforce_soft_avoidance,
                                &quality_report) &&
        !tryRepairTrajectoryQuality(pos, enforce_soft_avoidance,
                                    quality_report))
    {
      ROS_WARN("Final B-spline failed the local path quality gate. Skip publishing it.");
      continuous_failures_count_++;
      return false;
    }
    if (use_straight_reference_guide &&
        !checkTrajectoryGuideAdherence(pos, straight_reference_guide))
    {
      ROS_WARN("Final B-spline leaves or backtracks along an unobstructed straight global-reference corridor. Skip publishing it.");
      continuous_failures_count_++;
      return false;
    }

    t_refine = ros::Time::now() - t_start;

    // save planned results
    updateTrajInfo(pos, ros::Time::now());

    const double duration_after_feasibility = pos.getTimeSum();
    const double duration_scale = duration_before_feasibility > 1e-6
                                      ? duration_after_feasibility /
                                            duration_before_feasibility
                                      : 1.0;
    double maximum_planar_speed = 0.0;
    double maximum_planar_acceleration = 0.0;
    sampleTrajectoryDynamics(pos, maximum_planar_speed,
                             maximum_planar_acceleration);
    ROS_INFO("[SCAN speed] traj_id=%d initial_interval=%.4f duration_before=%.4f duration_after=%.4f duration_scale=%.3f max_v_xy=%.3f max_a_xy=%.3f.",
             local_data_.traj_id_, parameterized_interval,
             duration_before_feasibility, duration_after_feasibility,
             duration_scale, maximum_planar_speed,
             maximum_planar_acceleration);

    cout << "total time:\033[42m" << (t_init + t_opt + t_refine).toSec() << "\033[0m,optimize:" << (t_init + t_opt).toSec() << ",refine:" << t_refine.toSec() << endl;

    // success. YoY
    continuous_failures_count_ = 0;
    return true;
  }

  bool SCANPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos)
  {
    Eigen::MatrixXd control_points(3, 6);
    for (int i = 0; i < 6; i++)
    {
      control_points.col(i) = stop_pos;
    }

    updateTrajInfo(UniformBspline(control_points, 3, 1.0), ros::Time::now());

    return true;
  }

  bool SCANPlannerManager::generateReferencePathFallback(
      const Eigen::Vector3d &start_position,
      const Eigen::Vector3d &start_velocity,
      const std::vector<Eigen::Vector3d> &reference_guide,
      const Eigen::Vector3d &target_velocity,
      const bool fallback_mode)
  {
    if (!grid_map_ || reference_guide.size() < 2 ||
        pp_.max_vel_ <= 1e-3 || pp_.max_acc_ <= 1e-3)
      return false;

    std::vector<Eigen::Vector3d> guide;
    guide.reserve(reference_guide.size());
    guide.push_back(start_position);
    for (std::size_t index = 1; index < reference_guide.size(); ++index)
    {
      if ((reference_guide[index].head<2>() -
           guide.back().head<2>()).norm() > 0.02)
        guide.push_back(reference_guide[index]);
    }
    if (guide.size() < 2)
      return false;

    const double guide_length = planarPolylineLength(guide);
    if (!std::isfinite(guide_length) || guide_length <= 0.15)
      return false;

    const double point_spacing = std::max(
        0.06, std::min(0.15, pp_.ctrl_pt_dist));
    std::vector<Eigen::Vector3d> interpolation_points =
        resamplePlanarPolyline(guide, point_spacing);
    if (interpolation_points.size() < 7)
      return false;
    applyPlanarZReference(interpolation_points, start_position.z());

    const Eigen::Vector2d start_tangent =
        (interpolation_points[1].head<2>() -
         interpolation_points[0].head<2>()).normalized();
    const Eigen::Vector2d end_tangent =
        (interpolation_points.back().head<2>() -
         interpolation_points[interpolation_points.size() - 2].head<2>())
            .normalized();
    const double inherited_speed = std::max(
        0.0, std::min(pp_.max_vel_,
                      start_velocity.head<2>().dot(start_tangent)));
    const double requested_target_speed = std::max(
        0.0, std::min(pp_.max_vel_,
                      target_velocity.head<2>().dot(end_tangent)));

    Eigen::Vector3d fallback_start_velocity = Eigen::Vector3d::Zero();
    fallback_start_velocity.head<2>() = inherited_speed * start_tangent;
    Eigen::Vector3d fallback_target_velocity = Eigen::Vector3d::Zero();
    fallback_target_velocity.head<2>() =
        requested_target_speed * end_tangent;

    std::vector<Eigen::Vector3d> derivatives;
    derivatives.push_back(fallback_start_velocity);
    derivatives.push_back(fallback_target_velocity);
    derivatives.push_back(Eigen::Vector3d::Zero());
    derivatives.push_back(Eigen::Vector3d::Zero());

    // This is not a low-speed recovery.  Parameterize with the same maximum
    // velocity as normal SCAN planning; only the ordinary dynamic-feasibility
    // check may stretch time where a corner physically requires it.
    const double interval = point_spacing / pp_.max_vel_;
    Eigen::MatrixXd fallback_control_points;
    UniformBspline::parameterizeToBspline(
        interval, interpolation_points, derivatives,
        fallback_control_points);
    if (fallback_control_points.cols() < 4)
      return false;

    UniformBspline fallback(fallback_control_points, 3, interval);
    fallback.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_,
                               pp_.feasibility_tolerance_);
    for (int attempt = 0; attempt < 5; ++attempt)
    {
      double maximum_speed = 0.0;
      double maximum_acceleration = 0.0;
      sampleTrajectoryDynamics(fallback, maximum_speed,
                               maximum_acceleration);
      const double acceleration_limit =
          std::max(1e-3, pp_.max_acc_ + pp_.acc_tolerance_);
      const double scale = std::max(
          std::max(1.0,
                   maximum_speed / std::max(1e-3, pp_.max_vel_)),
          std::sqrt(maximum_acceleration / acceleration_limit));
      if (checkDynamicFeasibility(fallback) && scale <= 1.001)
        break;
      fallback.lengthenTime(std::min(2.0, std::max(1.02, scale * 1.02)));
    }

    double maximum_speed = 0.0;
    double maximum_acceleration = 0.0;
    sampleTrajectoryDynamics(fallback, maximum_speed,
                             maximum_acceleration);
    if (!checkDynamicFeasibility(fallback) ||
        maximum_speed > pp_.max_vel_ * 1.001)
      return false;

    const double duration = fallback.getTimeSum();
    if (!std::isfinite(duration) || duration <= 1e-3)
      return false;
    const double time_step = std::max(
        0.01, std::min(0.04, duration / 150.0));
    const double spatial_step =
        std::max(0.02, std::min(0.05, grid_map_->getResolution()));
    const double maximum_lateral_deviation =
        std::max(reference_corridor_width_, 2.0 * point_spacing);
    double previous_progress = 0.0;
    Eigen::Vector3d previous = fallback.evaluateDeBoorT(0.0);
    double spline_length = 0.0;
    for (double time = time_step; time <= duration + 1e-6;
         time += time_step)
    {
      const Eigen::Vector3d current =
          fallback.evaluateDeBoorT(std::min(time, duration));
      const PolylineProjection projection =
          projectOntoPlanarPolyline(current, guide);
      if (!std::isfinite(projection.distance) ||
          projection.distance > maximum_lateral_deviation ||
          projection.arc_length + reference_max_backtrack_ <
              previous_progress)
        return false;
      previous_progress = std::max(previous_progress,
                                   projection.arc_length);

      const Eigen::Vector2d delta =
          current.head<2>() - previous.head<2>();
      const double segment_length = delta.norm();
      spline_length += segment_length;
      if (segment_length > 1e-5)
      {
        const double yaw = std::atan2(delta.y(), delta.x());
        const int subdivisions = std::max(
            1, static_cast<int>(std::ceil(
                   segment_length / spatial_step)));
        for (int index = 1; index <= subdivisions; ++index)
        {
          const double ratio =
              static_cast<double>(index) / subdivisions;
          const Eigen::Vector3d sample =
              previous + ratio * (current - previous);
          if (grid_map_->getInflateOccupancy(sample, yaw) != 0)
            return false;
        }
      }
      previous = current;
    }

    const double endpoint_error =
        (fallback.evaluateDeBoorT(duration).head<2>() -
         guide.back().head<2>()).norm();
    if (endpoint_error > 0.12 ||
        spline_length > guide_length * 1.20 + 0.15)
      return false;

    updateTrajInfo(fallback, ros::Time::now());
    if (fallback_mode)
      ROS_WARN_STREAM(
          "Published normal-speed global-reference fallback: guide_length="
          << guide_length << " m, spline_length=" << spline_length
          << " m, max_v_xy=" << maximum_speed
          << " m/s, inherited_speed=" << inherited_speed << " m/s.");
    else
      ROS_INFO_STREAM(
          "Published direct straight-reference trajectory: guide_length="
          << guide_length << " m, spline_length=" << spline_length
          << " m, max_v_xy=" << maximum_speed
          << " m/s, inherited_speed=" << inherited_speed << " m/s.");
    return true;
  }

  void SCANPlannerManager::clearLocalTrajectoryPreserveSequence()
  {
    const int last_trajectory_id = local_data_.traj_id_;
    local_data_ = LocalTrajData();
    local_data_.traj_id_ = last_trajectory_id;
  }

  bool SCANPlannerManager::planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                                  const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    // generate global reference trajectory

    if (waypoints.empty())
      return false;

    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);

    for (size_t wp_i = 0; wp_i < waypoints.size(); wp_i++)
    {
      points.push_back(waypoints[wp_i]);
    }

    double total_len = 0;
    for (size_t i = 0; i < points.size() - 1; i++)
    {
      total_len += (points[i + 1] - points[i]).norm();
    }

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    double dist_thresh = max(total_len / 8, 4.0);

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    inter_points.push_back(points.back());

    // for ( int i=0; i<inter_points.size(); i++ )
    // {
    //   cout << inter_points[i].transpose() << endl;
    // }

    // write position matrix
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, pos.col(1), end_vel, end_acc, time(0));
    else
      return false;

    auto time_now = ros::Time::now();
    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool SCANPlannerManager::planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                         const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    // generate global reference trajectory

    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);
    points.push_back(end_pos);

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    const double dist_thresh = 4.0;

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    inter_points.push_back(points.back());

    // write position matrix
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, end_pos, end_vel, end_acc, time(0));
    else
      return false;

    auto time_now = ros::Time::now();
    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool SCANPlannerManager::refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points)
  {
    double t_inc;

    Eigen::MatrixXd ctrl_pts; // = traj.getControlPoint()

    // std::cout << "ratio: " << ratio << std::endl;
    reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);

    traj = UniformBspline(ctrl_pts, 3, ts);

    double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
    bspline_optimizer_rebound_->ref_pts_.clear();
    for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
      bspline_optimizer_rebound_->ref_pts_.push_back(traj.evaluateDeBoorT(t));

    bool success = bspline_optimizer_rebound_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);

    return success;
  }

  void SCANPlannerManager::updateTrajInfo(const UniformBspline &position_traj, const ros::Time time_now)
  {
    // Publication boundary invariant: even if a future initializer or repair
    // accidentally reintroduces Z variation, never expose a non-planar local
    // trajectory to the controller.  Preserve the original knot vector (and
    // therefore any feasibility time stretching) while projecting only the
    // control-point geometry to the first body-centre height.
    UniformBspline source = position_traj;
    Eigen::MatrixXd planar_control_points = source.getControlPoint();
    if (planar_control_points.rows() >= 3 &&
        planar_control_points.cols() > 0)
    {
      const double minimum_z = planar_control_points.row(2).minCoeff();
      const double maximum_z = planar_control_points.row(2).maxCoeff();
      const double planar_z = planar_control_points(2, 0);
      if (maximum_z - minimum_z > 1e-5)
      {
        ROS_WARN_STREAM(
            "[SCAN planar] projected unexpected local trajectory z_span="
            << maximum_z - minimum_z << " m onto z=" << planar_z << ".");
      }
      planar_control_points.row(2).setConstant(planar_z);
    }

    UniformBspline planar_position_traj(
        planar_control_points, 3, source.getInterval());
    planar_position_traj.setKnot(source.getKnot());

    local_data_.start_time_ = time_now;
    local_data_.position_traj_ = planar_position_traj;
    local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
    local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
    local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
    local_data_.duration_ = local_data_.position_traj_.getTimeSum();
    local_data_.traj_id_ += 1;
  }

  bool SCANPlannerManager::checkDynamicFeasibility(UniformBspline position_traj)
  {
    UniformBspline vel_traj = position_traj.getDerivative();
    UniformBspline acc_traj = vel_traj.getDerivative();
    const double duration = position_traj.getTimeSum();
    const double sample_dt = std::max(0.01, std::min(0.05, duration / 50.0));
    const double vel_limit = pp_.max_vel_ + pp_.vel_tolerance_;
    const double acc_limit = pp_.max_acc_ + pp_.acc_tolerance_;

    for (double t = 0.0; t < duration + 1e-6; t += sample_dt)
    {
      const double tc = std::min(t, duration);
      Eigen::Vector3d vel = vel_traj.evaluateDeBoorT(tc);
      const double planar_speed = vel.head<2>().norm();
      if (planar_speed > vel_limit)
      {
        ROS_WARN_STREAM("Dynamic feasibility check failed: velocity limit exceeded at t="
                        << tc << ", |v_xy|=" << planar_speed << " > " << vel_limit);
        return false;
      }

      Eigen::Vector3d acc = acc_traj.evaluateDeBoorT(tc);
      const double planar_acceleration = acc.head<2>().norm();
      if (planar_acceleration > acc_limit)
      {
        ROS_WARN_STREAM("Dynamic feasibility check failed: acceleration limit exceeded at t="
                        << tc << ", |a_xy|=" << planar_acceleration << " > " << acc_limit);
        return false;
      }
    }

    return true;
  }

  bool SCANPlannerManager::checkTrajectoryQuality(
      const UniformBspline &position_traj,
      const bool enforce_soft_avoidance,
      TrajectoryQualityReport *report) const
  {
    if (report != nullptr)
      *report = TrajectoryQualityReport();
    if (!trajectory_quality_check_enabled_ || !grid_map_)
      return true;

    UniformBspline position = position_traj;
    UniformBspline velocity = position.getDerivative();
    const double duration = position.getTimeSum();
    if (!std::isfinite(duration) || duration <= 1e-4)
    {
      if (report != nullptr)
        report->failure = TrajectoryQualityFailure::INVALID;
      return false;
    }

    const double sample_dt = std::max(
        0.01, std::min(0.05, duration / 150.0));
    Eigen::Vector3d previous = position.evaluateDeBoorT(0.0);
    Eigen::Vector2d previous_segment = Eigen::Vector2d::Zero();
    bool have_previous_segment = false;
    double previous_yaw = 0.0;
    double travelled = 0.0;
    double maximum_soft_cost = 0.0;
    double maximum_curvature = 0.0;

    Eigen::Vector3d initial_velocity = velocity.evaluateDeBoorT(0.0);
    if (initial_velocity.head<2>().norm() > 1e-3)
      previous_yaw = std::atan2(initial_velocity.y(), initial_velocity.x());
    const double initial_soft_cost =
        grid_map_->getSoftInflationCost(previous, previous_yaw);
    bool escaped_soft_band =
        initial_soft_cost <= soft_inflation_block_threshold_;
    maximum_soft_cost = initial_soft_cost;

    for (double t = sample_dt; t <= duration + 1e-6; t += sample_dt)
    {
      const double tc = std::min(t, duration);
      const Eigen::Vector3d current = position.evaluateDeBoorT(tc);
      const Eigen::Vector2d segment =
          current.head<2>() - previous.head<2>();
      const double segment_length = segment.norm();
      if (segment_length <= 1e-5)
      {
        previous = current;
        continue;
      }

      travelled += segment_length;
      const double yaw = std::atan2(segment.y(), segment.x());
      const int occupancy = grid_map_->getInflateOccupancy(current, yaw);
      if (occupancy != 0)
      {
        if (report != nullptr)
        {
          report->failure = TrajectoryQualityFailure::HARD_COLLISION;
          report->time = tc;
          report->value = occupancy;
          report->travelled = travelled;
          report->yaw = yaw;
          report->position = current;
        }
        ROS_WARN_STREAM("[SCAN quality] reject hard collision at t="
                        << tc << ", travelled=" << travelled
                        << ", occupancy=" << occupancy << ".");
        return false;
      }

      const double soft_cost =
          grid_map_->getSoftInflationCost(current, yaw);
      maximum_soft_cost = std::max(maximum_soft_cost, soft_cost);
      if (enforce_soft_avoidance)
      {
        if (!escaped_soft_band)
        {
          if (soft_cost <= soft_inflation_block_threshold_)
            escaped_soft_band = true;
          else if (travelled > soft_escape_max_distance_)
          {
            if (report != nullptr)
            {
              report->failure = TrajectoryQualityFailure::SOFT_ESCAPE;
              report->time = tc;
              report->value = soft_cost;
              report->travelled = travelled;
              report->yaw = yaw;
              report->position = current;
            }
            ROS_WARN_STREAM("[SCAN quality] reject trajectory that does not "
                            "leave the soft inflation band within "
                            << soft_escape_max_distance_ << " m.");
            return false;
          }
        }
        else if (soft_cost > soft_inflation_block_threshold_)
        {
          if (report != nullptr)
          {
            report->failure = TrajectoryQualityFailure::SOFT_REENTRY;
            report->time = tc;
            report->value = soft_cost;
            report->travelled = travelled;
            report->yaw = yaw;
            report->position = current;
          }
          ROS_WARN_STREAM("[SCAN quality] reject soft-band re-entry at t="
                          << tc << ", soft_cost=" << soft_cost << ".");
          return false;
        }
      }

      if (have_previous_segment &&
          travelled > trajectory_quality_grace_distance_)
      {
        const double heading_delta = std::abs(std::atan2(
            std::sin(yaw - previous_yaw),
            std::cos(yaw - previous_yaw)));
        const double arc_step = std::max(
            0.01, 0.5 * (previous_segment.norm() + segment_length));
        const double curvature = heading_delta / arc_step;
        maximum_curvature = std::max(maximum_curvature, curvature);
        if (curvature > trajectory_max_curvature_)
        {
          if (report != nullptr)
          {
            report->failure = TrajectoryQualityFailure::CURVATURE;
            report->time = tc;
            report->value = curvature;
            report->travelled = travelled;
            report->yaw = yaw;
            report->position = current;
          }
          ROS_WARN_STREAM("[SCAN quality] reject excessive curvature="
                          << curvature << " 1/m at t=" << tc
                          << " (limit=" << trajectory_max_curvature_ << ").");
          return false;
        }
      }

      previous_segment = segment;
      have_previous_segment = true;
      previous_yaw = yaw;
      previous = current;
    }

    ROS_INFO_STREAM("[SCAN quality] accepted: max_soft_cost="
                    << maximum_soft_cost
                    << ", max_curvature=" << maximum_curvature
                    << " 1/m, soft_relaxed="
                    << (enforce_soft_avoidance ? "false" : "true") << ".");
    return true;
  }

  bool SCANPlannerManager::tryRepairTrajectoryQuality(
      UniformBspline &position_traj,
      const bool enforce_soft_avoidance,
      const TrajectoryQualityReport &report)
  {
    if (!trajectory_quality_repair_enabled_ || !grid_map_)
      return false;

    const bool repair_soft_reentry =
        report.failure == TrajectoryQualityFailure::SOFT_REENTRY &&
        report.value <= trajectory_soft_repair_limit_;
    const bool repair_curvature =
        report.failure == TrajectoryQualityFailure::CURVATURE &&
        report.value <= trajectory_curvature_repair_limit_;
    if (!repair_soft_reentry && !repair_curvature)
      return false;

    Eigen::MatrixXd control_points = position_traj.getControlPoint();
    constexpr int spline_order = 3;
    const int first_movable = spline_order;
    const int last_movable = control_points.cols() - spline_order - 1;
    if (last_movable < first_movable)
      return false;

    int nearest = first_movable;
    double nearest_distance = std::numeric_limits<double>::infinity();
    for (int index = first_movable; index <= last_movable; ++index)
    {
      const double distance =
          (control_points.col(index).head<2>() -
           report.position.head<2>()).squaredNorm();
      if (distance < nearest_distance)
      {
        nearest_distance = distance;
        nearest = index;
      }
    }

    const int half_window = trajectory_repair_control_points_ / 2;
    const int repair_begin = std::max(first_movable, nearest - half_window);
    const int repair_end = std::min(last_movable, nearest + half_window);
    const Eigen::MatrixXd original_points = control_points;

    if (repair_soft_reentry)
    {
      // getSoftInflationGradient points towards increasing obstacle cost, so
      // its negative is the local direction away from the wall/soft band.
      Eigen::Vector3d outward =
          -grid_map_->getSoftInflationGradient(report.position, report.yaw);
      outward.z() = 0.0;

      // A flat/quantized cost cell can have a zero central-difference
      // gradient.  In that case sample a small ring and choose the safest
      // collision-free direction instead of guessing from the path normal.
      if (outward.head<2>().norm() <= 1e-5)
      {
        double best_cost = report.value;
        Eigen::Vector3d best_direction = Eigen::Vector3d::Zero();
        constexpr int direction_count = 16;
        for (int direction_id = 0; direction_id < direction_count;
             ++direction_id)
        {
          const double angle = 2.0 * M_PI * direction_id / direction_count;
          const Eigen::Vector3d direction(
              std::cos(angle), std::sin(angle), 0.0);
          const Eigen::Vector3d candidate =
              report.position + trajectory_repair_push_distance_ * direction;
          if (grid_map_->getInflateOccupancy(candidate, report.yaw) != 0)
            continue;
          const double candidate_cost =
              grid_map_->getSoftInflationCost(candidate, report.yaw);
          if (candidate_cost + 1e-6 < best_cost)
          {
            best_cost = candidate_cost;
            best_direction = direction;
          }
        }
        outward = best_direction;
      }

      const double outward_norm = outward.head<2>().norm();
      if (outward_norm <= 1e-5)
      {
        ROS_WARN_STREAM(
            "[SCAN quality repair] soft re-entry is repairable by value but "
            "no collision-free outward direction was found (cost="
            << report.value << ").");
        return false;
      }
      outward /= outward_norm;

      const double excess_fraction = std::max(
          0.0, std::min(1.0,
                        (report.value - soft_inflation_block_threshold_) /
                            std::max(1e-4,
                                     trajectory_soft_repair_limit_ -
                                         soft_inflation_block_threshold_)));
      const double push_distance = trajectory_repair_push_distance_ *
                                   (0.65 + 0.35 * excess_fraction);
      for (int index = repair_begin; index <= repair_end; ++index)
      {
        const double normalized_offset = half_window > 0
            ? std::abs(index - nearest) / static_cast<double>(half_window + 1)
            : 0.0;
        const double weight = std::max(0.25, 1.0 - normalized_offset);
        control_points.col(index) += weight * push_distance * outward;
      }
    }
    else
    {
      // Spread a marginal heading change across neighbouring control points.
      // This is only a seed for one rebound optimization; the collision/soft
      // costs remain active and must approve the resulting curve afterwards.
      for (int index = repair_begin; index <= repair_end; ++index)
      {
        if (index <= 0 || index + 1 >= control_points.cols())
          continue;
        const double normalized_offset = half_window > 0
            ? std::abs(index - nearest) / static_cast<double>(half_window + 1)
            : 0.0;
        const double blend = 0.30 * std::max(0.25, 1.0 - normalized_offset);
        const Eigen::Vector3d neighbour_average =
            0.5 * (original_points.col(index - 1) +
                   original_points.col(index + 1));
        control_points.col(index) =
            (1.0 - blend) * original_points.col(index) +
            blend * neighbour_average;
      }
    }

    ROS_WARN_STREAM(
        "[SCAN quality repair] attempt one local repair: type="
        << (repair_soft_reentry ? "soft_reentry" : "curvature")
        << ", value=" << report.value
        << ", control_points=" << repair_begin << ".." << repair_end << ".");

    // Reuse the established rebound objective and collision gradients.  The
    // first/last three control points were not moved, preserving the current
    // trajectory's boundary position, velocity and acceleration constraints.
    bspline_optimizer_rebound_->initControlPoints(control_points, true);
    if (!bspline_optimizer_rebound_->BsplineOptimizeTrajRebound(
            control_points, position_traj.getInterval()))
    {
      ROS_WARN("[SCAN quality repair] rebound L-BFGS failed; reject candidate.");
      return false;
    }

    UniformBspline repaired(
        control_points, spline_order, position_traj.getInterval());
    repaired.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_,
                               pp_.feasibility_tolerance_);

    // Geometry repair can slightly tighten local dynamics.  Permit time-only
    // correction, never another geometric repair, before the final checks.
    for (int attempt = 0; attempt < 3; ++attempt)
    {
      double maximum_speed = 0.0;
      double maximum_acceleration = 0.0;
      sampleTrajectoryDynamics(repaired, maximum_speed, maximum_acceleration);
      if (checkDynamicFeasibility(repaired) &&
          maximum_speed <= pp_.max_vel_ * 1.001)
        break;

      const double velocity_ratio =
          maximum_speed / std::max(1e-3, pp_.max_vel_);
      const double acceleration_ratio =
          maximum_acceleration /
          std::max(1e-3, pp_.max_acc_ + pp_.acc_tolerance_);
      double scale = std::max(1.02, velocity_ratio * 1.02);
      scale = std::max(
          scale, std::sqrt(std::max(1.0, acceleration_ratio)) * 1.02);
      repaired.lengthenTime(std::min(2.0, scale));
    }

    double repaired_maximum_speed = 0.0;
    double repaired_maximum_acceleration = 0.0;
    sampleTrajectoryDynamics(repaired, repaired_maximum_speed,
                             repaired_maximum_acceleration);
    if (!checkDynamicFeasibility(repaired) ||
        repaired_maximum_speed > pp_.max_vel_ * 1.001)
    {
      ROS_WARN("[SCAN quality repair] repaired curve is dynamically infeasible.");
      return false;
    }

    TrajectoryQualityReport repaired_report;
    if (!checkTrajectoryQuality(repaired, enforce_soft_avoidance,
                                &repaired_report))
    {
      ROS_WARN_STREAM(
          "[SCAN quality repair] one-shot repair did not pass final quality "
          "gate; remaining type="
          << static_cast<int>(repaired_report.failure)
          << ", value=" << repaired_report.value << ".");
      return false;
    }

    position_traj = repaired;
    ROS_INFO_STREAM(
        "[SCAN quality repair] accepted repaired trajectory; max_v_xy="
        << repaired_maximum_speed << ", max_a_xy="
        << repaired_maximum_acceleration << ".");
    return true;
  }

  void SCANPlannerManager::sampleTrajectoryDynamics(
      const UniformBspline &position_traj, double &maximum_planar_speed,
      double &maximum_planar_acceleration) const
  {
    UniformBspline position = position_traj;
    UniformBspline velocity = position.getDerivative();
    UniformBspline acceleration = velocity.getDerivative();
    const double duration = position.getTimeSum();
    const double sample_dt =
        std::max(0.01, std::min(0.05, duration / 100.0));

    maximum_planar_speed = 0.0;
    maximum_planar_acceleration = 0.0;
    for (double t = 0.0; t <= duration + 1e-6; t += sample_dt)
    {
      const double tc = std::min(t, duration);
      maximum_planar_speed = std::max(
          maximum_planar_speed,
          velocity.evaluateDeBoorT(tc).head<2>().norm());
      maximum_planar_acceleration = std::max(
          maximum_planar_acceleration,
          acceleration.evaluateDeBoorT(tc).head<2>().norm());
    }
  }

  bool SCANPlannerManager::buildUnobstructedStraightReferenceGuide(
      const Eigen::Vector3d &start_position,
      const Eigen::Vector3d &target_position,
      const std::vector<Eigen::Vector3d> &reference_guide,
      std::vector<Eigen::Vector3d> &guide)
  {
    guide.clear();
    if (!grid_map_)
      return false;
    std::vector<Eigen::Vector3d> reference_samples;
    if (reference_guide.size() >= 2)
    {
      // In REFERENCE_PATH mode this is the dense, authoritative piece of
      // /initial_path from the real A1 pose to the local target.  Do not use
      // the timing-only min-snap polynomial to decide whether its geometry is
      // straight: endpoint derivatives can bend that polynomial even when
      // every incoming path point is collinear.
      reference_samples = reference_guide;
    }
    else
    {
      if (!std::isfinite(global_data_.global_duration_) ||
          global_data_.global_duration_ <= 1e-3)
        return false;

      const double duration = global_data_.global_duration_;
      const double sample_dt = std::max(
          0.02, std::min(0.10, duration / 250.0));
      double start_time = 0.0;
      double start_distance = std::numeric_limits<double>::infinity();
      for (double t = 0.0; t <= duration + 1e-6; t += sample_dt)
      {
        const double tc = std::min(t, duration);
        const double distance =
            (global_data_.getPosition(tc).head<2>() -
             start_position.head<2>()).norm();
        if (distance < start_distance)
        {
          start_distance = distance;
          start_time = tc;
        }
      }

      double target_time = start_time;
      double target_distance = std::numeric_limits<double>::infinity();
      for (double t = start_time; t <= duration + 1e-6; t += sample_dt)
      {
        const double tc = std::min(t, duration);
        const double distance =
            (global_data_.getPosition(tc).head<2>() -
             target_position.head<2>()).norm();
        if (distance < target_distance)
        {
          target_distance = distance;
          target_time = tc;
        }
      }
      if (target_time <= start_time + 1e-3 || target_distance > 0.25)
        return false;
      for (double t = start_time; t < target_time; t += sample_dt)
        reference_samples.push_back(global_data_.getPosition(t));
      reference_samples.push_back(global_data_.getPosition(target_time));
    }
    if (reference_samples.size() < 2)
      return false;

    if ((reference_samples.front().head<2>() -
         start_position.head<2>()).norm() >
            straight_reference_tolerance_ ||
        (reference_samples.back().head<2>() -
         target_position.head<2>()).norm() > 0.12)
      return false;

    const Eigen::Vector2d reference_origin =
        reference_samples.front().head<2>();
    const Eigen::Vector2d reference_delta =
        reference_samples.back().head<2>() - reference_origin;
    const double reference_length = reference_delta.norm();
    if (reference_length <= 0.10)
      return false;
    const Eigen::Vector2d reference_tangent =
        reference_delta / reference_length;

    double previous_progress = -straight_reference_tolerance_;
    for (const Eigen::Vector3d &point : reference_samples)
    {
      const Eigen::Vector2d relative =
          point.head<2>() - reference_origin;
      const double progress = relative.dot(reference_tangent);
      const double lateral =
          std::abs(relative.x() * reference_tangent.y() -
                   relative.y() * reference_tangent.x());
      if (lateral > straight_reference_tolerance_ ||
          progress + straight_reference_tolerance_ < previous_progress)
        return false;
      previous_progress = std::max(previous_progress, progress);
    }

    // The global segment may be straight while an obstacle still requires a
    // local detour.  Activate the strict reference corridor only when the
    // complete truth-pose-to-target chord is clear of both hard occupancy and
    // the high-risk inner soft band.
    const Eigen::Vector2d direct_delta =
        target_position.head<2>() - start_position.head<2>();
    const double direct_length = direct_delta.norm();
    if (direct_length <= 0.10)
      return false;
    const double yaw = std::atan2(direct_delta.y(), direct_delta.x());
    const double spatial_step = std::max(
        0.02, std::min(0.05, grid_map_->getResolution()));
    const int subdivisions = std::max(
        1, static_cast<int>(std::ceil(direct_length / spatial_step)));
    for (int i = 0; i <= subdivisions; ++i)
    {
      const double ratio = static_cast<double>(i) / subdivisions;
      const Eigen::Vector3d sample =
          start_position + ratio * (target_position - start_position);
      if (grid_map_->getInflateOccupancy(sample, yaw) != 0 ||
          grid_map_->getSoftInflationCost(sample, yaw) >
              soft_inflation_block_threshold_)
        return false;
    }

    std::vector<Eigen::Vector3d> direct_polyline{
        start_position, target_position};
    guide = resamplePlanarPolyline(
        direct_polyline,
        std::max(0.06, std::min(0.15, pp_.ctrl_pt_dist)));
    if (guide.size() < 7)
      return false;
    applyPlanarZReference(guide, start_position.z());
    ROS_DEBUG_THROTTLE(
        1.0,
        "[SCAN reference corridor] unobstructed straight segment active, length=%.3f m.",
        direct_length);
    return true;
  }

  bool SCANPlannerManager::checkTrajectoryGuideAdherence(
      const UniformBspline &position_traj,
      const std::vector<Eigen::Vector3d> &guide) const
  {
    if (guide.size() < 2)
      return false;

    UniformBspline position = position_traj;
    const double duration = position.getTimeSum();
    if (!std::isfinite(duration) || duration <= 1e-4)
      return false;

    const double guide_length = planarPolylineLength(guide);
    if (guide_length <= 1e-4)
      return false;

    const double sample_dt = std::max(
        0.01, std::min(0.05, duration / 150.0));
    double previous_progress = 0.0;
    double trajectory_length = 0.0;
    Eigen::Vector3d previous = position.evaluateDeBoorT(0.0);
    for (double t = 0.0; t <= duration + 1e-6; t += sample_dt)
    {
      const double tc = std::min(t, duration);
      const Eigen::Vector3d current = position.evaluateDeBoorT(tc);
      const PolylineProjection projection =
          projectOntoPlanarPolyline(current, guide);
      if (!std::isfinite(projection.distance) ||
          projection.distance > reference_corridor_width_)
      {
        ROS_WARN_STREAM(
            "[SCAN reference corridor] reject lateral deviation="
            << projection.distance << " m (limit="
            << reference_corridor_width_ << ").");
        return false;
      }
      if (projection.arc_length + reference_max_backtrack_ <
          previous_progress)
      {
        ROS_WARN_STREAM(
            "[SCAN reference corridor] reject backward progress="
            << (previous_progress - projection.arc_length)
            << " m (limit=" << reference_max_backtrack_ << ").");
        return false;
      }
      previous_progress = std::max(
          previous_progress, projection.arc_length);
      if (t > 0.0)
        trajectory_length +=
            (current.head<2>() - previous.head<2>()).norm();
      previous = current;
    }

    const double endpoint_error =
        (position.evaluateDeBoorT(duration).head<2>() -
         guide.back().head<2>()).norm();
    if (endpoint_error > 0.12 ||
        trajectory_length > guide_length * 1.15 + 0.10)
    {
      ROS_WARN_STREAM(
          "[SCAN reference corridor] reject endpoint_error="
          << endpoint_error << " m or detour ratio="
          << trajectory_length / guide_length << ".");
      return false;
    }
    return true;
  }

  bool SCANPlannerManager::tryLowSpeedAStarFallback(
      const Eigen::Vector3d &start_position,
      const Eigen::Vector3d &start_velocity,
      const Eigen::Vector3d &start_acceleration,
      const Eigen::Vector3d &target_position,
      const Eigen::Vector3d &target_velocity)
  {
    (void)start_acceleration;
    if (!grid_map_ || !bspline_optimizer_rebound_ ||
        !bspline_optimizer_rebound_->a_star_)
      return false;

    const Eigen::Vector2d direct_delta =
        target_position.head<2>() - start_position.head<2>();
    if (direct_delta.norm() <= 0.05)
      return false;

    const double spatial_step =
        std::max(0.02, std::min(0.05, grid_map_->getResolution()));

    // Search from the real execution state to the complete local target.
    // The previous implementation reused control points left behind by a
    // failed LBFGS call; those points were only influenced by a short A*
    // collision segment and could form a hook after the obstacle.
    const ASTAR_RET search_result =
        bspline_optimizer_rebound_->a_star_->AstarSearch(
            grid_map_->getResolution(), start_position, target_position);
    if (search_result != ASTAR_RET::SUCCESS)
    {
      ROS_WARN_THROTTLE(
          1.0,
          "Reject low-speed fallback: complete start-to-target A* search failed.");
      return false;
    }

    std::vector<Eigen::Vector3d> raw_guide =
        bspline_optimizer_rebound_->a_star_->getPath();
    if (raw_guide.size() < 2)
      return false;

    raw_guide.front() = start_position;
    raw_guide.back() = target_position;
    applyPlanarZReference(raw_guide, start_position.z());

    const bool used_soft_relaxation =
        bspline_optimizer_rebound_->a_star_->lastSearchUsedSoftRelaxation();
    double guide_soft_limit = soft_inflation_block_threshold_;
    for (size_t i = 1; i < raw_guide.size(); ++i)
    {
      const Eigen::Vector2d delta =
          raw_guide[i].head<2>() - raw_guide[i - 1].head<2>();
      const double yaw = delta.norm() > 1e-5
                             ? std::atan2(delta.y(), delta.x())
                             : std::atan2(direct_delta.y(), direct_delta.x());
      guide_soft_limit = std::max(
          guide_soft_limit,
          grid_map_->getSoftInflationCost(raw_guide[i], yaw));
    }
    // A relaxed A* route may need the overlapping outer soft band, but a
    // shortcut must never cut through a riskier part of that band than the
    // route selected by A* itself.
    if (used_soft_relaxation)
      guide_soft_limit = std::min(1.0, guide_soft_limit + 0.02);

    auto segment_is_safe = [&](const Eigen::Vector3d &from,
                               const Eigen::Vector3d &to) {
      const Eigen::Vector2d delta = to.head<2>() - from.head<2>();
      const double distance = delta.norm();
      if (distance <= 1e-6)
        return true;

      const double yaw = std::atan2(delta.y(), delta.x());
      const int subdivisions = std::max(
          1, static_cast<int>(std::ceil(distance / spatial_step)));
      double previous_soft_cost =
          grid_map_->getSoftInflationCost(from, yaw);
      bool escaped_soft_band =
          previous_soft_cost <= guide_soft_limit;
      for (int i = 0; i <= subdivisions; ++i)
      {
        const double ratio = static_cast<double>(i) / subdivisions;
        const Eigen::Vector3d sample = from + ratio * (to - from);
        if (grid_map_->getInflateOccupancy(sample, yaw) != 0)
          return false;

        const double soft_cost =
            grid_map_->getSoftInflationCost(sample, yaw);
        if (!escaped_soft_band)
        {
          if (soft_cost <= guide_soft_limit)
            escaped_soft_band = true;
          else if (soft_cost > previous_soft_cost + 1e-5)
            return false;
        }
        else if (soft_cost > guide_soft_limit)
          return false;
        previous_soft_cost = soft_cost;
      }
      return true;
    };

    // Remove grid stair-steps using the farthest line-of-sight point.  Every
    // shortcut is checked with the A1 body model and the same soft-band risk
    // ceiling as the complete A* route.
    std::vector<Eigen::Vector3d> guide;
    guide.push_back(raw_guide.front());
    size_t anchor = 0;
    while (anchor + 1 < raw_guide.size())
    {
      size_t next = raw_guide.size() - 1;
      while (next > anchor + 1 &&
             !segment_is_safe(raw_guide[anchor], raw_guide[next]))
        --next;
      if (!segment_is_safe(raw_guide[anchor], raw_guide[next]))
        return false;
      guide.push_back(raw_guide[next]);
      anchor = next;
    }

    const double guide_length = planarPolylineLength(guide);
    if (!std::isfinite(guide_length) || guide_length <= 0.05)
      return false;

    const double point_spacing = std::max(
        0.06, std::min(0.15, pp_.ctrl_pt_dist));
    std::vector<Eigen::Vector3d> interpolation_points =
        resamplePlanarPolyline(guide, point_spacing);
    if (interpolation_points.size() < 7)
      return false;
    applyPlanarZReference(interpolation_points, start_position.z());

    const Eigen::Vector2d start_tangent =
        (interpolation_points[1].head<2>() -
         interpolation_points[0].head<2>()).normalized();
    const Eigen::Vector2d end_tangent =
        (interpolation_points.back().head<2>() -
         interpolation_points[interpolation_points.size() - 2].head<2>()).normalized();

    // Preserve the executable forward component at the switch, then settle
    // to the configured fallback cruise speed.  Lateral/opposite velocity is
    // intentionally not injected into the new geometric route.
    const double inherited_speed = std::max(
        0.0, std::min(pp_.max_vel_,
                      start_velocity.head<2>().dot(start_tangent)));
    Eigen::Vector3d fallback_start_velocity = Eigen::Vector3d::Zero();
    fallback_start_velocity.head<2>() = inherited_speed * start_tangent;

    double target_speed = std::max(
        0.0, target_velocity.head<2>().dot(end_tangent));
    target_speed = std::min(low_speed_fallback_speed_, target_speed);
    Eigen::Vector3d fallback_target_velocity = Eigen::Vector3d::Zero();
    fallback_target_velocity.head<2>() = target_speed * end_tangent;

    std::vector<Eigen::Vector3d> derivatives;
    derivatives.push_back(fallback_start_velocity);
    derivatives.push_back(fallback_target_velocity);
    derivatives.push_back(Eigen::Vector3d::Zero());
    derivatives.push_back(Eigen::Vector3d::Zero());

    const double interval = point_spacing /
                            std::max(0.05, low_speed_fallback_speed_);
    Eigen::MatrixXd fallback_control_points;
    UniformBspline::parameterizeToBspline(
        interval, interpolation_points, derivatives,
        fallback_control_points);
    if (fallback_control_points.cols() < 4)
      return false;

    UniformBspline fallback(fallback_control_points, 3, interval);
    const double original_duration = fallback.getTimeSum();
    if (!std::isfinite(original_duration) || original_duration <= 1e-3)
      return false;

    // Verify that spline smoothing did not cut the obstacle corner and that
    // it progresses monotonically along the complete A* guide.  This is the
    // key guard against the post-obstacle hook visible in RViz.
    const double time_step = std::max(
        0.01, std::min(0.05, original_duration / 120.0));
    const double maximum_lateral_deviation =
        std::max(0.18, 2.0 * point_spacing);
    const double maximum_backtrack =
        std::max(0.04, 0.75 * point_spacing);
    double previous_progress = 0.0;
    Eigen::Vector3d previous = fallback.evaluateDeBoorT(0.0);
    double spline_length = 0.0;
    for (double t = 0.0; t <= original_duration + 1e-6;
         t += time_step)
    {
      const double tc = std::min(t, original_duration);
      const Eigen::Vector3d current = fallback.evaluateDeBoorT(tc);
      const PolylineProjection projection =
          projectOntoPlanarPolyline(current, guide);
      if (!std::isfinite(projection.distance) ||
          projection.distance > maximum_lateral_deviation)
      {
        ROS_WARN_THROTTLE(
            1.0,
            "Reject low-speed fallback: spline leaves the complete A* guide corridor.");
        return false;
      }
      if (projection.arc_length + maximum_backtrack < previous_progress)
      {
        ROS_WARN_THROTTLE(
            1.0,
            "Reject low-speed fallback: spline backtracks/hooks after an obstacle.");
        return false;
      }
      previous_progress = std::max(
          previous_progress, projection.arc_length);

      if (t > 0.0)
      {
        const Eigen::Vector2d delta =
            current.head<2>() - previous.head<2>();
        const double distance = delta.norm();
        spline_length += distance;
        if (distance > 1e-5)
        {
          const double yaw = std::atan2(delta.y(), delta.x());
          const int subdivisions = std::max(
              1, static_cast<int>(std::ceil(distance / spatial_step)));
          for (int i = 1; i <= subdivisions; ++i)
          {
            const double ratio = static_cast<double>(i) / subdivisions;
            const Eigen::Vector3d sample =
                previous + ratio * (current - previous);
            if (grid_map_->getInflateOccupancy(sample, yaw) != 0)
            {
              ROS_WARN_THROTTLE(
                  1.0,
                  "Reject low-speed fallback: reconstructed body sweep intersects inflated occupancy.");
              return false;
            }
          }
        }
      }
      previous = current;
    }

    if ((fallback.evaluateDeBoorT(original_duration).head<2>() -
         target_position.head<2>()).norm() > 0.12 ||
        spline_length > guide_length * 1.35 + 0.20)
    {
      ROS_WARN_THROTTLE(
          1.0,
          "Reject low-speed fallback: endpoint or geometric detour is inconsistent with A* guide.");
      return false;
    }

    fallback.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_,
                               pp_.feasibility_tolerance_);
    double maximum_speed = 0.0;
    double maximum_acceleration = 0.0;
    sampleTrajectoryDynamics(fallback, maximum_speed,
                             maximum_acceleration);
    const double allowed_acceleration =
        std::max(1e-3, pp_.max_acc_ + pp_.acc_tolerance_);
    double dynamic_time_scale = std::max(
        1.0, maximum_speed / std::max(1e-3, pp_.max_vel_));
    dynamic_time_scale = std::max(
        dynamic_time_scale,
        std::sqrt(maximum_acceleration / allowed_acceleration));
    if (dynamic_time_scale > 1.0)
      fallback.lengthenTime(dynamic_time_scale * 1.02);
    if (!checkDynamicFeasibility(fallback))
      return false;

    if (!checkTrajectoryQuality(fallback, !used_soft_relaxation))
      return false;

    updateTrajInfo(fallback, ros::Time::now());
    ROS_WARN_STREAM(
        "Published reconstructed low-speed A* fallback: guide_length="
        << guide_length << " m, spline_length=" << spline_length
        << " m, inherited_speed=" << inherited_speed
        << " m/s, soft_relaxed="
        << (used_soft_relaxation ? "true" : "false") << ".");
    return true;
  }

  void SCANPlannerManager::reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                         Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc)
  {
    double time_origin = bspline.getTimeSum();
    int seg_num = bspline.getControlPoint().cols() - 3;
    // double length = bspline.getLength(0.1);
    // int seg_num = ceil(length / pp_.ctrl_pt_dist);

    bspline.lengthenTime(ratio);
    double duration = bspline.getTimeSum();
    dt = duration / double(seg_num);
    time_inc = duration - time_origin;

    vector<Eigen::Vector3d> point_set;
    for (double time = 0.0; time <= duration + 1e-4; time += dt)
    {
      point_set.push_back(bspline.evaluateDeBoorT(time));
    }
    UniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
  }

} // namespace scan_planner
