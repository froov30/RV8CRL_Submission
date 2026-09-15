// Headless planning benchmark: plans every stored query with a planner, re-validates every returned
// trajectory independently and writes one CSV row per (query, goal type, repeat).
//
//   ros2 run rv8crl_bench bench run --ik analytic -- --planners configs/planners.yaml --planner RRTConnect \
//       --queries scenes/v1/queries.yaml --repeats 10 --seed 0 --out plan.csv
//
// Runs in-process on planning_pipeline::PlanningPipeline: no move_group, controllers or ROS communication.
#include "bench_common.hpp"
#include "deterministic_rng.hpp"

#include <moveit/kinematic_constraints/kinematic_constraint.h>
#include <moveit/kinematic_constraints/utils.h>
#include <moveit/planning_interface/planning_response.h>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <ompl/util/RandomNumbers.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <set>

namespace
{
using namespace rv8crl_bench;

constexpr double kClearanceStep = 2.0 * M_PI / 180.0;  // clearance is sampled more coarsely than validity
constexpr double kJerkDt = 0.001;                      // 1 kHz resampling for the jerk integral

struct PlannerSpec
{
  std::string name, pipeline, planner_id;
  std::set<std::string> goals;
};

struct Options
{
  std::string planners_file, planner, queries_file, out, ik = "unknown", goal = "both", label;
  int repeats = 10, limit = 0;
  std::uint64_t seed = 0;
  double timeout = -1.0;
};

std::vector<Joints> densePath(const robot_trajectory::RobotTrajectory& trajectory, double step)
{
  std::vector<Joints> dense;
  for (std::size_t i = 0; i < trajectory.getWayPointCount(); ++i)
  {
    const Joints q = getArm(trajectory.getWayPoint(i));
    if (dense.empty())
    {
      dense.push_back(q);
      continue;
    }
    const Joints p = dense.back();
    double delta = 0.0;
    for (int j = 0; j < 6; ++j)
      delta = std::max(delta, std::abs(q[j] - p[j]));
    const int n = std::max(1, static_cast<int>(std::ceil(delta / step)));
    for (int s = 1; s <= n; ++s)
    {
      Joints r;
      for (int j = 0; j < 6; ++j)
        r[j] = p[j] + (q[j] - p[j]) * s / n;
      dense.push_back(r);
    }
  }
  return dense;
}

double jointDistance(const Joints& a, const Joints& b)
{
  double s = 0.0;
  for (int j = 0; j < 6; ++j)
    s += (a[j] - b[j]) * (a[j] - b[j]);
  return std::sqrt(s);
}

std::vector<PlannerSpec> loadPlanners(const std::string& path, double& timeout)
{
  const YAML::Node root = YAML::LoadFile(path);
  if (timeout < 0)
    timeout = root["timeout"].as<double>();
  std::vector<PlannerSpec> specs;
  for (const auto& p : root["planners"])
  {
    PlannerSpec spec{ p["name"].as<std::string>(), p["pipeline"].as<std::string>(),
                      p["planner_id"].as<std::string>(""), {} };
    for (const auto& g : p["goals"])
      spec.goals.insert(g.as<std::string>());
    specs.push_back(spec);
  }
  return specs;
}
}  // namespace

int main(int argc, char** argv)
{
  // Must precede the creation of any OMPL RNG (planners, samplers) or it is silently ignored.
  Options opt;
  const auto raw = rclcpp::remove_ros_arguments(argc, argv);
  for (std::size_t i = 1; i + 1 < raw.size(); i += 2)
  {
    const std::string& k = raw[i];
    const std::string& v = raw[i + 1];
    if (k == "--planners")
      opt.planners_file = v;
    else if (k == "--planner")
      opt.planner = v;
    else if (k == "--queries")
      opt.queries_file = v;
    else if (k == "--out")
      opt.out = v;
    else if (k == "--repeats")
      opt.repeats = std::stoi(v);
    else if (k == "--seed")
      opt.seed = std::stoull(v);
    else if (k == "--timeout")
      opt.timeout = std::stod(v);
    else if (k == "--limit")
      opt.limit = std::stoi(v);
    else if (k == "--ik")
      opt.ik = v;
    else if (k == "--goal")
      opt.goal = v;
    else if (k == "--label")
      opt.label = v;  // written to the planner column instead of the planner name (ablations)
    else
    {
      std::fprintf(stderr, "unknown argument %s\n", k.c_str());
      return 2;
    }
  }
  if (opt.planners_file.empty() || opt.queries_file.empty() || opt.out.empty())
  {
    std::fprintf(stderr, "required: --planners --queries --out\n");
    return 2;
  }
  ompl::RNG::setSeed(opt.seed);
  rv8crl_bench::seedMoveItRandomNumbers(opt.seed);
  rclcpp::init(argc, argv);
  rclcpp::get_logger("moveit.ompl_planning.model_based_planning_context").set_level(rclcpp::Logger::Level::Warn);

  auto node = rclcpp::Node::make_shared("run_bench",
                                        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  const auto model = loadRobotModel(node);
  auto specs = loadPlanners(opt.planners_file, opt.timeout);
  if (!opt.planner.empty())
  {
    specs.erase(std::remove_if(specs.begin(), specs.end(), [&](const PlannerSpec& s) { return s.name != opt.planner; }),
                specs.end());
    if (specs.empty())
    {
      std::fprintf(stderr, "planner %s not in %s\n", opt.planner.c_str(), opt.planners_file.c_str());
      return 2;
    }
  }

  // Fail loudly on unknown planner ids: MoveIt would otherwise fall back to a default planner.
  std::map<std::string, std::shared_ptr<planning_pipeline::PlanningPipeline>> pipelines;
  for (const auto& spec : specs)
  {
    if (spec.pipeline == "ompl" && !node->has_parameter("ompl.planner_configs." + spec.planner_id + ".type"))
    {
      std::fprintf(stderr, "OMPL planner config '%s' is not defined in ompl_planning.yaml\n", spec.planner_id.c_str());
      return 2;
    }
    if (spec.pipeline == "pilz_industrial_motion_planner" && spec.planner_id != "PTP")
    {
      std::fprintf(stderr, "only Pilz PTP is benchmarked (got %s)\n", spec.planner_id.c_str());
      return 2;
    }
    if (!pipelines.count(spec.pipeline))
    {
      auto pipeline = std::make_shared<planning_pipeline::PlanningPipeline>(model, node, spec.pipeline);
      if (!pipeline->getPlannerManager())
      {
        std::fprintf(stderr, "pipeline %s failed to load\n", spec.pipeline.c_str());
        return 2;
      }
      pipeline->displayComputedMotionPlans(false);
      pipeline->checkSolutionPaths(false);  // validated independently below
      pipelines[spec.pipeline] = pipeline;
    }
  }

  auto queries = loadQueries(opt.queries_file);
  if (opt.limit > 0 && static_cast<std::size_t>(opt.limit) < queries.size())
    queries.resize(opt.limit);
  const std::string scene_dir = std::filesystem::path(opt.queries_file).parent_path().string();
  std::map<std::string, planning_scene::PlanningScenePtr> scenes;

  std::filesystem::create_directories(std::filesystem::path(opt.out).parent_path().empty() ?
                                          "." :
                                          std::filesystem::path(opt.out).parent_path());
  std::ofstream csv(opt.out);
  csv << "planner,goal_type,ik,query_id,scene,tier,repeat,success,planner_success,error_code,plan_time_s,"
         "path_valid,goal_satisfied,waypoints,joint_path_rad,joint_path_ratio,cart_path_m,cart_path_ratio,"
         "duration_s,jerk_integral,min_clearance_m,invalid_at_fraction,invalid_reason\n";
  const trajectory_processing::TimeOptimalTrajectoryGeneration totg(0.1, kJerkDt);
  const auto* group = model->getJointModelGroup(kGroup);

  for (const auto& spec : specs)
  {
    const auto& pipeline = pipelines[spec.pipeline];
    for (const std::string goal_type : { "joint", "pose" })
    {
      if (!spec.goals.count(goal_type) || (opt.goal != "both" && opt.goal != goal_type))
        continue;
      int successes = 0, total = 0;
      for (const auto& query : queries)
      {
        if (!scenes.count(query.scene))
          scenes[query.scene] = makeScene(model, loadScene(scene_dir + "/" + query.scene + ".yaml"));
        const auto& scene = scenes[query.scene];

        moveit::core::RobotState start(scene->getCurrentState());
        setArm(start, query.start);
        moveit::core::RobotState goal_state(start);
        setArm(goal_state, query.goal_joints);

        planning_interface::MotionPlanRequest req;
        req.group_name = kGroup;
        req.pipeline_id = spec.pipeline;
        req.planner_id = spec.planner_id;
        req.allowed_planning_time = opt.timeout;
        req.num_planning_attempts = 1;  // >1 makes OMPL plan in parallel threads, which breaks determinism
        req.max_velocity_scaling_factor = 1.0;
        req.max_acceleration_scaling_factor = 1.0;
        req.workspace_parameters.header.frame_id = model->getModelFrame();
        req.workspace_parameters.min_corner.x = req.workspace_parameters.min_corner.y = -2.0;
        req.workspace_parameters.min_corner.z = -2.0;
        req.workspace_parameters.max_corner.x = req.workspace_parameters.max_corner.y = 2.0;
        req.workspace_parameters.max_corner.z = 2.0;
        moveit::core::robotStateToRobotStateMsg(start, req.start_state);
        if (goal_type == "joint")
        {
          req.goal_constraints.push_back(kinematic_constraints::constructGoalConstraints(goal_state, group, 1e-3));
        }
        else
        {
          geometry_msgs::msg::PoseStamped pose;
          pose.header.frame_id = "rv8crl_base";
          pose.pose.position.x = query.goal_position[0];
          pose.pose.position.y = query.goal_position[1];
          pose.pose.position.z = query.goal_position[2];
          pose.pose.orientation.x = query.goal_orientation[0];
          pose.pose.orientation.y = query.goal_orientation[1];
          pose.pose.orientation.z = query.goal_orientation[2];
          pose.pose.orientation.w = query.goal_orientation[3];
          req.goal_constraints.push_back(kinematic_constraints::constructGoalConstraints(kTip, pose, 1e-3, 1e-3));
        }
        kinematic_constraints::KinematicConstraintSet goal_check(model);
        goal_check.add(req.goal_constraints[0], scene->getTransforms());

        for (int repeat = 0; repeat < opt.repeats; ++repeat)
        {
          planning_interface::MotionPlanResponse res;
          const auto t0 = std::chrono::steady_clock::now();
          const bool planned = pipeline->generatePlan(scene, req, res);
          const double plan_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
          const bool planner_success =
              planned && res.error_code_.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS && res.trajectory_ &&
              res.trajectory_->getWayPointCount() > 0;

          bool path_valid = false, goal_ok = false;
          std::size_t waypoints = 0;
          double invalid_at = NAN;
          std::string invalid_reason;
          double joint_len = NAN, joint_ratio = NAN, cart_len = NAN, cart_ratio = NAN, duration = NAN, jerk = NAN,
                 clearance = NAN;
          if (planner_success)
          {
            const auto& traj = *res.trajectory_;
            waypoints = traj.getWayPointCount();
            moveit::core::RobotState state(start);
            // 1. Independent validation: dense joint-space resampling, full-robot collision + bounds.
            const auto dense = densePath(traj, kMaxJointStep);
            path_valid = true;
            joint_len = 0.0;
            cart_len = 0.0;
            Eigen::Vector3d previous_tip;
            for (std::size_t i = 0; i < dense.size(); ++i)
            {
              setArm(state, dense[i]);
              if (path_valid && !isValid(*scene, state))
              {
                path_valid = false;
                invalid_at = dense.size() > 1 ? static_cast<double>(i) / (dense.size() - 1) : 0.0;
                if (!state.satisfiesBounds())
                  invalid_reason = "bounds";
                else
                {
                  collision_detection::CollisionRequest creq;
                  creq.contacts = true;
                  creq.max_contacts = 1;
                  collision_detection::CollisionResult cres;
                  scene->checkCollision(creq, cres, state);
                  if (!cres.contacts.empty())
                    invalid_reason = cres.contacts.begin()->first.first + "|" + cres.contacts.begin()->first.second;
                }
              }
              const Eigen::Vector3d tip = state.getGlobalLinkTransform(kTip).translation();
              if (i > 0)
              {
                joint_len += jointDistance(dense[i - 1], dense[i]);
                cart_len += (tip - previous_tip).norm();
              }
              previous_tip = tip;
            }
            // 2. The final state must satisfy the goal as requested (planners may return approximate solutions).
            setArm(state, dense.back());
            goal_ok = goal_check.decide(state).satisfied;
            // 3. Path length relative to straight-line lower bounds.
            setArm(state, dense.front());
            const Eigen::Vector3d tip_start = state.getGlobalLinkTransform(kTip).translation();
            setArm(state, dense.back());
            const Eigen::Vector3d tip_end = state.getGlobalLinkTransform(kTip).translation();
            const double joint_lb = jointDistance(dense.front(), dense.back());
            const double cart_lb = (tip_end - tip_start).norm();
            joint_ratio = joint_lb > 1e-9 ? joint_len / joint_lb : NAN;
            cart_ratio = cart_lb > 1e-9 ? cart_len / cart_lb : NAN;
            // 4. Minimum clearance to world objects along the path.
            clearance = std::numeric_limits<double>::infinity();
            for (const auto& q : densePath(traj, kClearanceStep))
            {
              setArm(state, q);
              clearance = std::min(clearance, scene->distanceToCollision(state));
            }
            // 5. Duration and jerk after the same time parameterisation for every planner.
            robot_trajectory::RobotTrajectory timed(model, group);
            for (const auto& q : dense)
            {
              setArm(state, q);
              timed.addSuffixWayPoint(state, 0.0);
            }
            if (totg.computeTimeStamps(timed, 1.0, 1.0) && timed.getWayPointCount() > 4)
            {
              duration = timed.getDuration();
              jerk = 0.0;
              const std::size_t n = timed.getWayPointCount();
              std::vector<Joints> qs(n);
              for (std::size_t i = 0; i < n; ++i)
                qs[i] = getArm(timed.getWayPoint(i));
              for (std::size_t i = 2; i + 2 < n; ++i)
              {
                double norm2 = 0.0;
                for (int j = 0; j < 6; ++j)
                {
                  const double third = (-qs[i - 2][j] + 2 * qs[i - 1][j] - 2 * qs[i + 1][j] + qs[i + 2][j]) /
                                       (2 * kJerkDt * kJerkDt * kJerkDt);
                  norm2 += third * third;
                }
                jerk += norm2 * kJerkDt;
              }
            }
          }
          const bool success = planner_success && path_valid && goal_ok;
          successes += success;
          ++total;
          char row[1024];
          std::snprintf(row, sizeof(row), "%s,%s,%s,%s,%s,%s,%d,%d,%d,%d,%.6f,%d,%d,%zu,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.4f,%s\n",
                        (opt.label.empty() ? spec.name : opt.label).c_str(), goal_type.c_str(), opt.ik.c_str(),
                        query.id.c_str(), query.scene.c_str(),
                        query.tier.c_str(), repeat, success, planner_success, res.error_code_.val, plan_time,
                        path_valid, goal_ok, waypoints, joint_len, joint_ratio, cart_len, cart_ratio, duration, jerk,
                        clearance, invalid_at, invalid_reason.c_str());
          csv << row;
        }
        csv.flush();
      }
      std::printf("%s %s goals (ik=%s): %d/%d successful plans\n", spec.name.c_str(), goal_type.c_str(),
                  opt.ik.c_str(), successes, total);
      std::fflush(stdout);
    }
  }
  std::printf("deterministic random_numbers generators constructed: %lu\n",
              static_cast<unsigned long>(rv8crl_bench::moveItRandomNumberGenerators()));
  rclcpp::shutdown();
  return 0;
}
