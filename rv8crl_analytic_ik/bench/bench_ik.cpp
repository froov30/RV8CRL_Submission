// IK benchmark: the closed-form plugin vs KDL and pick_ik, on identical poses and seeds.
//
//   ros2 run rv8crl_analytic_ik bench_ik --poses 10000 --seed 0 --out ik.csv
//   ros2 run rv8crl_analytic_ik bench_ik --completeness 500 --seed 0 --out ik_completeness.csv
//
// Poses are FK of joint vectors drawn uniformly within limits, computed with MoveIt's RobotState (not the
// solver's own FK). Every returned solution is re-checked with RobotState FK and the joint limits.
#include "rv8crl_analytic_ik/rv8crl_ik.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <moveit/kinematics_base/kinematics_base.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <urdf_parser/urdf_parser.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <map>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>

namespace
{
constexpr const char* kGroup = "arm";
constexpr const char* kBase = "rv8crl_base";
constexpr const char* kTip = "rv8crl_tcp";
constexpr double kPositionTolerance = 1e-4;     // m   (M1 success threshold)
constexpr double kOrientationTolerance = 1e-3;  // rad

struct SolverSpec
{
  std::string name;
  std::string plugin;
  double timeout;
  std::vector<rclcpp::Parameter> parameters;
};

std::string readCommand(const std::string& command)
{
  std::unique_ptr<FILE, int (*)(FILE*)> pipe(popen(command.c_str(), "r"), pclose);
  if (!pipe)
    throw std::runtime_error("cannot run: " + command);
  std::string out;
  std::array<char, 4096> buffer;
  while (fgets(buffer.data(), buffer.size(), pipe.get()))
    out += buffer.data();
  return out;
}

std::string readFile(const std::string& path)
{
  std::ifstream in(path);
  if (!in)
    throw std::runtime_error("cannot read " + path);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

moveit::core::RobotModelPtr loadRobotModel()
{
  const std::string xml = readCommand(
      "xacro " + ament_index_cpp::get_package_share_directory("rv8crl_description") + "/urdf/rv8crl.urdf.xacro");
  auto urdf_model = urdf::parseURDF(xml);
  auto srdf_model = std::make_shared<srdf::Model>();
  if (!urdf_model ||
      !srdf_model->initString(*urdf_model, readFile(ament_index_cpp::get_package_share_directory("rv8crl_moveit_config") +
                                                    "/config/rv8crl.srdf")))
    throw std::runtime_error("failed to parse URDF/SRDF");
  return std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
}

double percentile(std::vector<double> v, double p)
{
  if (v.empty())
    return std::nan("");
  std::sort(v.begin(), v.end());
  const double rank = p / 100.0 * (v.size() - 1);
  const std::size_t lo = static_cast<std::size_t>(rank);
  const std::size_t hi = std::min(lo + 1, v.size() - 1);
  return v[lo] + (rank - lo) * (v[hi] - v[lo]);
}

class Bench
{
public:
  explicit Bench(std::uint64_t seed)
    : model_(loadRobotModel())
    , group_(model_->getJointModelGroup(kGroup))
    , state_(model_)
    , rng_(seed)
    , loader_("moveit_core", "kinematics::KinematicsBase")
  {
    state_.setToDefaultValues();
  }

  kinematics::KinematicsBasePtr load(const SolverSpec& spec)
  {
    std::vector<rclcpp::Parameter> overrides = spec.parameters;
    overrides.emplace_back(std::string("robot_description_kinematics.") + kGroup + ".kinematics_solver_timeout",
                           spec.timeout);
    auto node = std::make_shared<rclcpp::Node>(
        "bench_ik_" + spec.name,
        rclcpp::NodeOptions().parameter_overrides(overrides).automatically_declare_parameters_from_overrides(true));
    auto solver = loader_.createSharedInstance(spec.plugin);
    if (!solver->initialize(node, *model_, kGroup, kBase, { kTip }, 0.1))
      throw std::runtime_error("failed to initialize " + spec.name);
    nodes_.push_back(node);
    return solver;
  }

  std::vector<double> randomJoints()
  {
    std::vector<double> q;
    for (const auto* joint : group_->getActiveJointModels())
    {
      const auto& b = joint->getVariableBounds()[0];
      q.push_back(std::uniform_real_distribution<double>(b.min_position_, b.max_position_)(rng_));
    }
    return q;
  }

  Eigen::Isometry3d tipPose(const std::vector<double>& q)
  {
    state_.setJointGroupPositions(group_, q);
    state_.update();
    return state_.getGlobalLinkTransform(kBase).inverse() * state_.getGlobalLinkTransform(kTip);
  }

  bool withinLimits(const std::vector<double>& q)
  {
    state_.setJointGroupPositions(group_, q);
    return state_.satisfiesBounds(group_, 1e-9);
  }

  std::pair<double, double> error(const std::vector<double>& q, const Eigen::Isometry3d& target)
  {
    const Eigen::Isometry3d reached = tipPose(q);
    return { (reached.translation() - target.translation()).norm(),
             Eigen::AngleAxisd(reached.linear().transpose() * target.linear()).angle() };
  }

private:
  moveit::core::RobotModelPtr model_;
  const moveit::core::JointModelGroup* group_;
  moveit::core::RobotState state_;
  std::mt19937_64 rng_;
  pluginlib::ClassLoader<kinematics::KinematicsBase> loader_;
  std::vector<rclcpp::Node::SharedPtr> nodes_;
};

std::vector<SolverSpec> solverSpecs()
{
  const std::string prefix = std::string("robot_description_kinematics.") + kGroup + ".";
  return {
    { "analytic", "rv8crl_analytic_ik/Rv8crlKinematicsPlugin", 0.005, {} },
    { "kdl_5ms", "kdl_kinematics_plugin/KDLKinematicsPlugin", 0.005, {} },
    { "kdl_50ms", "kdl_kinematics_plugin/KDLKinematicsPlugin", 0.05, {} },
    { "pick_ik_default_50ms", "pick_ik/PickIkPlugin", 0.05, {} },
    // pick_ik's default thresholds (1 mm, 1e-3 rad) are looser than the M1 success threshold; also run it
    // asked to meet a tolerance tighter than M1.
    { "pick_ik_tight_50ms",
      "pick_ik/PickIkPlugin",
      0.05,
      { rclcpp::Parameter(prefix + "position_threshold", 1e-5), rclcpp::Parameter(prefix + "orientation_threshold", 1e-4) } },
  };
}

int runSolveRate(Bench& bench, int poses, const std::string& out_path)
{
  std::vector<std::pair<Eigen::Isometry3d, std::vector<double>>> queries;  // target, seed
  for (int i = 0; i < poses; ++i)
  {
    const Eigen::Isometry3d target = bench.tipPose(bench.randomJoints());
    queries.emplace_back(target, bench.randomJoints());
  }
  std::ofstream out(out_path);
  out << "solver,pose_id,success,returned,time_us,pos_err_m,rot_err_rad,n_solutions\n";
  std::printf("%-22s %9s %10s %10s %10s %12s %12s\n", "solver", "success", "p50_us", "p99_us", "max_us",
              "max_pos_err", "max_rot_err");
  for (const auto& spec : solverSpecs())
  {
    auto solver = bench.load(spec);
    // Warm-up (allocations, caches) on poses outside the measured set.
    for (int i = 0; i < 100; ++i)
    {
      std::vector<double> solution;
      moveit_msgs::msg::MoveItErrorCodes code;
      solver->searchPositionIK(tf2::toMsg(bench.tipPose(bench.randomJoints())), bench.randomJoints(), spec.timeout,
                               solution, code);
    }
    std::vector<double> times;
    double max_pos = 0.0, max_rot = 0.0;
    int successes = 0;
    for (int i = 0; i < poses; ++i)
    {
      const auto& [target, seed] = queries[i];
      const auto pose = tf2::toMsg(target);
      std::vector<double> solution;
      moveit_msgs::msg::MoveItErrorCodes code;
      const auto start = std::chrono::steady_clock::now();
      const bool returned = solver->searchPositionIK(pose, seed, spec.timeout, solution, code);
      const double us =
          std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
      double pos_err = std::nan(""), rot_err = std::nan("");
      bool success = false;
      std::size_t n_solutions = 0;
      if (returned && solution.size() == 6)
      {
        std::tie(pos_err, rot_err) = bench.error(solution, target);
        success = pos_err < kPositionTolerance && rot_err < kOrientationTolerance && bench.withinLimits(solution);
        n_solutions = 1;
        if (spec.name == "analytic")
        {
          std::vector<std::vector<double>> all;
          kinematics::KinematicsResult result;
          solver->getPositionIK({ pose }, seed, all, result, kinematics::KinematicsQueryOptions());
          n_solutions = all.size();
        }
      }
      if (success)
      {
        ++successes;
        times.push_back(us);
        max_pos = std::max(max_pos, pos_err);
        max_rot = std::max(max_rot, rot_err);
      }
      out << spec.name << ',' << i << ',' << success << ',' << returned << ',' << us << ',' << pos_err << ','
          << rot_err << ',' << n_solutions << '\n';
    }
    std::printf("%-22s %8.2f%% %10.1f %10.1f %10.1f %12.3e %12.3e\n", spec.name.c_str(), 100.0 * successes / poses,
                percentile(times, 50), percentile(times, 99), percentile(times, 100), max_pos, max_rot);
  }
  return 0;
}

int runCompleteness(Bench& bench, int poses, int seeds, const std::string& out_path, int only_pose = -1)
{
  const auto specs = solverSpecs();
  auto analytic = bench.load(specs[0]);
  auto kdl = bench.load(specs[2]);
  auto pick = bench.load(specs[4]);
  // Numerical solvers stop within 1e-4 m / 1e-3 rad of the target; near singular configurations that tolerance
  // spans several mrad in joint space, so a 1e-3 rad radius splits one solution into dozens. 0.05 rad is used
  // instead; the smallest separation between distinct closed-form solutions is printed to show it is far larger.
  constexpr double same = 0.05;  // rad (max-norm)
  auto distance = [](const std::vector<double>& a, const std::vector<double>& b) {
    double d = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i)
      d = std::max(d, std::abs(a[i] - b[i]));
    return d;
  };
  auto addDistinct = [&](std::vector<std::vector<double>>& set, const std::vector<double>& q) {
    for (const auto& s : set)
      if (distance(s, q) < same)
        return;
    set.push_back(q);
  };

  std::ofstream out(out_path);
  out << "pose_id,reference_n,analytic_n,analytic_covers_reference,kdl_multistart_n,pick_ik_multistart_n\n";
  double analytic_fraction = 0.0, kdl_single_fraction = 0.0, worst_match = 0.0;
  double min_separation = std::numeric_limits<double>::infinity();
  int uncovered = 0;
  for (int p = 0; p < poses; ++p)
  {
    const Eigen::Isometry3d target = bench.tipPose(bench.randomJoints());
    const auto pose = tf2::toMsg(target);
    if (only_pose >= 0 && p != only_pose)
    {  // replay the random stream without solving, so pose `only_pose` is identical to a full run
      for (int s = 0; s < seeds + 1; ++s)
        bench.randomJoints();
      continue;
    }
    std::vector<std::vector<double>> kdl_set, pick_set;
    for (int s = 0; s < seeds; ++s)
    {
      const auto seed = bench.randomJoints();
      for (auto& [solver, set, timeout] :
           { std::tie(kdl, kdl_set, specs[2].timeout), std::tie(pick, pick_set, specs[4].timeout) })
      {
        std::vector<double> q;
        moveit_msgs::msg::MoveItErrorCodes code;
        if (solver->searchPositionIK(pose, seed, timeout, q, code))
        {
          const auto [pos, rot] = bench.error(q, target);
          if (pos < kPositionTolerance && rot < kOrientationTolerance && bench.withinLimits(q))
            addDistinct(set, q);
        }
      }
    }
    std::vector<std::vector<double>> reference = kdl_set;
    for (const auto& q : pick_set)
      addDistinct(reference, q);

    std::vector<std::vector<double>> closed;
    kinematics::KinematicsResult result;
    analytic->getPositionIK({ pose }, bench.randomJoints(), closed, result, kinematics::KinematicsQueryOptions());
    if (only_pose >= 0)
    {
      for (const auto& [name, set] : { std::pair{ "closed", &closed }, std::pair{ "reference", &reference } })
        for (const auto& q : *set)
        {
          const auto [pos, rot] = bench.error(q, target);
          std::fprintf(stderr, "%s err %.1e m %.1e rad q =", name, pos, rot);
          for (double v : q)
            std::fprintf(stderr, " %.5f", v);
          std::fprintf(stderr, "\n");
        }
    }
    bool covers = true;
    for (const auto& r : reference)
    {
      double nearest = std::numeric_limits<double>::infinity();
      for (const auto& c : closed)
        nearest = std::min(nearest, distance(c, r));
      if (nearest < same)
        worst_match = std::max(worst_match, nearest);
      if (nearest >= same)
      {
        covers = false;
        const auto [pos, rot] = bench.error(r, target);
        std::fprintf(stderr, "pose %d: reference solution not in closed-form set (nearest %.3e rad, its error %.2e m %.2e rad) q =",
                     p, nearest, pos, rot);
        for (double v : r)
          std::fprintf(stderr, " %.6f", v);
        std::fprintf(stderr, "\n");
      }
    }
    uncovered += !covers;
    for (std::size_t a = 0; a < closed.size(); ++a)
      for (std::size_t b = a + 1; b < closed.size(); ++b)
        min_separation = std::min(min_separation, distance(closed[a], closed[b]));
    const double n_ref = std::max<std::size_t>(reference.size(), 1);
    analytic_fraction += std::min<double>(closed.size(), n_ref) / n_ref;
    kdl_single_fraction += 1.0 / n_ref;
    out << p << ',' << reference.size() << ',' << closed.size() << ',' << covers << ',' << kdl_set.size() << ','
        << pick_set.size() << '\n';
  }
  std::printf("completeness over %d poses x %d seeds (reference = KDL + pick_ik multi-start):\n", poses, seeds);
  std::printf("  analytic: mean fraction of reference solutions %.4f, poses where it misses a reference solution: %d\n",
              analytic_fraction / poses, uncovered);
  std::printf("  largest distance from a reference solution to its closed-form match: %.3e rad; "
              "smallest separation between two closed-form solutions of one pose: %.3e rad\n",
              worst_match, min_separation);
  std::printf("  any single-solution solver (KDL, pick_ik per call): mean fraction %.4f\n", kdl_single_fraction / poses);
  return uncovered == 0 ? 0 : 1;
}
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  int poses = 10000, completeness = 0, seeds = 200, only_pose = -1;
  std::uint64_t seed = 0;
  std::string out = "ik.csv";
  for (std::size_t i = 1; i + 1 < args.size(); i += 2)
  {
    const std::string& key = args[i];
    const std::string& value = args[i + 1];
    if (key == "--poses")
      poses = std::stoi(value);
    else if (key == "--seed")
      seed = std::stoull(value);
    else if (key == "--out")
      out = value;
    else if (key == "--completeness")
      completeness = std::stoi(value);
    else if (key == "--seeds")
      seeds = std::stoi(value);
    else if (key == "--only-pose")
      only_pose = std::stoi(value);
    else
    {
      std::fprintf(stderr, "unknown argument %s\n", key.c_str());
      return 2;
    }
  }
  rclcpp::get_logger("kdl_kinematics_plugin").set_level(rclcpp::Logger::Level::Error);
  int rc;
  {
    Bench bench(seed);
    rc = completeness > 0 ? runCompleteness(bench, completeness, seeds, out, only_pose) : runSolveRate(bench, poses, out);
  }
  rclcpp::shutdown();
  return rc;
}
