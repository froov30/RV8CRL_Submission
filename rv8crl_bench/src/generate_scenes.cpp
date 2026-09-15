// Seeded scene + query generator. Every goal is checked with MoveIt's collision checker and classified by
// measurement (straight-line feasibility, goal clearance, goal inside the shelf slot), then the set is
// balanced to one query per tier per scene.
//
//   ros2 run rv8crl_bench bench generate --seed 0 --scenes 50 --out <dir>
#include "bench_common.hpp"

#include <rv8crl_analytic_ik/rv8crl_ik.hpp>

#include <cstdio>
#include <filesystem>
#include <random>

namespace
{
using namespace rv8crl_bench;

constexpr double kGripperOpenWidth = 0.155;  // outer finger span of the open 2F-85 (measured, ~0.152 m) + margin
constexpr double kHardClearance = 0.03;      // m
constexpr int kProposalsPerTier = 1500;
const Joints kHome = { 0.0, 0.0, 1.5708, 0.0, 1.5708, 0.0 };  // SRDF "home"

struct Generator
{
  moveit::core::RobotModelConstPtr model;
  rv8crl_analytic_ik::Geometry geometry;
  rv8crl_analytic_ik::JointLimits limits;
  std::mt19937_64 rng;

  double uniform(double lo, double hi)
  {
    return std::uniform_real_distribution<double>(lo, hi)(rng);
  }

  Scene makeScene(const std::string& id)
  {
    Scene scene;
    scene.id = id;
    auto box = [&](const std::string& name, double sx, double sy, double sz, double x, double y, double z) {
      scene.objects.push_back({ name, "box", { sx, sy, sz }, { x, y, z }, 0.0 });
    };
    // Mounting surface (robot base and workcell share it). Top 2 mm below z = 0 so the base link, which
    // starts at z = 0, is not in contact with it.
    box("surface", 2.40, 2.40, 0.05, 0.0, 0.0, -0.027);

    // Shelf with a slot opening towards the robot (-x).
    const double wall = 0.02, depth = 0.25;
    const double x0 = uniform(0.50, 0.62), yc = uniform(-0.25, 0.25);
    const double width = uniform(kGripperOpenWidth + 0.02, kGripperOpenWidth + 0.06);
    const double height = uniform(0.18, 0.26);
    box("shelf_left", depth, wall, height, x0 + depth / 2, yc - width / 2 - wall / 2, height / 2);
    box("shelf_right", depth, wall, height, x0 + depth / 2, yc + width / 2 + wall / 2, height / 2);
    box("shelf_top", depth, width + 2 * wall, wall, x0 + depth / 2, yc, height + wall / 2);
    box("shelf_back", wall, width + 2 * wall, height, x0 + depth + wall / 2, yc, height / 2);
    scene.slot.min = { x0, yc - width / 2, 0.0 };
    scene.slot.max = { x0 + depth, yc + width / 2, height };

    // Clutter in the cell in front of the robot, outside the shelf footprint and not overlapping (bounding circles).
    struct Circle
    {
      double x, y, r;
    };
    std::vector<Circle> placed;
    const int clutter = std::uniform_int_distribution<int>(3, 10)(rng);
    for (int i = 0, tries = 0; i < clutter && tries < 1000; ++tries)
    {
      Object o;
      o.id = "clutter_" + std::to_string(i);
      double r;
      if (uniform(0, 1) < 0.5)
      {
        o.type = "box";
        o.size = { uniform(0.04, 0.12), uniform(0.04, 0.12), uniform(0.04, 0.12) };
        r = 0.5 * std::hypot(o.size[0], o.size[1]);
        o.position[2] = o.size[2] / 2;
      }
      else
      {
        o.type = "cylinder";
        o.size = { uniform(0.05, 0.20), uniform(0.02, 0.05) };  // height, radius
        r = o.size[1];
        o.position[2] = o.size[0] / 2;
      }
      o.position[0] = uniform(0.32 + r, 1.00 - r);
      o.position[1] = uniform(-0.48 + r, 0.48 - r);
      o.yaw = uniform(-M_PI, M_PI);
      const bool on_shelf = o.position[0] + r > x0 - 0.02 && o.position[0] - r < x0 + depth + wall + 0.02 &&
                            o.position[1] + r > yc - width / 2 - wall - 0.02 &&
                            o.position[1] - r < yc + width / 2 + wall + 0.02;
      bool overlaps = on_shelf;
      for (const auto& c : placed)
        overlaps = overlaps || std::hypot(c.x - o.position[0], c.y - o.position[1]) < c.r + r + 0.01;
      if (overlaps)
        continue;
      placed.push_back({ o.position[0], o.position[1], r });
      scene.objects.push_back(o);
      ++i;
    }
    return scene;
  }

  /// Goal proposals (the tier is measured afterwards, never assumed from the proposal type):
  /// a uniform joint vector, a perturbation of the start, or an IK solution for a TCP pose inside the slot.
  bool propose(const Scene& scene, Joints& q)
  {
    const double kind = uniform(0, 1);
    if (kind < 1.0 / 3)
    {
      for (int j = 0; j < 6; ++j)
        q[j] = uniform(limits.lower[j], limits.upper[j]);
      return true;
    }
    if (kind < 2.0 / 3)
    {
      std::normal_distribution<double> noise(0.0, 0.6);
      for (int j = 0; j < 6; ++j)
        q[j] = std::clamp(kHome[j] + noise(rng), limits.lower[j], limits.upper[j]);
      return true;
    }
    const auto& s = scene.slot;
    Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
    target.translation() << uniform(s.min[0] + 0.04, s.max[0] - 0.06),
        uniform(s.min[1] + 0.03, s.max[1] - 0.03), uniform(s.min[2] + 0.06, s.max[2] - 0.05);
    // Tool axis into the slot (+x), small yaw, any roll about the tool axis.
    target.linear() = (Eigen::AngleAxisd(uniform(-0.2, 0.2), Eigen::Vector3d::UnitZ()) *
                       Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitY()) *
                       Eigen::AngleAxisd(uniform(-M_PI, M_PI), Eigen::Vector3d::UnitZ()))
                          .toRotationMatrix();
    const auto solutions = rv8crl_analytic_ik::ik(geometry, target, limits);
    if (solutions.empty())
      return false;
    const auto& pick = solutions[std::uniform_int_distribution<std::size_t>(0, solutions.size() - 1)(rng)];
    for (int j = 0; j < 6; ++j)
      q[j] = pick[j];
    return true;
  }
};
}  // namespace

int main(int argc, char** argv)
{
  std::setvbuf(stdout, nullptr, _IOLBF, 0);
  rclcpp::init(argc, argv);
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  std::uint64_t seed = 0;
  int scenes = 50;
  std::string out = "scenes/v1";
  for (std::size_t i = 1; i + 1 < args.size(); i += 2)
  {
    if (args[i] == "--seed")
      seed = std::stoull(args[i + 1]);
    else if (args[i] == "--scenes")
      scenes = std::stoi(args[i + 1]);
    else if (args[i] == "--out")
      out = args[i + 1];
    else
    {
      std::fprintf(stderr, "unknown argument %s\n", args[i].c_str());
      return 2;
    }
  }
  auto node = rclcpp::Node::make_shared(
      "generate_scenes", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  Generator gen;
  gen.model = loadRobotModel(node);
  gen.geometry = rv8crl_analytic_ik::Geometry::fromUrdf(*gen.model->getURDF(), "rv8crl_base", kTip);
  gen.limits = rv8crl_analytic_ik::Geometry::limitsFromUrdf(*gen.model->getURDF(), "rv8crl_base", kTip);
  gen.rng.seed(seed);
  std::filesystem::create_directories(out);

  std::vector<Query> queries;
  int rejected_scenes = 0;
  for (int index = 0; index < scenes;)
  {
    char id[32];
    std::snprintf(id, sizeof(id), "scene_%03d", index);
    const Scene scene = gen.makeScene(id);
    auto ps = makeScene(gen.model, scene);
    moveit::core::RobotState state(ps->getCurrentState());
    setArm(state, kHome);
    if (!isValid(*ps, state))
    {
      if (rejected_scenes == 0)
      {
        collision_detection::CollisionRequest creq;
        creq.contacts = true;
        creq.max_contacts = 10;
        collision_detection::CollisionResult cres;
        ps->checkCollision(creq, cres, state);
        std::printf("start state invalid (bounds ok: %d); contacts:", state.satisfiesBounds());
        for (const auto& c : cres.contacts)
          std::printf(" [%s - %s]", c.first.first.c_str(), c.first.second.c_str());
        std::printf("\n");
      }
      if (++rejected_scenes > 100 * scenes)
      {
        std::fprintf(stderr, "start state keeps colliding with the generated scenes; giving up\n");
        return 1;
      }
      continue;
    }
    const Eigen::Isometry3d world_T_base = state.getGlobalLinkTransform("rv8crl_base");
    std::map<std::string, Query> by_tier;
    const std::vector<std::string> tiers = { "easy", "medium", "hard" };
    for (int proposal = 0; proposal < 3 * kProposalsPerTier && by_tier.size() < 3; ++proposal)
    {
      Joints q;
      if (!gen.propose(scene, q))
        continue;
      setArm(state, q);
      if (!isValid(*ps, state))
        continue;
      Query query;
      query.scene = scene.id;
      query.start = kHome;
      query.goal_joints = q;
      const Eigen::Isometry3d tip = world_T_base.inverse() * state.getGlobalLinkTransform(kTip);
      const Eigen::Quaterniond quat(tip.linear());
      query.goal_position = { tip.translation().x(), tip.translation().y(), tip.translation().z() };
      query.goal_orientation = { quat.x(), quat.y(), quat.z(), quat.w() };
      query.goal_clearance = ps->distanceToCollision(state);
      query.goal_in_slot = insideSlot(scene.slot, state.getGlobalLinkTransform(kTip).translation());
      query.tier = (query.goal_in_slot || query.goal_clearance < kHardClearance) ? "hard" : "";
      if (query.tier.empty())
      {
        if (by_tier.count("easy") && by_tier.count("medium"))
          continue;
        query.straight_line_free = straightLineFree(*ps, kHome, q);
        query.tier = query.straight_line_free ? "easy" : "medium";
      }
      if (!by_tier.count(query.tier))
        by_tier[query.tier] = query;
    }
    if (by_tier.size() < 3)
    {
      std::printf("%s redrawn: found tiers", scene.id.c_str());
      for (const auto& entry : by_tier)
        std::printf(" %s", entry.first.c_str());
      std::printf("\n");
      if (++rejected_scenes > 100 * scenes)
      {
        std::fprintf(stderr, "cannot find all three tiers; giving up\n");
        return 1;
      }
      continue;
    }
    saveScene(scene, out + "/" + scene.id + ".yaml");
    for (const auto& tier : tiers)
    {
      Query q = by_tier[tier];
      q.id = scene.id + "_" + tier;
      if (tier == "hard")
        q.straight_line_free = straightLineFree(*ps, kHome, q.goal_joints);
      queries.push_back(q);
    }
    std::printf("%s: %zu objects, queries easy/medium/hard found\n", scene.id.c_str(), scene.objects.size());
    ++index;
  }
  saveQueries(queries, out + "/queries.yaml");
  std::printf("wrote %d scenes, %zu queries (seed %lu, %d scenes rejected and redrawn)\n", scenes, queries.size(),
              static_cast<unsigned long>(seed), rejected_scenes);
  rclcpp::shutdown();
  return 0;
}
