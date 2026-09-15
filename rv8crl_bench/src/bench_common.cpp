#include "bench_common.hpp"

#include <moveit/robot_model_loader/robot_model_loader.h>
#include <yaml-cpp/yaml.h>

#include <fstream>
#include <stdexcept>

namespace rv8crl_bench
{
namespace
{
template <typename T, std::size_t N>
std::array<T, N> toArray(const YAML::Node& node)
{
  if (!node.IsSequence() || node.size() != N)
    throw std::runtime_error("expected a sequence of " + std::to_string(N));
  std::array<T, N> out;
  for (std::size_t i = 0; i < N; ++i)
    out[i] = node[i].as<T>();
  return out;
}

template <typename Container>
YAML::Node flow(const Container& values)
{
  YAML::Node node(YAML::NodeType::Sequence);
  for (double v : values)
    node.push_back(v);
  node.SetStyle(YAML::EmitterStyle::Flow);
  return node;
}

void write(const YAML::Node& node, const std::string& path)
{
  std::ofstream out(path);
  if (!out)
    throw std::runtime_error("cannot write " + path);
  YAML::Emitter emitter;
  emitter.SetDoublePrecision(10);
  emitter << node;
  out << emitter.c_str() << '\n';
}
}  // namespace

Scene loadScene(const std::string& path)
{
  const YAML::Node root = YAML::LoadFile(path);
  Scene scene;
  scene.id = root["id"].as<std::string>();
  for (const auto& o : root["objects"])
  {
    Object object;
    object.id = o["id"].as<std::string>();
    object.type = o["type"].as<std::string>();
    object.size = o["size"].as<std::vector<double>>();
    object.position = toArray<double, 3>(o["position"]);
    object.yaw = o["yaw"].as<double>();
    scene.objects.push_back(object);
  }
  scene.slot.min = toArray<double, 3>(root["slot"]["min"]);
  scene.slot.max = toArray<double, 3>(root["slot"]["max"]);
  return scene;
}

void saveScene(const Scene& scene, const std::string& path)
{
  YAML::Node root;
  root["id"] = scene.id;
  for (const auto& object : scene.objects)
  {
    YAML::Node o;
    o["id"] = object.id;
    o["type"] = object.type;
    o["size"] = flow(object.size);
    o["position"] = flow(object.position);
    o["yaw"] = object.yaw;
    root["objects"].push_back(o);
  }
  root["slot"]["min"] = flow(scene.slot.min);
  root["slot"]["max"] = flow(scene.slot.max);
  write(root, path);
}

std::vector<Query> loadQueries(const std::string& path)
{
  std::vector<Query> queries;
  for (const auto& q : YAML::LoadFile(path)["queries"])
  {
    Query query;
    query.id = q["id"].as<std::string>();
    query.scene = q["scene"].as<std::string>();
    query.tier = q["tier"].as<std::string>();
    query.start = toArray<double, 6>(q["start"]);
    query.goal_joints = toArray<double, 6>(q["goal_joints"]);
    query.goal_position = toArray<double, 3>(q["goal_pose"]["position"]);
    query.goal_orientation = toArray<double, 4>(q["goal_pose"]["orientation_xyzw"]);
    query.straight_line_free = q["measured"]["straight_line_free"].as<bool>();
    query.goal_clearance = q["measured"]["goal_clearance_m"].as<double>();
    query.goal_in_slot = q["measured"]["goal_in_slot"].as<bool>();
    queries.push_back(query);
  }
  return queries;
}

void saveQueries(const std::vector<Query>& queries, const std::string& path)
{
  YAML::Node root;
  for (const auto& query : queries)
  {
    YAML::Node q;
    q["id"] = query.id;
    q["scene"] = query.scene;
    q["tier"] = query.tier;
    q["start"] = flow(query.start);
    q["goal_joints"] = flow(query.goal_joints);
    q["goal_pose"]["position"] = flow(query.goal_position);
    q["goal_pose"]["orientation_xyzw"] = flow(query.goal_orientation);
    q["measured"]["straight_line_free"] = query.straight_line_free;
    q["measured"]["goal_clearance_m"] = query.goal_clearance;
    q["measured"]["goal_in_slot"] = query.goal_in_slot;
    root["queries"].push_back(q);
  }
  write(root, path);
}

std::vector<moveit_msgs::msg::CollisionObject> toCollisionObjects(const Scene& scene, const std::string& frame)
{
  std::vector<moveit_msgs::msg::CollisionObject> out;
  for (const auto& object : scene.objects)
  {
    moveit_msgs::msg::CollisionObject co;
    co.id = object.id;
    co.header.frame_id = frame;
    co.operation = moveit_msgs::msg::CollisionObject::ADD;
    shape_msgs::msg::SolidPrimitive primitive;
    if (object.type == "box")
      primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
    else if (object.type == "cylinder")
      primitive.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    else
      throw std::runtime_error("unknown object type " + object.type);
    primitive.dimensions.assign(object.size.begin(), object.size.end());
    geometry_msgs::msg::Pose pose;
    pose.position.x = object.position[0];
    pose.position.y = object.position[1];
    pose.position.z = object.position[2];
    pose.orientation.z = std::sin(object.yaw / 2);
    pose.orientation.w = std::cos(object.yaw / 2);
    co.primitives.push_back(primitive);
    co.primitive_poses.push_back(pose);
    out.push_back(co);
  }
  return out;
}

moveit::core::RobotModelPtr loadRobotModel(const rclcpp::Node::SharedPtr& node)
{
  robot_model_loader::RobotModelLoader loader(node, "robot_description", true);
  auto model = loader.getModel();
  if (!model)
    throw std::runtime_error("robot model failed to load (robot_description parameters missing?)");
  return model;
}

planning_scene::PlanningScenePtr makeScene(const moveit::core::RobotModelConstPtr& model, const Scene& scene)
{
  auto ps = std::make_shared<planning_scene::PlanningScene>(model);
  for (const auto& co : toCollisionObjects(scene, model->getModelFrame()))
  {
    if (!ps->processCollisionObjectMsg(co))
      throw std::runtime_error("cannot add object " + co.id);
    // The base is bolted to the mounting surface: ignore that pair for collision and clearance.
    if (co.id == "surface")
      ps->getAllowedCollisionMatrixNonConst().setEntry("surface", "rv8crl_base", true);
  }
  auto& state = ps->getCurrentStateNonConst();
  state.setToDefaultValues();
  state.setVariablePosition(kGripperJoint, 0.0);
  state.update();
  return ps;
}

void setArm(moveit::core::RobotState& state, const Joints& q)
{
  state.setJointGroupPositions(kGroup, q.data());
  state.update();
}

Joints getArm(const moveit::core::RobotState& state)
{
  Joints q;
  state.copyJointGroupPositions(kGroup, q.data());
  return q;
}

bool isValid(const planning_scene::PlanningScene& scene, moveit::core::RobotState& state)
{
  state.update();
  // Empty group: check every robot link (gripper included), not just the arm group links.
  return state.satisfiesBounds(state.getJointModelGroup(kGroup)) && !scene.isStateColliding(state, "");
}

bool straightLineFree(const planning_scene::PlanningScene& scene, const Joints& a, const Joints& b)
{
  double max_delta = 0.0;
  for (std::size_t i = 0; i < 6; ++i)
    max_delta = std::max(max_delta, std::abs(b[i] - a[i]));
  const int steps = std::max(1, static_cast<int>(std::ceil(max_delta / kMaxJointStep)));
  moveit::core::RobotState state(scene.getCurrentState());
  // Same set of states as a linear sweep at kMaxJointStep, visited coarse-to-fine (stride halving) so a
  // colliding segment is usually rejected after a handful of checks.
  std::vector<char> checked(steps + 1, 0);
  int stride = 1;
  while (stride * 2 <= steps)
    stride *= 2;
  for (; stride >= 1; stride /= 2)
  {
    for (int s = 0; s <= steps; s += stride)
    {
      if (checked[s])
        continue;
      checked[s] = 1;
      Joints q;
      for (std::size_t i = 0; i < 6; ++i)
        q[i] = a[i] + (b[i] - a[i]) * s / steps;
      setArm(state, q);
      if (!isValid(scene, state))
        return false;
    }
    if (!checked[steps])
    {
      checked[steps] = 1;
      setArm(state, b);
      if (!isValid(scene, state))
        return false;
    }
  }
  return true;
}

bool insideSlot(const Slot& slot, const Eigen::Vector3d& p)
{
  for (int i = 0; i < 3; ++i)
    if (p[i] < slot.min[i] || p[i] > slot.max[i])
      return false;
  return true;
}

}  // namespace rv8crl_bench
