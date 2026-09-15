// Shared types for the RV-8CRL planning benchmark: scene/query files, robot model and helpers.
#pragma once

#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <rclcpp/rclcpp.hpp>

#include <Eigen/Geometry>
#include <array>
#include <map>
#include <string>
#include <vector>

namespace rv8crl_bench
{
constexpr const char* kGroup = "arm";
constexpr const char* kTip = "rv8crl_tcp";
constexpr const char* kGripperJoint = "gripper_robotiq_85_left_knuckle_joint";
constexpr double kMaxJointStep = 0.5 * M_PI / 180.0;  // dense validation resolution (rad)

using Joints = std::array<double, 6>;

struct Object
{
  std::string id;
  std::string type;              // "box" | "cylinder"
  std::vector<double> size;      // box: x y z; cylinder: height radius
  std::array<double, 3> position;
  double yaw = 0.0;
};

struct Slot  // axis-aligned opening of the shelf, used to classify goals
{
  std::array<double, 3> min;
  std::array<double, 3> max;
};

struct Scene
{
  std::string id;
  std::vector<Object> objects;
  Slot slot;
};

struct Query
{
  std::string id;
  std::string scene;
  std::string tier;  // easy | medium | hard
  Joints start;
  Joints goal_joints;
  std::array<double, 3> goal_position;
  std::array<double, 4> goal_orientation;  // x y z w
  bool straight_line_free = false;
  double goal_clearance = 0.0;
  bool goal_in_slot = false;
};

Scene loadScene(const std::string& path);
void saveScene(const Scene& scene, const std::string& path);
std::vector<Query> loadQueries(const std::string& path);
void saveQueries(const std::vector<Query>& queries, const std::string& path);

std::vector<moveit_msgs::msg::CollisionObject> toCollisionObjects(const Scene& scene, const std::string& frame);

/// Robot model with kinematics plugins from the node's parameters (robot_description*, see scripts/bench).
moveit::core::RobotModelPtr loadRobotModel(const rclcpp::Node::SharedPtr& node);

planning_scene::PlanningScenePtr makeScene(const moveit::core::RobotModelConstPtr& model, const Scene& scene);

void setArm(moveit::core::RobotState& state, const Joints& q);
Joints getArm(const moveit::core::RobotState& state);

/// Valid = inside bounds and collision free (self with SRDF ACM, and world).
bool isValid(const planning_scene::PlanningScene& scene, moveit::core::RobotState& state);

/// Joint-space straight line a -> b checked at kMaxJointStep.
bool straightLineFree(const planning_scene::PlanningScene& scene, const Joints& a, const Joints& b);

bool insideSlot(const Slot& slot, const Eigen::Vector3d& p);

}  // namespace rv8crl_bench
