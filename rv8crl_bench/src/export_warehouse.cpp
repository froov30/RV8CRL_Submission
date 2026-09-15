// Store the benchmark scenes and joint-goal queries in a MoveIt warehouse so that MoveIt's own
// moveit_run_benchmark can plan exactly the same problems (harness validation, metric M15).
// Expects a fresh database file.
//
//   ros2 run rv8crl_bench bench export -- --queries scenes/v1/queries.yaml \
//       --ros-args -p warehouse_plugin:=warehouse_ros_sqlite::DatabaseConnection -p warehouse_host:=/tmp/bench.sqlite
#include "bench_common.hpp"

#include <moveit/kinematic_constraints/utils.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/warehouse/planning_scene_storage.h>

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <set>

int main(int argc, char** argv)
{
  using namespace rv8crl_bench;
  rclcpp::init(argc, argv);
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  std::string queries_file;
  for (std::size_t i = 1; i + 1 < args.size(); i += 2)
    if (args[i] == "--queries")
      queries_file = args[i + 1];
  if (queries_file.empty())
  {
    std::fprintf(stderr, "required: --queries\n");
    return 2;
  }
  auto node = rclcpp::Node::make_shared("export_warehouse",
                                        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  const auto model = loadRobotModel(node);
  auto connection = moveit_warehouse::loadDatabase(node);
  const std::string host = node->get_parameter("warehouse_host").as_string();
  connection->setParams(host, 0);
  if (!connection->connect())
  {
    std::fprintf(stderr, "cannot connect to warehouse %s\n", host.c_str());
    return 1;
  }
  moveit_warehouse::PlanningSceneStorage storage(connection);
  const auto queries = loadQueries(queries_file);
  const std::string dir = std::filesystem::path(queries_file).parent_path().string();
  std::map<std::string, planning_scene::PlanningScenePtr> scenes;
  std::map<std::string, std::set<std::string>> wanted;
  bool columns_created = false;
  for (const auto& query : queries)
  {
    if (!scenes.count(query.scene))
    {
      scenes[query.scene] = makeScene(model, loadScene(dir + "/" + query.scene + ".yaml"));
      moveit_msgs::msg::PlanningScene msg;
      scenes[query.scene]->getPlanningSceneMsg(msg);  // full message: world, robot state and ACM (SRDF + surface)
      msg.name = query.scene;
      storage.addPlanningScene(msg);
    }
    const auto& scene = scenes[query.scene];
    moveit::core::RobotState start(scene->getCurrentState());
    setArm(start, query.start);
    moveit::core::RobotState goal(start);
    setArm(goal, query.goal_joints);
    moveit_msgs::msg::MotionPlanRequest req;
    req.group_name = kGroup;
    req.num_planning_attempts = 1;
    moveit::core::robotStateToRobotStateMsg(start, req.start_state);
    req.goal_constraints.push_back(
        kinematic_constraints::constructGoalConstraints(goal, model->getJointModelGroup(kGroup), 1e-3));
    if (!columns_created)
    {
      // warehouse_ros_sqlite creates metadata columns on first insert, but addPlanningQuery() with a name
      // first deletes by those columns and throws on an empty table. An unnamed insert of the same request
      // creates them. The placeholder stays in the database under a generated name ('Motion Plan Request N');
      // compare_moveit_benchmarks.py selects queries by the 'scene_' regex, so it is never benchmarked.
      storage.addPlanningQuery(req, query.scene, "");
      // Replacing a query also deletes its stored results, so the result table needs its columns too.
      storage.addPlanningResult(req, moveit_msgs::msg::RobotTrajectory(), query.scene);
      columns_created = true;
    }
    storage.addPlanningQuery(req, query.scene, query.id);
    wanted[query.scene].insert(query.id);
  }
  std::size_t stored = 0;
  for (const auto& [scene_name, ids] : wanted)
  {
    std::vector<std::string> names;
    storage.getPlanningQueriesNames(names, scene_name);
    for (const auto& name : names)
      stored += ids.count(name);
  }
  if (stored != queries.size())
  {
    std::fprintf(stderr, "stored %zu queries, expected %zu\n", stored, queries.size());
    return 1;
  }
  std::printf("stored %zu scenes and %zu queries in %s\n", scenes.size(), queries.size(), host.c_str());
  rclcpp::shutdown();
  // moveit_warehouse::loadDatabase keeps its plugin loader in a static; destroying it at exit unloads the
  // sqlite plugin library under live objects and aborts. Everything is committed, so skip static destructors.
  std::fflush(nullptr);
  std::_Exit(0);
}
