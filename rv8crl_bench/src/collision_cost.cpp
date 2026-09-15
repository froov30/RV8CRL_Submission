// Cost of one state validity check (bounds + self collision with the SRDF ACM + world) for the robot's
// current collision geometry, in the benchmark scenes (metric M12a).
//
//   ros2 run rv8crl_bench bench collision --collision visual --
//       --queries scenes/v1/queries.yaml --states 2000 --seed 0 --label visual --out collision_cost.csv
//
// The same joint vectors (uniform within limits, seeded) are checked in every scene referenced by the query
// file, after 200 warm-up checks. perf/callgrind were not available on the reference laptop
// (perf_event_paranoid = 4, no valgrind), so this measures the check directly instead of a profile share.
#include "bench_common.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <random>
#include <set>

using namespace rv8crl_bench;

int main(int argc, char** argv)
{
  std::string queries_file, out, label = "unknown";
  int n_states = 2000;
  unsigned seed = 0;
  for (int i = 1; i + 1 < argc; ++i)
  {
    const std::string k = argv[i];
    if (k == "--ros-args")
      break;
    const std::string v = argv[++i];
    if (k == "--queries")
      queries_file = v;
    else if (k == "--out")
      out = v;
    else if (k == "--label")
      label = v;
    else if (k == "--states")
      n_states = std::stoi(v);
    else if (k == "--seed")
      seed = static_cast<unsigned>(std::stoul(v));
    else
    {
      std::fprintf(stderr, "unknown argument %s\n", k.c_str());
      return 2;
    }
  }
  if (queries_file.empty() || out.empty())
  {
    std::fprintf(stderr, "required: --queries --out\n");
    return 2;
  }

  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("collision_cost",
                                        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  const auto model = loadRobotModel(node);
  const auto* group = model->getJointModelGroup(kGroup);

  std::set<std::string> scene_ids;
  for (const auto& q : loadQueries(queries_file))
    scene_ids.insert(q.scene);
  const std::string scene_dir = std::filesystem::path(queries_file).parent_path().string();

  std::mt19937_64 rng(seed);
  std::vector<Joints> states(n_states);
  const auto& bounds = group->getActiveJointModelsBounds();
  for (auto& q : states)
    for (std::size_t j = 0; j < 6; ++j)
      q[j] = std::uniform_real_distribution<double>((*bounds[j])[0].min_position_, (*bounds[j])[0].max_position_)(rng);

  std::vector<double> micros;
  std::size_t valid = 0;
  for (const auto& id : scene_ids)
  {
    const auto scene = makeScene(model, loadScene(scene_dir + "/" + id + ".yaml"));
    moveit::core::RobotState state(scene->getCurrentState());
    for (int i = 0; i < 200; ++i)  // warm-up: FCL caches, allocator
    {
      setArm(state, states[i % n_states]);
      isValid(*scene, state);
    }
    for (const auto& q : states)
    {
      setArm(state, q);
      state.update();
      const auto t0 = std::chrono::steady_clock::now();
      valid += isValid(*scene, state);
      micros.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
    }
  }

  std::sort(micros.begin(), micros.end());
  const auto pct = [&](double p) { return micros[static_cast<std::size_t>(p * (micros.size() - 1))]; };
  double mean = 0.0;
  for (double m : micros)
    mean += m / micros.size();
  std::ofstream csv(out);
  csv << "label,scenes,checks,valid_fraction,mean_us,p50_us,p95_us,p99_us\n"
      << label << ',' << scene_ids.size() << ',' << micros.size() << ','
      << static_cast<double>(valid) / micros.size() << ',' << mean << ',' << pct(0.5) << ',' << pct(0.95) << ','
      << pct(0.99) << '\n';
  csv.close();  // std::_Exit below does not flush streams
  std::printf("%s: %zu checks in %zu scenes, mean %.1f us, p50 %.1f us, p95 %.1f us, valid %.3f\n", label.c_str(),
              micros.size(), scene_ids.size(), mean, pct(0.5), pct(0.95), static_cast<double>(valid) / micros.size());
  std::fflush(stdout);
  std::_Exit(0);  // skip static destructors (see export_warehouse)
}
