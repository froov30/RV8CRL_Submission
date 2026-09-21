// Every pose the cell asks the robot for must be solvable, read from the same config/factory_cell.yaml
// the world is generated from. A cell whose tote is 2 cm too low or too far is not a planning failure
// and not a grasp failure; it is a layout bug, and without this test it shows up as an unexplained
// stream of misses at run time. The first tote placement failed here: its far slots sat at z = -0.39,
// where the arm reaches only to y = -0.61, so two of six slots were outside the workspace.
#include <rv8crl_analytic_ik/rv8crl_ik.hpp>
#include <urdf_parser/urdf_parser.h>
#include <yaml-cpp/yaml.h>

#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace rv8crl_analytic_ik;

namespace
{
std::string run(const std::string& cmd)
{
  std::string out;
  FILE* pipe = popen(cmd.c_str(), "r");
  EXPECT_NE(pipe, nullptr) << cmd;
  if (!pipe)
    return out;
  char buf[4096];
  while (fgets(buf, sizeof(buf), pipe))
    out += buf;
  pclose(pipe);
  return out;
}

/// Source tree, found from this file's own location, so the test reads the YAML that is committed
/// rather than an installed copy that may lag behind it.
std::filesystem::path sourceDir()
{
  return std::filesystem::path(__FILE__).parent_path().parent_path();
}

struct Cell
{
  Geometry geometry;
  JointLimits limits;
  YAML::Node cfg;
};

Cell load()
{
  Cell c;
  c.cfg = YAML::LoadFile((sourceDir() / "config" / "factory_cell.yaml").string());
  const auto urdf = run("xacro " + (sourceDir().parent_path() / "rv8crl_description" / "urdf" /
                                    "rv8crl.urdf.xacro").string() + " sim:=gz");
  auto model = urdf::parseURDF(urdf);
  EXPECT_NE(model, nullptr) << "xacro produced no parsable URDF";
  c.geometry = Geometry::fromUrdf(*model, "rv8crl_base", "rv8crl_tcp");
  c.limits = Geometry::limitsFromUrdf(*model, "rv8crl_base", "rv8crl_tcp");
  return c;
}

/// Tool pointing straight down, rotated by yaw about the world z axis.
Eigen::Isometry3d downAt(double x, double y, double z, double yaw = 0.0)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() = Eigen::Vector3d(x, y, z);
  t.linear() = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX())).toRotationMatrix();
  return t;
}

const Cell& cell()
{
  static const Cell c = load();
  return c;
}

void expectReachable(const Eigen::Isometry3d& pose, const std::string& what)
{
  const auto solutions = ik(cell().geometry, pose, cell().limits);
  EXPECT_FALSE(solutions.empty())
      << what << " at (" << pose.translation().x() << ", " << pose.translation().y() << ", "
      << pose.translation().z() << ") has no in-limit IK solution";
}
}  // namespace

TEST(Reach, PickPoseAndItsJitterEnvelope)
{
  const auto& cfg = cell().cfg;
  const double y = cfg["conveyor"]["y"].as<double>();
  const double belt = cfg["conveyor"]["belt_top_z"].as<double>();
  const double part_h = cfg["part"]["size"][2].as<double>();
  const double grasp_z = belt + part_h / 2.0;
  const double lateral = cfg["part"]["spawn_jitter"]["lateral"].as<double>();
  const double yaw = cfg["part"]["spawn_jitter"]["yaw"].as<double>();
  const double approach = cfg["pick"]["approach_height"].as<double>();
  const double x = cfg["photo_eye"]["x"].as<double>();

  // A part can stop anywhere in the jitter envelope, at any yaw in it; all four corners must work.
  for (const double dy : { -lateral, 0.0, lateral })
    for (const double dyaw : { -yaw, 0.0, yaw })
    {
      expectReachable(downAt(x, y + dy, grasp_z, dyaw), "pick");
      expectReachable(downAt(x, y + dy, grasp_z + approach, dyaw), "pick approach");
    }
}

TEST(Reach, EveryToteSlotAndItsLift)
{
  const auto& tote = cell().cfg["tote"];
  const double cx = tote["centre_xy"][0].as<double>();
  const double cy = tote["centre_xy"][1].as<double>();
  const double ix = tote["inner"][0].as<double>();
  const double iy = tote["inner"][1].as<double>();
  const int nx = tote["slots"][0].as<int>();
  const int ny = tote["slots"][1].as<int>();
  const double release = tote["floor_z"].as<double>() + tote["release_height"].as<double>();
  const double lift = tote["lift_z"].as<double>();

  for (int i = 0; i < nx; ++i)
    for (int j = 0; j < ny; ++j)
    {
      const double x = cx + (i - (nx - 1) / 2.0) * ix / nx;
      const double y = cy + (j - (ny - 1) / 2.0) * iy / ny;
      const auto slot = "tote slot " + std::to_string(i) + "," + std::to_string(j);
      expectReachable(downAt(x, y, release), slot);
      expectReachable(downAt(x, y, lift), slot + " lift");
    }
}

TEST(Reach, ToteSlotsClearTheToteWalls)
{
  // A slot centre that is reachable is not enough: the part must fit inside the slot without the
  // neighbouring walls, so the grid pitch has to leave room for the part footprint.
  const auto& cfg = cell().cfg;
  const double ix = cfg["tote"]["inner"][0].as<double>();
  const double iy = cfg["tote"]["inner"][1].as<double>();
  const int nx = cfg["tote"]["slots"][0].as<int>();
  const int ny = cfg["tote"]["slots"][1].as<int>();
  const double px = cfg["part"]["size"][0].as<double>();
  const double py = cfg["part"]["size"][1].as<double>();

  EXPECT_GT(ix / nx, px) << "tote slot pitch in x is narrower than the part";
  EXPECT_GT(iy / ny, py) << "tote slot pitch in y is narrower than the part";
}

TEST(Reach, ToteAndConveyorAreInsideTheFence)
{
  const auto& cfg = cell().cfg;
  const double x0 = cfg["fence"]["x"][0].as<double>(), x1 = cfg["fence"]["x"][1].as<double>();
  const double y0 = cfg["fence"]["y"][0].as<double>(), y1 = cfg["fence"]["y"][1].as<double>();
  const double half = cfg["conveyor"]["length"].as<double>() / 2.0;
  EXPECT_LT(half, x1);
  EXPECT_GT(-half, x0);
  EXPECT_LT(cfg["conveyor"]["y"].as<double>(), y1);
  EXPECT_GT(cfg["tote"]["centre_xy"][1].as<double>(), y0);
}
