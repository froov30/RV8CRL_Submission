#include "rv8crl_analytic_ik/rv8crl_ik.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gtest/gtest.h>
#include <urdf_parser/urdf_parser.h>

#include <array>
#include <cstdio>
#include <memory>
#include <random>
#include <regex>
#include <stdexcept>

using rv8crl_analytic_ik::Geometry;
using rv8crl_analytic_ik::JointLimits;
using rv8crl_analytic_ik::Vec6;

namespace
{
std::string expandXacro()
{
  const std::string path =
      ament_index_cpp::get_package_share_directory("rv8crl_description") + "/urdf/rv8crl.urdf.xacro";
  std::unique_ptr<FILE, int (*)(FILE*)> pipe(popen(("xacro " + path).c_str(), "r"), pclose);
  if (!pipe)
    throw std::runtime_error("cannot run xacro");
  std::string xml;
  std::array<char, 4096> buffer;
  while (fgets(buffer.data(), buffer.size(), pipe.get()))
    xml += buffer.data();
  return xml;
}

class RobotModel : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    xml_ = expandXacro();
    auto model = urdf::parseURDF(xml_);
    ASSERT_TRUE(model);
    geometry_ = Geometry::fromUrdf(*model, "rv8crl_base", "rv8crl_tcp");
    limits_ = Geometry::limitsFromUrdf(*model, "rv8crl_base", "rv8crl_tcp");
  }

  static Vec6 randomQ(std::mt19937_64& rng)
  {
    Vec6 q;
    for (int j = 0; j < 6; ++j)
      q[j] = std::uniform_real_distribution<double>(limits_.lower[j], limits_.upper[j])(rng);
    return q;
  }

  static double poseError(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b)
  {
    const double position = (a.translation() - b.translation()).norm();
    const double rotation = Eigen::AngleAxisd(a.linear().transpose() * b.linear()).angle();
    return std::max(position, rotation);
  }

  static std::string xml_;
  static Geometry geometry_;
  static JointLimits limits_;
};
std::string RobotModel::xml_;
Geometry RobotModel::geometry_;
JointLimits RobotModel::limits_;

/// Damped least squares from one seed; independent of the closed form (numerical check for completeness).
bool dls(const Geometry& g, const JointLimits& limits, const Eigen::Isometry3d& target, Vec6 q, Vec6& out)
{
  for (int iteration = 0; iteration < 300; ++iteration)
  {
    const Eigen::Isometry3d current = rv8crl_analytic_ik::fk(g, q);
    Eigen::Matrix<double, 6, 1> e;
    e.head<3>() = target.translation() - current.translation();
    const Eigen::AngleAxisd rot(target.linear() * current.linear().transpose());
    e.tail<3>() = rot.angle() * rot.axis();
    if (e.norm() < 1e-12)
    {
      out = q;
      return true;
    }
    Eigen::Matrix<double, 6, 6> J;
    constexpr double h = 1e-7;
    for (int j = 0; j < 6; ++j)
    {
      Vec6 dq = q;
      dq[j] += h;
      const Eigen::Isometry3d moved = rv8crl_analytic_ik::fk(g, dq);
      J.col(j).head<3>() = (moved.translation() - current.translation()) / h;
      const Eigen::AngleAxisd d(moved.linear() * current.linear().transpose());
      J.col(j).tail<3>() = d.angle() * d.axis() / h;
    }
    const double lambda = e.norm() > 1e-3 ? 0.05 : 1e-6;
    const Vec6 step = J.transpose() * (J * J.transpose() + lambda * lambda * Eigen::Matrix<double, 6, 6>::Identity())
                                          .ldlt()
                                          .solve(e);
    q = (q + step).cwiseMax(limits.lower).cwiseMin(limits.upper);
  }
  return false;
}
}  // namespace

TEST_F(RobotModel, GeometryMatchesUrdf)
{
  EXPECT_NEAR(geometry_.d0, 0.0, 1e-12);
  EXPECT_NEAR(geometry_.d1, 0.39, 1e-12);
  EXPECT_NEAR(geometry_.a2, 0.45, 1e-12);
  EXPECT_NEAR(geometry_.ex, -0.10, 1e-12);
  EXPECT_NEAR(geometry_.ez, 0.0, 1e-12);
  EXPECT_NEAR(geometry_.d4, 0.47, 1e-12);
  EXPECT_NEAR(geometry_.d6, 0.085, 1e-12);
  EXPECT_NEAR(geometry_.flange_T_tip.translation().z(), 0.1208, 1e-12);
  EXPECT_NEAR(limits_.lower[2], 0.0, 1e-12);
  EXPECT_NEAR(limits_.upper[5], 2 * M_PI, 1e-9);
}

TEST_F(RobotModel, RejectsChainWithoutWristIntersection)
{
  // Offset J5 sideways: J4, J5, J6 no longer meet in a point, so the closed form would be wrong.
  const std::string broken = std::regex_replace(
      xml_, std::regex(R"(<origin rpy="0 0 0" xyz="0 0 0.47"/>)"), R"(<origin rpy="0 0 0" xyz="0 0.01 0.47"/>)");
  ASSERT_NE(broken, xml_);
  auto model = urdf::parseURDF(broken);
  ASSERT_TRUE(model);
  EXPECT_THROW(Geometry::fromUrdf(*model, "rv8crl_base", "rv8crl_tcp"), std::invalid_argument);
}

TEST_F(RobotModel, RoundTripRecoversJointsAndEverySolutionIsExact)
{
  std::mt19937_64 rng(0);
  constexpr int samples = 100000;
  double worst_joint = 0.0, worst_residual = 0.0;
  std::size_t solutions = 0, not_recovered = 0;
  for (int i = 0; i < samples; ++i)
  {
    const Vec6 q = randomQ(rng);
    const Eigen::Isometry3d target = rv8crl_analytic_ik::fk(geometry_, q);
    rv8crl_analytic_ik::Hints hints;
    hints.q1 = q[0];
    hints.q4 = q[3];
    const auto all = rv8crl_analytic_ik::ik(geometry_, target, limits_, hints);
    double best = std::numeric_limits<double>::infinity();
    for (const auto& s : all)
    {
      best = std::min(best, (s - q).cwiseAbs().maxCoeff());
      worst_residual = std::max(worst_residual, poseError(rv8crl_analytic_ik::fk(geometry_, s), target));
      EXPECT_TRUE((s.array() >= limits_.lower.array()).all() && (s.array() <= limits_.upper.array()).all());
    }
    solutions += all.size();
    not_recovered += best > 1e-9;
    worst_joint = std::max(worst_joint, best);
  }
  std::printf("round trip: %d samples, %.2f solutions/pose, worst joint recovery %.3e rad, "
              "worst residual %.3e, not recovered within 1e-9: %zu\n",
              samples, static_cast<double>(solutions) / samples, worst_joint, worst_residual, not_recovered);
  EXPECT_LT(worst_residual, 1e-9);
  EXPECT_LT(worst_joint, 1e-6);
  EXPECT_LE(not_recovered, static_cast<std::size_t>(samples / 1000));
}

TEST_F(RobotModel, WristSingularityGivesFiniteExactSolutions)
{
  std::mt19937_64 rng(1);
  double worst = 0.0;
  for (int i = 0; i < 1000; ++i)
  {
    Vec6 q = randomQ(rng);
    q[4] = std::uniform_real_distribution<double>(-1e-10, 1e-10)(rng);
    const Eigen::Isometry3d target = rv8crl_analytic_ik::fk(geometry_, q);
    const auto all = rv8crl_analytic_ik::ik(geometry_, target, limits_);
    ASSERT_FALSE(all.empty());
    for (const auto& s : all)
    {
      ASSERT_TRUE(s.allFinite());
      worst = std::max(worst, poseError(rv8crl_analytic_ik::fk(geometry_, s), target));
    }
  }
  std::printf("wrist singularity: worst residual %.3e\n", worst);
  EXPECT_LT(worst, 1e-9);
}

TEST_F(RobotModel, UnreachablePoseHasNoSolution)
{
  Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
  target.translation() << 2.0, 0.0, 0.5;
  EXPECT_TRUE(rv8crl_analytic_ik::ik(geometry_, target, limits_).empty());
}

TEST_F(RobotModel, NumericalMultiStartFindsNothingTheClosedFormMisses)
{
  std::mt19937_64 rng(2);
  std::size_t numerical_total = 0, analytic_total = 0, unmatched = 0;
  constexpr int poses = 500, seeds = 200;
  for (int i = 0; i < poses; ++i)
  {
    const Eigen::Isometry3d target = rv8crl_analytic_ik::fk(geometry_, randomQ(rng));
    const auto analytic = rv8crl_analytic_ik::ik(geometry_, target, limits_);
    std::vector<Vec6> numerical;
    for (int s = 0; s < seeds; ++s)
    {
      Vec6 q;
      if (!dls(geometry_, limits_, target, randomQ(rng), q))
        continue;
      bool known = false;
      for (const auto& n : numerical)
        known = known || (n - q).cwiseAbs().maxCoeff() < 1e-6;
      if (!known)
        numerical.push_back(q);
    }
    for (const auto& n : numerical)
    {
      bool matched = false;
      for (const auto& a : analytic)
        matched = matched || (a - n).cwiseAbs().maxCoeff() < 1e-6;
      unmatched += !matched;
    }
    numerical_total += numerical.size();
    analytic_total += analytic.size();
  }
  std::printf("completeness: %d poses x %d seeds: numerical found %zu distinct, closed form %zu, unmatched %zu\n",
              poses, seeds, numerical_total, analytic_total, unmatched);
  EXPECT_EQ(unmatched, 0u);
  EXPECT_GE(analytic_total, numerical_total);
}
