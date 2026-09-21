#include "rv8crl_analytic_ik/rv8crl_ik.hpp"

#include <urdf_model/model.h>

#include <cmath>
#include <sstream>
#include <stdexcept>

namespace rv8crl_analytic_ik
{
namespace
{
constexpr double kTwoPi = 2.0 * M_PI;

Eigen::Isometry3d translation(double x, double y, double z)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() << x, y, z;
  return t;
}

Eigen::Isometry3d rotZ(double a)
{
  return Eigen::Isometry3d(Eigen::AngleAxisd(a, Eigen::Vector3d::UnitZ()));
}

Eigen::Isometry3d rotY(double a)
{
  return Eigen::Isometry3d(Eigen::AngleAxisd(a, Eigen::Vector3d::UnitY()));
}

Eigen::Isometry3d toEigen(const urdf::Pose& pose)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.translation() << pose.position.x, pose.position.y, pose.position.z;
  double qx, qy, qz, qw;
  pose.rotation.getQuaternion(qx, qy, qz, qw);
  t.linear() = Eigen::Quaterniond(qw, qx, qy, qz).toRotationMatrix();
  return t;
}

/// Revolute joints (and trailing fixed transform) between base and tip, base first.
struct Chain
{
  std::vector<urdf::JointConstSharedPtr> revolute;
  Eigen::Isometry3d after_last = Eigen::Isometry3d::Identity();
};

Chain extractChain(const urdf::ModelInterface& model, const std::string& base_link, const std::string& tip_link)
{
  std::vector<urdf::JointConstSharedPtr> joints;  // tip -> base
  urdf::LinkConstSharedPtr link = model.getLink(tip_link);
  if (!link)
    throw std::invalid_argument("tip link '" + tip_link + "' not in URDF");
  while (link->name != base_link)
  {
    if (!link->parent_joint)
      throw std::invalid_argument("'" + base_link + "' is not an ancestor of '" + tip_link + "'");
    joints.push_back(link->parent_joint);
    link = model.getLink(link->parent_joint->parent_link_name);
  }
  Chain chain;
  bool seen_revolute = false;
  for (auto it = joints.rbegin(); it != joints.rend(); ++it)
  {
    const auto& joint = *it;
    if (joint->type == urdf::Joint::REVOLUTE || joint->type == urdf::Joint::CONTINUOUS)
    {
      if (!chain.after_last.isApprox(Eigen::Isometry3d::Identity()) || (!seen_revolute && it != joints.rbegin()))
        throw std::invalid_argument("fixed joint before or between revolute joints ('" + joint->name +
                                    "') is not supported");
      chain.revolute.push_back(joint);
      seen_revolute = true;
    }
    else if (joint->type == urdf::Joint::FIXED)
    {
      if (seen_revolute)
        chain.after_last = chain.after_last * toEigen(joint->parent_to_joint_origin_transform);
    }
    else
    {
      throw std::invalid_argument("joint '" + joint->name + "' is neither revolute nor fixed");
    }
  }
  if (chain.revolute.size() != 6)
    throw std::invalid_argument("expected 6 revolute joints, found " + std::to_string(chain.revolute.size()));
  return chain;
}

/// Append v + k*2pi (k in {-2..2}) that fall inside [lower, upper] (with tolerance, clamped).
void inLimit(double v, double lower, double upper, std::vector<double>& out)
{
  constexpr double eps = 1e-9;
  v = std::remainder(v, kTwoPi);
  for (int k = -2; k <= 2; ++k)
  {
    double c = v + k * kTwoPi;
    if (c >= lower - eps && c <= upper + eps)
      out.push_back(std::min(std::max(c, lower), upper));
  }
}
}  // namespace

Geometry Geometry::fromUrdf(const urdf::ModelInterface& model, const std::string& base_link,
                            const std::string& tip_link, double tolerance)
{
  const Chain chain = extractChain(model, base_link, tip_link);
  const Eigen::Vector3d expected_axis[6] = { Eigen::Vector3d::UnitZ(), Eigen::Vector3d::UnitY(),
                                             Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitZ(),
                                             Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitZ() };
  // Which origin components may be non-zero for joint i (x, y, z): anything else breaks an intersection.
  const bool free_component[6][3] = { { false, false, true }, { false, false, true }, { false, false, true },
                                      { true, false, true },  { false, false, true }, { false, false, true } };
  Geometry g;
  double* z_param[6] = { &g.d0, &g.d1, &g.a2, &g.ez, &g.d4, &g.d6 };
  for (std::size_t i = 0; i < 6; ++i)
  {
    const auto& joint = chain.revolute[i];
    const Eigen::Isometry3d origin = toEigen(joint->parent_to_joint_origin_transform);
    std::ostringstream name;
    name << "joint " << i + 1 << " ('" << joint->name << "')";
    if (!origin.linear().isIdentity(tolerance))
      throw std::invalid_argument(name.str() + ": origin rpy must be zero");
    const Eigen::Vector3d axis(joint->axis.x, joint->axis.y, joint->axis.z);
    if (!axis.isApprox(expected_axis[i], tolerance))
      throw std::invalid_argument(name.str() + ": unexpected axis (need z, y, y, z, y, z)");
    const Eigen::Vector3d t = origin.translation();
    for (int c = 0; c < 3; ++c)
      if (!free_component[i][c] && std::abs(t[c]) > tolerance)
        throw std::invalid_argument(name.str() + ": offset breaks the shoulder/wrist intersection (Pieper) condition");
    *z_param[i] = t.z();
    if (i == 3)
      g.ex = t.x();
  }
  g.flange_T_tip = chain.after_last;
  return g;
}

JointLimits Geometry::limitsFromUrdf(const urdf::ModelInterface& model, const std::string& base_link,
                                     const std::string& tip_link)
{
  const Chain chain = extractChain(model, base_link, tip_link);
  JointLimits limits;
  for (std::size_t i = 0; i < 6; ++i)
  {
    const auto& joint = chain.revolute[i];
    if (joint->type == urdf::Joint::CONTINUOUS || !joint->limits)
    {
      limits.lower[i] = -kTwoPi;
      limits.upper[i] = kTwoPi;
    }
    else
    {
      limits.lower[i] = joint->limits->lower;
      limits.upper[i] = joint->limits->upper;
    }
  }
  return limits;
}

Eigen::Isometry3d fk(const Geometry& g, const Vec6& q)
{
  return translation(0, 0, g.d0) * rotZ(q[0]) * translation(0, 0, g.d1) * rotY(q[1]) * translation(0, 0, g.a2) *
         rotY(q[2]) * translation(g.ex, 0, g.ez) * rotZ(q[3]) * translation(0, 0, g.d4) * rotY(q[4]) *
         translation(0, 0, g.d6) * rotZ(q[5]) * g.flange_T_tip;
}

std::vector<Vec6> ik(const Geometry& g, const Eigen::Isometry3d& base_T_tip, const JointLimits& limits,
                     const Hints& hints, double singular_tolerance)
{
  std::vector<Vec6> solutions;
  const Eigen::Isometry3d flange = base_T_tip * g.flange_T_tip.inverse();

  // Wrist centre (section 2) relative to the J1 origin.
  const Eigen::Vector3d p = flange.translation() - g.d6 * flange.linear().col(2) - Eigen::Vector3d(0, 0, g.d0);
  const double rho = std::hypot(p.x(), p.y());
  const double h = p.z() - g.d1;

  // Elbow (section 3).
  const double wx = g.ex, wz = g.ez + g.d4;
  const double L = std::hypot(wx, wz);
  const double psi = std::atan2(wx, wz);
  const double K = (rho * rho + h * h - g.a2 * g.a2 - L * L) / (2.0 * g.a2);
  if (std::abs(K) > L * (1.0 + 1e-12))
    return solutions;  // out of reach
  const double elbow = std::acos(std::clamp(K / L, -1.0, 1.0));

  const bool shoulder_singular = rho < singular_tolerance;
  const double q1_base = shoulder_singular ? hints.q1 : std::atan2(p.y(), p.x());

  for (int shoulder = 0; shoulder < 2; ++shoulder)
  {
    const double q1 = q1_base + shoulder * M_PI;
    const double r = shoulder == 0 ? rho : -rho;
    for (int elbow_sign : { 1, -1 })
    {
      const double q3 = -psi + elbow_sign * elbow;
      const double ux = wx * std::cos(q3) + wz * std::sin(q3);
      const double uz = g.a2 - wx * std::sin(q3) + wz * std::cos(q3);
      const double q2 = std::atan2(uz * r - ux * h, ux * r + uz * h);

      // Wrist (section 4).
      const Eigen::Matrix3d R03 = (rotZ(q1) * rotY(q2 + q3)).linear();
      const Eigen::Matrix3d R = R03.transpose() * flange.linear();
      const double sb = std::hypot(R(0, 2), R(1, 2));
      std::vector<Eigen::Vector3d> wrists;
      if (sb < singular_tolerance)
      {
        if (R(2, 2) > 0)  // q5 = 0: only q4 + q6 is determined
          wrists.emplace_back(hints.q4, 0.0, std::atan2(R(1, 0), R(0, 0)) - hints.q4);
        else  // q5 = pi: only q4 - q6 is determined (outside the RV-8CRL J5 limit; kept for generality)
          wrists.emplace_back(hints.q4, M_PI, hints.q4 - std::atan2(-R(1, 0), -R(0, 0)));
      }
      else
      {
        for (double s : { 1.0, -1.0 })
          wrists.emplace_back(std::atan2(s * R(1, 2), s * R(0, 2)), std::atan2(s * sb, R(2, 2)),
                              std::atan2(s * R(2, 1), -s * R(2, 0)));
      }

      for (const auto& w : wrists)
      {
        const double raw[6] = { q1, q2, q3, w[0], w[1], w[2] };
        std::vector<double> candidates[6];
        bool feasible = true;
        for (int j = 0; j < 6 && feasible; ++j)
        {
          inLimit(raw[j], limits.lower[j], limits.upper[j], candidates[j]);
          feasible = !candidates[j].empty();
        }
        if (!feasible)
          continue;
        Vec6 q;
        for (double a : candidates[0])
          for (double b : candidates[1])
            for (double c : candidates[2])
              for (double d : candidates[3])
                for (double e : candidates[4])
                  for (double f : candidates[5])
                  {
                    q << a, b, c, d, e, f;
                    bool duplicate = false;
                    for (const auto& s : solutions)
                      duplicate = duplicate || (s - q).cwiseAbs().maxCoeff() < 1e-9;
                    if (!duplicate)
                      solutions.push_back(q);
                  }
      }
    }
  }
  return solutions;
}

}  // namespace rv8crl_analytic_ik
