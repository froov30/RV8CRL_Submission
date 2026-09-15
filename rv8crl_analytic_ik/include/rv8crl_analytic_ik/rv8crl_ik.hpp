// Closed-form inverse kinematics for the Mitsubishi RV-8CRL (see docs/ik_derivation.md).
#pragma once

#include <Eigen/Geometry>
#include <string>
#include <vector>

namespace urdf
{
class ModelInterface;
}

namespace rv8crl_analytic_ik
{
using Vec6 = Eigen::Matrix<double, 6, 1>;

struct JointLimits
{
  Vec6 lower;
  Vec6 upper;
};

/// Link parameters of the chain
///   T(0,0,d0) Rz(q1) T(0,0,d1) Ry(q2) T(0,0,a2) Ry(q3) T(ex,0,ez) Rz(q4) T(0,0,d4) Ry(q5) T(0,0,d6) Rz(q6) flange_T_tip
struct Geometry
{
  double d0 = 0.0, d1 = 0.0, a2 = 0.0, ex = 0.0, ez = 0.0, d4 = 0.0, d6 = 0.0;
  Eigen::Isometry3d flange_T_tip = Eigen::Isometry3d::Identity();

  /// Read the chain base -> tip from a URDF. Throws std::invalid_argument when the chain does not have
  /// the structure above (so the closed form would be wrong), naming the violated condition.
  static Geometry fromUrdf(const urdf::ModelInterface& model, const std::string& base_link, const std::string& tip_link,
                           double tolerance = 1e-9);

  /// Joint limits of the six revolute joints of the same chain, in chain order.
  static JointLimits limitsFromUrdf(const urdf::ModelInterface& model, const std::string& base_link,
                                    const std::string& tip_link);
};

/// Values used where a joint is not determined by the pose (singular configurations).
struct Hints
{
  double q1 = 0.0;  ///< wrist centre on the J1 axis (shoulder singularity)
  double q4 = 0.0;  ///< q5 == 0, only q4 + q6 is determined (wrist singularity)
};

Eigen::Isometry3d fk(const Geometry& geometry, const Vec6& q);

/// All in-limit joint solutions reaching base_T_tip exactly (up to 8 geometric branches, each expanded by
/// +-2*pi where the limits allow). Empty if the pose is unreachable.
std::vector<Vec6> ik(const Geometry& geometry, const Eigen::Isometry3d& base_T_tip, const JointLimits& limits,
                     const Hints& hints = Hints(), double singular_tolerance = 1e-9);

}  // namespace rv8crl_analytic_ik
