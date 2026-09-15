// MoveIt kinematics plugin wrapping the closed-form RV-8CRL solver.
#include "rv8crl_analytic_ik/rv8crl_ik.hpp"

#include <moveit/kinematics_base/kinematics_base.h>
#include <moveit/robot_model/robot_model.h>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <algorithm>
#include <numeric>

namespace rv8crl_analytic_ik
{
namespace
{
const rclcpp::Logger kLogger = rclcpp::get_logger("rv8crl_analytic_ik");
}

class Rv8crlKinematicsPlugin : public kinematics::KinematicsBase
{
public:
  bool initialize(const rclcpp::Node::SharedPtr& node, const moveit::core::RobotModel& robot_model,
                  const std::string& group_name, const std::string& base_frame,
                  const std::vector<std::string>& tip_frames, double search_discretization) override
  {
    node_ = node;
    storeValues(robot_model, group_name, base_frame, tip_frames, search_discretization);
    const moveit::core::JointModelGroup* group = robot_model.getJointModelGroup(group_name);
    if (!group || tip_frames.size() != 1)
    {
      RCLCPP_ERROR(kLogger, "group '%s' must exist and have exactly one tip", group_name.c_str());
      return false;
    }
    try
    {
      geometry_ = Geometry::fromUrdf(*robot_model.getURDF(), base_frame_, tip_frames_[0]);
      limits_ = Geometry::limitsFromUrdf(*robot_model.getURDF(), base_frame_, tip_frames_[0]);
    }
    catch (const std::invalid_argument& e)
    {
      RCLCPP_ERROR(kLogger, "chain %s -> %s is not supported: %s", base_frame_.c_str(), tip_frames_[0].c_str(),
                   e.what());
      return false;
    }
    joint_names_ = group->getActiveJointModelNames();
    if (joint_names_.size() != 6)
    {
      RCLCPP_ERROR(kLogger, "group '%s' has %zu active joints, expected 6", group_name.c_str(), joint_names_.size());
      return false;
    }
    // MoveIt may tighten URDF position limits (joint_limits.yaml); respect the model's bounds.
    for (std::size_t i = 0; i < 6; ++i)
    {
      const auto& bounds = robot_model.getVariableBounds(joint_names_[i]);
      if (bounds.position_bounded_)
      {
        limits_.lower[i] = std::max(limits_.lower[i], bounds.min_position_);
        limits_.upper[i] = std::min(limits_.upper[i], bounds.max_position_);
      }
    }
    link_names_ = { tip_frames_[0] };
    RCLCPP_INFO(kLogger, "initialized for group '%s' (%s -> %s)", group_name.c_str(), base_frame_.c_str(),
                tip_frames_[0].c_str());
    return true;
  }

  bool getPositionIK(const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
                     std::vector<double>& solution, moveit_msgs::msg::MoveItErrorCodes& error_code,
                     const kinematics::KinematicsQueryOptions& options) const override
  {
    return solve(ik_pose, ik_seed_state, {}, solution, IKCallbackFn(), error_code, options);
  }

  bool searchPositionIK(const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
                        double /*timeout*/, std::vector<double>& solution,
                        moveit_msgs::msg::MoveItErrorCodes& error_code,
                        const kinematics::KinematicsQueryOptions& options) const override
  {
    return solve(ik_pose, ik_seed_state, {}, solution, IKCallbackFn(), error_code, options);
  }

  bool searchPositionIK(const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
                        double /*timeout*/, const std::vector<double>& consistency_limits,
                        std::vector<double>& solution, moveit_msgs::msg::MoveItErrorCodes& error_code,
                        const kinematics::KinematicsQueryOptions& options) const override
  {
    return solve(ik_pose, ik_seed_state, consistency_limits, solution, IKCallbackFn(), error_code, options);
  }

  bool searchPositionIK(const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
                        double /*timeout*/, std::vector<double>& solution, const IKCallbackFn& solution_callback,
                        moveit_msgs::msg::MoveItErrorCodes& error_code,
                        const kinematics::KinematicsQueryOptions& options) const override
  {
    return solve(ik_pose, ik_seed_state, {}, solution, solution_callback, error_code, options);
  }

  bool searchPositionIK(const geometry_msgs::msg::Pose& ik_pose, const std::vector<double>& ik_seed_state,
                        double /*timeout*/, const std::vector<double>& consistency_limits,
                        std::vector<double>& solution, const IKCallbackFn& solution_callback,
                        moveit_msgs::msg::MoveItErrorCodes& error_code,
                        const kinematics::KinematicsQueryOptions& options) const override
  {
    return solve(ik_pose, ik_seed_state, consistency_limits, solution, solution_callback, error_code, options);
  }

  /// Every in-limit solution, nearest to the seed first.
  bool getPositionIK(const std::vector<geometry_msgs::msg::Pose>& ik_poses, const std::vector<double>& ik_seed_state,
                     std::vector<std::vector<double>>& solutions, kinematics::KinematicsResult& result,
                     const kinematics::KinematicsQueryOptions& /*options*/) const override
  {
    solutions.clear();
    if (ik_poses.size() != 1 || ik_seed_state.size() != 6)
    {
      result.kinematic_error = kinematics::KinematicErrors::MULTIPLE_TIPS_NOT_SUPPORTED;
      return false;
    }
    for (const auto& q : ranked(ik_poses[0], ik_seed_state, {}))
      solutions.emplace_back(q.data(), q.data() + 6);
    result.kinematic_error =
        solutions.empty() ? kinematics::KinematicErrors::NO_SOLUTION : kinematics::KinematicErrors::OK;
    result.solution_percentage = solutions.empty() ? 0.0 : 1.0;
    return !solutions.empty();
  }

  bool getPositionFK(const std::vector<std::string>& link_names, const std::vector<double>& joint_angles,
                     std::vector<geometry_msgs::msg::Pose>& poses) const override
  {
    if (joint_angles.size() != 6)
      return false;
    poses.clear();
    const Eigen::Isometry3d tip = fk(geometry_, Eigen::Map<const Vec6>(joint_angles.data()));
    for (const auto& link : link_names)
    {
      if (link != tip_frames_[0])
      {
        RCLCPP_ERROR(kLogger, "FK is only available for the tip frame '%s'", tip_frames_[0].c_str());
        return false;
      }
      poses.push_back(tf2::toMsg(tip));
    }
    return true;
  }

  const std::vector<std::string>& getJointNames() const override
  {
    return joint_names_;
  }

  const std::vector<std::string>& getLinkNames() const override
  {
    return link_names_;
  }

private:
  std::vector<Vec6> ranked(const geometry_msgs::msg::Pose& pose, const std::vector<double>& seed_state,
                           const std::vector<double>& consistency_limits) const
  {
    Eigen::Isometry3d target;
    tf2::fromMsg(pose, target);
    const Vec6 seed = Eigen::Map<const Vec6>(seed_state.data());
    Hints hints;
    hints.q1 = seed[0];
    hints.q4 = seed[3];
    std::vector<Vec6> all = ik(geometry_, target, limits_, hints);
    if (consistency_limits.size() == 6)
    {
      const Vec6 limit = Eigen::Map<const Vec6>(consistency_limits.data());
      all.erase(std::remove_if(all.begin(), all.end(),
                               [&](const Vec6& q) { return ((q - seed).cwiseAbs() - limit).maxCoeff() > 0.0; }),
                all.end());
    }
    std::sort(all.begin(), all.end(), [&](const Vec6& a, const Vec6& b) {
      return (a - seed).squaredNorm() < (b - seed).squaredNorm();
    });
    return all;
  }

  bool solve(const geometry_msgs::msg::Pose& pose, const std::vector<double>& seed_state,
             const std::vector<double>& consistency_limits, std::vector<double>& solution,
             const IKCallbackFn& callback, moveit_msgs::msg::MoveItErrorCodes& error_code,
             const kinematics::KinematicsQueryOptions& /*options*/) const
  {
    if (seed_state.size() != 6)
    {
      error_code.val = moveit_msgs::msg::MoveItErrorCodes::INVALID_ROBOT_STATE;
      return false;
    }
    const std::vector<Vec6> candidates = ranked(pose, seed_state, consistency_limits);
    for (const auto& q : candidates)
    {
      solution.assign(q.data(), q.data() + 6);
      if (!callback)
      {
        error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
        return true;
      }
      callback(pose, solution, error_code);
      if (error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
        return true;
    }
    error_code.val = moveit_msgs::msg::MoveItErrorCodes::NO_IK_SOLUTION;
    return false;
  }

  Geometry geometry_;
  JointLimits limits_;
  std::vector<std::string> joint_names_;
  std::vector<std::string> link_names_;
};

}  // namespace rv8crl_analytic_ik

PLUGINLIB_EXPORT_CLASS(rv8crl_analytic_ik::Rv8crlKinematicsPlugin, kinematics::KinematicsBase)
