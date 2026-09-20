// Grasp by attachment: weld a part to the gripper, but only when it is really between the pads.
//
// A friction-only grasp of a 0.2 kg box between two 2F-85 pads is possible in Gazebo but fragile: it
// depends on contact stiffness, the solver iteration count and the exact closing force, and it fails in
// ways that say nothing about the motion planning this repository measures. So the transport is a fixed
// joint instead, created at the moment of the grasp and removed at the release.
//
// What keeps that honest is that the weld is refused unless the part is actually where a grasped part
// would be. The plugin checks, in the TCP frame, that the part centre is within <lateral_tolerance> of
// the gripper axis and <axial_tolerance> of <axial_offset> along it, and that the knuckle has closed past
// <min_knuckle>. A mistimed or badly placed pick is therefore reported as a miss rather than silently
// succeeding, which is the failure mode the cell metrics are supposed to catch.
//
// Everything after the weld - carrying, releasing, falling into the tote, settling - is ordinary physics.
//
//   attach:  ign topic -t /rv8crl/grasp/command -m ignition.msgs.StringMsg -p 'data: "part_3"'
//   release: ign topic -t /rv8crl/grasp/command -m ignition.msgs.StringMsg -p 'data: ""'
//   state:   ign topic -e -t /rv8crl/grasp/state
#include <gz/msgs/stringmsg.pb.h>

#include <gz/common/Profiler.hh>
#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>

#include <mutex>
#include <optional>
#include <string>

namespace rv8crl_gazebo
{
using namespace ignition;
using namespace gazebo;

class GraspAttachSystem : public System, public ISystemConfigure, public ISystemPreUpdate
{
public:
  void Configure(const Entity& entity, const std::shared_ptr<const sdf::Element>& sdf, EntityComponentManager& ecm,
                 EventManager&) override
  {
    model_ = Model(entity);
    if (!model_.Valid(ecm))
    {
      ignerr << "GraspAttachSystem must be attached to a model\n";
      return;
    }
    gripper_link_name_ = sdf->Get<std::string>("gripper_link", gripper_link_name_).first;
    knuckle_joint_name_ = sdf->Get<std::string>("knuckle_joint", knuckle_joint_name_).first;
    tcp_offset_ = sdf->Get<double>("tcp_offset", tcp_offset_).first;
    lateral_tol_ = sdf->Get<double>("lateral_tolerance", lateral_tol_).first;
    axial_tol_ = sdf->Get<double>("axial_tolerance", axial_tol_).first;
    axial_offset_ = sdf->Get<double>("axial_offset", axial_offset_).first;
    min_knuckle_ = sdf->Get<double>("min_knuckle", min_knuckle_).first;
    const auto command_topic = sdf->Get<std::string>("command_topic", "/rv8crl/grasp/command").first;
    const auto state_topic = sdf->Get<std::string>("state_topic", "/rv8crl/grasp/state").first;

    node_.Subscribe(command_topic, &GraspAttachSystem::OnCommand, this);
    state_pub_ = node_.Advertise<msgs::StringMsg>(state_topic);
    ignmsg << "GraspAttachSystem: listening on " << command_topic << ", reporting on " << state_topic << "\n";
  }

  void PreUpdate(const UpdateInfo& info, EntityComponentManager& ecm) override
  {
    IGN_PROFILE("GraspAttachSystem::PreUpdate");
    if (info.paused)
      return;

    std::optional<std::string> command;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      command.swap(pending_);
    }

    // The joint entity outlives the request that made it; check it is still there before reporting held.
    if (joint_entity_ != kNullEntity && !ecm.HasEntity(joint_entity_))
      Forget();

    if (!command)
      return;
    if (command->empty())
    {
      Release(ecm);
      return;
    }
    Attach(ecm, *command);
  }

private:
  void OnCommand(const msgs::StringMsg& msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_ = msg.data();
  }

  void Report(const std::string& state)
  {
    msgs::StringMsg msg;
    msg.set_data(state);
    state_pub_.Publish(msg);
  }

  void Forget()
  {
    joint_entity_ = kNullEntity;
    held_.clear();
  }

  void Release(EntityComponentManager& ecm)
  {
    if (joint_entity_ == kNullEntity)
    {
      Report("released:none");
      return;
    }
    const auto part = held_;
    ecm.RequestRemoveEntity(joint_entity_);
    Forget();
    Report("released:" + part);
  }

  void Attach(EntityComponentManager& ecm, const std::string& part_name)
  {
    if (joint_entity_ != kNullEntity)
    {
      Report("rejected:already_holding:" + held_);
      return;
    }
    const Entity gripper = model_.LinkByName(ecm, gripper_link_name_);
    if (gripper == kNullEntity)
    {
      Report("rejected:no_gripper_link:" + gripper_link_name_);
      return;
    }
    const Entity part_model = ecm.EntityByComponents(components::Name(part_name), components::Model());
    if (part_model == kNullEntity)
    {
      Report("rejected:no_such_part:" + part_name);
      return;
    }
    const Entity part_link = Model(part_model).CanonicalLink(ecm);
    if (part_link == kNullEntity)
    {
      Report("rejected:part_has_no_link:" + part_name);
      return;
    }

    // Is the gripper actually closed on something?
    const double knuckle = KnucklePosition(ecm);
    if (knuckle < min_knuckle_)
    {
      Report("rejected:gripper_open:" + std::to_string(knuckle));
      return;
    }

    // Is the part where a grasped part would be? Measured in the TCP frame: z along the gripper axis,
    // x and y across the pads.
    const auto gripper_pose = worldPose(gripper, ecm);
    const auto part_pose = worldPose(part_link, ecm);
    const math::Pose3d tcp(gripper_pose * math::Pose3d(0, 0, tcp_offset_, 0, 0, 0));
    const auto in_tcp = tcp.Inverse() * part_pose;
    const double lateral = std::hypot(in_tcp.Pos().X(), in_tcp.Pos().Y());
    // The pads do not close on the part's centre: the task grasps below the part's top face so the
    // gripper base clears it, which puts the centre <axial_offset> further along the tool axis than the
    // pad midpoint. The tolerance is about that offset, not about zero.
    const double axial = std::abs(in_tcp.Pos().Z() - axial_offset_);
    if (lateral > lateral_tol_ || axial > axial_tol_)
    {
      Report("rejected:not_between_pads:lateral=" + std::to_string(lateral) +
             ":axial=" + std::to_string(axial));
      return;
    }

    joint_entity_ = ecm.CreateEntity();
    ecm.CreateComponent(joint_entity_, components::DetachableJoint({ gripper, part_link, "fixed" }));
    held_ = part_name;
    Report("attached:" + part_name);
  }

  double KnucklePosition(EntityComponentManager& ecm)
  {
    const Entity joint = model_.JointByName(ecm, knuckle_joint_name_);
    if (joint == kNullEntity)
      return 0.0;
    const auto* pos = ecm.Component<components::JointPosition>(joint);
    return (pos && !pos->Data().empty()) ? pos->Data()[0] : 0.0;
  }

  Model model_{ kNullEntity };
  Entity joint_entity_{ kNullEntity };
  std::string held_;

  // The flange, not the gripper base: sdformat collapses fixed-joint links when it converts the
  // URDF, so gripper_robotiq_85_base_link does not exist in Gazebo - it is merged into the link
  // above it. The two share a frame (the gripper is mounted at the flange origin), and the URDF
  // measures the TCP 0.1208 m from the flange, so the offset below is unchanged.
  std::string gripper_link_name_{ "rv8crl_hand_flange" };
  std::string knuckle_joint_name_{ "gripper_robotiq_85_left_knuckle_joint" };
  double tcp_offset_{ 0.1208 };   // gripper base -> pad midpoint, measured by tools/measure_tcp.py
  double lateral_tol_{ 0.010 };
  double axial_tol_{ 0.015 };
  double axial_offset_{ 0.030 };  // task grasp offset: TCP sits this far above the part centre
  double min_knuckle_{ 0.25 };

  transport::Node node_;
  transport::Node::Publisher state_pub_;
  std::mutex mutex_;
  std::optional<std::string> pending_;
};

}  // namespace rv8crl_gazebo

IGNITION_ADD_PLUGIN(rv8crl_gazebo::GraspAttachSystem, ignition::gazebo::System,
                    rv8crl_gazebo::GraspAttachSystem::ISystemConfigure,
                    rv8crl_gazebo::GraspAttachSystem::ISystemPreUpdate)
IGNITION_ADD_PLUGIN_ALIAS(rv8crl_gazebo::GraspAttachSystem, "rv8crl_gazebo::GraspAttachSystem")
