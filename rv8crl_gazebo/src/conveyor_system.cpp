// A conveyor belt that drags what rests on it, by tangential friction.
//
// Gazebo ships a TrackController system and its conveyor.sdf demo uses it for exactly this. It does not
// work here: with the belt as a static link it subscribes to its velocity topic, receives the commands
// (verified on the wire) and registers the belt collision for contact-surface customization, but imparts
// no motion to a box resting on it. That system exists to drive a tracked *vehicle* - the surface motion
// it computes moves the body the track belongs to - and a belt bolted to the world is not that.
//
// So this models the belt the way a belt actually works. For every free body resting on the belt surface,
// it applies a horizontal force pulling the body towards the belt's surface velocity, limited by Coulomb
// friction (mu * m * g). Below that limit the part is carried at belt speed; above it the part slips,
// which is what a real belt does with a part that is being held or is jammed against a guard. Gravity,
// contact, toppling and settling are left entirely to physics - this only supplies the tangential force
// the static belt surface cannot.
//
//   speed:  ign topic -t /model/infeed_conveyor/link/belt/speed -m ignition.msgs.Double -p 'data: 0.15'
//   stop:   the same with 0.0
#include <gz/msgs/double.pb.h>

#include <gz/common/Profiler.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <sdf/Box.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Static.hh>
#include <gz/transport/Node.hh>

#include <atomic>
#include <string>

namespace rv8crl_gazebo
{
using namespace ignition;
using namespace gazebo;

class ConveyorSystem : public System, public ISystemConfigure, public ISystemPreUpdate
{
public:
  void Configure(const Entity& entity, const std::shared_ptr<const sdf::Element>& sdf, EntityComponentManager& ecm,
                 EventManager&) override
  {
    model_ = Model(entity);
    if (!model_.Valid(ecm))
    {
      ignerr << "ConveyorSystem must be attached to a model\n";
      return;
    }
    const auto link_name = sdf->Get<std::string>("link", "belt").first;
    belt_ = model_.LinkByName(ecm, link_name);
    if (belt_ == kNullEntity)
    {
      ignerr << "ConveyorSystem: no link [" << link_name << "] in model [" << model_.Name(ecm) << "]\n";
      return;
    }
    // Belt geometry, so we can tell what is on the belt. Taken from the link's own collision box rather
    // than repeated in the plugin parameters.
    if (!BeltExtents(ecm))
      return;

    mu_ = sdf->Get<double>("mu", mu_).first;
    gain_ = sdf->Get<double>("gain", gain_).first;
    clearance_ = sdf->Get<double>("clearance", clearance_).first;
    direction_ = sdf->Get<math::Vector3d>("direction", direction_).first;
    if (direction_.Length() < 1e-9)
      direction_ = math::Vector3d::UnitX;
    direction_.Normalize();

    const auto topic = sdf->Get<std::string>(
        "topic", "/model/" + model_.Name(ecm) + "/link/" + link_name + "/speed").first;
    node_.Subscribe(topic, &ConveyorSystem::OnSpeed, this);
    ignmsg << "ConveyorSystem: belt [" << link_name << "] listening on " << topic << "\n";
    ready_ = true;
  }

  void PreUpdate(const UpdateInfo& info, EntityComponentManager& ecm) override
  {
    IGN_PROFILE("ConveyorSystem::PreUpdate");
    if (!ready_ || info.paused)
      return;
    const double speed = speed_.load();

    const auto belt_pose = worldPose(belt_, ecm);
    const double surface_z = belt_pose.Pos().Z() + half_.Z();
    const math::Vector3d surface_velocity = direction_ * speed;

    // Every free model in the world is a candidate; the robot and the cell furniture are static, and the
    // robot's own links belong to a model that is not.
    ecm.Each<components::Model, components::Name>(
        [&](const Entity& entity, const components::Model*, const components::Name* name) -> bool
        {
          if (entity == model_.Entity() || name->Data() == robot_)
            return true;
          const auto* is_static = ecm.Component<components::Static>(entity);
          if (is_static && is_static->Data())
            return true;
          const Entity link = Model(entity).CanonicalLink(ecm);
          if (link == kNullEntity)
            return true;
          Drag(ecm, link, belt_pose, surface_z, surface_velocity, speed);
          return true;
        });
  }

private:
  void OnSpeed(const msgs::Double& msg)
  {
    speed_.store(msg.data());
  }

  /// Half-extents of the belt link's collision box.
  bool BeltExtents(const EntityComponentManager& ecm)
  {
    bool found = false;
    ecm.Each<components::Collision, components::ParentEntity, components::Geometry>(
        [&](const Entity&, const components::Collision*, const components::ParentEntity* parent,
            const components::Geometry* geometry) -> bool
        {
          if (parent->Data() != belt_ || found)
            return true;
          const auto* box = geometry->Data().BoxShape();
          if (!box)
            return true;
          half_ = box->Size() / 2.0;
          found = true;
          return true;
        });
    if (!found)
      ignerr << "ConveyorSystem: the belt link has no box collision, so its surface is unknown\n";
    return found;
  }

  /// Pull one body towards the belt surface velocity, if it is resting on the belt.
  void Drag(EntityComponentManager& ecm, const Entity& link, const math::Pose3d& belt_pose, double surface_z,
            const math::Vector3d& surface_velocity, double speed)
  {
    const auto pose = worldPose(link, ecm);
    const auto local = belt_pose.Inverse() * pose;  // where the body sits over the belt
    if (std::abs(local.Pos().X()) > half_.X() || std::abs(local.Pos().Y()) > half_.Y())
      return;
    const double height = pose.Pos().Z() - surface_z;
    if (height < -clearance_ || height > max_part_height_)
      return;

    const auto* inertial = ecm.Component<components::Inertial>(link);
    if (!inertial)
      return;
    const double mass = inertial->Data().MassMatrix().Mass();
    if (mass <= 0.0)
      return;

    gazebo::Link body(link);
    body.EnableVelocityChecks(ecm, true);
    const auto velocity = body.WorldLinearVelocity(ecm);
    if (!velocity)
      return;

    // Tangential friction towards the surface velocity, capped at what the contact can transmit. With
    // the belt stopped this is what brings a sliding part to rest, so a part does not coast past the
    // photo eye after the belt is switched off.
    math::Vector3d error = surface_velocity - *velocity;
    error.Z(0.0);
    math::Vector3d force = error * gain_ * mass;
    const double limit = mu_ * mass * 9.80665;
    if (force.Length() > limit)
      force = force.Normalized() * limit;
    if (speed == 0.0 && error.Length() < 1e-4)
      return;
    body.AddWorldForce(ecm, force);
  }

  Model model_{ kNullEntity };
  Entity belt_{ kNullEntity };
  math::Vector3d half_;
  math::Vector3d direction_{ math::Vector3d::UnitX };
  std::string robot_{ "rv8crl" };
  double mu_{ 0.8 };          // belt-part friction coefficient
  double gain_{ 20.0 };       // how hard the belt pulls towards its surface speed, per unit mass
  double clearance_{ 0.01 };  // how far below the surface still counts as resting on it
  double max_part_height_{ 0.25 };
  bool ready_{ false };
  std::atomic<double> speed_{ 0.0 };
  transport::Node node_;
};

}  // namespace rv8crl_gazebo

IGNITION_ADD_PLUGIN(rv8crl_gazebo::ConveyorSystem, ignition::gazebo::System,
                    rv8crl_gazebo::ConveyorSystem::ISystemConfigure,
                    rv8crl_gazebo::ConveyorSystem::ISystemPreUpdate)
IGNITION_ADD_PLUGIN_ALIAS(rv8crl_gazebo::ConveyorSystem, "rv8crl_gazebo::ConveyorSystem")
