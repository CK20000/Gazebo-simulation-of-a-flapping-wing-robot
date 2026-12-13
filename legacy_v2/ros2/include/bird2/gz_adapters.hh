// Glue between Gazebo Harmonic (gz-sim 8) types and the plain C++ physics library.
// Shared by the four systems; contains no physics.
//
// Built and flown with ROS 2 Jazzy + Gazebo Harmonic (gz-sim 8.15); docs/ros2_port_notes.md lists
// the gz-sim API calls used here and how they were cross-checked.
#ifndef BIRD2_GZ_ADAPTERS_HH
#define BIRD2_GZ_ADAPTERS_HH

#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <sdf/Element.hh>

#include "ornithopter/link_state.hpp"
#include "ornithopter/math.hpp"
#include "ornithopter/params.hpp"

namespace bird2_gz
{
inline ornithopter::Vec3 toCore(const gz::math::Vector3d &v)
{
  return ornithopter::Vec3{v.X(), v.Y(), v.Z()};
}

inline ornithopter::Quat toCore(const gz::math::Quaterniond &q)
{
  return ornithopter::Quat{q.W(), q.X(), q.Y(), q.Z()};
}

inline gz::math::Vector3d toGz(const ornithopter::Vec3 &v)
{
  return gz::math::Vector3d(v.x, v.y, v.z);
}

inline gz::math::Pose3d toGz(const ornithopter::Pose &pose)
{
  return gz::math::Pose3d(
      toGz(pose.position),
      gz::math::Quaterniond(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z));
}

inline double seconds(const std::chrono::steady_clock::duration &duration)
{
  return std::chrono::duration<double>(duration).count();
}

/// Asks the physics system to report the velocities of a link (call once, in Configure).
inline void enableLinkState(gz::sim::EntityComponentManager &ecm, gz::sim::Entity link)
{
  gz::sim::Link(link).EnableVelocityChecks(ecm, true);
}

/// Pose and velocity of a link frame in world axes.
/// Returns false until the physics system has written the velocities (first step).
inline bool readLinkState(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity link,
                          ornithopter::LinkState &state)
{
  const gz::sim::Link wrapper(link);
  const auto linear = wrapper.WorldLinearVelocity(ecm);   // velocity of the link frame origin
  const auto angular = wrapper.WorldAngularVelocity(ecm);
  if (!linear.has_value() || !angular.has_value())
  {
    return false;
  }
  const gz::math::Pose3d pose = gz::sim::worldPose(link, ecm);
  state.position = toCore(pose.Pos());
  state.orientation = toCore(pose.Rot());
  state.linear_velocity = toCore(*linear);
  state.angular_velocity = toCore(*angular);
  return true;
}

/// Applies a wrench given as "force at the link frame origin + torque about that origin" (world
/// axes) - exactly the convention of gz-sim's ExternalWorldWrenchCmd / Link::AddWorldWrench.
inline void applyWrenchAtLinkOrigin(gz::sim::EntityComponentManager &ecm, gz::sim::Entity link,
                                    const ornithopter::Wrench &wrench)
{
  gz::sim::Link(link).AddWorldWrench(ecm, toGz(wrench.force), toGz(wrench.torque));
}

/// Applies mass * acceleration at the centre of mass of a link (uniform acceleration field).
inline void applyAcceleration(gz::sim::EntityComponentManager &ecm, gz::sim::Entity link,
                              const ornithopter::Vec3 &acceleration)
{
  const auto *inertial = ecm.Component<gz::sim::components::Inertial>(link);
  if (inertial == nullptr)
  {
    return;
  }
  const gz::math::Pose3d pose = gz::sim::worldPose(link, ecm);
  const gz::math::Vector3d force = toGz(acceleration) * inertial->Data().MassMatrix().Mass();
  const gz::math::Vector3d arm = pose.Rot().RotateVector(inertial->Data().Pose().Pos());
  gz::sim::Link(link).AddWorldWrench(ecm, force, arm.Cross(force));
}

/// Asks the physics system to report position and velocity of a joint (call once, in Configure).
inline void enableJointState(gz::sim::EntityComponentManager &ecm, gz::sim::Entity joint)
{
  if (ecm.Component<gz::sim::components::JointPosition>(joint) == nullptr)
  {
    ecm.CreateComponent(joint, gz::sim::components::JointPosition());
  }
  if (ecm.Component<gz::sim::components::JointVelocity>(joint) == nullptr)
  {
    ecm.CreateComponent(joint, gz::sim::components::JointVelocity());
  }
}

/// Position and velocity of a single-axis joint.  Returns false until the physics system has written them.
inline bool readJointState(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity joint, double &position,
                           double &velocity)
{
  const auto *position_component = ecm.Component<gz::sim::components::JointPosition>(joint);
  const auto *velocity_component = ecm.Component<gz::sim::components::JointVelocity>(joint);
  if (position_component == nullptr || velocity_component == nullptr || position_component->Data().empty() ||
      velocity_component->Data().empty())
  {
    return false;
  }
  position = position_component->Data()[0];
  velocity = velocity_component->Data()[0];
  return true;
}

/// Adds a torque to a single-axis joint for the coming step.  Several systems may add to the same
/// joint; the physics system clears the command after every step.
inline void addJointTorque(gz::sim::EntityComponentManager &ecm, gz::sim::Entity joint, double torque)
{
  auto *command = ecm.Component<gz::sim::components::JointForceCmd>(joint);
  if (command == nullptr)
  {
    ecm.CreateComponent(joint, gz::sim::components::JointForceCmd({torque}));
  }
  else if (command->Data().empty())
  {
    command->Data().push_back(torque);
  }
  else
  {
    command->Data()[0] += torque;
  }
}

/// Reads plugin parameters from the <plugin> element of the model SDF.
class SdfParamSource : public ornithopter::ParamSource
{
public:
  explicit SdfParamSource(std::shared_ptr<const sdf::Element> sdf) : sdf_(std::move(sdf)) {}

  bool has(const std::string &name) const override { return sdf_->HasElement(name); }
  std::string text(const std::string &name) const override { return sdf_->Get<std::string>(name); }

private:
  std::shared_ptr<const sdf::Element> sdf_;
};

/// Text of an optional SDF element, or `fallback`.
inline std::string sdfText(const std::shared_ptr<const sdf::Element> &sdf, const std::string &name,
                           const std::string &fallback)
{
  return sdf->HasElement(name) ? sdf->Get<std::string>(name) : fallback;
}

inline double sdfNumber(const std::shared_ptr<const sdf::Element> &sdf, const std::string &name, double fallback)
{
  return sdf->HasElement(name) ? sdf->Get<double>(name) : fallback;
}

/// "/<namespace>/<name>" - the topic layout of the original package.
inline std::string topicName(const std::string &model_namespace, const std::string &name)
{
  return "/" + model_namespace + "/" + name;
}
}  // namespace bird2_gz

#endif
