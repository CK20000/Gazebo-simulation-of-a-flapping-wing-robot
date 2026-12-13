// Glue between Gazebo Harmonic (gz-sim 8) types and the plain C++ physics library (ornithopter_core).
// Contains no physics.  Used by ornithopter_system.cpp and chase_camera_system.cpp.
#ifndef ORNITHOPTER_SIM_GZ_ADAPTERS_HH
#define ORNITHOPTER_SIM_GZ_ADAPTERS_HH

#include <chrono>
#include <memory>
#include <string>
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
#include <sdf/Element.hh>

#include "ornithopter/link_state.hpp"
#include "ornithopter/math.hpp"

namespace ornithopter_gz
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
  const auto linear = wrapper.WorldLinearVelocity(ecm);  // velocity of the link frame origin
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

/// Applies a wrench given as "force at the link frame origin + torque about that origin" (world axes) -
/// the convention of gz-sim's Link::AddWorldWrench and of ornithopter::AeroOutput::links.
inline void applyWrenchAtLinkOrigin(gz::sim::EntityComponentManager &ecm, gz::sim::Entity link,
                                    const ornithopter::Wrench &wrench)
{
  gz::sim::Link(link).AddWorldWrench(ecm, toGz(wrench.force), toGz(wrench.torque));
}

/// Applies mass * acceleration at the centre of mass of a link (uniform acceleration field, launch assist).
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

/// Adds a torque to a single-axis joint for the coming step (the physics system clears the command after
/// every step; several sources may add to the same joint).
inline void addJointTorque(gz::sim::EntityComponentManager &ecm, gz::sim::Entity joint, double torque)
{
  if (joint == gz::sim::kNullEntity)
  {
    return;
  }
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

/// "/<namespace>/<name>".
inline std::string topicName(const std::string &model_namespace, const std::string &name)
{
  return "/" + model_namespace + "/" + name;
}
}  // namespace ornithopter_gz

#endif
