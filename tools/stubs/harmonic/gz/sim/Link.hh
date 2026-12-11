// STUB of gz-sim8 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

#include <optional>

#include <gz/math/Pose3.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>

namespace gz
{
namespace sim
{
class Link
{
public:
  explicit Link(Entity _entity = kNullEntity);

  /// Creates the velocity / world pose components the physics system then fills in.
  void EnableVelocityChecks(EntityComponentManager &_ecm, bool _enable = true) const;

  /// Velocity of the origin of the link frame, world axes.
  std::optional<math::Vector3d> WorldLinearVelocity(const EntityComponentManager &_ecm) const;
  std::optional<math::Vector3d> WorldAngularVelocity(const EntityComponentManager &_ecm) const;

  /// Wrench in world axes applied at the origin of the link frame, for one step.
  void AddWorldWrench(EntityComponentManager &_ecm, const math::Vector3d &_force, const math::Vector3d &_torque) const;
};
}  // namespace sim
}  // namespace gz
