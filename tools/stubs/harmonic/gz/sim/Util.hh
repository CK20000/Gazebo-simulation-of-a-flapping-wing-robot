// STUB of gz-sim8 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

#include <gz/math/Pose3.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>

namespace gz
{
namespace sim
{
/// Pose of an entity in the world frame, computed from the Pose components up the entity tree.
math::Pose3d worldPose(const Entity &_entity, const EntityComponentManager &_ecm);
}  // namespace sim
}  // namespace gz
