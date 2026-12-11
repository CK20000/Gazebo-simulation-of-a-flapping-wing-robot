// STUB of gz-sim8 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>

namespace gz
{
namespace sim
{
class Model
{
public:
  explicit Model(Entity _entity = kNullEntity);

  bool Valid(const EntityComponentManager &_ecm) const;
  std::string Name(const EntityComponentManager &_ecm) const;
  Entity LinkByName(const EntityComponentManager &_ecm, const std::string &_name) const;
  Entity JointByName(const EntityComponentManager &_ecm, const std::string &_name) const;
  std::vector<Entity> Links(const EntityComponentManager &_ecm) const;
  void SetWorldPoseCmd(EntityComponentManager &_ecm, const math::Pose3d &_pose);
};
}  // namespace sim
}  // namespace gz
