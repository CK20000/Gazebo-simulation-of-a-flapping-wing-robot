// STUB of gz-sim8 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

#include <gz/math/Pose3.hh>
#include <gz/sim/Types.hh>

namespace gz
{
namespace sim
{
namespace components
{
/// Pose of an entity in the frame of its parent (for a model in the world: its world pose).
class Pose
{
public:
  Pose() = default;
  explicit Pose(const gz::math::Pose3d &_data);
  gz::math::Pose3d &Data();
  const gz::math::Pose3d &Data() const;

  inline static ComponentTypeId typeId{0};
};
}  // namespace components
}  // namespace sim
}  // namespace gz
