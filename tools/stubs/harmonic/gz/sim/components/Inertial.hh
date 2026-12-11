// STUB of gz-sim8 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

#include <gz/math/Pose3.hh>

namespace gz
{
namespace sim
{
namespace components
{
class Inertial
{
public:
  const gz::math::Inertiald &Data() const;
};
}  // namespace components
}  // namespace sim
}  // namespace gz
