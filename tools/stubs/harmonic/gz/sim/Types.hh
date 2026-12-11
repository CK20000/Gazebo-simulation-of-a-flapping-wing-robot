// STUB of gz-sim8 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

#include <cstdint>

namespace gz
{
namespace sim
{
using ComponentTypeId = uint64_t;

/// How a component changed during a step: decides how the change travels to the Gazebo window.
enum class ComponentState
{
  NoChange = 0,
  PeriodicChange = 1,
  OneTimeChange = 2
};
}  // namespace sim
}  // namespace gz
