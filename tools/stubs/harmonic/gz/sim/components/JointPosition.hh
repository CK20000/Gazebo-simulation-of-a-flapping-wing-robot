// STUB of gz-sim8 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

#include <utility>
#include <vector>

namespace gz
{
namespace sim
{
namespace components
{
/// Stand-in for the Component<std::vector<double>, Tag> instances of gz-sim.
template <int Tag>
class VectorComponentStub
{
public:
  VectorComponentStub() = default;
  explicit VectorComponentStub(std::vector<double> _data) : data(std::move(_data)) {}
  std::vector<double> &Data() { return data; }
  const std::vector<double> &Data() const { return data; }

private:
  std::vector<double> data;
};

using JointPosition = VectorComponentStub<1>;
using JointVelocity = VectorComponentStub<2>;
using JointForceCmd = VectorComponentStub<3>;
}  // namespace components
}  // namespace sim
}  // namespace gz
