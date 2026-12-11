// STUB of gz-sim8 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

#include <string>

namespace gz
{
namespace sim
{
namespace components
{
class Name
{
public:
  Name() = default;
  explicit Name(const std::string &_data);
  const std::string &Data() const;
};
}  // namespace components
}  // namespace sim
}  // namespace gz
