// STUB of sdformat14 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

#include <memory>
#include <string>

namespace sdf
{
class Element
{
public:
  bool HasElement(const std::string &_name) const;
  template <typename T>
  T Get(const std::string &_key = "") const;
};
using ElementPtr = std::shared_ptr<Element>;
}  // namespace sdf
