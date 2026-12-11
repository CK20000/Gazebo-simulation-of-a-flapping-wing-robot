// STUB of gz-msgs10 (see tools/stubs/README.md).
#pragma once

namespace gz
{
namespace msgs
{
class Double_V
{
public:
  int data_size() const;
  double data(int _index) const;
  void add_data(double _value);
};
}  // namespace msgs
}  // namespace gz
