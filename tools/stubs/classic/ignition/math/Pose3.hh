// STUB of ignition-math6 (see tools/stubs/README.md) - only what the bird2 wrappers use.
#pragma once

#include <ignition/math/Quaternion.hh>
#include <ignition/math/Vector3.hh>

namespace ignition
{
namespace math
{
class Pose3d
{
public:
  Pose3d() = default;
  Pose3d(const Vector3d &_pos, const Quaterniond &_rot) : pos(_pos), rot(_rot) {}
  const Vector3d &Pos() const { return pos; }
  const Quaterniond &Rot() const { return rot; }

private:
  Vector3d pos;
  Quaterniond rot;
};
}  // namespace math
}  // namespace ignition
