// STUB of gz-math7 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>

namespace gz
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

class MassMatrix3d
{
public:
  double Mass() const;
};

class Inertiald
{
public:
  const MassMatrix3d &MassMatrix() const;
  const Pose3d &Pose() const;
};
}  // namespace math
}  // namespace gz
