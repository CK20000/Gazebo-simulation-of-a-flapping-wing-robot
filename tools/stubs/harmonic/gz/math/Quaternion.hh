// STUB of gz-math7 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

#include <gz/math/Vector3.hh>

namespace gz
{
namespace math
{
class Quaterniond
{
public:
  Quaterniond() = default;
  Quaterniond(double _w, double _x, double _y, double _z) : w(_w), x(_x), y(_y), z(_z) {}
  /// From Euler angles: roll about x, pitch about y, yaw about z [rad].
  Quaterniond(double _roll, double _pitch, double _yaw);
  double W() const { return w; }
  double X() const { return x; }
  double Y() const { return y; }
  double Z() const { return z; }
  Vector3d RotateVector(const Vector3d &_vec) const;

private:
  double w{1.0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
};
}  // namespace math
}  // namespace gz
