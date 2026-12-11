// STUB of gz-math7 (see tools/stubs/README.md) - only what the bird2 systems use.
#pragma once

namespace gz
{
namespace math
{
class Vector3d
{
public:
  Vector3d() = default;
  Vector3d(double _x, double _y, double _z) : x(_x), y(_y), z(_z) {}
  double X() const { return x; }
  double Y() const { return y; }
  double Z() const { return z; }
  Vector3d operator-(const Vector3d &_v) const { return Vector3d(x - _v.x, y - _v.y, z - _v.z); }
  Vector3d operator+(const Vector3d &_v) const { return Vector3d(x + _v.x, y + _v.y, z + _v.z); }
  Vector3d operator*(double _s) const { return Vector3d(x * _s, y * _s, z * _s); }
  Vector3d Cross(const Vector3d &_v) const
  {
    return Vector3d(y * _v.z - z * _v.y, z * _v.x - x * _v.z, x * _v.y - y * _v.x);
  }

private:
  double x{0.0};
  double y{0.0};
  double z{0.0};
};
}  // namespace math
}  // namespace gz
