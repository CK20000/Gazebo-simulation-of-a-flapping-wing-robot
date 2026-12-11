// Minimal 3-D math for the ornithopter physics library (no external dependencies).
//
// Conventions used everywhere in the library
//   * right-handed frames, SI units, angles in radians
//   * body frame of the bird: x forward, y left, z up (the frame of link "dummy")
//   * world frame: z up
//   * a Quat stored for a link rotates vectors from the link frame into the world frame
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace ornithopter {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kGravity = 9.81;

inline double clampValue(double value, double low, double high) {
  return std::min(std::max(value, low), high);
}

inline double degToRad(double degrees) { return degrees * kPi / 180.0; }
inline double radToDeg(double radians) { return radians * 180.0 / kPi; }

/// Wraps an angle into (-pi, pi].
inline double wrapPi(double angle) {
  double wrapped = std::fmod(angle + kPi, kTwoPi);
  if (wrapped <= 0.0) {
    wrapped += kTwoPi;
  }
  return wrapped - kPi;
}

/// True when |a - b| <= tolerance.  Used instead of == on floating-point commands.
inline bool nearlyEqual(double a, double b, double tolerance = 1e-9) {
  return std::fabs(a - b) <= tolerance;
}

struct Vec3 {
  double x{0.0};
  double y{0.0};
  double z{0.0};

  constexpr Vec3() = default;
  constexpr Vec3(double x_value, double y_value, double z_value) : x(x_value), y(y_value), z(z_value) {}

  Vec3& operator+=(const Vec3& other) {
    x += other.x;
    y += other.y;
    z += other.z;
    return *this;
  }
  Vec3& operator-=(const Vec3& other) {
    x -= other.x;
    y -= other.y;
    z -= other.z;
    return *this;
  }
  Vec3& operator*=(double scale) {
    x *= scale;
    y *= scale;
    z *= scale;
    return *this;
  }

  double squaredNorm() const { return x * x + y * y + z * z; }
  double norm() const { return std::sqrt(squaredNorm()); }
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator-(const Vec3& a) { return {-a.x, -a.y, -a.z}; }
inline Vec3 operator*(const Vec3& a, double scale) { return {a.x * scale, a.y * scale, a.z * scale}; }
inline Vec3 operator*(double scale, const Vec3& a) { return a * scale; }
inline Vec3 operator/(const Vec3& a, double divisor) { return {a.x / divisor, a.y / divisor, a.z / divisor}; }

inline double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

inline Vec3 cross(const Vec3& a, const Vec3& b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

/// Unit vector along v, or `fallback` when v is (numerically) zero.
inline Vec3 normalized(const Vec3& v, const Vec3& fallback = Vec3{}) {
  const double length = v.norm();
  if (length < 1e-12) {
    return fallback;
  }
  return v / length;
}

inline bool isFinite(const Vec3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

/// Row-major 3x3 matrix.
struct Mat3 {
  std::array<double, 9> m{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

  static Mat3 identity() {
    Mat3 result;
    result.m = {{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}};
    return result;
  }
  static Mat3 diagonal(double a, double b, double c) {
    Mat3 result;
    result.m = {{a, 0.0, 0.0, 0.0, b, 0.0, 0.0, 0.0, c}};
    return result;
  }
  /// Symmetric inertia tensor from its six independent components.
  static Mat3 inertia(double ixx, double iyy, double izz, double ixy, double ixz, double iyz) {
    Mat3 result;
    result.m = {{ixx, ixy, ixz, ixy, iyy, iyz, ixz, iyz, izz}};
    return result;
  }

  double& operator()(int row, int column) { return m[static_cast<std::size_t>(row * 3 + column)]; }
  double operator()(int row, int column) const { return m[static_cast<std::size_t>(row * 3 + column)]; }

  Vec3 operator*(const Vec3& v) const {
    return {m[0] * v.x + m[1] * v.y + m[2] * v.z, m[3] * v.x + m[4] * v.y + m[5] * v.z,
            m[6] * v.x + m[7] * v.y + m[8] * v.z};
  }

  Mat3 operator*(const Mat3& other) const {
    Mat3 result;
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column) {
        double sum = 0.0;
        for (int k = 0; k < 3; ++k) {
          sum += (*this)(row, k) * other(k, column);
        }
        result(row, column) = sum;
      }
    }
    return result;
  }

  Mat3 operator+(const Mat3& other) const {
    Mat3 result;
    for (std::size_t i = 0; i < 9; ++i) {
      result.m[i] = m[i] + other.m[i];
    }
    return result;
  }

  Mat3 operator*(double scale) const {
    Mat3 result;
    for (std::size_t i = 0; i < 9; ++i) {
      result.m[i] = m[i] * scale;
    }
    return result;
  }

  Mat3 transposed() const {
    Mat3 result;
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column) {
        result(row, column) = (*this)(column, row);
      }
    }
    return result;
  }
};

/// Unit quaternion (w, x, y, z).  q.rotate(v) takes v from the local frame to the parent/world frame.
struct Quat {
  double w{1.0};
  double x{0.0};
  double y{0.0};
  double z{0.0};

  constexpr Quat() = default;
  constexpr Quat(double w_value, double x_value, double y_value, double z_value)
      : w(w_value), x(x_value), y(y_value), z(z_value) {}

  static Quat identity() { return Quat{}; }

  static Quat fromAxisAngle(const Vec3& axis, double angle) {
    const Vec3 unit = normalized(axis, Vec3{1.0, 0.0, 0.0});
    const double half = 0.5 * angle;
    const double s = std::sin(half);
    return Quat{std::cos(half), unit.x * s, unit.y * s, unit.z * s};
  }

  /// Fixed-axis roll-pitch-yaw as used by SDF/URDF/ROS: R = Rz(yaw) * Ry(pitch) * Rx(roll).
  static Quat fromRpy(double roll, double pitch, double yaw) {
    const double cr = std::cos(0.5 * roll);
    const double sr = std::sin(0.5 * roll);
    const double cp = std::cos(0.5 * pitch);
    const double sp = std::sin(0.5 * pitch);
    const double cy = std::cos(0.5 * yaw);
    const double sy = std::sin(0.5 * yaw);
    return Quat{cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy};
  }

  Quat conjugate() const { return Quat{w, -x, -y, -z}; }

  Quat normalizedQuat() const {
    const double length = std::sqrt(w * w + x * x + y * y + z * z);
    if (length < 1e-12) {
      return Quat{};
    }
    return Quat{w / length, x / length, y / length, z / length};
  }

  Vec3 rotate(const Vec3& v) const {
    const Vec3 u{x, y, z};
    const Vec3 t = cross(u, v) * 2.0;
    return v + t * w + cross(u, t);
  }

  Vec3 inverseRotate(const Vec3& v) const { return conjugate().rotate(v); }

  Mat3 toMatrix() const {
    Mat3 result;
    result(0, 0) = 1.0 - 2.0 * (y * y + z * z);
    result(0, 1) = 2.0 * (x * y - w * z);
    result(0, 2) = 2.0 * (x * z + w * y);
    result(1, 0) = 2.0 * (x * y + w * z);
    result(1, 1) = 1.0 - 2.0 * (x * x + z * z);
    result(1, 2) = 2.0 * (y * z - w * x);
    result(2, 0) = 2.0 * (x * z - w * y);
    result(2, 1) = 2.0 * (y * z + w * x);
    result(2, 2) = 1.0 - 2.0 * (x * x + y * y);
    return result;
  }
};

/// Composition: (a * b).rotate(v) == a.rotate(b.rotate(v)).
inline Quat operator*(const Quat& a, const Quat& b) {
  return Quat{a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
              a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

/// Advances an orientation by a world-frame angular velocity over dt (exact for constant omega).
inline Quat integrateOrientation(const Quat& orientation, const Vec3& angular_velocity_world, double dt) {
  const double angle = angular_velocity_world.norm() * dt;
  if (angle < 1e-14) {
    return orientation;
  }
  return (Quat::fromAxisAngle(angular_velocity_world, angle) * orientation).normalizedQuat();
}

/// Rotation angle of `q` about the unit `axis` (twist part of a swing-twist split), in (-pi, pi].
inline double twistAngleAbout(const Quat& q, const Vec3& axis) {
  const double projection = q.x * axis.x + q.y * axis.y + q.z * axis.z;
  return wrapPi(2.0 * std::atan2(projection, q.w));
}

/// Position and orientation of a frame expressed in its parent frame.
struct Pose {
  Vec3 position{};
  Quat orientation{};

  Vec3 transformPoint(const Vec3& local) const { return position + orientation.rotate(local); }
};

inline Pose operator*(const Pose& parent, const Pose& child) {
  return Pose{parent.position + parent.orientation.rotate(child.position), parent.orientation * child.orientation};
}

/// Attitude of the bird in pilot terms; every sign is spelled out in the name.
struct Attitude {
  double roll_right{0.0};  ///< bank angle, positive = right wing down (rotation about +x forward)
  double pitch_up{0.0};    ///< elevation of the nose above the horizon, positive = nose up
  double heading{0.0};     ///< direction of the nose in the horizontal plane, positive = turned left (about +z)
};

/// Attitude from the body orientation (body x forward, y left, z up; world z up).
inline Attitude attitudeFromOrientation(const Quat& body_to_world) {
  const Vec3 forward = body_to_world.rotate(Vec3{1.0, 0.0, 0.0});
  const Vec3 left = body_to_world.rotate(Vec3{0.0, 1.0, 0.0});
  const Vec3 up = body_to_world.rotate(Vec3{0.0, 0.0, 1.0});
  Attitude attitude;
  attitude.pitch_up = std::asin(clampValue(forward.z, -1.0, 1.0));
  attitude.heading = std::atan2(forward.y, forward.x);
  attitude.roll_right = std::atan2(left.z, up.z);
  return attitude;
}

/// A force with the torque it exerts about a stated reference point, both in world axes.
struct Wrench {
  Vec3 force{};
  Vec3 torque{};

  Wrench& operator+=(const Wrench& other) {
    force += other.force;
    torque += other.torque;
    return *this;
  }
};

/// Re-expresses a wrench about another reference point.
/// `offset_to_new_point` = new_point - old_point (world axes).
inline Wrench shiftWrench(const Wrench& wrench, const Vec3& offset_to_new_point) {
  return Wrench{wrench.force, wrench.torque - cross(offset_to_new_point, wrench.force)};
}

}  // namespace ornithopter
