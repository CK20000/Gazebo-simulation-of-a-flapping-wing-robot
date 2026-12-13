// Glue between Gazebo Classic 11 / ROS 1 types and the plain C++ physics library.
// Shared by the four model plugins; contains no physics.
#ifndef BIRD2_GAZEBO_CLASSIC_ADAPTERS_H
#define BIRD2_GAZEBO_CLASSIC_ADAPTERS_H

#include <string>

#include <gazebo/physics/physics.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Quaternion.hh>
#include <ignition/math/Vector3.hh>
#include <ros/ros.h>
#include <sdf/sdf.hh>

#include "ornithopter/link_state.hpp"
#include "ornithopter/math.hpp"
#include "ornithopter/params.hpp"

namespace bird2
{
inline ornithopter::Vec3 toCore(const ignition::math::Vector3d &v)
{
  return ornithopter::Vec3{v.X(), v.Y(), v.Z()};
}

inline ornithopter::Quat toCore(const ignition::math::Quaterniond &q)
{
  return ornithopter::Quat{q.W(), q.X(), q.Y(), q.Z()};
}

inline ignition::math::Vector3d toGazebo(const ornithopter::Vec3 &v)
{
  return ignition::math::Vector3d(v.x, v.y, v.z);
}

inline ignition::math::Pose3d toGazebo(const ornithopter::Pose &pose)
{
  return ignition::math::Pose3d(
      toGazebo(pose.position),
      ignition::math::Quaterniond(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z));
}

/// Pose and velocity of a link frame in world axes.
inline ornithopter::LinkState linkState(const gazebo::physics::LinkPtr &link)
{
  const ignition::math::Pose3d pose = link->WorldPose();
  ornithopter::LinkState state;
  state.position = toCore(pose.Pos());
  state.orientation = toCore(pose.Rot());
  state.linear_velocity = toCore(link->WorldLinearVel());    // velocity of the link frame origin
  state.angular_velocity = toCore(link->WorldAngularVel());
  return state;
}

/// Applies a wrench given as "force at the link frame origin + torque about that origin" (world axes).
/// Gazebo's AddForce acts at the centre of mass, so the torque is first re-expressed about it.
inline void applyWrenchAtLinkOrigin(const gazebo::physics::LinkPtr &link, const ornithopter::Wrench &wrench)
{
  const ignition::math::Vector3d origin = link->WorldPose().Pos();
  const ignition::math::Vector3d centre_of_mass = link->WorldCoGPose().Pos();
  const ornithopter::Wrench about_centre = ornithopter::shiftWrench(wrench, toCore(centre_of_mass - origin));
  link->AddForce(toGazebo(about_centre.force));
  link->AddTorque(toGazebo(about_centre.torque));
}

/// Reads plugin parameters from the <plugin> element of the model SDF.
class SdfParamSource : public ornithopter::ParamSource
{
public:
  explicit SdfParamSource(sdf::ElementPtr sdf) : sdf_(sdf) {}

  bool has(const std::string &name) const override { return sdf_->HasElement(name); }
  std::string text(const std::string &name) const override { return sdf_->Get<std::string>(name); }

private:
  sdf::ElementPtr sdf_;
};

/// Text of an optional SDF element, or `fallback`.
inline std::string sdfText(const sdf::ElementPtr &sdf, const std::string &name, const std::string &fallback)
{
  return sdf->HasElement(name) ? sdf->Get<std::string>(name) : fallback;
}

/// "/<namespace>/<name>" - the topic layout of the original package.
inline std::string topicName(const std::string &model_namespace, const std::string &name)
{
  return "/" + model_namespace + "/" + name;
}

/// True when a periodic output is due.  Also true when the simulation time has jumped back
/// (world or time reset), so publishing never stalls.
inline bool publishDue(double time, double period, double &last_time)
{
  if (time < last_time || time - last_time >= period)
  {
    last_time = time;
    return true;
  }
  return false;
}

/// Starts roscpp inside gzserver when nothing else has done so yet.
inline void ensureRosIsInitialised()
{
  if (!ros::isInitialized())
  {
    int argc = 0;
    char **argv = nullptr;
    ros::init(argc, argv, "bird2_gazebo_plugins", ros::init_options::NoSigintHandler);
  }
}
}  // namespace bird2

#endif
