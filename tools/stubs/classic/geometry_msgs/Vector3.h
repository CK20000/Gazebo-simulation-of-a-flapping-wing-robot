// STUB of geometry_msgs (ROS 1; see tools/stubs/README.md).
#pragma once

#include <ros/ros.h>

namespace geometry_msgs
{
struct Vector3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  typedef boost::shared_ptr<Vector3 const> ConstPtr;
};
}  // namespace geometry_msgs
