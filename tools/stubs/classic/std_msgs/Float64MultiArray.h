// STUB of std_msgs (ROS 1; see tools/stubs/README.md).
#pragma once

#include <vector>

#include <ros/ros.h>

namespace std_msgs
{
struct Float64MultiArray
{
  std::vector<double> data;
  typedef boost::shared_ptr<Float64MultiArray const> ConstPtr;
};
}  // namespace std_msgs
