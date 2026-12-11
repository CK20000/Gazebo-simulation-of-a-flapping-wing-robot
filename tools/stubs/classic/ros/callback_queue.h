// STUB of roscpp (ROS 1 Noetic; see tools/stubs/README.md).
#pragma once

#include <ros/ros.h>

namespace ros
{
class CallbackQueue : public CallbackQueueInterface
{
public:
  void callAvailable(WallDuration _timeout = WallDuration());
};
}  // namespace ros
