// Gazebo Classic model plugin: roll (bank) controller acting through the two tail halves in
// opposite directions.
//
// Topics under /<namespace>/ (default bird2):
//   in   direction       std_msgs/Float32  legacy stick -1 .. +1 (+1 = bank and turn right)
//   in   roll_setpoint   std_msgs/Float32  bank angle to hold, right wing down positive [rad]
//   out  tail_differential  std_msgs/Float32  differential tail command (right half up positive) [rad]
#ifndef ROLLING_CONTROLLER_H
#define ROLLING_CONTROLLER_H

#include "tail_axis_plugin.h"

namespace gazebo
{
class RollingController : public TailAxisPlugin
{
protected:
  AxisSetup Setup() const override;
};
}  // namespace gazebo

#endif
