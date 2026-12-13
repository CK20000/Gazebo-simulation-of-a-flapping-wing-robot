// Gazebo Classic model plugin: pitch attitude controller acting through the tail as an elevator.
//
// Topics under /<namespace>/ (default bird2):
//   in   position        std_msgs/Float32  legacy stick -1 .. +1 (+1 = nose up): attitude = trim + stick * range
//   in   pitch_setpoint  std_msgs/Float32  nose-up angle to hold [rad] (replaces the stick until the next stick message)
//   out  elevator        std_msgs/Float32  elevator command, trailing edge up positive [rad]
#ifndef PITCHING_CONTROLLER_H
#define PITCHING_CONTROLLER_H

#include "tail_axis_plugin.h"

namespace gazebo
{
class PitchingController : public TailAxisPlugin
{
protected:
  AxisSetup Setup() const override;
};
}  // namespace gazebo

#endif
