// Gazebo Harmonic system: roll (bank) controller acting through the two tail halves in opposite
// directions.  Port of the Gazebo Classic plugin src/rolling_controller.cpp.
//
// gz-transport topics under /<namespace>/ (default bird2):
//   in   direction          gz.msgs.Float  legacy stick -1 .. +1 (+1 = bank and turn right)
//   in   roll_setpoint      gz.msgs.Float  bank angle to hold, right wing down positive [rad]
//   in   states             gz.msgs.Boolean  true = start: controller reset
//   out  tail_differential  gz.msgs.Float  differential tail command (right half up positive) [rad]
#include <gz/plugin/Register.hh>

#include "bird2/tail_axis_system.hh"

namespace bird2_gz
{
class RollingControllerSystem : public TailAxisSystem
{
protected:
  AxisSetup Setup() const override
  {
    AxisSetup setup;
    setup.axis = ornithopter::TailAxis::kRoll;
    setup.defaults = ornithopter::makeRollConfig();
    setup.system_name = "rolling_controller";
    setup.namespace_element = "namespace_model2";  // element name of the original model file
    setup.stick_topic = "direction";
    setup.setpoint_topic = "roll_setpoint";
    setup.deflection_topic = "tail_differential";
    return setup;
  }
};
}  // namespace bird2_gz

GZ_ADD_PLUGIN(bird2_gz::RollingControllerSystem, gz::sim::System, bird2_gz::RollingControllerSystem::ISystemConfigure,
              bird2_gz::RollingControllerSystem::ISystemPreUpdate, bird2_gz::RollingControllerSystem::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(bird2_gz::RollingControllerSystem, "bird2_gz::RollingControllerSystem")
