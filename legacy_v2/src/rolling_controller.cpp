#include "rolling_controller.h"

namespace gazebo
{
auto RollingController::Setup() const -> AxisSetup
{
  AxisSetup setup;
  setup.axis = ornithopter::TailAxis::kRoll;
  setup.defaults = ornithopter::makeRollConfig();
  setup.plugin_name = "rolling_controller";
  setup.namespace_element = "namespace_model2";  // element name of the original model file
  setup.stick_topic = "direction";
  setup.setpoint_topic = "roll_setpoint";
  setup.deflection_topic = "tail_differential";
  return setup;
}

GZ_REGISTER_MODEL_PLUGIN(RollingController)
}  // namespace gazebo
