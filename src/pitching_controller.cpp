#include "pitching_controller.h"

namespace gazebo
{
auto PitchingController::Setup() const -> AxisSetup
{
  AxisSetup setup;
  setup.axis = ornithopter::TailAxis::kPitch;
  setup.defaults = ornithopter::makePitchConfig();
  setup.plugin_name = "pitching_controller";
  setup.namespace_element = "namespace_model1";  // element name of the original model file
  setup.stick_topic = "position";
  setup.setpoint_topic = "pitch_setpoint";
  setup.deflection_topic = "elevator";
  return setup;
}

GZ_REGISTER_MODEL_PLUGIN(PitchingController)
}  // namespace gazebo
