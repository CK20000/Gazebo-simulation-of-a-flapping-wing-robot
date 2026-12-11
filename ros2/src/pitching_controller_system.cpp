// Gazebo Harmonic system: pitch attitude controller acting through the tail as an elevator.
// Port of the Gazebo Classic plugin src/pitching_controller.cpp.
//
// gz-transport topics under /<namespace>/ (default bird2):
//   in   position        gz.msgs.Float  legacy stick -1 .. +1 (+1 = nose up): attitude = trim + stick * range
//   in   pitch_setpoint  gz.msgs.Float  nose-up angle to hold [rad]
//   in   states          gz.msgs.Boolean  true = start: controller reset
//   out  elevator        gz.msgs.Float  elevator command, trailing edge up positive [rad]
#include <gz/plugin/Register.hh>

#include "bird2/tail_axis_system.hh"

namespace bird2_gz
{
class PitchingControllerSystem : public TailAxisSystem
{
protected:
  AxisSetup Setup() const override
  {
    AxisSetup setup;
    setup.axis = ornithopter::TailAxis::kPitch;
    setup.defaults = ornithopter::makePitchConfig();
    setup.system_name = "pitching_controller";
    setup.namespace_element = "namespace_model1";  // element name of the original model file
    setup.stick_topic = "position";
    setup.setpoint_topic = "pitch_setpoint";
    setup.deflection_topic = "elevator";
    return setup;
  }
};
}  // namespace bird2_gz

GZ_ADD_PLUGIN(bird2_gz::PitchingControllerSystem, gz::sim::System, bird2_gz::PitchingControllerSystem::ISystemConfigure,
              bird2_gz::PitchingControllerSystem::ISystemPreUpdate, bird2_gz::PitchingControllerSystem::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(bird2_gz::PitchingControllerSystem, "bird2_gz::PitchingControllerSystem")
