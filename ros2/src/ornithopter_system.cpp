// Gazebo Harmonic system: the whole ornithopter - aerodynamics (with wake and unsteady effects), flapping
// drive (motor, gearbox, crank mechanism, hinge springs, battery) and attitude/height control - for ANY
// airframe described by an airframe.json (docs/airframe_format.md).  One instance per model:
//
//   <plugin filename="ornithopter_system" name="ornithopter_gz::OrnithopterSystem">
//     <airframe>bird3/airframe.json</airframe>  absolute, or relative to a folder in ORNITHOPTER_AIRFRAME_PATH
//                                               or GZ_SIM_RESOURCE_PATH
//     <namespace>bird3</namespace>              topic namespace (default: the airframe name)
//     <publish_rate>50</publish_rate>           telemetry rate [Hz]
//     <set>aero.wake.enabled=false</set>        optional overrides, any number (same syntax as the CLI --set)
//   </plugin>
//
// The model's links and revolute joints must carry the names used in the airframe file (the import tool
// tools/ornithopter_import writes both from the same source).  The physics is the same library code as the
// stand-alone simulator (ornithopter_cli / FlightSim): per step the system reads the link states, calls
// AeroLogic, DriveLogic and ControlLogic and applies the wrenches and joint torques.
//
// gz-transport topics under /<namespace>/ (ROS 2 reaches them through ros_gz_bridge, see the launch file):
//   in   start             gz.msgs.Boolean   true = put the bird at its start pose and launch it
//   in   frequency         gz.msgs.Float     manual flapping frequency [Hz] (ends height hold)
//   in   height_hold       gz.msgs.Boolean   height controller on/off
//   in   height_setpoint   gz.msgs.Float     [m] (switches height hold on)
//   in   sticks            gz.msgs.Vector3d  x roll (+ right wing down), y pitch (+ nose up), z yaw (+ nose left), -1..1
//   out  telemetry/height, airspeed, flap_frequency, electrical_power, current, state_of_charge,
//        wing_angle, lift, thrust (gz.msgs.Float); telemetry/attitude (x roll, y pitch, z heading [rad]),
//        telemetry/velocity and acceleration (world), moment (flight axes), mixer (pitch / roll / yaw
//        demands in radians), motor_torque (N m), frequency_setpoint (Hz), height_setpoint (m),
//        height_hold (bool) and wingbeat (one complete cycle per JSON record, not 50 Hz snapshots).
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <locale>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/float.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/transport/Node.hh>

#include "ornithopter/aero_logic.hpp"
#include "ornithopter/airframe.hpp"
#include "ornithopter/control_logic.hpp"
#include "ornithopter/drive_logic.hpp"
#include "ornithopter_sim/gz_adapters.hh"

namespace ornithopter_gz
{
namespace
{
/// Folders of an environment variable that holds a path list (':' on Linux, ';' on Windows).
std::vector<std::string> pathList(const char *variable)
{
  std::vector<std::string> out;
  const char *value = std::getenv(variable);
  if (value == nullptr)
  {
    return out;
  }
#ifdef _WIN32
  const char separator = ';';
#else
  const char separator = ':';
#endif
  std::stringstream stream(value);
  std::string item;
  while (std::getline(stream, item, separator))
  {
    if (!item.empty())
    {
      out.push_back(item);
    }
  }
  return out;
}

std::string resolveAirframe(const std::string &name)
{
  namespace fs = std::filesystem;
  if (fs::exists(name))
  {
    return name;
  }
  for (const char *variable : {"ORNITHOPTER_AIRFRAME_PATH", "GZ_SIM_RESOURCE_PATH"})
  {
    for (const std::string &folder : pathList(variable))
    {
      const fs::path candidate = fs::path(folder) / name;
      if (fs::exists(candidate))
      {
        return candidate.string();
      }
    }
  }
  return "";
}
}  // namespace

class OrnithopterSystem : public gz::sim::System,
                          public gz::sim::ISystemConfigure,
                          public gz::sim::ISystemPreUpdate,
                          public gz::sim::ISystemReset
{
public:
  void Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager &_eventMgr) override;
  void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override;
  void Reset(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override;

private:
  void ResetDynamics();
  void ClearPilotInputs();  // caller holds mutex_
  void OnStart(const gz::msgs::Boolean &_msg);
  void OnFrequency(const gz::msgs::Float &_msg);
  void OnHeightHold(const gz::msgs::Boolean &_msg);
  void OnHeightSetpoint(const gz::msgs::Float &_msg);
  void OnSticks(const gz::msgs::Vector3d &_msg);
  void Publish(const ornithopter::AeroOutput &_aero, const ornithopter::DriveOutput &_drive,
               const ornithopter::ControlOutput &_control);
  void PublishWingbeat(const ornithopter::WingbeatRecord &_beat);
  gz::sim::Entity JointOfLink(int _link) const;

  ornithopter::Airframe airframe_;
  std::unique_ptr<ornithopter::AeroLogic> aero_;
  std::unique_ptr<ornithopter::DriveLogic> drive_;
  std::unique_ptr<ornithopter::ControlLogic> control_;
  std::unique_ptr<ornithopter::PilotCommandState> pilot_;
  gz::sim::Model model_{gz::sim::kNullEntity};
  std::vector<gz::sim::Entity> links_;   // per airframe link
  std::vector<gz::sim::Entity> joints_;  // per airframe link: the joint that moves it (kNullEntity for the body)
  std::vector<int> dof_link_;            // per joint coordinate: the airframe link it belongs to
  bool ready_{false};
  bool launch_pending_{false};  // simulation thread only, after the pose command

  gz::transport::Node node_;
  std::vector<gz::transport::Node::Publisher> float_pubs_;
  gz::transport::Node::Publisher attitude_pub_;
  gz::transport::Node::Publisher velocity_pub_;
  gz::transport::Node::Publisher acceleration_pub_;
  gz::transport::Node::Publisher moment_pub_;
  gz::transport::Node::Publisher mixer_pub_;
  gz::transport::Node::Publisher hold_pub_;
  gz::transport::Node::Publisher beat_pub_;
  double publish_period_{0.02};
  double last_publish_time_{-1.0e9};
  ornithopter::WingbeatRecord last_wingbeat_{};

  // Written by gz-transport threads, read in PreUpdate.
  std::mutex mutex_;
  bool start_requested_{false};
  bool frequency_pending_{false};
  double frequency_{0.0};
  bool hold_pending_{false};
  bool hold_on_{false};
  bool setpoint_pending_{false};
  double setpoint_{0.0};
  double roll_stick_{0.0};
  double pitch_stick_{0.0};
  double yaw_stick_{0.0};
};

void OrnithopterSystem::Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                                  gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager & /*_eventMgr*/)
{
  this->model_ = gz::sim::Model(_entity);
  if (!this->model_.Valid(_ecm))
  {
    gzerr << "[ornithopter] must be attached to a model; the system stays inactive" << std::endl;
    return;
  }
  const std::string requested = sdfText(_sdf, "airframe", "");
  const std::string path = resolveAirframe(requested);
  if (path.empty())
  {
    gzerr << "[ornithopter] airframe file [" << requested << "] not found (absolute path, or relative to a folder in "
          << "ORNITHOPTER_AIRFRAME_PATH or GZ_SIM_RESOURCE_PATH); the system stays inactive" << std::endl;
    return;
  }
  std::vector<std::string> overrides;
  if (_sdf->HasElement("set"))
  {
    overrides.push_back(_sdf->Get<std::string>("set"));   // one override; more: list them in the airframe file
  }
  try
  {
    this->airframe_ = ornithopter::loadAirframe(path, overrides);
  }
  catch (const std::exception &error)
  {
    gzerr << "[ornithopter] " << path << ": " << error.what() << "; the system stays inactive" << std::endl;
    return;
  }
  for (const std::string &warning : ornithopter::checkAirframe(this->airframe_))
  {
    gzwarn << "[ornithopter] " << warning << std::endl;
  }

  // ---- links and joints by name ------------------------------------------------------------------------
  const std::size_t count = this->airframe_.links.size();
  this->links_.assign(count, gz::sim::kNullEntity);
  this->joints_.assign(count, gz::sim::kNullEntity);
  this->dof_link_.assign(this->airframe_.dofCount(), -1);
  for (std::size_t k = 0; k < count; ++k)
  {
    const ornithopter::AirframeLink &link = this->airframe_.links[k];
    this->links_[k] = this->model_.LinkByName(_ecm, link.name);
    if (this->links_[k] == gz::sim::kNullEntity)
    {
      gzerr << "[ornithopter] the model has no link [" << link.name << "] of the airframe; the system stays inactive"
            << std::endl;
      return;
    }
    enableLinkState(_ecm, this->links_[k]);
    if (link.joint_type == ornithopter::JointType::kRevolute)
    {
      this->joints_[k] = this->model_.JointByName(_ecm, link.joint_name);
      if (this->joints_[k] == gz::sim::kNullEntity)
      {
        gzerr << "[ornithopter] the model has no joint [" << link.joint_name << "] of the airframe; the system stays "
              << "inactive" << std::endl;
        return;
      }
      if (link.dof >= 0 && static_cast<std::size_t>(link.dof) < this->dof_link_.size())
      {
        this->dof_link_[static_cast<std::size_t>(link.dof)] = static_cast<int>(k);
      }
    }
  }

  this->aero_ = std::make_unique<ornithopter::AeroLogic>(this->airframe_);
  this->drive_ = std::make_unique<ornithopter::DriveLogic>(this->airframe_);
  this->control_ = std::make_unique<ornithopter::ControlLogic>(this->airframe_);
  this->pilot_ = std::make_unique<ornithopter::PilotCommandState>(this->airframe_.controller.hold_height_after_start);

  const double publish_rate = sdfNumber(_sdf, "publish_rate", 50.0);
  this->publish_period_ = publish_rate > 0.0 ? 1.0 / publish_rate : 0.0;

  // ---- topics ------------------------------------------------------------------------------------------------
  const std::string ns = sdfText(_sdf, "namespace", this->airframe_.name.empty() ? "ornithopter" : this->airframe_.name);
  this->node_.Subscribe(topicName(ns, "start"), &OrnithopterSystem::OnStart, this);
  this->node_.Subscribe(topicName(ns, "frequency"), &OrnithopterSystem::OnFrequency, this);
  this->node_.Subscribe(topicName(ns, "height_hold"), &OrnithopterSystem::OnHeightHold, this);
  this->node_.Subscribe(topicName(ns, "height_setpoint"), &OrnithopterSystem::OnHeightSetpoint, this);
  this->node_.Subscribe(topicName(ns, "sticks"), &OrnithopterSystem::OnSticks, this);
  for (const char *name : {"height", "airspeed", "flap_frequency", "electrical_power", "current", "state_of_charge",
                           "wing_angle", "lift", "thrust", "motor_torque", "frequency_setpoint", "height_setpoint"})
  {
    this->float_pubs_.push_back(this->node_.Advertise<gz::msgs::Float>(topicName(ns, std::string("telemetry/") + name)));
  }
  this->attitude_pub_ = this->node_.Advertise<gz::msgs::Vector3d>(topicName(ns, "telemetry/attitude"));
  this->velocity_pub_ = this->node_.Advertise<gz::msgs::Vector3d>(topicName(ns, "telemetry/velocity"));
  this->acceleration_pub_ = this->node_.Advertise<gz::msgs::Vector3d>(topicName(ns, "telemetry/acceleration"));
  this->moment_pub_ = this->node_.Advertise<gz::msgs::Vector3d>(topicName(ns, "telemetry/moment"));
  this->mixer_pub_ = this->node_.Advertise<gz::msgs::Vector3d>(topicName(ns, "telemetry/mixer"));
  this->hold_pub_ = this->node_.Advertise<gz::msgs::Boolean>(topicName(ns, "telemetry/height_hold"));
  this->beat_pub_ = this->node_.Advertise<gz::msgs::StringMsg>(topicName(ns, "telemetry/wingbeat"));

  gzmsg << "[ornithopter] " << this->airframe_.name << " from " << path << ": " << count << " links, "
        << this->airframe_.surfaces.size() << " surfaces, " << this->airframe_.drive.joints.size() << " driven joints, "
        << this->airframe_.controls.size() << " controls; topics under /" << ns << "/" << std::endl;
  this->ready_ = true;
}

gz::sim::Entity OrnithopterSystem::JointOfLink(int _link) const
{
  if (_link < 0 || static_cast<std::size_t>(_link) >= this->joints_.size())
  {
    return gz::sim::kNullEntity;
  }
  return this->joints_[static_cast<std::size_t>(_link)];
}

void OrnithopterSystem::PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm)
{
  if (!this->ready_ || _info.paused)
  {
    return;
  }
  const double dt = seconds(_info.dt);
  if (dt <= 0.0)
  {
    return;
  }
  const double time = seconds(_info.simTime);

  bool reset_pose = false;
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    reset_pose = this->start_requested_;
    this->start_requested_ = false;
  }
  if (reset_pose)
  {
    // Match FlightSim::start: the body and every joint start from rest. Pose and
    // velocity commands are consumed by Physics *after* PreUpdate. In particular,
    // do not feed the old ground-contact state to the new filters or launcher.
    this->ResetDynamics();
    const auto pose = this->aero_->startPose();
    this->model_.SetWorldPoseCmd(_ecm, toGz(pose));
    const gz::sim::Link body(this->links_.front());
    body.SetLinearVelocity(_ecm, gz::math::Vector3d::Zero);
    body.SetAngularVelocity(_ecm, gz::math::Vector3d::Zero);
    for (const auto entity : this->joints_)
    {
      if (entity != gz::sim::kNullEntity)
      {
        gz::sim::Joint joint(entity);
        joint.ResetPosition(_ecm, {0.0});
        joint.ResetVelocity(_ecm, {0.0});
      }
    }
    if (this->airframe_.controller.hold_height_after_start)
    {
      this->pilot_->onHeightSetpoint(pose.position.z);
    }
    this->launch_pending_ = true;
    return;
  }

  if (this->launch_pending_)
  {
    // Unlike a world pose command, a Link velocity command persists. Release
    // both components before applying forces, or DART keeps imposing rest.
    _ecm.RemoveComponent<gz::sim::components::LinearVelocityCmd>(this->links_.front());
    _ecm.RemoveComponent<gz::sim::components::AngularVelocityCmd>(this->links_.front());
  }

  std::vector<ornithopter::LinkState> states(this->links_.size());
  for (std::size_t k = 0; k < this->links_.size(); ++k)
  {
    if (!readLinkState(_ecm, this->links_[k], states[k]))
    {
      return;  // the physics system has not written the velocities yet (first step)
    }
  }

  // ---- commands from the transport threads ---------------------------------------------------------------
  double roll_stick = 0.0;
  double pitch_stick = 0.0;
  double yaw_stick = 0.0;
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    if (this->frequency_pending_)
    {
      this->pilot_->onFrequency(this->frequency_);
      this->frequency_pending_ = false;
    }
    if (this->setpoint_pending_)
    {
      this->pilot_->onHeightSetpoint(this->setpoint_);
      this->setpoint_pending_ = false;
    }
    if (this->hold_pending_)
    {
      if (this->hold_on_)
      {
        this->pilot_->onHeightSetpoint(states[0].position.z);
      }
      else
      {
        this->pilot_->onFrequency(this->frequency_);
      }
      this->hold_pending_ = false;
    }
    roll_stick = this->roll_stick_;
    pitch_stick = this->pitch_stick_;
    yaw_stick = this->yaw_stick_;
  }

  // ---- aerodynamics: forces on every link, joint angles from the link poses -------------------------------
  ornithopter::AeroInput aero_input;
  aero_input.time = time;
  aero_input.dt = dt;
  aero_input.links = states;
  aero_input.start_requested = this->launch_pending_;
  this->launch_pending_ = false;
  aero_input.roll_stick = roll_stick;
  const ornithopter::AeroOutput aero = this->aero_->update(aero_input);
  for (std::size_t k = 0; k < this->links_.size() && k < aero.links.size(); ++k)
  {
    applyWrenchAtLinkOrigin(_ecm, this->links_[k], aero.links[k]);
    if (aero.launch_active)
    {
      applyAcceleration(_ecm, this->links_[k], aero.launch_acceleration);
    }
  }

  // ---- passive joint springs of the airframe ----------------------------------------------------------------
  const std::vector<double> springs = ornithopter::passiveJointTorques(this->airframe_, aero.joint_angle);
  for (std::size_t dof = 0; dof < springs.size() && dof < this->dof_link_.size(); ++dof)
  {
    addJointTorque(_ecm, this->JointOfLink(this->dof_link_[dof]), springs[dof]);
  }

  // ---- flapping drive and height controller -----------------------------------------------------------------
  ornithopter::DriveOutput drive;
  if (this->drive_->present())
  {
    ornithopter::DriveInput drive_input;
    drive_input.time = time;
    drive_input.dt = dt;
    drive_input.height = states[0].position.z;
    drive_input.vertical_speed = states[0].linear_velocity.z;
    drive_input.joint_angle = aero.joint_angle;
    drive_input.joint_rate = aero.joint_rate;
    drive_input.climb_stick = pitch_stick;
    this->pilot_->apply(time, drive_input.height, drive_input);
    drive = this->drive_->update(drive_input);
    this->pilot_->onHeightMoved(drive.height_setpoint);
    for (std::size_t i = 0; i < this->airframe_.drive.joints.size() && i < drive.joint_torque.size(); ++i)
    {
      addJointTorque(_ecm, this->JointOfLink(this->airframe_.drive.joints[i].link), drive.joint_torque[i]);
    }
    if (drive.wingbeat_completed)
    {
      this->last_wingbeat_ = this->aero_->recordDriveWingbeat(drive.wingbeat);
      if (this->publish_period_ > 0.0)
      {
        this->PublishWingbeat(this->last_wingbeat_);
      }
    }
  }

  // ---- attitude control: servo torques on the control surfaces ---------------------------------------------
  ornithopter::ControlInput control_input;
  control_input.time = time;
  control_input.dt = dt;
  control_input.body_orientation = states[0].orientation;
  control_input.body_angular_velocity = states[0].angular_velocity;
  control_input.body_linear_velocity = states[0].linear_velocity;
  control_input.air_velocity = aero.air_velocity;
  control_input.joint_angle = aero.joint_angle;
  control_input.joint_rate = aero.joint_rate;
  control_input.pitch_stick = this->pilot_->heightHold() ? 0.0 : pitch_stick;
  control_input.roll_stick = roll_stick;
  control_input.yaw_stick = yaw_stick;
  const ornithopter::ControlOutput control = this->control_->update(control_input);
  for (std::size_t k = 0; k < this->airframe_.controls.size() && k < control.joint_torque.size(); ++k)
  {
    addJointTorque(_ecm, this->JointOfLink(this->airframe_.controls[k].link), control.joint_torque[k]);
  }

  if (this->publish_period_ > 0.0 && time - this->last_publish_time_ >= this->publish_period_)
  {
    this->last_publish_time_ = time;
    this->Publish(aero, drive, control);
  }
}

// The bridge in Jazzy supports StringMsg, but not a variable-length array of doubles.
// Keep each cycle atomic: its means cannot be reconstructed from the instantaneous 50 Hz crank speed.
void OrnithopterSystem::PublishWingbeat(const ornithopter::WingbeatRecord &beat)
{
  std::ostringstream data;
  data.imbue(std::locale::classic());
  data << std::setprecision(12) << "{\"time_s\":" << beat.time_end << ",\"frequency_hz\":" << beat.frequency
       << ",\"lift_N\":" << beat.lift << ",\"thrust_N\":" << beat.thrust
       << ",\"motor_torque_Nm\":" << beat.motor_torque_mean << ",\"electrical_power_W\":" << beat.electrical_power_mean
       << '}';
  gz::msgs::StringMsg message;
  message.set_data(data.str());
  this->beat_pub_.Publish(message);
}

void OrnithopterSystem::Publish(const ornithopter::AeroOutput &_aero, const ornithopter::DriveOutput &_drive,
                                  const ornithopter::ControlOutput &_control)
{
  const double values[] = {_aero.height,
                           _aero.forces.airspeed,
                           _drive.sample.crank_speed / ornithopter::kTwoPi,
                           _drive.sample.electrical_power,
                           _drive.sample.current,
                           _drive.sample.state_of_charge,
                           _aero.mean_flap_angle,
                           this->last_wingbeat_.lift,
                           this->last_wingbeat_.thrust,
                           _drive.sample.motor_torque,
                           _drive.frequency_setpoint,
                           _drive.height_setpoint};
  for (std::size_t k = 0; k < this->float_pubs_.size(); ++k)
  {
    gz::msgs::Float message;
    message.set_data(static_cast<float>(values[k]));
    this->float_pubs_[k].Publish(message);
  }
  const auto vector = [](double x, double y, double z) {
    gz::msgs::Vector3d value;
    value.set_x(x);
    value.set_y(y);
    value.set_z(z);
    return value;
  };
  this->attitude_pub_.Publish(vector(_aero.attitude.roll_right, _aero.attitude.pitch_up, _aero.attitude.heading));
  this->velocity_pub_.Publish(vector(_aero.velocity.x, _aero.velocity.y, _aero.velocity.z));
  this->acceleration_pub_.Publish(vector(_aero.acceleration.x, _aero.acceleration.y, _aero.acceleration.z));
  const auto &moment = _aero.total_moment_body;
  this->moment_pub_.Publish(vector(moment.x, moment.y, moment.z));
  this->mixer_pub_.Publish(vector(_control.pitch.command, _control.roll.command, _control.yaw.command));
  gz::msgs::Boolean hold;
  hold.set_data(this->pilot_->heightHold());
  this->hold_pub_.Publish(hold);
}

void OrnithopterSystem::Reset(const gz::sim::UpdateInfo & /*_info*/, gz::sim::EntityComponentManager & /*_ecm*/)
{
  if (!this->ready_)
  {
    return;
  }
  this->ResetDynamics();
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->start_requested_ = false;
  this->ClearPilotInputs();
}

void OrnithopterSystem::ResetDynamics()
{
  this->aero_->reset();
  this->drive_->reset();
  this->control_->reset();
  this->pilot_ = std::make_unique<ornithopter::PilotCommandState>(this->airframe_.controller.hold_height_after_start);
  this->last_publish_time_ = -1.0e9;
  this->last_wingbeat_ = {};
  this->launch_pending_ = false;
}

void OrnithopterSystem::ClearPilotInputs()
{
  this->frequency_pending_ = false;
  this->frequency_ = 0.0;
  this->hold_pending_ = false;
  this->setpoint_pending_ = false;
  this->roll_stick_ = 0.0;
  this->pitch_stick_ = 0.0;
  this->yaw_stick_ = 0.0;
}

void OrnithopterSystem::OnStart(const gz::msgs::Boolean &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  if (_msg.data())
  {
    // Discard pre-launch commands, but preserve commands sent *after* start.
    this->ClearPilotInputs();
    this->start_requested_ = true;
  }
}

void OrnithopterSystem::OnFrequency(const gz::msgs::Float &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->frequency_ = std::max(0.0, static_cast<double>(_msg.data()));
  this->frequency_pending_ = true;
}

void OrnithopterSystem::OnHeightHold(const gz::msgs::Boolean &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->hold_on_ = _msg.data();
  this->hold_pending_ = true;
}

void OrnithopterSystem::OnHeightSetpoint(const gz::msgs::Float &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->setpoint_ = static_cast<double>(_msg.data());
  this->setpoint_pending_ = true;
}

void OrnithopterSystem::OnSticks(const gz::msgs::Vector3d &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->roll_stick_ = std::clamp(_msg.x(), -1.0, 1.0);
  this->pitch_stick_ = std::clamp(_msg.y(), -1.0, 1.0);
  this->yaw_stick_ = std::clamp(_msg.z(), -1.0, 1.0);
}
}  // namespace ornithopter_gz

GZ_ADD_PLUGIN(ornithopter_gz::OrnithopterSystem, gz::sim::System, ornithopter_gz::OrnithopterSystem::ISystemConfigure,
              ornithopter_gz::OrnithopterSystem::ISystemPreUpdate, ornithopter_gz::OrnithopterSystem::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(ornithopter_gz::OrnithopterSystem, "ornithopter_gz::OrnithopterSystem")
