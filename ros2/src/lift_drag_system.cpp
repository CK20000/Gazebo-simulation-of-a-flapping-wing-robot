// Gazebo Harmonic system: aerodynamics of the bird (thin wrapper around ornithopter::AeroLogic).
// Port of the Gazebo Classic plugin src/lift_drag_plugin.cpp; the physics is the same library code.
//
// gz-transport topics under /<namespace>/ (default bird2); the ROS 2 side reaches them through
// ros_gz_bridge (ros2/config/bridge.yaml):
//   in   states        gz.msgs.Boolean   true = start: put the bird at the start pose and launch it
//   in   wingbeat      gz.msgs.Double_V  motor data of one wingbeat from the flapping controller
//   in   head          gz.msgs.Float     head command -1 .. +1 (+1 = to the right); needs a steerable head
//   in   direction     gz.msgs.Float     roll stick; with a steerable head it also turns the head
//   out  height        gz.msgs.Float     body height [m]
//   out  velocity      gz.msgs.Vector3d  body velocity, world axes [m/s]
//   out  acceleration  gz.msgs.Vector3d  body acceleration, world axes [m/s^2]
//   out  t4            gz.msgs.Vector3d  aerodynamic moment about the centre of mass, body axes [N m]
//   out  attitude      gz.msgs.Vector3d  x roll (right wing down +), y pitch (nose up +), z heading [rad]
//   out  airspeed      gz.msgs.Float     [m/s]
//   out  lift, thrust  gz.msgs.Float     cycle-averaged over the last wingbeat [N]
#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/float.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

#include "bird2/gz_adapters.hh"
#include "ornithopter/plugin_logic.hpp"

namespace bird2_gz
{
class LiftDragSystem : public gz::sim::System,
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
  void OnStart(const gz::msgs::Boolean &_msg);
  void OnDriveWingbeat(const gz::msgs::Double_V &_msg);
  void OnHead(const gz::msgs::Float &_msg);
  void OnRollStick(const gz::msgs::Float &_msg);
  void PublishTelemetry(const ornithopter::AeroOutput &_output);
  void PublishCycle(double _lift, double _thrust);

  gz::sim::Model model_{gz::sim::kNullEntity};
  gz::sim::Entity body_{gz::sim::kNullEntity};
  std::array<gz::sim::Entity, ornithopter::kSurfaceCount> surfaces_{};
  std::vector<gz::sim::Entity> all_links_;
  ornithopter::AeroConfig config_;
  std::unique_ptr<ornithopter::AeroLogic> logic_;
  bool ready_{false};

  gz::transport::Node node_;
  gz::transport::Node::Publisher height_pub_;
  gz::transport::Node::Publisher velocity_pub_;
  gz::transport::Node::Publisher acceleration_pub_;
  gz::transport::Node::Publisher moment_pub_;
  gz::transport::Node::Publisher attitude_pub_;
  gz::transport::Node::Publisher airspeed_pub_;
  gz::transport::Node::Publisher lift_pub_;
  gz::transport::Node::Publisher thrust_pub_;

  // Written by gz-transport threads, read in PreUpdate.
  std::mutex mutex_;
  bool start_requested_{false};
  double head_stick_{0.0};
  double roll_stick_{0.0};
  std::vector<ornithopter::WingbeatDriveSummary> pending_wingbeats_;
  bool drive_seen_{false};

  double publish_period_{0.02};
  double last_publish_time_{-1.0e9};
};

void LiftDragSystem::Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                               gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager & /*_eventMgr*/)
{
  this->model_ = gz::sim::Model(_entity);
  if (!this->model_.Valid(_ecm))
  {
    gzerr << "[bird2 lift_drag] must be attached to a model; the system stays inactive" << std::endl;
    return;
  }

  // ---- parameters: every tunable of the aerodynamic model can be set in the <plugin> element ----
  ornithopter::ParamBinder binder;
  ornithopter::describeAeroParams(this->config_, binder);
  binder.load(SdfParamSource(_sdf));
  this->logic_ = std::make_unique<ornithopter::AeroLogic>(this->config_);

  const double publish_rate = sdfNumber(_sdf, "publish_rate", 50.0);
  this->publish_period_ = publish_rate > 0.0 ? 1.0 / publish_rate : 0.0;

  // ---- links ---------------------------------------------------------------------------------------
  const ornithopter::Bird2Model &bird = this->logic_->model();
  this->body_ = this->model_.LinkByName(_ecm, sdfText(_sdf, "body_link", bird.body_link));
  if (this->body_ == gz::sim::kNullEntity)
  {
    gzerr << "[bird2 lift_drag] body link not found; the system stays inactive" << std::endl;
    return;
  }
  enableLinkState(_ecm, this->body_);
  for (std::size_t i = 0; i < ornithopter::kSurfaceCount; ++i)
  {
    this->surfaces_[i] = this->model_.LinkByName(_ecm, bird.hinges[i].link_name);
    if (this->surfaces_[i] == gz::sim::kNullEntity)
    {
      gzerr << "[bird2 lift_drag] link [" << bird.hinges[i].link_name << "] not found; the system stays inactive"
            << std::endl;
      return;
    }
    enableLinkState(_ecm, this->surfaces_[i]);
  }
  this->all_links_ = this->model_.Links(_ecm);

  // ---- topics ----------------------------------------------------------------------------------------
  const std::string model_namespace = sdfText(_sdf, "namespace_model3", "bird2");
  this->node_.Subscribe(topicName(model_namespace, "states"), &LiftDragSystem::OnStart, this);
  this->node_.Subscribe(topicName(model_namespace, "wingbeat"), &LiftDragSystem::OnDriveWingbeat, this);
  this->node_.Subscribe(topicName(model_namespace, "head"), &LiftDragSystem::OnHead, this);
  this->node_.Subscribe(topicName(model_namespace, "direction"), &LiftDragSystem::OnRollStick, this);
  this->height_pub_ = this->node_.Advertise<gz::msgs::Float>(topicName(model_namespace, "height"));
  this->velocity_pub_ = this->node_.Advertise<gz::msgs::Vector3d>(topicName(model_namespace, "velocity"));
  this->acceleration_pub_ = this->node_.Advertise<gz::msgs::Vector3d>(topicName(model_namespace, "acceleration"));
  this->moment_pub_ = this->node_.Advertise<gz::msgs::Vector3d>(topicName(model_namespace, "t4"));
  this->attitude_pub_ = this->node_.Advertise<gz::msgs::Vector3d>(topicName(model_namespace, "attitude"));
  this->airspeed_pub_ = this->node_.Advertise<gz::msgs::Float>(topicName(model_namespace, "airspeed"));
  this->lift_pub_ = this->node_.Advertise<gz::msgs::Float>(topicName(model_namespace, "lift"));
  this->thrust_pub_ = this->node_.Advertise<gz::msgs::Float>(topicName(model_namespace, "thrust"));

  this->ready_ = true;
  gzmsg << "[bird2 lift_drag] loaded: wing area " << bird.wingArea() << " m^2, total mass " << bird.totalMass()
        << " kg" << std::endl;
}

void LiftDragSystem::Reset(const gz::sim::UpdateInfo & /*_info*/, gz::sim::EntityComponentManager & /*_ecm*/)
{
  if (!this->ready_)
  {
    return;
  }
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->logic_->reset();  // filters, averages, launch assist; the CSV file stays open
  this->start_requested_ = false;
  this->head_stick_ = 0.0;
  this->roll_stick_ = 0.0;
  this->pending_wingbeats_.clear();
  this->last_publish_time_ = -1.0e9;
}

void LiftDragSystem::OnHead(const gz::msgs::Float &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->head_stick_ = static_cast<double>(_msg.data());  // cleaned and clamped inside the logic
}

void LiftDragSystem::OnRollStick(const gz::msgs::Float &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->roll_stick_ = static_cast<double>(_msg.data());
}

void LiftDragSystem::OnStart(const gz::msgs::Boolean &_msg)
{
  if (_msg.data())
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    this->start_requested_ = true;
  }
}

void LiftDragSystem::OnDriveWingbeat(const gz::msgs::Double_V &_msg)
{
  // Layout written by the flapping controller: index, time_end, period, frequency, motor torque
  // mean / rms / peak, crank torque mean, mechanical power, electrical power.
  if (_msg.data_size() < 10)
  {
    return;
  }
  ornithopter::WingbeatDriveSummary summary;
  summary.index = static_cast<long>(_msg.data(0));
  summary.time_end = _msg.data(1);
  summary.period = _msg.data(2);
  summary.frequency = _msg.data(3);
  summary.motor_torque_mean = _msg.data(4);
  summary.motor_torque_rms = _msg.data(5);
  summary.motor_torque_peak = _msg.data(6);
  summary.crank_torque_mean = _msg.data(7);
  summary.mechanical_power_mean = _msg.data(8);
  summary.electrical_power_mean = _msg.data(9);
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->pending_wingbeats_.push_back(summary);
  this->drive_seen_ = true;
}

void LiftDragSystem::PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm)
{
  if (!this->ready_ || _info.paused)
  {
    return;
  }

  ornithopter::AeroInput input;
  input.time = seconds(_info.simTime);
  input.dt = seconds(_info.dt);

  bool start = false;
  bool drive_seen = false;
  std::vector<ornithopter::WingbeatDriveSummary> wingbeats;
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    start = this->start_requested_;
    this->start_requested_ = false;
    wingbeats.swap(this->pending_wingbeats_);
    drive_seen = this->drive_seen_;
    input.head_stick = this->head_stick_;
    input.roll_stick = this->roll_stick_;
  }

  if (start)
  {
    // The explicit "start" command: place the bird at the start pose.  The speed is then built up
    // by the launch assist with forces only; nothing else ever sets a pose or a velocity.
    this->model_.SetWorldPoseCmd(_ecm, toGz(this->logic_->startPose()));
    input.start_requested = true;
  }

  if (!readLinkState(_ecm, this->body_, input.body))
  {
    return;  // the physics system has not reported velocities yet (very first step)
  }
  for (std::size_t i = 0; i < ornithopter::kSurfaceCount; ++i)
  {
    if (!readLinkState(_ecm, this->surfaces_[i], input.surfaces[i]))
    {
      return;
    }
  }

  const ornithopter::AeroOutput output = this->logic_->update(input);

  applyWrenchAtLinkOrigin(_ecm, this->body_, output.body);
  for (std::size_t i = 0; i < ornithopter::kSurfaceCount; ++i)
  {
    applyWrenchAtLinkOrigin(_ecm, this->surfaces_[i], output.surfaces[i]);
  }
  if (output.launch_active)
  {
    // One acceleration for every link: the launcher pushes the bird as a whole.
    for (const gz::sim::Entity &link : this->all_links_)
    {
      applyAcceleration(_ecm, link, output.launch_acceleration);
    }
  }

  // Motor torque of completed wingbeats joined with lift and thrust over the same wingbeats (CSV row).
  for (const ornithopter::WingbeatDriveSummary &summary : wingbeats)
  {
    const ornithopter::WingbeatRecord record = this->logic_->recordDriveWingbeat(summary);
    this->PublishCycle(record.lift, record.thrust);
  }
  if (output.wingbeat_completed && !drive_seen)
  {
    // No flapping controller is reporting wingbeats: publish the averages detected from the flap angle.
    this->PublishCycle(output.wingbeat.lift, output.wingbeat.thrust);
  }

  if (input.time - this->last_publish_time_ >= this->publish_period_)
  {
    this->last_publish_time_ = input.time;
    this->PublishTelemetry(output);
  }
}

void LiftDragSystem::PublishCycle(double _lift, double _thrust)
{
  gz::msgs::Float value;
  value.set_data(static_cast<float>(_lift));
  this->lift_pub_.Publish(value);
  value.set_data(static_cast<float>(_thrust));
  this->thrust_pub_.Publish(value);
}

void LiftDragSystem::PublishTelemetry(const ornithopter::AeroOutput &_output)
{
  gz::msgs::Float scalar;
  scalar.set_data(static_cast<float>(_output.height));
  this->height_pub_.Publish(scalar);
  scalar.set_data(static_cast<float>(_output.forces.airspeed));
  this->airspeed_pub_.Publish(scalar);

  const auto publish_vector = [](gz::transport::Node::Publisher &publisher, double x, double y, double z) {
    gz::msgs::Vector3d vector;
    vector.set_x(x);
    vector.set_y(y);
    vector.set_z(z);
    publisher.Publish(vector);
  };
  publish_vector(this->velocity_pub_, _output.velocity.x, _output.velocity.y, _output.velocity.z);
  publish_vector(this->acceleration_pub_, _output.acceleration.x, _output.acceleration.y, _output.acceleration.z);
  publish_vector(this->moment_pub_, _output.total_moment_body.x, _output.total_moment_body.y,
                 _output.total_moment_body.z);
  publish_vector(this->attitude_pub_, _output.attitude.roll_right, _output.attitude.pitch_up, _output.attitude.heading);
}
}  // namespace bird2_gz

GZ_ADD_PLUGIN(bird2_gz::LiftDragSystem, gz::sim::System, bird2_gz::LiftDragSystem::ISystemConfigure,
              bird2_gz::LiftDragSystem::ISystemPreUpdate, bird2_gz::LiftDragSystem::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(bird2_gz::LiftDragSystem, "bird2_gz::LiftDragSystem")
