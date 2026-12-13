#include "lift_drag_plugin.h"

#include <functional>

#include "gazebo_classic_adapters.h"
#include "ornithopter/wingbeat_log.hpp"

namespace gazebo
{
void LiftDragPlugin::Load(physics::ModelPtr _model, sdf::ElementPtr _sdf)
{
  this->model_ = _model;

  // ---- parameters: every tunable of the aerodynamic model can be set in the <plugin> element ----
  ornithopter::AeroConfig config;
  ornithopter::ParamBinder binder;
  ornithopter::describeAeroParams(config, binder);
  binder.load(bird2::SdfParamSource(_sdf));
  this->logic_.reset(new ornithopter::AeroLogic(config));

  const double publish_rate = _sdf->HasElement("publish_rate") ? _sdf->Get<double>("publish_rate") : 50.0;
  this->publish_period_ = publish_rate > 0.0 ? 1.0 / publish_rate : 0.0;

  // ---- links: the body and the four moving surfaces (names from the model description) ----------
  const ornithopter::Bird2Model &bird = this->logic_->model();
  this->body_ = _model->GetLink(bird2::sdfText(_sdf, "body_link", bird.body_link));
  if (!this->body_)
  {
    gzerr << "[lift_drag_plugin] body link not found; the plugin stays inactive\n";
    return;
  }
  for (std::size_t i = 0; i < ornithopter::kSurfaceCount; ++i)
  {
    this->surfaces_[i] = _model->GetLink(bird.hinges[i].link_name);
    if (!this->surfaces_[i])
    {
      gzerr << "[lift_drag_plugin] link [" << bird.hinges[i].link_name << "] not found; the plugin stays inactive\n";
      return;
    }
  }

  // ---- ROS: callbacks are run from OnUpdate (own queue), so no extra thread and no locking ------
  // The element name of the original model file is kept; it holds the topic namespace.
  const std::string model_namespace = bird2::sdfText(_sdf, "namespace_model3", "bird2");
  bird2::ensureRosIsInitialised();
  this->node_.reset(new ros::NodeHandle(model_namespace));
  this->node_->setCallbackQueue(&this->queue_);

  this->start_sub_ =
      this->node_->subscribe(bird2::topicName(model_namespace, "states"), 10, &LiftDragPlugin::OnStart, this);
  this->wingbeat_sub_ = this->node_->subscribe(bird2::topicName(model_namespace, "wingbeat"), 50,
                                               &LiftDragPlugin::OnDriveWingbeat, this);
  this->head_sub_ =
      this->node_->subscribe(bird2::topicName(model_namespace, "head"), 10, &LiftDragPlugin::OnHead, this);
  this->roll_stick_sub_ =
      this->node_->subscribe(bird2::topicName(model_namespace, "direction"), 10, &LiftDragPlugin::OnRollStick, this);

  this->height_pub_ = this->node_->advertise<std_msgs::Float32>(bird2::topicName(model_namespace, "height"), 1);
  this->velocity_pub_ =
      this->node_->advertise<geometry_msgs::Vector3>(bird2::topicName(model_namespace, "velocity"), 1);
  this->acceleration_pub_ =
      this->node_->advertise<geometry_msgs::Vector3>(bird2::topicName(model_namespace, "acceleration"), 1);
  this->moment_pub_ = this->node_->advertise<geometry_msgs::Vector3>(bird2::topicName(model_namespace, "t4"), 1);
  this->attitude_pub_ =
      this->node_->advertise<geometry_msgs::Vector3>(bird2::topicName(model_namespace, "attitude"), 1);
  this->airspeed_pub_ = this->node_->advertise<std_msgs::Float32>(bird2::topicName(model_namespace, "airspeed"), 1);
  this->lift_pub_ = this->node_->advertise<std_msgs::Float32>(bird2::topicName(model_namespace, "lift"), 10);
  this->thrust_pub_ = this->node_->advertise<std_msgs::Float32>(bird2::topicName(model_namespace, "thrust"), 10);

  this->update_connection_ =
      event::Events::ConnectWorldUpdateBegin(std::bind(&LiftDragPlugin::OnUpdate, this, std::placeholders::_1));

  double total_mass = 0.0;
  for (const physics::LinkPtr &link : _model->GetLinks())
  {
    total_mass += link->GetInertial()->Mass();
  }
  ROS_INFO("lift_drag_plugin loaded for model %s: total weight %.3f N, wing area %.4f m^2", _model->GetName().c_str(),
           total_mass * ornithopter::kGravity, bird.wingArea());
}

void LiftDragPlugin::Reset()
{
  // World reset: forget filters, averages and a pending launch.  The CSV file stays open.
  if (this->logic_)
  {
    this->logic_->reset();
  }
  this->start_requested_ = false;
  this->head_stick_ = 0.0;
  this->roll_stick_ = 0.0;
  this->last_publish_time_ = -1.0e9;
}

void LiftDragPlugin::OnHead(const std_msgs::Float32::ConstPtr &_msg)
{
  this->head_stick_ = static_cast<double>(_msg->data);  // cleaned and clamped inside the logic
}

void LiftDragPlugin::OnRollStick(const std_msgs::Float32::ConstPtr &_msg)
{
  this->roll_stick_ = static_cast<double>(_msg->data);
}

void LiftDragPlugin::OnStart(const std_msgs::Bool::ConstPtr &_msg)
{
  if (_msg->data)
  {
    this->start_requested_ = true;
  }
}

void LiftDragPlugin::OnDriveWingbeat(const std_msgs::Float64MultiArray::ConstPtr &_msg)
{
  // Layout written by flapping_controller: index, time_end, period, frequency, motor torque
  // mean / rms / peak, crank torque mean, mechanical power, electrical power.
  if (_msg->data.size() < 10)
  {
    return;
  }
  ornithopter::WingbeatDriveSummary summary;
  summary.index = static_cast<long>(_msg->data[0]);
  summary.time_end = _msg->data[1];
  summary.period = _msg->data[2];
  summary.frequency = _msg->data[3];
  summary.motor_torque_mean = _msg->data[4];
  summary.motor_torque_rms = _msg->data[5];
  summary.motor_torque_peak = _msg->data[6];
  summary.crank_torque_mean = _msg->data[7];
  summary.mechanical_power_mean = _msg->data[8];
  summary.electrical_power_mean = _msg->data[9];

  // Lift and thrust averaged over exactly this wingbeat, written to the CSV together with the motor torque.
  const ornithopter::WingbeatRecord record = this->logic_->recordDriveWingbeat(summary);
  std_msgs::Float32 value;
  value.data = static_cast<float>(record.lift);
  this->lift_pub_.publish(value);
  value.data = static_cast<float>(record.thrust);
  this->thrust_pub_.publish(value);
}

void LiftDragPlugin::OnUpdate(const common::UpdateInfo &_info)
{
  this->queue_.callAvailable(ros::WallDuration());

  ornithopter::AeroInput input;
  input.time = _info.simTime.Double();
  input.dt = this->model_->GetWorld()->Physics()->GetMaxStepSize();

  if (this->start_requested_)
  {
    // The explicit "start" command: place the bird at the start pose, at rest.  The speed is then
    // built up by the launch assist with forces only; nothing else ever sets a pose or a velocity.
    this->model_->SetWorldPose(bird2::toGazebo(this->logic_->startPose()));
    this->model_->ResetPhysicsStates();
    input.start_requested = true;
    this->start_requested_ = false;
  }

  input.body = bird2::linkState(this->body_);
  for (std::size_t i = 0; i < ornithopter::kSurfaceCount; ++i)
  {
    input.surfaces[i] = bird2::linkState(this->surfaces_[i]);
  }
  input.head_stick = this->head_stick_;
  input.roll_stick = this->roll_stick_;

  const ornithopter::AeroOutput output = this->logic_->update(input);

  bird2::applyWrenchAtLinkOrigin(this->body_, output.body);
  for (std::size_t i = 0; i < ornithopter::kSurfaceCount; ++i)
  {
    bird2::applyWrenchAtLinkOrigin(this->surfaces_[i], output.surfaces[i]);
  }
  if (output.launch_active)
  {
    // One acceleration for every link: the launcher pushes the bird as a whole.
    const ignition::math::Vector3d acceleration = bird2::toGazebo(output.launch_acceleration);
    for (const physics::LinkPtr &link : this->model_->GetLinks())
    {
      link->AddForce(acceleration * link->GetInertial()->Mass());
    }
  }

  if (output.wingbeat_completed && !output.wingbeat.has_drive && this->wingbeat_sub_.getNumPublishers() == 0)
  {
    // No flapping_controller is reporting wingbeats: publish the averages detected from the flap angle.
    std_msgs::Float32 value;
    value.data = static_cast<float>(output.wingbeat.lift);
    this->lift_pub_.publish(value);
    value.data = static_cast<float>(output.wingbeat.thrust);
    this->thrust_pub_.publish(value);
  }

  if (bird2::publishDue(input.time, this->publish_period_, this->last_publish_time_))
  {
    this->PublishTelemetry(output);
  }
}

void LiftDragPlugin::PublishTelemetry(const ornithopter::AeroOutput &_output)
{
  std_msgs::Float32 scalar;
  scalar.data = static_cast<float>(_output.height);
  this->height_pub_.publish(scalar);
  scalar.data = static_cast<float>(_output.forces.airspeed);
  this->airspeed_pub_.publish(scalar);

  geometry_msgs::Vector3 vector;
  vector.x = _output.velocity.x;
  vector.y = _output.velocity.y;
  vector.z = _output.velocity.z;
  this->velocity_pub_.publish(vector);

  vector.x = _output.acceleration.x;
  vector.y = _output.acceleration.y;
  vector.z = _output.acceleration.z;
  this->acceleration_pub_.publish(vector);

  vector.x = _output.total_moment_body.x;
  vector.y = _output.total_moment_body.y;
  vector.z = _output.total_moment_body.z;
  this->moment_pub_.publish(vector);

  vector.x = _output.attitude.roll_right;
  vector.y = _output.attitude.pitch_up;
  vector.z = _output.attitude.heading;
  this->attitude_pub_.publish(vector);
}

GZ_REGISTER_MODEL_PLUGIN(LiftDragPlugin)
}  // namespace gazebo
