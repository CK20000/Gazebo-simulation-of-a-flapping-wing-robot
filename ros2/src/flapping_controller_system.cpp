// Gazebo Harmonic system: flapping drive of the wings (thin wrapper around ornithopter::FlappingLogic).
// Port of the Gazebo Classic plugin src/flapping_controller.cpp; the physics is the same library code.
//
// The wings are driven by motor torque through the crank mechanism: the system adds the pushrod
// torques to the two wing joints (JointForceCmd).  Nothing sets joint positions.
//
// gz-transport topics under /<namespace>/ (default bird2):
//   in   frequency        gz.msgs.Float     manual flapping frequency [Hz], any value 0 .. max
//   in   height_setpoint  gz.msgs.Float     switches to height hold at this height [m]
//   in   position         gz.msgs.Float     pitch stick -1 .. +1 (the pitching controller listens to it
//                                           too): while the height is held, back (+) climbs and forward (-)
//                                           descends; let go, the bird holds the height it has reached
//   in   states           gz.msgs.Boolean   true = start: drive reset; the start height is held until
//                                           a frequency is commanded (see <hold_height_after_start>)
//   out  wing_angle       gz.msgs.Float     mean flap angle of the wings, tip up positive [rad]
//   out  motor_torque     gz.msgs.Float     motor shaft torque [N m]
//   out  flap_frequency   gz.msgs.Float     frequency of the wingbeat just completed [Hz]
//   out  motor_torque_mean gz.msgs.Float    mean motor torque of the wingbeat just completed [N m]
//   out  wingbeat         gz.msgs.Double_V  motor data of each completed wingbeat: index, time_end,
//                                           period, frequency, motor torque mean / rms / peak,
//                                           crank torque mean, mechanical power, electrical power
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/float.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

#include "bird2/gz_adapters.hh"
#include "ornithopter/bird2.hpp"
#include "ornithopter/plugin_logic.hpp"

namespace bird2_gz
{
class FlappingControllerSystem : public gz::sim::System,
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
  void OnFrequency(const gz::msgs::Float &_msg);
  void OnHeightSetpoint(const gz::msgs::Float &_msg);
  void OnPitchStick(const gz::msgs::Float &_msg);
  void OnStart(const gz::msgs::Boolean &_msg);

  gz::sim::Entity body_{gz::sim::kNullEntity};
  gz::sim::Entity left_joint_{gz::sim::kNullEntity};
  gz::sim::Entity right_joint_{gz::sim::kNullEntity};
  double left_up_sign_{-1.0};   // joint angle -> "tip up" angle (from the model description)
  double right_up_sign_{1.0};
  ornithopter::FlappingConfig config_;
  std::unique_ptr<ornithopter::FlappingLogic> logic_;
  bool ready_{false};

  gz::transport::Node node_;
  gz::transport::Node::Publisher wing_angle_pub_;
  gz::transport::Node::Publisher motor_torque_pub_;
  gz::transport::Node::Publisher flap_frequency_pub_;
  gz::transport::Node::Publisher motor_torque_mean_pub_;
  gz::transport::Node::Publisher wingbeat_pub_;

  // Written by gz-transport threads, read in PreUpdate.
  std::mutex mutex_;
  bool frequency_received_{false};
  double frequency_value_{0.0};
  bool height_setpoint_received_{false};
  double height_setpoint_value_{0.0};
  double pitch_stick_value_{0.0};  // stays until the next message, like a stick that is held
  bool start_received_{false};

  ornithopter::FlappingCommandState commands_;  // newest of: frequency, height setpoint, start
  double publish_period_{0.02};
  double last_publish_time_{-1.0e9};
};

void FlappingControllerSystem::Configure(const gz::sim::Entity &_entity,
                                         const std::shared_ptr<const sdf::Element> &_sdf,
                                         gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager & /*_eventMgr*/)
{
  const gz::sim::Model model(_entity);
  if (!model.Valid(_ecm))
  {
    gzerr << "[bird2 flapping_controller] must be attached to a model; the system stays inactive" << std::endl;
    return;
  }

  // ---- parameters of motor, gearbox, crank mechanism and height controller ----------------------
  ornithopter::ParamBinder binder;
  ornithopter::describeFlappingParams(this->config_, binder);
  binder.load(SdfParamSource(_sdf));
  this->logic_ = std::make_unique<ornithopter::FlappingLogic>(this->config_);
  this->commands_ = ornithopter::FlappingCommandState(this->config_.hold_height_after_start);

  const double publish_rate = sdfNumber(_sdf, "publish_rate", 50.0);
  this->publish_period_ = publish_rate > 0.0 ? 1.0 / publish_rate : 0.0;

  // ---- joints and sign conventions from the model description -----------------------------------
  const ornithopter::Bird2Model bird = ornithopter::makeBird2Model();
  const ornithopter::HingeDefinition &left = bird.hinges[ornithopter::kLeftWing];
  const ornithopter::HingeDefinition &right = bird.hinges[ornithopter::kRightWing];
  this->body_ = model.LinkByName(_ecm, sdfText(_sdf, "body_link", bird.body_link));
  this->left_joint_ = model.JointByName(_ecm, sdfText(_sdf, "left_wing_joint", left.joint_name));
  this->right_joint_ = model.JointByName(_ecm, sdfText(_sdf, "right_wing_joint", right.joint_name));
  this->left_up_sign_ = left.up_sign;
  this->right_up_sign_ = right.up_sign;
  if (this->body_ == gz::sim::kNullEntity || this->left_joint_ == gz::sim::kNullEntity ||
      this->right_joint_ == gz::sim::kNullEntity)
  {
    gzerr << "[bird2 flapping_controller] body link or wing joints not found; the system stays inactive" << std::endl;
    return;
  }
  enableLinkState(_ecm, this->body_);
  enableJointState(_ecm, this->left_joint_);
  enableJointState(_ecm, this->right_joint_);

  // ---- topics ----------------------------------------------------------------------------------------
  const std::string model_namespace = sdfText(_sdf, "namespace_model", "bird2");
  this->node_.Subscribe(topicName(model_namespace, "frequency"), &FlappingControllerSystem::OnFrequency, this);
  this->node_.Subscribe(topicName(model_namespace, "height_setpoint"), &FlappingControllerSystem::OnHeightSetpoint,
                        this);
  this->node_.Subscribe(topicName(model_namespace, "position"), &FlappingControllerSystem::OnPitchStick, this);
  this->node_.Subscribe(topicName(model_namespace, "states"), &FlappingControllerSystem::OnStart, this);
  this->wing_angle_pub_ = this->node_.Advertise<gz::msgs::Float>(topicName(model_namespace, "wing_angle"));
  this->motor_torque_pub_ = this->node_.Advertise<gz::msgs::Float>(topicName(model_namespace, "motor_torque"));
  this->flap_frequency_pub_ = this->node_.Advertise<gz::msgs::Float>(topicName(model_namespace, "flap_frequency"));
  this->motor_torque_mean_pub_ =
      this->node_.Advertise<gz::msgs::Float>(topicName(model_namespace, "motor_torque_mean"));
  this->wingbeat_pub_ = this->node_.Advertise<gz::msgs::Double_V>(topicName(model_namespace, "wingbeat"));

  this->ready_ = true;
  gzmsg << "[bird2 flapping_controller] loaded: stroke +/-" << this->logic_->drive().mechanism().amplitude()
        << " rad, gear ratio " << this->config_.drive.motor.gear_ratio << std::endl;
}

void FlappingControllerSystem::Reset(const gz::sim::UpdateInfo & /*_info*/, gz::sim::EntityComponentManager & /*_ecm*/)
{
  if (!this->ready_)
  {
    return;
  }
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->logic_->reset();  // crank stopped, height controller cleared; the CSV files stay open
  this->commands_ = ornithopter::FlappingCommandState(this->config_.hold_height_after_start);
  this->frequency_received_ = false;
  this->height_setpoint_received_ = false;
  this->pitch_stick_value_ = 0.0;
  this->start_received_ = false;
  this->last_publish_time_ = -1.0e9;
}

void FlappingControllerSystem::OnFrequency(const gz::msgs::Float &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->frequency_value_ = static_cast<double>(_msg.data());
  this->frequency_received_ = true;
}

void FlappingControllerSystem::OnHeightSetpoint(const gz::msgs::Float &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->height_setpoint_value_ = static_cast<double>(_msg.data());
  this->height_setpoint_received_ = true;
}

void FlappingControllerSystem::OnPitchStick(const gz::msgs::Float &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->pitch_stick_value_ = static_cast<double>(_msg.data());  // cleaned and clamped inside the logic
}

void FlappingControllerSystem::OnStart(const gz::msgs::Boolean &_msg)
{
  if (_msg.data())
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    this->start_received_ = true;
  }
}

void FlappingControllerSystem::PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm)
{
  if (!this->ready_ || _info.paused)
  {
    return;
  }

  ornithopter::FlappingInput input;
  input.time = seconds(_info.simTime);
  input.dt = seconds(_info.dt);

  // Commands that arrived since the last step (the newest one decides: manual frequency or height hold).
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    if (this->start_received_)
    {
      this->logic_->reset();
      this->commands_.onStart(input.time);
      this->start_received_ = false;
    }
    if (this->frequency_received_)
    {
      this->commands_.onFrequency(this->frequency_value_);
      this->frequency_received_ = false;
    }
    if (this->height_setpoint_received_)
    {
      this->commands_.onHeightSetpoint(this->height_setpoint_value_);
      this->height_setpoint_received_ = false;
    }
    input.climb_stick = this->pitch_stick_value_;
  }

  ornithopter::LinkState body;
  double left_position = 0.0;
  double left_velocity = 0.0;
  double right_position = 0.0;
  double right_velocity = 0.0;
  if (!readLinkState(_ecm, this->body_, body) ||
      !readJointState(_ecm, this->left_joint_, left_position, left_velocity) ||
      !readJointState(_ecm, this->right_joint_, right_position, right_velocity))
  {
    return;  // the physics system has not reported states yet (very first step)
  }

  input.height = body.position.z;
  input.vertical_speed = body.linear_velocity.z;
  input.left.up_angle = this->left_up_sign_ * left_position;
  input.left.up_rate = this->left_up_sign_ * left_velocity;
  input.right.up_angle = this->right_up_sign_ * right_position;
  input.right.up_rate = this->right_up_sign_ * right_velocity;
  this->commands_.apply(input.time, input.height, input);  // manual frequency or height hold

  const ornithopter::FlappingOutput output = this->logic_->update(input);
  this->commands_.onHeightMoved(output.height_setpoint);  // the pitch stick may have moved the height that is held

  // Motor torque reaches the wings through the pushrods: joint torques, never joint positions.
  addJointTorque(_ecm, this->left_joint_, this->left_up_sign_ * output.left_up_torque);
  addJointTorque(_ecm, this->right_joint_, this->right_up_sign_ * output.right_up_torque);

  if (output.wingbeat_completed)
  {
    const ornithopter::WingbeatDriveSummary &beat = output.wingbeat;
    gz::msgs::Double_V summary;
    for (const double value : {static_cast<double>(beat.index), beat.time_end, beat.period, beat.frequency,
                               beat.motor_torque_mean, beat.motor_torque_rms, beat.motor_torque_peak,
                               beat.crank_torque_mean, beat.mechanical_power_mean, beat.electrical_power_mean})
    {
      summary.add_data(value);
    }
    this->wingbeat_pub_.Publish(summary);

    gz::msgs::Float value;
    value.set_data(static_cast<float>(beat.frequency));
    this->flap_frequency_pub_.Publish(value);
    value.set_data(static_cast<float>(beat.motor_torque_mean));
    this->motor_torque_mean_pub_.Publish(value);
  }

  if (input.time - this->last_publish_time_ >= this->publish_period_)
  {
    this->last_publish_time_ = input.time;
    gz::msgs::Float value;
    value.set_data(static_cast<float>(0.5 * (input.left.up_angle + input.right.up_angle)));
    this->wing_angle_pub_.Publish(value);
    value.set_data(static_cast<float>(output.sample.motor_torque));
    this->motor_torque_pub_.Publish(value);
  }
}
}  // namespace bird2_gz

GZ_ADD_PLUGIN(bird2_gz::FlappingControllerSystem, gz::sim::System, bird2_gz::FlappingControllerSystem::ISystemConfigure,
              bird2_gz::FlappingControllerSystem::ISystemPreUpdate, bird2_gz::FlappingControllerSystem::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(bird2_gz::FlappingControllerSystem, "bird2_gz::FlappingControllerSystem")
