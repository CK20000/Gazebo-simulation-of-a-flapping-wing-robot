#include "flapping_controller.h"

#include <cmath>
#include <functional>

#include "gazebo_classic_adapters.h"
#include "ornithopter/bird2.hpp"

namespace gazebo
{
void FlappingController::Load(physics::ModelPtr _model, sdf::ElementPtr _sdf)
{
  this->model_ = _model;

  // ---- parameters of motor, gearbox, crank mechanism and height controller ----------------------
  ornithopter::FlappingConfig config;
  ornithopter::ParamBinder binder;
  ornithopter::describeFlappingParams(config, binder);
  binder.load(bird2::SdfParamSource(_sdf));
  this->logic_.reset(new ornithopter::FlappingLogic(config));
  this->commands_ = ornithopter::FlappingCommandState(config.hold_height_after_start);

  const double publish_rate = _sdf->HasElement("publish_rate") ? _sdf->Get<double>("publish_rate") : 50.0;
  this->publish_period_ = publish_rate > 0.0 ? 1.0 / publish_rate : 0.0;

  // ---- joints and sign conventions from the model description -----------------------------------
  const ornithopter::Bird2Model bird = ornithopter::makeBird2Model();
  const ornithopter::HingeDefinition &left = bird.hinges[ornithopter::kLeftWing];
  const ornithopter::HingeDefinition &right = bird.hinges[ornithopter::kRightWing];
  this->body_ = _model->GetLink(bird2::sdfText(_sdf, "body_link", bird.body_link));
  this->left_joint_ = _model->GetJoint(bird2::sdfText(_sdf, "left_wing_joint", left.joint_name));
  this->right_joint_ = _model->GetJoint(bird2::sdfText(_sdf, "right_wing_joint", right.joint_name));
  this->left_up_sign_ = left.up_sign;
  this->right_up_sign_ = right.up_sign;
  if (!this->body_ || !this->left_joint_ || !this->right_joint_)
  {
    gzerr << "[flapping_controller] body link or wing joints not found; the plugin stays inactive\n";
    return;
  }

  // ---- ROS (callbacks run from OnUpdate through this plugin's own queue) ------------------------
  const std::string model_namespace = bird2::sdfText(_sdf, "namespace_model", "bird2");
  bird2::ensureRosIsInitialised();
  this->node_.reset(new ros::NodeHandle(model_namespace));
  this->node_->setCallbackQueue(&this->queue_);

  this->frequency_sub_ = this->node_->subscribe(bird2::topicName(model_namespace, "frequency"), 10,
                                                &FlappingController::OnFrequency, this);
  this->height_setpoint_sub_ = this->node_->subscribe(bird2::topicName(model_namespace, "height_setpoint"), 10,
                                                      &FlappingController::OnHeightSetpoint, this);
  this->pitch_stick_sub_ =
      this->node_->subscribe(bird2::topicName(model_namespace, "position"), 10, &FlappingController::OnPitchStick, this);
  this->start_sub_ =
      this->node_->subscribe(bird2::topicName(model_namespace, "states"), 10, &FlappingController::OnStart, this);
  this->wing_angle_pub_ = this->node_->advertise<std_msgs::Float32>(bird2::topicName(model_namespace, "wing_angle"), 1);
  this->motor_torque_pub_ =
      this->node_->advertise<std_msgs::Float32>(bird2::topicName(model_namespace, "motor_torque"), 1);
  this->flap_frequency_pub_ =
      this->node_->advertise<std_msgs::Float32>(bird2::topicName(model_namespace, "flap_frequency"), 10);
  this->motor_torque_mean_pub_ =
      this->node_->advertise<std_msgs::Float32>(bird2::topicName(model_namespace, "motor_torque_mean"), 10);
  this->wingbeat_pub_ =
      this->node_->advertise<std_msgs::Float64MultiArray>(bird2::topicName(model_namespace, "wingbeat"), 50);

  this->update_connection_ =
      event::Events::ConnectWorldUpdateBegin(std::bind(&FlappingController::OnUpdate, this, std::placeholders::_1));

  ROS_INFO("flapping_controller loaded for model %s: stroke +/-%.3f rad, gear ratio %.1f", _model->GetName().c_str(),
           this->logic_->drive().mechanism().amplitude(), config.drive.motor.gear_ratio);
}

void FlappingController::Reset()
{
  // World reset: stop the crank and forget the commands (the CSV files stay open).
  if (this->logic_)
  {
    this->logic_->reset();
    this->commands_ = ornithopter::FlappingCommandState(this->logic_->config().hold_height_after_start);
  }
  this->pitch_stick_ = 0.0;
  this->last_publish_time_ = -1.0e9;
}

void FlappingController::OnFrequency(const std_msgs::Float32::ConstPtr &_msg)
{
  // Any frequency is accepted (fractions included); the drive clamps it to 0 .. max_frequency.
  this->commands_.onFrequency(static_cast<double>(_msg->data));
}

void FlappingController::OnHeightSetpoint(const std_msgs::Float32::ConstPtr &_msg)
{
  this->commands_.onHeightSetpoint(static_cast<double>(_msg->data));
}

void FlappingController::OnPitchStick(const std_msgs::Float32::ConstPtr &_msg)
{
  this->pitch_stick_ = static_cast<double>(_msg->data);  // cleaned and clamped inside the logic
}

void FlappingController::OnStart(const std_msgs::Bool::ConstPtr &_msg)
{
  if (_msg->data)
  {
    this->logic_->reset();
    this->commands_.onStart(this->sim_time_);
  }
}

void FlappingController::OnUpdate(const common::UpdateInfo &_info)
{
  this->sim_time_ = _info.simTime.Double();
  this->queue_.callAvailable(ros::WallDuration());

  ornithopter::FlappingInput input;
  input.time = this->sim_time_;
  input.dt = this->model_->GetWorld()->Physics()->GetMaxStepSize();
  input.height = this->body_->WorldPose().Pos().Z();
  input.vertical_speed = this->body_->WorldLinearVel().Z();
  input.left.up_angle = this->left_up_sign_ * this->left_joint_->Position(0);
  input.left.up_rate = this->left_up_sign_ * this->left_joint_->GetVelocity(0);
  input.right.up_angle = this->right_up_sign_ * this->right_joint_->Position(0);
  input.right.up_rate = this->right_up_sign_ * this->right_joint_->GetVelocity(0);
  this->commands_.apply(input.time, input.height, input);  // manual frequency or height hold
  input.climb_stick = this->pitch_stick_;                  // with height hold: climb and descent

  const ornithopter::FlappingOutput output = this->logic_->update(input);
  this->commands_.onHeightMoved(output.height_setpoint);  // the pitch stick may have moved the height that is held

  // Motor torque reaches the wings through the pushrods: joint torques, never joint positions.
  this->left_joint_->SetForce(0, this->left_up_sign_ * output.left_up_torque);
  this->right_joint_->SetForce(0, this->right_up_sign_ * output.right_up_torque);

  if (output.wingbeat_completed)
  {
    const ornithopter::WingbeatDriveSummary &beat = output.wingbeat;
    std_msgs::Float64MultiArray summary;
    summary.data = {static_cast<double>(beat.index), beat.time_end, beat.period, beat.frequency,
                    beat.motor_torque_mean, beat.motor_torque_rms, beat.motor_torque_peak, beat.crank_torque_mean,
                    beat.mechanical_power_mean, beat.electrical_power_mean};
    this->wingbeat_pub_.publish(summary);

    std_msgs::Float32 frequency;
    frequency.data = static_cast<float>(beat.frequency);
    this->flap_frequency_pub_.publish(frequency);
    std_msgs::Float32 torque;
    torque.data = static_cast<float>(beat.motor_torque_mean);
    this->motor_torque_mean_pub_.publish(torque);
  }

  if (bird2::publishDue(input.time, this->publish_period_, this->last_publish_time_))
  {
    std_msgs::Float32 value;
    value.data = static_cast<float>(0.5 * (input.left.up_angle + input.right.up_angle));
    this->wing_angle_pub_.publish(value);
    value.data = static_cast<float>(output.sample.motor_torque);
    this->motor_torque_pub_.publish(value);
  }
}

GZ_REGISTER_MODEL_PLUGIN(FlappingController)
}  // namespace gazebo
