#include "tail_axis_plugin.h"

#include <cmath>
#include <functional>

#include "gazebo_classic_adapters.h"
#include "ornithopter/bird2.hpp"

namespace gazebo
{
void TailAxisPlugin::Load(physics::ModelPtr _model, sdf::ElementPtr _sdf)
{
  this->model_ = _model;
  const AxisSetup setup = this->Setup();

  // ---- controller and servo parameters ------------------------------------------------------------
  ornithopter::TailAxisConfig config = setup.defaults;
  ornithopter::ParamBinder binder;
  ornithopter::describeTailAxisParams(config, binder);
  binder.load(bird2::SdfParamSource(_sdf));
  this->logic_.reset(new ornithopter::TailAxisLogic(setup.axis, config));

  const double publish_rate = _sdf->HasElement("publish_rate") ? _sdf->Get<double>("publish_rate") : 50.0;
  this->publish_period_ = publish_rate > 0.0 ? 1.0 / publish_rate : 0.0;

  // ---- joints and sign conventions from the model description -----------------------------------
  const ornithopter::Bird2Model bird = ornithopter::makeBird2Model();
  const ornithopter::HingeDefinition &left = bird.hinges[ornithopter::kLeftTail];
  const ornithopter::HingeDefinition &right = bird.hinges[ornithopter::kRightTail];
  this->body_ = _model->GetLink(bird2::sdfText(_sdf, "body_link", bird.body_link));
  this->left_joint_ = _model->GetJoint(bird2::sdfText(_sdf, "left_tail_joint", left.joint_name));
  this->right_joint_ = _model->GetJoint(bird2::sdfText(_sdf, "right_tail_joint", right.joint_name));
  this->left_up_sign_ = left.up_sign;
  this->right_up_sign_ = right.up_sign;
  if (!this->body_ || !this->left_joint_ || !this->right_joint_)
  {
    gzerr << "[" << setup.plugin_name << "] body link or tail joints not found; the plugin stays inactive\n";
    return;
  }

  // ---- ROS (callbacks run from OnUpdate through this plugin's own queue) ------------------------
  const std::string model_namespace = bird2::sdfText(_sdf, setup.namespace_element, "bird2");
  bird2::ensureRosIsInitialised();
  this->node_.reset(new ros::NodeHandle(model_namespace));
  this->node_->setCallbackQueue(&this->queue_);
  this->stick_sub_ = this->node_->subscribe(bird2::topicName(model_namespace, setup.stick_topic), 10,
                                            &TailAxisPlugin::OnStick, this);
  this->setpoint_sub_ = this->node_->subscribe(bird2::topicName(model_namespace, setup.setpoint_topic), 10,
                                               &TailAxisPlugin::OnSetpoint, this);
  this->start_sub_ =
      this->node_->subscribe(bird2::topicName(model_namespace, "states"), 10, &TailAxisPlugin::OnStart, this);
  this->deflection_pub_ =
      this->node_->advertise<std_msgs::Float32>(bird2::topicName(model_namespace, setup.deflection_topic), 1);

  this->update_connection_ =
      event::Events::ConnectWorldUpdateBegin(std::bind(&TailAxisPlugin::OnUpdate, this, std::placeholders::_1));

  ROS_INFO("%s loaded for model %s: kp %.2f, tail authority +/-%.2f rad", setup.plugin_name.c_str(),
           _model->GetName().c_str(), config.kp, config.max_deflection);
}

void TailAxisPlugin::Reset()
{
  // World reset: fresh integrator and filters, stick centred.
  if (this->logic_)
  {
    this->logic_->reset();
  }
  this->stick_ = 0.0;
  this->use_setpoint_ = false;
  this->last_publish_time_ = -1.0e9;
}

void TailAxisPlugin::OnStick(const std_msgs::Float32::ConstPtr &_msg)
{
  // Cleaned and clamped inside the logic; no comparison of floats with ==.
  this->stick_ = static_cast<double>(_msg->data);
  this->use_setpoint_ = false;
}

void TailAxisPlugin::OnSetpoint(const std_msgs::Float32::ConstPtr &_msg)
{
  if (std::isfinite(_msg->data))
  {
    this->setpoint_ = static_cast<double>(_msg->data);
    this->use_setpoint_ = true;
  }
}

void TailAxisPlugin::OnStart(const std_msgs::Bool::ConstPtr &_msg)
{
  if (_msg->data)
  {
    this->logic_->reset();  // fresh integrator and filters for the new flight
  }
}

void TailAxisPlugin::OnUpdate(const common::UpdateInfo &_info)
{
  this->queue_.callAvailable(ros::WallDuration());

  ornithopter::TailAxisInput input;
  input.time = _info.simTime.Double();
  input.dt = this->model_->GetWorld()->Physics()->GetMaxStepSize();
  input.body_orientation = bird2::toCore(this->body_->WorldPose().Rot());
  input.body_angular_velocity = bird2::toCore(this->body_->WorldAngularVel());
  input.body_linear_velocity = bird2::toCore(this->body_->WorldLinearVel());  // speed hold of the pitch axis
  input.left_up_angle = this->left_up_sign_ * this->left_joint_->Position(0);
  input.left_up_rate = this->left_up_sign_ * this->left_joint_->GetVelocity(0);
  input.right_up_angle = this->right_up_sign_ * this->right_joint_->Position(0);
  input.right_up_rate = this->right_up_sign_ * this->right_joint_->GetVelocity(0);
  input.stick = this->stick_;
  input.use_setpoint = this->use_setpoint_;
  input.setpoint = this->setpoint_;

  const ornithopter::TailAxisOutput output = this->logic_->update(input);

  // Servo torques on the tail joints.  The pitch and the roll plugin each add their share;
  // joint torques from several plugins add up within one simulation step.
  this->left_joint_->SetForce(0, this->left_up_sign_ * output.left_up_torque);
  this->right_joint_->SetForce(0, this->right_up_sign_ * output.right_up_torque);

  if (bird2::publishDue(input.time, this->publish_period_, this->last_publish_time_))
  {
    std_msgs::Float32 value;
    value.data = static_cast<float>(output.deflection_command);
    this->deflection_pub_.publish(value);
  }
}
}  // namespace gazebo
