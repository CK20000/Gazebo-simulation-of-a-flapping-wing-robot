// Common part of the pitch and roll controller systems (Gazebo Harmonic, thin wrapper around
// ornithopter::TailAxisLogic).  Port of the Gazebo Classic file src/tail_axis_plugin.cpp.
//
//   pitch: both tail halves together (elevator), feedback = nose-up angle and pitch rate about body y
//   roll:  tail halves in opposite directions,   feedback = bank angle and roll rate about body x
// The tail is a real control surface: the systems only add servo torques to the two tail joints;
// the aerodynamic forces of the deflected tail (lift_drag system) turn the bird.  No torque is
// applied to the body and no joint position is ever set.
#ifndef BIRD2_TAIL_AXIS_SYSTEM_HH
#define BIRD2_TAIL_AXIS_SYSTEM_HH

#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/float.pb.h>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

#include "bird2/gz_adapters.hh"
#include "ornithopter/bird2.hpp"
#include "ornithopter/plugin_logic.hpp"

namespace bird2_gz
{
class TailAxisSystem : public gz::sim::System,
                       public gz::sim::ISystemConfigure,
                       public gz::sim::ISystemPreUpdate,
                       public gz::sim::ISystemReset
{
public:
  void Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager &_eventMgr) override;
  void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override;
  void Reset(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override;

protected:
  /// What distinguishes the pitch system from the roll system.
  struct AxisSetup
  {
    ornithopter::TailAxis axis;
    ornithopter::TailAxisConfig defaults;
    std::string system_name;        ///< for log messages
    std::string namespace_element;  ///< SDF element that holds the topic namespace
    std::string stick_topic;        ///< legacy command -1 .. +1
    std::string setpoint_topic;     ///< attitude setpoint [rad]
    std::string deflection_topic;   ///< published tail deflection command [rad]
  };

  virtual AxisSetup Setup() const = 0;

private:
  void OnStick(const gz::msgs::Float &_msg);
  void OnSetpoint(const gz::msgs::Float &_msg);
  void OnStart(const gz::msgs::Boolean &_msg);

  gz::sim::Entity body_{gz::sim::kNullEntity};
  gz::sim::Entity left_joint_{gz::sim::kNullEntity};
  gz::sim::Entity right_joint_{gz::sim::kNullEntity};
  double left_up_sign_{-1.0};   // joint angle -> "trailing edge up" angle (from the model description)
  double right_up_sign_{-1.0};
  ornithopter::TailAxis axis_{ornithopter::TailAxis::kPitch};
  ornithopter::TailAxisConfig config_;
  std::unique_ptr<ornithopter::TailAxisLogic> logic_;
  bool ready_{false};

  gz::transport::Node node_;
  gz::transport::Node::Publisher deflection_pub_;

  // Written by gz-transport threads, read in PreUpdate.
  std::mutex mutex_;
  double stick_{0.0};
  bool use_setpoint_{false};
  double setpoint_{0.0};
  bool start_received_{false};

  double publish_period_{0.02};
  double last_publish_time_{-1.0e9};
};

inline void TailAxisSystem::Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                                      gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager & /*_eventMgr*/)
{
  const AxisSetup setup = this->Setup();
  const gz::sim::Model model(_entity);
  if (!model.Valid(_ecm))
  {
    gzerr << "[bird2 " << setup.system_name << "] must be attached to a model; the system stays inactive"
          << std::endl;
    return;
  }

  // ---- controller and servo parameters ------------------------------------------------------------
  this->axis_ = setup.axis;
  this->config_ = setup.defaults;
  ornithopter::ParamBinder binder;
  ornithopter::describeTailAxisParams(this->config_, binder);
  binder.load(SdfParamSource(_sdf));
  this->logic_ = std::make_unique<ornithopter::TailAxisLogic>(this->axis_, this->config_);

  const double publish_rate = sdfNumber(_sdf, "publish_rate", 50.0);
  this->publish_period_ = publish_rate > 0.0 ? 1.0 / publish_rate : 0.0;

  // ---- joints and sign conventions from the model description -----------------------------------
  const ornithopter::Bird2Model bird = ornithopter::makeBird2Model();
  const ornithopter::HingeDefinition &left = bird.hinges[ornithopter::kLeftTail];
  const ornithopter::HingeDefinition &right = bird.hinges[ornithopter::kRightTail];
  this->body_ = model.LinkByName(_ecm, sdfText(_sdf, "body_link", bird.body_link));
  this->left_joint_ = model.JointByName(_ecm, sdfText(_sdf, "left_tail_joint", left.joint_name));
  this->right_joint_ = model.JointByName(_ecm, sdfText(_sdf, "right_tail_joint", right.joint_name));
  this->left_up_sign_ = left.up_sign;
  this->right_up_sign_ = right.up_sign;
  if (this->body_ == gz::sim::kNullEntity || this->left_joint_ == gz::sim::kNullEntity ||
      this->right_joint_ == gz::sim::kNullEntity)
  {
    gzerr << "[bird2 " << setup.system_name << "] body link or tail joints not found; the system stays inactive"
          << std::endl;
    return;
  }
  enableLinkState(_ecm, this->body_);
  enableJointState(_ecm, this->left_joint_);
  enableJointState(_ecm, this->right_joint_);

  // ---- topics ----------------------------------------------------------------------------------------
  const std::string model_namespace = sdfText(_sdf, setup.namespace_element, "bird2");
  this->node_.Subscribe(topicName(model_namespace, setup.stick_topic), &TailAxisSystem::OnStick, this);
  this->node_.Subscribe(topicName(model_namespace, setup.setpoint_topic), &TailAxisSystem::OnSetpoint, this);
  this->node_.Subscribe(topicName(model_namespace, "states"), &TailAxisSystem::OnStart, this);
  this->deflection_pub_ = this->node_.Advertise<gz::msgs::Float>(topicName(model_namespace, setup.deflection_topic));

  this->ready_ = true;
  gzmsg << "[bird2 " << setup.system_name << "] loaded: kp " << this->config_.kp << ", tail authority +/-"
        << this->config_.max_deflection << " rad" << std::endl;
}

inline void TailAxisSystem::Reset(const gz::sim::UpdateInfo & /*_info*/, gz::sim::EntityComponentManager & /*_ecm*/)
{
  if (!this->ready_)
  {
    return;
  }
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->logic_->reset();
  this->stick_ = 0.0;
  this->use_setpoint_ = false;
  this->start_received_ = false;
  this->last_publish_time_ = -1.0e9;
}

inline void TailAxisSystem::OnStick(const gz::msgs::Float &_msg)
{
  // Cleaned and clamped inside the logic; no comparison of floats with ==.
  std::lock_guard<std::mutex> lock(this->mutex_);
  this->stick_ = static_cast<double>(_msg.data());
  this->use_setpoint_ = false;
}

inline void TailAxisSystem::OnSetpoint(const gz::msgs::Float &_msg)
{
  if (std::isfinite(_msg.data()))
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    this->setpoint_ = static_cast<double>(_msg.data());
    this->use_setpoint_ = true;
  }
}

inline void TailAxisSystem::OnStart(const gz::msgs::Boolean &_msg)
{
  if (_msg.data())
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    this->start_received_ = true;
  }
}

inline void TailAxisSystem::PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm)
{
  if (!this->ready_ || _info.paused)
  {
    return;
  }

  ornithopter::TailAxisInput input;
  input.time = seconds(_info.simTime);
  input.dt = seconds(_info.dt);
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    if (this->start_received_)
    {
      this->logic_->reset();  // fresh integrator and filters for the new flight
      this->start_received_ = false;
    }
    input.stick = this->stick_;
    input.use_setpoint = this->use_setpoint_;
    input.setpoint = this->setpoint_;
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
  input.body_orientation = body.orientation;
  input.body_angular_velocity = body.angular_velocity;
  input.body_linear_velocity = body.linear_velocity;  // speed hold of the pitch axis
  input.left_up_angle = this->left_up_sign_ * left_position;
  input.left_up_rate = this->left_up_sign_ * left_velocity;
  input.right_up_angle = this->right_up_sign_ * right_position;
  input.right_up_rate = this->right_up_sign_ * right_velocity;

  const ornithopter::TailAxisOutput output = this->logic_->update(input);

  // Servo torques on the tail joints.  The pitch and the roll system each add their share.
  addJointTorque(_ecm, this->left_joint_, this->left_up_sign_ * output.left_up_torque);
  addJointTorque(_ecm, this->right_joint_, this->right_up_sign_ * output.right_up_torque);

  if (input.time - this->last_publish_time_ >= this->publish_period_)
  {
    this->last_publish_time_ = input.time;
    gz::msgs::Float value;
    value.set_data(static_cast<float>(output.deflection_command));
    this->deflection_pub_.Publish(value);
  }
}
}  // namespace bird2_gz

#endif
