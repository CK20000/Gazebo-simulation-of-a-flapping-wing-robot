// Common part of pitching_controller and rolling_controller (Gazebo Classic, thin wrapper).
//
// Each of the two plugins controls one attitude axis with the tail (ornithopter::TailAxisLogic):
//   pitch: both tail halves together (elevator), feedback = nose-up angle and pitch rate about body y
//   roll:  tail halves in opposite directions,   feedback = bank angle and roll rate about body x
// The tail is a real control surface: the plugins only apply servo torques to the two tail joints;
// the aerodynamic forces of the deflected tail (lift_drag_plugin) turn the bird.  No torque is
// applied to the body and no joint position is ever set.
#ifndef TAIL_AXIS_PLUGIN_H
#define TAIL_AXIS_PLUGIN_H

#include <memory>
#include <string>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>

#include "ornithopter/plugin_logic.hpp"

namespace gazebo
{
class TailAxisPlugin : public ModelPlugin
{
public:
  void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf) override;
  void Reset() override;

protected:
  /// What distinguishes the pitch plugin from the roll plugin.
  struct AxisSetup
  {
    ornithopter::TailAxis axis;
    ornithopter::TailAxisConfig defaults;
    std::string plugin_name;        ///< for log messages
    std::string namespace_element;  ///< SDF element that holds the topic namespace
    std::string stick_topic;        ///< legacy command -1 .. +1
    std::string setpoint_topic;     ///< attitude setpoint [rad]
    std::string deflection_topic;   ///< published tail deflection command [rad]
  };

  virtual AxisSetup Setup() const = 0;

private:
  void OnUpdate(const common::UpdateInfo &_info);
  void OnStick(const std_msgs::Float32::ConstPtr &_msg);
  void OnSetpoint(const std_msgs::Float32::ConstPtr &_msg);
  void OnStart(const std_msgs::Bool::ConstPtr &_msg);

  physics::ModelPtr model_;
  physics::LinkPtr body_;
  physics::JointPtr left_joint_;
  physics::JointPtr right_joint_;
  double left_up_sign_{-1.0};   // joint angle -> "trailing edge up" angle (from the model description)
  double right_up_sign_{-1.0};
  event::ConnectionPtr update_connection_;
  std::unique_ptr<ornithopter::TailAxisLogic> logic_;

  std::unique_ptr<ros::NodeHandle> node_;
  ros::CallbackQueue queue_;
  ros::Subscriber stick_sub_;
  ros::Subscriber setpoint_sub_;
  ros::Subscriber start_sub_;
  ros::Publisher deflection_pub_;

  double stick_{0.0};
  bool use_setpoint_{false};
  double setpoint_{0.0};
  double publish_period_{0.02};
  double last_publish_time_{-1.0e9};
};
}  // namespace gazebo

#endif
