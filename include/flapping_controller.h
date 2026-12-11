// Gazebo Classic model plugin: flapping drive of the wings (thin wrapper).
//
// The wings are driven by motor torque through the crank mechanism (ornithopter::FlappingLogic);
// the plugin applies the pushrod torques to the two wing joints.  Nothing sets joint positions.
//
// Topics under /<namespace>/ (default bird2):
//   in   frequency         std_msgs/Float32  manual flapping frequency [Hz], any value 0 .. max
//   in   height_setpoint   std_msgs/Float32  switches to height hold at this height [m]
//                                            (a later message on "frequency" switches back to manual)
//   in   position          std_msgs/Float32  pitch stick -1 .. +1 (the pitching controller listens to it
//                                            too): while the height is held, back (+) climbs and forward (-)
//                                            descends; let go, the bird holds the height it has reached
//   in   states            std_msgs/Bool     true = start: the drive is reset and, unless switched off with
//                                            <hold_height_after_start>, the start height is held until a
//                                            frequency is commanded
//   out  wing_angle        std_msgs/Float32  mean flap angle of the wings, tip up positive [rad]
//   out  motor_torque      std_msgs/Float32  motor shaft torque [N m]
//   out  flap_frequency    std_msgs/Float32  frequency of the wingbeat just completed [Hz]
//   out  motor_torque_mean std_msgs/Float32  mean motor torque of the wingbeat just completed [N m]
//   out  wingbeat          std_msgs/Float64MultiArray  motor data of each completed wingbeat:
//                          index, time_end, period, frequency, motor torque mean / rms / peak,
//                          crank torque mean, mechanical power, electrical power
#ifndef FLAPPING_CONTROLLER_HH
#define FLAPPING_CONTROLLER_HH

#include <memory>
#include <string>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Float64MultiArray.h>

#include "ornithopter/plugin_logic.hpp"

namespace gazebo
{
class FlappingController : public ModelPlugin
{
public:
  FlappingController() = default;
  ~FlappingController() override = default;

  void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf) override;
  void Reset() override;

private:
  void OnUpdate(const common::UpdateInfo &_info);
  void OnFrequency(const std_msgs::Float32::ConstPtr &_msg);
  void OnHeightSetpoint(const std_msgs::Float32::ConstPtr &_msg);
  void OnPitchStick(const std_msgs::Float32::ConstPtr &_msg);
  void OnStart(const std_msgs::Bool::ConstPtr &_msg);

  physics::ModelPtr model_;
  physics::LinkPtr body_;
  physics::JointPtr left_joint_;
  physics::JointPtr right_joint_;
  double left_up_sign_{-1.0};   // joint angle -> "tip up" angle (from the model description)
  double right_up_sign_{1.0};
  event::ConnectionPtr update_connection_;
  std::unique_ptr<ornithopter::FlappingLogic> logic_;

  std::unique_ptr<ros::NodeHandle> node_;
  ros::CallbackQueue queue_;
  ros::Subscriber frequency_sub_;
  ros::Subscriber height_setpoint_sub_;
  ros::Subscriber pitch_stick_sub_;
  ros::Subscriber start_sub_;
  ros::Publisher wing_angle_pub_;
  ros::Publisher motor_torque_pub_;
  ros::Publisher flap_frequency_pub_;
  ros::Publisher motor_torque_mean_pub_;
  ros::Publisher wingbeat_pub_;

  ornithopter::FlappingCommandState commands_;  // newest of: frequency, height setpoint, start
  double pitch_stick_{0.0};  // stays until the next message, like a stick that is held
  double sim_time_{0.0};
  double publish_period_{0.02};
  double last_publish_time_{-1.0e9};
};
}  // namespace gazebo

#endif
