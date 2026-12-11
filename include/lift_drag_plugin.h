// Gazebo Classic model plugin: aerodynamics of the bird (thin wrapper).
//
// All physics is in the plain C++ library (ornithopter::AeroLogic): blade-element forces on
// both wings and both tail halves, fuselage drag, launch assist and wingbeat averages.
// This file only moves data between Gazebo/ROS and that class.
//
// Topics (std_msgs unless noted), all under /<namespace>/ (default bird2):
//   in   states            Bool     true = start: put the bird at the start pose and launch it
//   in   wingbeat          Float64MultiArray  motor data of one wingbeat from flapping_controller
//   in   head              Float32  head command -1 .. +1 (+1 = head to the right); only acts when the
//                                   model has a steerable head (<head_max_deflection> greater than 0)
//   in   direction         Float32  roll stick; with a steerable head it also turns the head (<head_roll_mix>)
//   out  height            Float32  body height [m]
//   out  velocity          geometry_msgs/Vector3  body velocity, world axes [m/s]
//   out  acceleration      geometry_msgs/Vector3  body acceleration, world axes [m/s^2]
//   out  t4                geometry_msgs/Vector3  aerodynamic moment about the centre of mass,
//                                                 body axes (x roll, y pitch, z yaw) [N m]
//   out  attitude          geometry_msgs/Vector3  x = roll (right wing down +), y = pitch (nose up +),
//                                                 z = heading (left +) [rad]
//   out  airspeed          Float32  [m/s]
//   out  lift, thrust      Float32  cycle-averaged over the last wingbeat [N]
#ifndef LIFT_DRAG_PLUGIN_HH
#define LIFT_DRAG_PLUGIN_HH

#include <array>
#include <memory>
#include <string>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/Vector3.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Float64MultiArray.h>

#include "ornithopter/plugin_logic.hpp"

namespace gazebo
{
class LiftDragPlugin : public ModelPlugin
{
public:
  LiftDragPlugin() = default;
  ~LiftDragPlugin() override = default;

  void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf) override;
  void Reset() override;

private:
  void OnUpdate(const common::UpdateInfo &_info);
  void OnStart(const std_msgs::Bool::ConstPtr &_msg);
  void OnDriveWingbeat(const std_msgs::Float64MultiArray::ConstPtr &_msg);
  void OnHead(const std_msgs::Float32::ConstPtr &_msg);
  void OnRollStick(const std_msgs::Float32::ConstPtr &_msg);
  void PublishTelemetry(const ornithopter::AeroOutput &_output);

  physics::ModelPtr model_;
  physics::LinkPtr body_;
  std::array<physics::LinkPtr, ornithopter::kSurfaceCount> surfaces_;
  event::ConnectionPtr update_connection_;
  std::unique_ptr<ornithopter::AeroLogic> logic_;

  std::unique_ptr<ros::NodeHandle> node_;
  ros::CallbackQueue queue_;
  ros::Subscriber start_sub_;
  ros::Subscriber wingbeat_sub_;
  ros::Subscriber head_sub_;
  ros::Subscriber roll_stick_sub_;
  ros::Publisher height_pub_;
  ros::Publisher velocity_pub_;
  ros::Publisher acceleration_pub_;
  ros::Publisher moment_pub_;
  ros::Publisher attitude_pub_;
  ros::Publisher airspeed_pub_;
  ros::Publisher lift_pub_;
  ros::Publisher thrust_pub_;

  bool start_requested_{false};
  double head_stick_{0.0};
  double roll_stick_{0.0};
  double publish_period_{0.02};
  double last_publish_time_{-1.0e9};
};
}  // namespace gazebo

#endif
