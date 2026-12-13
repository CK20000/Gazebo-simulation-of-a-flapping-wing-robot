// ROS 2 transport of the bird2 control panel.
//
// The panel itself (gui/panel_window.h, layout in src/test1.ui) is the same code as in ROS 1: it
// emits the pilot's commands as Qt signals and takes telemetry through Qt slots.  This file
// connects those to ROS 2 topics; ros_gz_bridge carries them to the Gazebo Harmonic systems
// (ros2/config/bridge.yaml).  Pause / run goes through the bridged world-control service.
//
// Built and flown with ROS 2 Jazzy + Gazebo Harmonic (Qt 5.15, QCustomPlot 2.1); see
// docs/ros2_port_notes.md.
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <QApplication>
#include <QMetaObject>
#include <QObject>

#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ros_gz_interfaces/srv/control_world.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>

#include "panel_window.h"

namespace
{
using FloatPublisher = rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr;
using BoolPublisher = rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr;
using ControlWorld = ros_gz_interfaces::srv::ControlWorld;

void publishFloat(const FloatPublisher &publisher, double value)
{
  std_msgs::msg::Float32 message;
  message.data = static_cast<float>(value);
  publisher->publish(message);
}

class Ros2Transport
{
public:
  Ros2Transport(rclcpp::Node::SharedPtr node, PanelWindow *window) : node_(std::move(node)), window_(window)
  {
    // ---- commands: panel -> systems ----
    const FloatPublisher frequency = advertiseFloat("/bird2/frequency");
    const FloatPublisher height_setpoint = advertiseFloat("/bird2/height_setpoint");
    const FloatPublisher pitch_stick = advertiseFloat("/bird2/position");
    const FloatPublisher roll_stick = advertiseFloat("/bird2/direction");
    const FloatPublisher head_stick = advertiseFloat("/bird2/head");
    const BoolPublisher states = advertiseBool("/bird2/states");

    QObject::connect(window, &PanelWindow::frequencyCommanded,
                     [frequency](double hertz) { publishFloat(frequency, hertz); });
    QObject::connect(window, &PanelWindow::heightSetpointCommanded,
                     [height_setpoint](double metres) { publishFloat(height_setpoint, metres); });
    QObject::connect(window, &PanelWindow::pitchStickChanged,
                     [pitch_stick](double stick) { publishFloat(pitch_stick, stick); });
    QObject::connect(window, &PanelWindow::rollStickChanged,
                     [roll_stick](double stick) { publishFloat(roll_stick, stick); });
    QObject::connect(window, &PanelWindow::headStickChanged,
                     [head_stick](double stick) { publishFloat(head_stick, stick); });

    // Pause / run the Gazebo world (service bridged by ros_gz_bridge, see ros2/launch/bird2.launch.py).
    const std::string world_name = node_->declare_parameter<std::string>("world_name", "default");
    world_control_ = node_->create_client<ControlWorld>("/world/" + world_name + "/control");

    // start: run the physics, then tell the systems to launch the bird; stop: pause the physics
    QObject::connect(window, &PanelWindow::startRequested, [this, states]() {
      setSimulationPaused(false);
      std_msgs::msg::Bool message;
      message.data = true;
      states->publish(message);
    });
    QObject::connect(window, &PanelWindow::stopRequested, [this, states]() {
      setSimulationPaused(true);
      std_msgs::msg::Bool message;
      message.data = false;
      states->publish(message);
    });

    // ---- telemetry: systems -> panel (callbacks run in the spinner thread and only forward numbers) ----
    subscribeFloat("/bird2/height", "onHeight");
    subscribeFloat("/bird2/airspeed", "onAirspeed");
    subscribeVector("/bird2/velocity", "onVelocity");
    subscribeVector("/bird2/acceleration", "onAcceleration");
    subscribeVector("/bird2/t4", "onMoment");
    subscribeVector("/bird2/attitude", "onAttitude");
    subscribeFloat("/bird2/lift", "onLift");
    subscribeFloat("/bird2/thrust", "onThrust");
    subscribeFloat("/bird2/wing_angle", "onWingAngle");
    subscribeFloat("/bird2/motor_torque", "onMotorTorque");
    subscribeFloat("/bird2/motor_torque_mean", "onMotorTorqueMean");
    subscribeFloat("/bird2/flap_frequency", "onFlapFrequency");
    subscribeFloat("/bird2/elevator", "onElevator");
    subscribeFloat("/bird2/tail_differential", "onTailDifferential");
  }

private:
  FloatPublisher advertiseFloat(const std::string &topic)
  {
    return node_->create_publisher<std_msgs::msg::Float32>(topic, 10);
  }

  BoolPublisher advertiseBool(const std::string &topic)
  {
    return node_->create_publisher<std_msgs::msg::Bool>(topic, 10);
  }

  void subscribeFloat(const std::string &topic, const char *slot)
  {
    PanelWindow *window = window_;
    subscriptions_.push_back(node_->create_subscription<std_msgs::msg::Float32>(
        topic, 10, [window, slot](std_msgs::msg::Float32::ConstSharedPtr message) {
          QMetaObject::invokeMethod(window, slot, Qt::QueuedConnection,
                                    Q_ARG(double, static_cast<double>(message->data)));
        }));
  }

  void subscribeVector(const std::string &topic, const char *slot)
  {
    PanelWindow *window = window_;
    subscriptions_.push_back(node_->create_subscription<geometry_msgs::msg::Vector3>(
        topic, 10, [window, slot](geometry_msgs::msg::Vector3::ConstSharedPtr message) {
          QMetaObject::invokeMethod(window, slot, Qt::QueuedConnection, Q_ARG(double, message->x),
                                    Q_ARG(double, message->y), Q_ARG(double, message->z));
        }));
  }

  void setSimulationPaused(bool paused)
  {
    if (!world_control_->service_is_ready())
    {
      RCLCPP_WARN(node_->get_logger(), "world control service %s is not available; is the bridge running?",
                  world_control_->get_service_name());
      return;
    }
    auto request = std::make_shared<ControlWorld::Request>();
    request->world_control.pause = paused;
    // The reply (success flag) is not needed; the callback only lets rclcpp drop the pending request.
    world_control_->async_send_request(request, [](rclcpp::Client<ControlWorld>::SharedFuture) {});
  }

  rclcpp::Node::SharedPtr node_;
  PanelWindow *window_;
  rclcpp::Client<ControlWorld>::SharedPtr world_control_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
};
}  // namespace

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  QApplication application(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("flight_simulator_gui");
  PanelWindow window;
  Ros2Transport transport(node, &window);
  window.show();

  std::thread spinner([node] { rclcpp::spin(node); });
  const int result = application.exec();
  rclcpp::shutdown();  // lets rclcpp::spin() return, so the thread can be joined and the program exits
  spinner.join();
  return result;
}
