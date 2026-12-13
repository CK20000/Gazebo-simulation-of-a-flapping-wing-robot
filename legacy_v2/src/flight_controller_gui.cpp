// ROS 1 transport of the bird2 control panel.
//
// The panel itself (gui/panel_window.h, layout in src/test1.ui) knows nothing about ROS: it emits
// the pilot's commands as Qt signals and takes telemetry through Qt slots.  This file connects
// those to the topics of the Gazebo Classic plugins.  The ROS 2 panel does the same with rclcpp.
//
// Publishes   /bird2/frequency, height_setpoint, position (pitch stick), direction (roll stick),
//             head (std_msgs/Float32), /bird2/states (std_msgs/Bool)
// Subscribes  every telemetry topic of the plugins (see the subscribe... lines below)
#include <string>
#include <vector>

#include <QApplication>
#include <QMetaObject>
#include <QObject>

#include <boost/function.hpp>
#include <geometry_msgs/Vector3.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_srvs/Empty.h>

#include "panel_window.h"

namespace
{
void publishFloat(const ros::Publisher &publisher, double value)
{
  std_msgs::Float32 message;
  message.data = static_cast<float>(value);
  publisher.publish(message);
}

class Ros1Transport
{
public:
  explicit Ros1Transport(PanelWindow *window) : window_(window)
  {
    // ---- commands: panel -> plugins ----
    const ros::Publisher frequency = advertiseFloat("/bird2/frequency");
    const ros::Publisher height_setpoint = advertiseFloat("/bird2/height_setpoint");
    const ros::Publisher pitch_stick = advertiseFloat("/bird2/position");
    const ros::Publisher roll_stick = advertiseFloat("/bird2/direction");
    const ros::Publisher head_stick = advertiseFloat("/bird2/head");
    const ros::Publisher states = advertiseBool("/bird2/states");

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

    // start: run the physics, then tell the plugins to launch the bird; stop: pause the physics
    QObject::connect(window, &PanelWindow::startRequested, [states]() {
      std_srvs::Empty service;
      ros::service::call("/gazebo/unpause_physics", service);
      std_msgs::Bool message;
      message.data = true;
      states.publish(message);
    });
    QObject::connect(window, &PanelWindow::stopRequested, [states]() {
      std_srvs::Empty service;
      ros::service::call("/gazebo/pause_physics", service);
      std_msgs::Bool message;
      message.data = false;
      states.publish(message);
    });

    // ---- telemetry: plugins -> panel (callbacks run in the spinner thread and only forward numbers) ----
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
  ros::Publisher advertiseFloat(const std::string &topic) { return node_.advertise<std_msgs::Float32>(topic, 10); }
  ros::Publisher advertiseBool(const std::string &topic) { return node_.advertise<std_msgs::Bool>(topic, 10); }

  void subscribeFloat(const std::string &topic, const char *slot)
  {
    PanelWindow *window = window_;
    const boost::function<void(const std_msgs::Float32::ConstPtr &)> callback =
        [window, slot](const std_msgs::Float32::ConstPtr &message) {
          QMetaObject::invokeMethod(window, slot, Qt::QueuedConnection,
                                    Q_ARG(double, static_cast<double>(message->data)));
        };
    subscribers_.push_back(node_.subscribe<std_msgs::Float32>(topic, 10, callback));
  }

  void subscribeVector(const std::string &topic, const char *slot)
  {
    PanelWindow *window = window_;
    const boost::function<void(const geometry_msgs::Vector3::ConstPtr &)> callback =
        [window, slot](const geometry_msgs::Vector3::ConstPtr &message) {
          QMetaObject::invokeMethod(window, slot, Qt::QueuedConnection, Q_ARG(double, message->x),
                                    Q_ARG(double, message->y), Q_ARG(double, message->z));
        };
    subscribers_.push_back(node_.subscribe<geometry_msgs::Vector3>(topic, 10, callback));
  }

  ros::NodeHandle node_;
  PanelWindow *window_;
  std::vector<ros::Subscriber> subscribers_;
};
}  // namespace

int main(int argc, char **argv)
{
  ros::init(argc, argv, "flight_simulator_gui");
  QApplication application(argc, argv);

  PanelWindow window;
  Ros1Transport transport(&window);
  ros::AsyncSpinner spinner(1);  // its own thread; stopped below, so the program exits cleanly
  spinner.start();
  window.show();

  const int result = application.exec();
  spinner.stop();
  ros::shutdown();
  return result;
}
