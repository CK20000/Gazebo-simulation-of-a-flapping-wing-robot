// ROS 2 Jazzy transport for the v3 flight lab. Qt owns the event loop; every
// callback executes on the GUI thread through a bounded spin, never a worker.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ros_gz_interfaces/srv/control_world.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include "ornithopter/airframe.hpp"

#include <QApplication>
#include <QDir>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTimer>

#include "panel_ros.h"
#include "panel_window.h"

namespace
{
using Bool = std_msgs::msg::Bool;
using Float = std_msgs::msg::Float32;
using Vector = geometry_msgs::msg::Vector3;
using String = std_msgs::msg::String;
using Clock = rosgraph_msgs::msg::Clock;
using ControlWorld = ros_gz_interfaces::srv::ControlWorld;

PanelProfile readProfile(rclcpp::Node &node)
{
  const auto model = node.declare_parameter<std::string>("model", "bird3");
  const auto extra = node.declare_parameter<std::string>("model_path", "");
  QStringList paths;
  if (!extra.empty())
    paths << QString::fromStdString(extra);
  for (const char *variable : {"ORNITHOPTER_AIRFRAME_PATH", "GZ_SIM_RESOURCE_PATH"})
    paths += qEnvironmentVariable(variable).split(QDir::listSeparator(), Qt::SkipEmptyParts);
  const QString id = QString::fromStdString(model);
  for (const QString &path : paths)
  {
    const QString file = QDir(path).filePath(id + "/airframe.json");
    if (!QFileInfo(file).isFile())
      continue;
    const auto airframe = ornithopter::loadAirframe(file.toStdString());
    const double mass = airframe.totalMass();
    const bool powered = airframe.drive.present && !airframe.drive.joints.empty();
    const double limit = airframe.drive.params.speed.max_frequency;
    if (!(mass > 0) || (powered && !(limit > 0)))
      throw std::runtime_error("Invalid aircraft mass or motor limit: " + file.toStdString());
    const bool yaw = std::any_of(airframe.controls.begin(), airframe.controls.end(),
                                 [](const auto &c) { return c.yaw_gain != 0.0; });
    RCLCPP_INFO(node.get_logger(), "Flight lab /%s: %.3f g, %.2f Hz limit; %s", model.c_str(),
                1000 * mass, limit, file.toUtf8().constData());
    return {id, 9.81 * mass, powered ? limit : 1.0,
            powered ? std::clamp(airframe.controller.height.trim_frequency, 0.0, limit) : 0.0,
            airframe.launch.start_position.z, airframe.launch.launch_speed, powered,
            powered && airframe.drive.params.battery.enabled, yaw,
            powered && airframe.controller.hold_height_after_start};
  }
  throw std::runtime_error("Cannot resolve " + model + "/airframe.json. Source the workspace or set model_path.");
}

template<class Message, typename T>
void publish(const std::shared_ptr<rclcpp::Publisher<Message>> &publisher, T value)
{
  Message msg;
  msg.data = value;
  publisher->publish(msg);
}
}  // namespace

struct RosPanel::Impl
{
  rclcpp::Node::SharedPtr node;
  PanelWindow window;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
  rclcpp::Publisher<Bool>::SharedPtr launch, hold;
  rclcpp::Publisher<Float>::SharedPtr frequency, height;
  rclcpp::Publisher<Vector>::SharedPtr sticks;
  rclcpp::Client<ControlWorld>::SharedPtr world;
  QTimer spin;
  QTimer world_timeout;
  int64_t request_id{-1};

  explicit Impl(const char *name) : node(std::make_shared<rclcpp::Node>(name)), window(readProfile(*node))
  {
    const std::string ns = "/" + node->get_parameter("model").as_string() + "/";
    const auto world_name = node->declare_parameter<std::string>("world_name", "default");
    world = node->create_client<ControlWorld>("/world/" + world_name + "/control");
    launch = node->create_publisher<Bool>(ns + "start", 5);
    hold = node->create_publisher<Bool>(ns + "height_hold", 5);
    frequency = node->create_publisher<Float>(ns + "frequency", 5);
    height = node->create_publisher<Float>(ns + "height_setpoint", 5);
    sticks = node->create_publisher<Vector>(ns + "sticks", 5);
    QObject::connect(&window, &PanelWindow::startRequested, &spin, [this] { publish(launch, true); });
    QObject::connect(&window, &PanelWindow::heightHoldCommanded, &spin, [this](bool on) { publish(hold, on); });
    QObject::connect(&window, &PanelWindow::frequencyCommanded, &spin, [this](double f) { publish(frequency, f); });
    QObject::connect(&window, &PanelWindow::heightSetpointCommanded, &spin, [this](double z) { publish(height, z); });
    QObject::connect(&window, &PanelWindow::sticksChanged, &spin, [this](double roll, double pitch, double yaw) {
      Vector msg;
      msg.x = roll;
      msg.y = pitch;
      msg.z = yaw;
      sticks->publish(msg);
    });
    world_timeout.setSingleShot(true);
    QObject::connect(&world_timeout, &QTimer::timeout, &spin, [this] {
      world->remove_pending_request(request_id);
      window.worldResult(false, false);
    });
    QObject::connect(&window, &PanelWindow::pauseRequested, &spin, [this](bool paused) {
      if (!world->service_is_ready())
      {
        window.worldResult(false, paused);
        return;
      }
      auto request = std::make_shared<ControlWorld::Request>();
      request->world_control.pause = paused;
      auto pending = world->async_send_request(request, [this, paused](rclcpp::Client<ControlWorld>::SharedFuture result) {
        world_timeout.stop();
        window.worldResult(result.get()->success, paused);
      });
      request_id = pending.request_id;
      world_timeout.start(4000);
    });

    const auto snapshots = rclcpp::QoS(3).best_effort();
    for (int i = 0; i < PanelWindow::kTopicCount; ++i)
    {
      const auto topic = static_cast<PanelWindow::Topic>(i);
      const auto path = window.topicName(topic).toStdString();
      if (topic == PanelWindow::kTopicWingbeat)
        subscriptions.push_back(node->create_subscription<String>(path, 32, [this](String::ConstSharedPtr m) {
          const auto data = QJsonDocument::fromJson(QByteArray::fromStdString(m->data)).object();
          for (const char *key : {"time_s", "frequency_hz", "lift_N", "thrust_N", "motor_torque_Nm", "electrical_power_W"})
          {
            if (!data.value(key).isDouble())
              return;
          }
          window.wingbeat(data.value("time_s").toDouble(), data.value("frequency_hz").toDouble(),
                          data.value("lift_N").toDouble(), data.value("thrust_N").toDouble(),
                          data.value("motor_torque_Nm").toDouble(), data.value("electrical_power_W").toDouble());
        }));
      else if (topic == PanelWindow::kTopicHeightHold)
        subscriptions.push_back(node->create_subscription<Bool>(path, snapshots, [this, topic](Bool::ConstSharedPtr m) {
          window.telemetry(topic, m->data);
        }));
      else if (topic >= PanelWindow::kTopicVelocity && topic <= PanelWindow::kTopicMixer)
        subscriptions.push_back(node->create_subscription<Vector>(path, snapshots, [this, topic](Vector::ConstSharedPtr m) {
          window.telemetry(topic, m->x, m->y, m->z);
        }));
      else
        subscriptions.push_back(node->create_subscription<Float>(path, snapshots, [this, topic](Float::ConstSharedPtr m) {
          window.telemetry(topic, m->data);
        }));
    }
    subscriptions.push_back(node->create_subscription<Clock>("/clock", rclcpp::ClockQoS(), [this](Clock::ConstSharedPtr m) {
      window.simulationTime(m->clock.sec + m->clock.nanosec * 1e-9);
    }));
    executor.add_node(node);
    QObject::connect(&spin, &QTimer::timeout, &window, [this] {
      if (!rclcpp::ok())
      {
        QApplication::quit();
        return;
      }
      executor.spin_some(std::chrono::milliseconds(4));
      const bool ready = launch->get_subscription_count() && hold->get_subscription_count() &&
                         frequency->get_subscription_count() && height->get_subscription_count() &&
                         sticks->get_subscription_count();
      window.setConnection(ready, world->service_is_ready());
    });
    spin.start(8);
  }

  ~Impl()
  {
    spin.stop();
    world_timeout.stop();
    if (rclcpp::ok())
      window.releaseSticks();
  }
};

RosPanel::RosPanel(int argc, char **argv, const char *name)
{
  rclcpp::init(argc, argv);
  try
  {
    impl_ = std::make_unique<Impl>(name);
  }
  catch (...)
  {
    rclcpp::shutdown();
    throw;
  }
}

RosPanel::~RosPanel()
{
  impl_.reset();
  if (rclcpp::ok())
    rclcpp::shutdown();
}

PanelWindow &RosPanel::window() { return impl_->window; }
