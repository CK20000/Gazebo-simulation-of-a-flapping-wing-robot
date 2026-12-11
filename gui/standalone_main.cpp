// The bird2 control panel without ROS and without Gazebo: the same window, flown on the built-in
// flight simulator of the physics library (ornithopter::FlightSim - the multibody model with the
// very same aerodynamics, drive and controllers the Gazebo plugins use).
//
//     bird2_panel_standalone [name=value ...]     e.g.  bird2_panel_standalone membrane_enabled=true
//
// "start" places the bird at its start pose and launches it; there is no ground in this
// simulator, a bird that sinks below zero height is simply stopped.
#include <algorithm>
#include <cstddef>
#include <exception>
#include <iostream>
#include <memory>
#include <string>

#include <QApplication>
#include <QElapsedTimer>
#include <QObject>
#include <QTimer>

#include "ornithopter/flight_sim.hpp"
#include "panel_window.h"

namespace
{
class SimulatorTransport
{
public:
  SimulatorTransport(const ornithopter::FlightSimConfig &config, PanelWindow *window)
      : config_(config), window_(window), sim_(new ornithopter::FlightSim(config))
  {
    QObject::connect(window, &PanelWindow::frequencyCommanded, [this](double hertz) {
      command_.frequency = hertz;
      command_.height_hold = false;
    });
    QObject::connect(window, &PanelWindow::heightSetpointCommanded, [this](double metres) {
      command_.height_setpoint = metres;
      command_.height_hold = true;
    });
    QObject::connect(window, &PanelWindow::pitchStickChanged, [this](double stick) {
      // In Gazebo the pitching and the flapping controller listen to the same stick topic.
      command_.pitch_stick = stick;
      command_.climb_stick = stick;
    });
    QObject::connect(window, &PanelWindow::rollStickChanged, [this](double stick) { command_.roll_stick = stick; });
    QObject::connect(window, &PanelWindow::headStickChanged, [this](double stick) { command_.head_stick = stick; });
    QObject::connect(window, &PanelWindow::startRequested, [this]() {
      // What the "start" topic does in Gazebo: start pose, launch assist, hold the start height.
      sim_.reset(new ornithopter::FlightSim(config_));
      sim_->start();
      reported_wingbeats_ = 0;
      command_.height_hold = true;
      command_.height_setpoint = config_.aero.start_position.z;
      running_ = true;
      wall_clock_.start();
    });
    QObject::connect(window, &PanelWindow::stopRequested, [this]() { running_ = false; });

    QObject::connect(&timer_, &QTimer::timeout, [this]() { advance(); });
    timer_.start(20);
  }

private:
  void advance()
  {
    if (!running_)
    {
      return;
    }
    // Real time: as many 1 ms steps as wall-clock time has passed (at most 50 ms per call).
    const double elapsed = std::min(0.05, 0.001 * static_cast<double>(wall_clock_.restart()));
    const long steps = static_cast<long>(elapsed / config_.dt + 0.5);
    ornithopter::FlightSample sample = sim_->sample();
    try
    {
      for (long step = 0; step < steps; ++step)
      {
        sample = sim_->step(command_);
        if (command_.height_hold)
        {
          // The pitch stick moves the height that is held (climb and descent): take it over.
          command_.height_setpoint = sample.flapping.height_setpoint;
        }
      }
    }
    catch (const std::exception &error)
    {
      std::cerr << "simulation stopped: " << error.what() << "\n";
      running_ = false;
      return;
    }
    if (steps == 0)
    {
      return;
    }

    // The telemetry topics of the plugins, as direct calls.
    const ornithopter::AeroOutput &aero = sample.aero;
    window_->onHeight(aero.height);
    window_->onAirspeed(aero.forces.airspeed);
    window_->onVelocity(aero.velocity.x, aero.velocity.y, aero.velocity.z);
    window_->onAcceleration(aero.acceleration.x, aero.acceleration.y, aero.acceleration.z);
    window_->onMoment(aero.total_moment_body.x, aero.total_moment_body.y, aero.total_moment_body.z);
    window_->onAttitude(aero.attitude.roll_right, aero.attitude.pitch_up, aero.attitude.heading);
    window_->onWingAngle(0.5 * (sample.up_angle[ornithopter::kLeftWing] + sample.up_angle[ornithopter::kRightWing]));
    window_->onMotorTorque(sample.flapping.sample.motor_torque);
    window_->onElevator(sample.pitch.deflection_command);
    window_->onTailDifferential(sample.roll.deflection_command);

    // One set of cycle averages per completed wingbeat.
    const std::size_t beats = sim_->wingbeats().size();
    for (std::size_t index = reported_wingbeats_; index < beats; ++index)
    {
      const ornithopter::WingbeatRecord &beat = sim_->wingbeats()[index];
      window_->onLift(beat.lift);
      window_->onThrust(beat.thrust);
      window_->onMotorTorqueMean(beat.motor_torque_mean);
      window_->onFlapFrequency(beat.frequency);
    }
    reported_wingbeats_ = beats;

    if (aero.height < 0.0)
    {
      running_ = false;  // no ground in this simulator
    }
  }

  ornithopter::FlightSimConfig config_;
  PanelWindow *window_;
  std::unique_ptr<ornithopter::FlightSim> sim_;
  ornithopter::PilotCommand command_;
  QTimer timer_;
  QElapsedTimer wall_clock_;
  bool running_{false};
  std::size_t reported_wingbeats_{0};
};

// name=value arguments override model parameters, as in ornithopter_cli (pitch. / roll. prefixes).
ornithopter::FlightSimConfig configFromArguments(int argc, char **argv)
{
  ornithopter::FlightSimConfig config;
  config.flapping.ground_cutoff = false;  // the bird starts in the air
  ornithopter::ParamBinder aero_binder;
  ornithopter::ParamBinder flapping_binder;
  ornithopter::ParamBinder pitch_binder;
  ornithopter::ParamBinder roll_binder;
  ornithopter::describeAeroParams(config.aero, aero_binder);
  ornithopter::describeFlappingParams(config.flapping, flapping_binder);
  ornithopter::describeTailAxisParams(config.pitch, pitch_binder);
  ornithopter::describeTailAxisParams(config.roll, roll_binder);
  ornithopter::MapParamSource aero_source;
  ornithopter::MapParamSource flapping_source;
  ornithopter::MapParamSource pitch_source;
  ornithopter::MapParamSource roll_source;
  for (int index = 1; index < argc; ++index)
  {
    const std::string assignment = argv[index];
    const std::string name = assignment.substr(0, assignment.find('='));
    if (name.rfind("pitch.", 0) == 0)
    {
      pitch_source.setFromAssignment(assignment.substr(6));
    }
    else if (name.rfind("roll.", 0) == 0)
    {
      roll_source.setFromAssignment(assignment.substr(5));
    }
    else if (aero_binder.knows(name))
    {
      aero_source.setFromAssignment(assignment);
    }
    else if (flapping_binder.knows(name))
    {
      flapping_source.setFromAssignment(assignment);
    }
    // anything else (Qt options such as -platform) is left to QApplication
  }
  aero_binder.load(aero_source);
  flapping_binder.load(flapping_source);
  pitch_binder.load(pitch_source);
  roll_binder.load(roll_source);
  config.aero.wingbeat_csv.clear();
  return config;
}
}  // namespace

int main(int argc, char **argv)
{
  QApplication application(argc, argv);
  try
  {
    const ornithopter::FlightSimConfig config = configFromArguments(argc, argv);
    PanelWindow window;
    window.setWindowTitle(QStringLiteral("bird2 flight lab - built-in simulator"));
    SimulatorTransport transport(config, &window);
    window.show();
    return application.exec();
  }
  catch (const std::exception &error)
  {
    std::cerr << "error: " << error.what() << "\n";
    return 1;
  }
}
