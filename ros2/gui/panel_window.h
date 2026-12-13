// Flight lab, ported from the v2 Qt controller. No ROS or Gazebo headers in the UI.
#pragma once

#include <memory>
#include <QElapsedTimer>
#include <QFile>
#include <QMainWindow>
#include <QStringList>
#include <QVector>

class QCustomPlot;
class QKeyEvent;
class QPropertyAnimation;
class QTimer;
namespace Ui { class MainWindow; }

struct PanelProfile
{
  QString model;
  double weight;        // N, all links
  double max_frequency;
  double trim_frequency;
  double launch_height;
  double launch_speed;
  bool powered;
  bool battery;
  bool yaw_mix;
  bool start_hold;
};

class PanelWindow : public QMainWindow
{
  Q_OBJECT
public:
  explicit PanelWindow(const PanelProfile &profile, QWidget *parent = nullptr);
  ~PanelWindow() override;

  // Scalar, vector, bool and cycle topics. The transport uses the same names as the health table.
  enum Topic
  {
    kTopicHeight, kTopicAirspeed, kTopicFlapFrequency, kTopicPower, kTopicCurrent, kTopicCharge,
    kTopicWingAngle, kTopicLift, kTopicThrust, kTopicMotorTorque, kTopicFrequencyTarget, kTopicHeightTarget,
    kTopicVelocity, kTopicAcceleration, kTopicMoment, kTopicAttitude, kTopicMixer,
    kTopicHeightHold, kTopicWingbeat, kTopicCount
  };
  QString topicName(Topic topic) const;
  void telemetry(Topic topic, double x, double y = 0.0, double z = 0.0);
  void wingbeat(double time, double frequency, double lift, double thrust, double torque, double power);
  void simulationTime(double time);
  void setConnection(bool commands, bool service);
  void worldResult(bool success, bool paused);
  void releaseSticks();

signals:
  void frequencyCommanded(double hertz);
  void sticksChanged(double roll, double pitch, double yaw);
  void heightSetpointCommanded(double metres);
  void heightHoldCommanded(bool hold);
  void startRequested();
  void pauseRequested(bool pause);

protected:
  void keyPressEvent(QKeyEvent *event) override;
  void keyReleaseEvent(QKeyEvent *event) override;
  bool event(QEvent *event) override;

private:
  enum Channel
  {
    kHeight, kAirspeed, kClimb, kPitch, kRoll, kHeading, kElevator, kDifferential, kWingAngle, kLift,
    kThrust, kFrequency, kTorque, kPower, kCurrent, kCharge, kChannelCount
  };
  struct Beat
  {
    double time, frequency, lift, thrust, torque, power;
  };
  void buildSeries();
  void buildTables();
  void buildPlots();
  void touch(Topic topic);
  double wallTime() const;
  void refresh();
  void start();
  void togglePause();
  void holdHeight();
  void commandSticks();
  void sampleHistories(double time);
  void updateInstruments();
  void updateNumbers();
  void updateTopicTable(double time);
  void updateTimePlots(double time);
  void updateControls();
  void setMode(const QString &text);
  void commandFrequency(double hertz);
  void setThrottle(double hertz);
  void toggleRecording(bool on);
  void togglePlotPause(bool paused);
  void clearPlots();
  void printPlots();
  void saveHistory();
  void toggleSweep(bool on);
  void stepSweep(double time);
  void finishSweepStep(double time);
  void clearSweep();
  void saveSweep();
  void showHelp();
  bool writeTable(const QString &path, const QStringList &header, const QVector<QStringList> &rows);

  PanelProfile profile_;
  std::unique_ptr<Ui::MainWindow> ui;
  QTimer *refresh_timer_{nullptr};
  QElapsedTimer clock_;
  QPropertyAnimation *start_animation_{nullptr};
  QPropertyAnimation *stop_animation_{nullptr};
  double sim_time_{0.0};
  double last_sample_{-1.0};
  bool clock_seen_{false};
  bool fresh_{false};
  bool commands_ready_{false};
  bool service_ready_{false};
  bool paused_{false};
  bool pause_pending_{false};
  bool start_after_resume_{false};
  double latest_[kChannelCount] = {};
  double velocity_[3] = {};
  double acceleration_[3] = {};
  double moment_[3] = {};
  double yaw_command_{0.0};
  double motor_torque_now_{0.0};
  double frequency_target_{0.0};
  long topic_count_[kTopicCount] = {};
  long topic_count_before_[kTopicCount] = {};
  double topic_last_seen_[kTopicCount] = {};
  double topic_rate_time_{0.0};
  QVector<double> history_time_;
  QVector<double> history_[kChannelCount];
  QCustomPlot *series_plot_[kChannelCount] = {};
  int series_graph_[kChannelCount] = {};
  bool plots_paused_{false};
  long tick_{0};
  bool flying_{false};
  double flight_started_{0.0};
  double height_target_{0.0};
  bool height_hold_{false};
  QVector<Beat> beats_;
  bool sweep_running_{false};
  double sweep_frequency_{0.0};
  double sweep_step_started_{0.0};
  QFile record_file_;
  long recorded_rows_{0};
};
