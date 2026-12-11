// The bird2 control panel ("flight lab").  Plain Qt + QCustomPlot, no ROS: the window emits the
// pilot's commands as Qt signals and takes telemetry through Qt slots.  A transport carries them:
// ROS 1 topics (src/flight_controller_gui.cpp), ROS 2 topics (ros2/src/flight_controller_gui_ros2.cpp)
// or the built-in flight simulator (gui/standalone_main.cpp).  The layout is src/test1.ui.
//
//   Main  flight deck: throttle, stick pad, head, height hold; horizon, the moving bird, gauges
//   More  every number, and the health of every telemetry topic
//   View  time plots with selectable series; pause, clear, print, save
//   Lab   lift / thrust / motor torque against flapping frequency, wingbeat by wingbeat, with an
//         automatic frequency sweep and the lift table of the original plugin as reference
#ifndef BIRD2_PANEL_WINDOW_H
#define BIRD2_PANEL_WINDOW_H

#include <memory>

#include <QElapsedTimer>
#include <QFile>
#include <QMainWindow>
#include <QString>
#include <QStringList>
#include <QVector>

class QCheckBox;
class QCustomPlot;
class QKeyEvent;
class QPropertyAnimation;
class QTimer;

namespace Ui
{
class MainWindow;
}

class PanelWindow : public QMainWindow
{
  Q_OBJECT

public:
  explicit PanelWindow(QWidget *parent = nullptr);
  ~PanelWindow() override;

signals:
  // What the pilot commands.  Sticks are -1 .. +1 (+1 = nose up / to the right).
  void frequencyCommanded(double hertz);
  void pitchStickChanged(double stick);
  void rollStickChanged(double stick);
  void headStickChanged(double stick);
  void heightSetpointCommanded(double metres);
  void startRequested();
  void stopRequested();

public slots:
  // Telemetry.  Invoked through queued connections, so always in the GUI thread.
  void onHeight(double metres);
  void onAirspeed(double metres_per_second);
  void onVelocity(double x, double y, double z);
  void onAcceleration(double x, double y, double z);
  void onMoment(double roll, double pitch, double yaw);
  void onAttitude(double roll, double pitch, double heading);
  void onLift(double newtons);
  void onThrust(double newtons);
  void onWingAngle(double radians);
  void onMotorTorque(double newton_metres);
  void onMotorTorqueMean(double newton_metres);
  void onFlapFrequency(double hertz);
  void onElevator(double radians);
  void onTailDifferential(double radians);

protected:
  void keyPressEvent(QKeyEvent *event) override;
  void keyReleaseEvent(QKeyEvent *event) override;

private slots:
  void refresh();
  void start();
  void stop();
  void throttleMoved(int value);
  void stickMoved(double roll, double pitch);
  void headMoved(int value);
  void headReleased();
  void holdHeight();
  void toggleRecording(bool on);
  void togglePlotPause(bool paused);
  void clearPlots();
  void printPlots();
  void saveHistory();
  void toggleSweep(bool on);
  void clearSweep();
  void saveSweep();
  void showHelp();

private:
  // Signals kept as time histories and offered as plot series.
  enum Channel
  {
    kHeight,
    kAirspeed,
    kClimb,
    kPitch,
    kRoll,
    kHeading,
    kElevator,
    kDifferential,
    kWingAngle,
    kLift,
    kThrust,
    kFrequency,
    kTorque,
    kChannelCount
  };
  enum Topic
  {
    kTopicHeight,
    kTopicAirspeed,
    kTopicVelocity,
    kTopicAcceleration,
    kTopicMoment,
    kTopicAttitude,
    kTopicLift,
    kTopicThrust,
    kTopicWingAngle,
    kTopicMotorTorque,
    kTopicMotorTorqueMean,
    kTopicFlapFrequency,
    kTopicElevator,
    kTopicDifferential,
    kTopicCount
  };
  struct Beat
  {
    double time{0.0};
    double frequency{0.0};
    double lift{0.0};
    double thrust{0.0};
    double torque{0.0};
  };

  void buildSeries();
  void buildTables();
  void buildPlots();
  void touch(Topic topic);
  double now() const;
  void sampleHistories(double time);
  void updateInstruments();
  void updateNumbers();
  void updateTopicTable(double time);
  void updateTimePlots(double time);
  void consumeWingbeat(double time);
  void stepSweep(double time);
  void finishSweepStep(double time);
  void setMode(const QString &text);
  void commandFrequency(double hertz);
  void setThrottle(double hertz);
  bool writeTable(const QString &path, const QStringList &header, const QVector<QStringList> &rows);

  std::unique_ptr<Ui::MainWindow> ui;
  QTimer *refresh_timer_{nullptr};
  QElapsedTimer clock_;
  QPropertyAnimation *start_animation_{nullptr};
  QPropertyAnimation *stop_animation_{nullptr};

  // latest telemetry
  double latest_[kChannelCount] = {};
  double velocity_[3] = {};
  double acceleration_[3] = {};
  double moment_[3] = {};
  double motor_torque_now_{0.0};
  double head_stick_{0.0};
  long topic_count_[kTopicCount] = {};
  long topic_count_before_[kTopicCount] = {};
  double topic_last_seen_[kTopicCount] = {};
  double topic_rate_time_{0.0};

  // histories and plots
  QVector<double> history_time_;
  QVector<double> history_[kChannelCount];
  QCheckBox *series_box_[kChannelCount] = {};
  QCustomPlot *series_plot_[kChannelCount] = {};
  int series_graph_[kChannelCount] = {};
  bool plots_paused_{false};
  long tick_{0};

  // flight state shown in the header
  bool flying_{false};
  double flight_started_{0.0};
  double height_target_{0.0};
  bool height_hold_{false};
  bool stick_height_{false};  // the pitch stick is commanding a climb or a descent at the moment

  // wingbeats, sweep, recorder
  QVector<Beat> beats_;
  bool beat_pending_{false};
  double beat_time_{0.0};
  double beat_frequency_{0.0};
  bool sweep_running_{false};
  double sweep_frequency_{0.0};
  double sweep_step_started_{0.0};
  QFile record_file_;
  long recorded_rows_{0};
};

#endif
