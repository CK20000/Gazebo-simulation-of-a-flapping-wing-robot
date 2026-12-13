#include "panel_window.h"

#include <algorithm>
#include <cmath>

#include <QApplication>
#include <QCheckBox>
#include <QDateTime>
#include <QDir>
#include <QFileDialog>
#include <QHeaderView>
#include <QKeyEvent>
#include <QMessageBox>
#include <QPropertyAnimation>
#include <QSignalBlocker>
#include <QStatusBar>
#include <QStringList>
#include <QTableWidgetItem>
#include <QTextStream>
#include <QTimer>

#include "panel_instruments.h"
#include "panel_style.h"
#include "qcustomplot.h"
#include "ui_test1.h"

namespace
{
const double kRadToDeg = 57.29577951308232;
const double kWeight = 0.4080716 * 9.81;  // of bird2 [N]
const double kMaxFrequency = 10.0;        // top of the throttle [Hz] (max_frequency of the drive)
const double kHistorySeconds = 300.0;

// Lift that the original lift_drag_plugin applied at 1 .. 8 Hz: the reference curve of the Lab tab.
const double kOldLiftTable[8] = {0.0008872,  0.06861017, 1.70014306, 3.8030878,
                                 4.29144139, 6.6919642,  8.24759058, 10.46655156};

struct SeriesInfo
{
  const char *name;
  const char *unit;
  int plot;        // 0 flight path, 1 angles, 2 forces and drive
  QColor colour;
  bool shown;      // ticked when the panel starts
};

// One entry per PanelWindow::Channel, in the same order.
const SeriesInfo kSeries[] = {
    {"Height", "m", 0, QColor(0x2E, 0xC4, 0xB6), true},
    {"Airspeed", "m/s", 0, QColor(0xFF, 0x9F, 0x1C), true},
    {"Climb rate", "m/s", 0, QColor(0xA8, 0xA8, 0xA8), false},
    {"Pitch", "deg", 1, QColor(0x2E, 0xC4, 0xB6), true},
    {"Roll", "deg", 1, QColor(0xFF, 0x9F, 0x1C), true},
    {"Heading", "deg", 1, QColor(0xA8, 0xA8, 0xA8), false},
    {"Elevator", "deg", 1, QColor(0xE7, 0x1D, 0x36), false},
    {"Tail differential", "deg", 1, QColor(0x9B, 0x5D, 0xE5), false},
    {"Wing angle", "deg", 1, QColor(0x5B, 0x8D, 0xEF), false},
    {"Lift", "N", 2, QColor(0x2E, 0xC4, 0xB6), true},
    {"Thrust", "N", 2, QColor(0xFF, 0x9F, 0x1C), true},
    {"Flap frequency", "Hz", 2, QColor(0xA8, 0xA8, 0xA8), true},
    {"Motor torque", "mN m", 2, QColor(0xE7, 0x1D, 0x36), false},
};

const char *const kTopicNames[] = {
    "/bird2/height",       "/bird2/airspeed",          "/bird2/velocity",       "/bird2/acceleration",
    "/bird2/t4",           "/bird2/attitude",          "/bird2/lift",           "/bird2/thrust",
    "/bird2/wing_angle",   "/bird2/motor_torque",      "/bird2/motor_torque_mean", "/bird2/flap_frequency",
    "/bird2/elevator",     "/bird2/tail_differential",
};

void styleAxis(QCPAxis *axis)
{
  axis->setBasePen(QPen(panel_style::kDimText));
  axis->setTickPen(QPen(panel_style::kDimText));
  axis->setSubTickPen(QPen(panel_style::kDimText));
  axis->setTickLabelColor(panel_style::kText);
  axis->setLabelColor(panel_style::kText);
  axis->grid()->setPen(QPen(panel_style::kRaised, 1.0, Qt::DotLine));
}

void stylePlot(QCustomPlot *plot)
{
  plot->setBackground(QBrush(panel_style::kPanel));
  styleAxis(plot->xAxis);
  styleAxis(plot->yAxis);
  styleAxis(plot->xAxis2);
  styleAxis(plot->yAxis2);
  plot->legend->setVisible(true);
  plot->legend->setBrush(QBrush(QColor(0x2E, 0x2E, 0x2E, 210)));
  plot->legend->setTextColor(panel_style::kText);
  plot->legend->setBorderPen(QPen(panel_style::kRaised));
}

QString number(double value, int decimals)
{
  return QString::number(value, 'f', decimals);
}
}  // namespace

// --------------------------------------------------------------------------------------------- set-up

PanelWindow::PanelWindow(QWidget *parent) : QMainWindow(parent), ui(new Ui::MainWindow)
{
  ui->setupUi(this);
  qApp->setStyleSheet(panel_style::kStyleSheet);
  setFocusPolicy(Qt::StrongFocus);
  clock_.start();

  // start / stop with the animated colours of the original panel
  start_animation_ = new QPropertyAnimation(ui->startButton, "color", this);
  stop_animation_ = new QPropertyAnimation(ui->stopButton, "color", this);
  connect(ui->startButton, &QPushButton::clicked, this, &PanelWindow::start);
  connect(ui->stopButton, &QPushButton::clicked, this, &PanelWindow::stop);
  connect(ui->helpButton, &QAbstractButton::clicked, this, &PanelWindow::showHelp);
  connect(ui->recordButton, &QPushButton::toggled, this, &PanelWindow::toggleRecording);

  // pilot controls
  connect(ui->throttleSlider, &QSlider::valueChanged, this, &PanelWindow::throttleMoved);
  connect(ui->stickPad, &StickPad::moved, this, &PanelWindow::stickMoved);
  connect(ui->headSlider, &QSlider::valueChanged, this, &PanelWindow::headMoved);
  connect(ui->headSlider, &QSlider::sliderReleased, this, &PanelWindow::headReleased);
  connect(ui->holdButton, &QPushButton::clicked, this, &PanelWindow::holdHeight);

  // gauges
  ui->gaugeSpeed->configure(QStringLiteral("airspeed"), QStringLiteral("m/s"), 0.0, 15.0, 1);
  ui->gaugeHeight->configure(QStringLiteral("height"), QStringLiteral("m"), 0.0, 10.0, 2);
  ui->gaugeFrequency->configure(QStringLiteral("flapping"), QStringLiteral("Hz"), 0.0, kMaxFrequency, 2);
  ui->gaugeLift->configure(QStringLiteral("lift / weight"), QStringLiteral(""), 0.0, 2.0, 2);
  ui->gaugeLift->setTarget(1.0);

  buildSeries();
  buildTables();
  buildPlots();

  // View and Lab buttons
  connect(ui->pauseButton, &QPushButton::toggled, this, &PanelWindow::togglePlotPause);
  connect(ui->clearButton, &QPushButton::clicked, this, &PanelWindow::clearPlots);
  connect(ui->printButton, &QPushButton::clicked, this, &PanelWindow::printPlots);
  connect(ui->saveButton, &QPushButton::clicked, this, &PanelWindow::saveHistory);
  connect(ui->sweepButton, &QPushButton::toggled, this, &PanelWindow::toggleSweep);
  connect(ui->sweepClearButton, &QPushButton::clicked, this, &PanelWindow::clearSweep);
  connect(ui->sweepSaveButton, &QPushButton::clicked, this, &PanelWindow::saveSweep);

  for (int topic = 0; topic < kTopicCount; ++topic)
  {
    topic_last_seen_[topic] = -1.0;
  }
  setMode(QStringLiteral("IDLE"));
  statusBar()->showMessage(QStringLiteral("Press start to launch the bird.  H shows the keys."));

  refresh_timer_ = new QTimer(this);
  connect(refresh_timer_, &QTimer::timeout, this, &PanelWindow::refresh);
  refresh_timer_->start(50);
}

PanelWindow::~PanelWindow()
{
  if (record_file_.isOpen())
  {
    record_file_.close();
  }
}

void PanelWindow::buildSeries()
{
  QCustomPlot *plots[3] = {ui->plotPath, ui->plotAttitude, ui->plotForces};
  for (int channel = 0; channel < kChannelCount; ++channel)
  {
    const SeriesInfo &info = kSeries[channel];
    QCustomPlot *plot = plots[info.plot];
    QCPGraph *graph = plot->addGraph();
    graph->setName(QStringLiteral("%1 [%2]").arg(QString::fromLatin1(info.name), QString::fromLatin1(info.unit)));
    graph->setPen(QPen(info.colour, 1.8));
    graph->setVisible(info.shown);
    if (!info.shown)
    {
      graph->removeFromLegend();
    }
    series_plot_[channel] = plot;
    series_graph_[channel] = plot->graphCount() - 1;

    // one tick box per series, in the colour of its curve (the "Graph" box of the original panel)
    QCheckBox *box = new QCheckBox(QString::fromLatin1(info.name), ui->graphBox);
    box->setChecked(info.shown);
    box->setStyleSheet(QStringLiteral("color: %1;").arg(info.colour.name()));
    ui->seriesLayout->addWidget(box);
    series_box_[channel] = box;
    connect(box, &QCheckBox::toggled, this, [this, channel](bool shown) {
      QCPGraph *series = series_plot_[channel]->graph(series_graph_[channel]);
      series->setVisible(shown);
      if (shown)
      {
        series->addToLegend();
      }
      else
      {
        series->removeFromLegend();
      }
      series_plot_[channel]->replot();
    });
  }
}

void PanelWindow::buildTables()
{
  // "More": every number of the telemetry
  const QStringList rows = {"Velocity [m/s]",    "Acceleration [m/s2]", "Moments [N m]",   "Attitude [deg]",
                            "Tail [deg]",        "Wings",               "Forces (cycle)",  "Motor torque [mN m]"};
  ui->numbersTable->setColumnCount(4);
  ui->numbersTable->setRowCount(rows.size());
  ui->numbersTable->setHorizontalHeaderLabels({"x / first", "y / second", "z / third", "magnitude / note"});
  ui->numbersTable->setVerticalHeaderLabels(rows);
  ui->numbersTable->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  ui->numbersTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
  for (int row = 0; row < rows.size(); ++row)
  {
    for (int column = 0; column < 4; ++column)
    {
      ui->numbersTable->setItem(row, column, new QTableWidgetItem(QStringLiteral("-")));
    }
  }

  // "More": is every topic alive?
  ui->topicsTable->setColumnCount(3);
  ui->topicsTable->setRowCount(kTopicCount);
  ui->topicsTable->setHorizontalHeaderLabels({"messages", "rate [Hz]", "age [s]"});
  ui->topicsTable->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  ui->topicsTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
  QStringList topic_names;
  for (int topic = 0; topic < kTopicCount; ++topic)
  {
    topic_names << QString::fromLatin1(kTopicNames[topic]);
    for (int column = 0; column < 3; ++column)
    {
      ui->topicsTable->setItem(topic, column, new QTableWidgetItem(QStringLiteral("-")));
    }
  }
  ui->topicsTable->setVerticalHeaderLabels(topic_names);

  // "Lab": results of the frequency sweep
  ui->sweepTable->setColumnCount(6);
  ui->sweepTable->setHorizontalHeaderLabels(
      {"f command [Hz]", "f measured [Hz]", "lift [N]", "thrust [N]", "torque [mN m]", "wingbeats"});
  ui->sweepTable->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  ui->sweepTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
}

void PanelWindow::buildPlots()
{
  const char *const titles[3] = {"flight path", "angles [deg]", "forces and drive"};
  QCustomPlot *plots[3] = {ui->plotPath, ui->plotAttitude, ui->plotForces};
  for (int index = 0; index < 3; ++index)
  {
    stylePlot(plots[index]);
    plots[index]->yAxis->setLabel(QString::fromLatin1(titles[index]));
  }
  ui->plotForces->xAxis->setLabel(QStringLiteral("time [s]"));

  // Lab: one dot per wingbeat.  Graph 0 = old table, 1 = lift, 2 = thrust, 3 = motor torque (right axis).
  QCustomPlot *sweep = ui->sweepPlot;
  stylePlot(sweep);
  sweep->xAxis->setLabel(QStringLiteral("flapping frequency [Hz]"));
  sweep->yAxis->setLabel(QStringLiteral("cycle-averaged force [N]"));
  sweep->yAxis2->setLabel(QStringLiteral("mean motor torque [mN m]"));
  sweep->yAxis2->setVisible(true);
  sweep->xAxis->setRange(0.0, kMaxFrequency + 0.5);
  sweep->yAxis->setRange(-1.0, 11.0);
  sweep->yAxis2->setRange(0.0, 40.0);

  QVector<double> table_frequency;
  QVector<double> table_lift;
  for (int index = 0; index < 8; ++index)
  {
    table_frequency << index + 1.0;
    table_lift << kOldLiftTable[index];
  }
  QCPGraph *reference = sweep->addGraph();
  reference->setName(QStringLiteral("lift table of the original plugin"));
  reference->setPen(QPen(panel_style::kDimText, 1.5, Qt::DashLine));
  reference->setScatterStyle(QCPScatterStyle(QCPScatterStyle::ssCross, 7));
  reference->setData(table_frequency, table_lift);

  const QColor colours[3] = {panel_style::kAccent, panel_style::kWarm, QColor(0xE7, 0x1D, 0x36)};
  const char *const names[3] = {"lift", "thrust", "motor torque (right axis)"};
  for (int index = 0; index < 3; ++index)
  {
    QCPGraph *graph = index < 2 ? sweep->addGraph() : sweep->addGraph(sweep->xAxis, sweep->yAxis2);
    graph->setName(QString::fromLatin1(names[index]));
    graph->setLineStyle(QCPGraph::lsNone);
    graph->setScatterStyle(QCPScatterStyle(QCPScatterStyle::ssDisc, 5));
    graph->setPen(QPen(colours[index]));
  }
  // The weight: where the lift curve has to be for level flight.
  QCPGraph *weight = sweep->addGraph();
  weight->setName(QStringLiteral("weight of the bird"));
  weight->setPen(QPen(panel_style::kGood, 1.0, Qt::DotLine));
  weight->setData(QVector<double>() << 0.0 << kMaxFrequency + 0.5, QVector<double>() << kWeight << kWeight);
  sweep->replot();
}

// ------------------------------------------------------------------------------------------ telemetry

double PanelWindow::now() const
{
  return 0.001 * static_cast<double>(clock_.elapsed());
}

void PanelWindow::touch(Topic topic)
{
  ++topic_count_[topic];
  topic_last_seen_[topic] = now();
}

void PanelWindow::onHeight(double metres)
{
  latest_[kHeight] = metres;
  touch(kTopicHeight);
}

void PanelWindow::onAirspeed(double metres_per_second)
{
  latest_[kAirspeed] = metres_per_second;
  touch(kTopicAirspeed);
}

void PanelWindow::onVelocity(double x, double y, double z)
{
  velocity_[0] = x;
  velocity_[1] = y;
  velocity_[2] = z;
  latest_[kClimb] = z;
  touch(kTopicVelocity);
}

void PanelWindow::onAcceleration(double x, double y, double z)
{
  acceleration_[0] = x;
  acceleration_[1] = y;
  acceleration_[2] = z;
  touch(kTopicAcceleration);
}

void PanelWindow::onMoment(double roll, double pitch, double yaw)
{
  moment_[0] = roll;
  moment_[1] = pitch;
  moment_[2] = yaw;
  touch(kTopicMoment);
}

void PanelWindow::onAttitude(double roll, double pitch, double heading)
{
  latest_[kRoll] = roll * kRadToDeg;
  latest_[kPitch] = pitch * kRadToDeg;
  latest_[kHeading] = heading * kRadToDeg;
  touch(kTopicAttitude);
}

void PanelWindow::onLift(double newtons)
{
  latest_[kLift] = newtons;
  touch(kTopicLift);
}

void PanelWindow::onThrust(double newtons)
{
  latest_[kThrust] = newtons;
  touch(kTopicThrust);
}

void PanelWindow::onWingAngle(double radians)
{
  latest_[kWingAngle] = radians * kRadToDeg;
  touch(kTopicWingAngle);
}

void PanelWindow::onMotorTorque(double newton_metres)
{
  motor_torque_now_ = 1000.0 * newton_metres;
  touch(kTopicMotorTorque);
}

void PanelWindow::onMotorTorqueMean(double newton_metres)
{
  latest_[kTorque] = 1000.0 * newton_metres;
  touch(kTopicMotorTorqueMean);
}

void PanelWindow::onFlapFrequency(double hertz)
{
  latest_[kFrequency] = hertz;
  touch(kTopicFlapFrequency);
  // One message per completed wingbeat.  Lift, thrust and torque of the same wingbeat arrive
  // within milliseconds; they are collected a moment later, in refresh().
  beat_pending_ = true;
  beat_time_ = now();
  beat_frequency_ = hertz;
}

void PanelWindow::onElevator(double radians)
{
  latest_[kElevator] = radians * kRadToDeg;
  touch(kTopicElevator);
}

void PanelWindow::onTailDifferential(double radians)
{
  latest_[kDifferential] = radians * kRadToDeg;
  touch(kTopicDifferential);
}

// ------------------------------------------------------------------------------------- periodic update

void PanelWindow::refresh()
{
  const double time = now();
  ++tick_;

  // The drive reports a frequency only while it turns; after a second without wingbeats it is zero.
  if (topic_last_seen_[kTopicFlapFrequency] >= 0.0 && time - topic_last_seen_[kTopicFlapFrequency] > 1.5)
  {
    latest_[kFrequency] = 0.0;
  }

  consumeWingbeat(time);
  sampleHistories(time);
  updateInstruments();
  stepSweep(time);
  if (tick_ % 2 == 0)
  {
    updateNumbers();
    updateTimePlots(time);
  }
  if (tick_ % 20 == 0)
  {
    updateTopicTable(time);
  }

  // header: link lamp and flight clock
  const double age = topic_last_seen_[kTopicHeight] < 0.0 ? 1e9 : time - topic_last_seen_[kTopicHeight];
  const bool linked = age < 1.0;
  ui->linkLabel->setText(linked ? QStringLiteral("LIVE") : QStringLiteral("NO DATA"));
  ui->linkLabel->setStyleSheet(QStringLiteral("color: %1;").arg((linked ? panel_style::kGood : panel_style::kBad).name()));
  if (flying_)
  {
    const int seconds = static_cast<int>(time - flight_started_);
    ui->clockLabel->setText(QStringLiteral("%1:%2").arg(seconds / 60, 2, 10, QChar('0')).arg(seconds % 60, 2, 10, QChar('0')));
  }

  // recorder: one row per refresh
  if (record_file_.isOpen())
  {
    QTextStream out(&record_file_);
    out << number(time, 3);
    for (int channel = 0; channel < kChannelCount; ++channel)
    {
      out << ',' << QString::number(latest_[channel], 'g', 8);
    }
    for (int axis = 0; axis < 3; ++axis)
    {
      out << ',' << QString::number(velocity_[axis], 'g', 8);
    }
    for (int axis = 0; axis < 3; ++axis)
    {
      out << ',' << QString::number(acceleration_[axis], 'g', 8);
    }
    for (int axis = 0; axis < 3; ++axis)
    {
      out << ',' << QString::number(moment_[axis], 'g', 8);
    }
    out << ',' << number(0.01 * ui->throttleSlider->value(), 2) << ',' << number(ui->stickPad->pitch(), 2) << ','
        << number(ui->stickPad->roll(), 2) << ',' << number(head_stick_, 2) << '\n';
    ++recorded_rows_;
  }
}

void PanelWindow::consumeWingbeat(double time)
{
  if (!beat_pending_ || time - beat_time_ < 0.04)
  {
    return;
  }
  beat_pending_ = false;
  Beat beat;
  beat.time = beat_time_;
  beat.frequency = beat_frequency_;
  beat.lift = latest_[kLift];
  beat.thrust = latest_[kThrust];
  beat.torque = latest_[kTorque];
  beats_.append(beat);
  if (beats_.size() > 20000)
  {
    beats_.remove(0, 5000);
  }
  ui->sweepPlot->graph(1)->addData(beat.frequency, beat.lift);
  ui->sweepPlot->graph(2)->addData(beat.frequency, beat.thrust);
  ui->sweepPlot->graph(3)->addData(beat.frequency, beat.torque);
  if (beat.torque > ui->sweepPlot->yAxis2->range().upper)
  {
    ui->sweepPlot->yAxis2->setRange(0.0, 1.3 * beat.torque);
  }
  if (ui->tabWidget->currentWidget() == ui->tabLab)
  {
    ui->sweepPlot->replot();
  }
}

void PanelWindow::sampleHistories(double time)
{
  history_time_.append(time);
  for (int channel = 0; channel < kChannelCount; ++channel)
  {
    history_[channel].append(latest_[channel]);
  }
  // Drop what is older than the history length (in blocks, so this stays cheap).
  if (!history_time_.isEmpty() && time - history_time_.first() > kHistorySeconds + 20.0)
  {
    int drop = 0;
    while (drop < history_time_.size() && time - history_time_[drop] > kHistorySeconds)
    {
      ++drop;
    }
    history_time_.remove(0, drop);
    for (int channel = 0; channel < kChannelCount; ++channel)
    {
      history_[channel].remove(0, drop);
    }
  }
}

void PanelWindow::updateInstruments()
{
  ui->attitudeView->setAttitude(latest_[kRoll] / kRadToDeg, latest_[kPitch] / kRadToDeg, latest_[kHeading] / kRadToDeg);
  // Head: the panel only knows what it commanded (the model reports no head angle); 0.35 rad at full stick.
  ui->birdView->setSurfaces(latest_[kWingAngle] / kRadToDeg, latest_[kElevator] / kRadToDeg,
                            latest_[kDifferential] / kRadToDeg, -0.35 * head_stick_);
  ui->birdView->setForces(latest_[kLift] / kWeight, latest_[kThrust], latest_[kFrequency]);

  ui->gaugeSpeed->setValue(latest_[kAirspeed]);
  if (stick_height_)
  {
    height_target_ = latest_[kHeight];  // the height to hold follows the bird while the stick commands
    ui->gaugeHeight->setTarget(height_target_);
  }
  // The height scale follows the flight: 10 m, 20 m, 50 m ...
  double height_scale = 10.0;
  const double height_shown = std::min(1.0e5, std::max(latest_[kHeight], height_target_) * 1.15);
  while (height_scale < height_shown)
  {
    height_scale *= (height_scale < 15.0 || height_scale > 40.0) ? 2.0 : 2.5;
  }
  ui->gaugeHeight->configure(QStringLiteral("height"), QStringLiteral("m"), 0.0, height_scale, 2);
  ui->gaugeHeight->setValue(latest_[kHeight]);
  ui->gaugeFrequency->setValue(latest_[kFrequency]);
  ui->gaugeLift->setValue(latest_[kLift] / kWeight);

  const double speed = std::sqrt(velocity_[0] * velocity_[0] + velocity_[1] * velocity_[1] + velocity_[2] * velocity_[2]);
  const double acceleration = std::sqrt(acceleration_[0] * acceleration_[0] + acceleration_[1] * acceleration_[1] +
                                        acceleration_[2] * acceleration_[2]);
  ui->valueHeight->setText(number(latest_[kHeight], 3) + QStringLiteral(" m"));
  ui->valueVelocity->setText(number(speed, 2) + QStringLiteral(" m/s"));
  ui->valueAcceleration->setText(number(acceleration, 2) + QStringLiteral(" m/s2"));
  ui->valueFrequency->setText(number(latest_[kFrequency], 2) + QStringLiteral(" Hz"));
  ui->valueLift->setText(number(latest_[kLift], 2) + QStringLiteral(" N"));
  ui->valueThrust->setText(number(latest_[kThrust], 2) + QStringLiteral(" N"));
  ui->valueTorque->setText(number(latest_[kTorque], 1) + QStringLiteral(" mN m"));
}

void PanelWindow::updateNumbers()
{
  if (ui->tabWidget->currentWidget() != ui->tabMore)
  {
    return;
  }
  const auto set_row = [this](int row, const QString &a, const QString &b, const QString &c, const QString &d) {
    ui->numbersTable->item(row, 0)->setText(a);
    ui->numbersTable->item(row, 1)->setText(b);
    ui->numbersTable->item(row, 2)->setText(c);
    ui->numbersTable->item(row, 3)->setText(d);
  };
  const auto magnitude = [](const double *v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); };
  set_row(0, number(velocity_[0], 3), number(velocity_[1], 3), number(velocity_[2], 3), number(magnitude(velocity_), 3));
  set_row(1, number(acceleration_[0], 2), number(acceleration_[1], 2), number(acceleration_[2], 2),
          number(magnitude(acceleration_), 2));
  set_row(2, number(moment_[0], 4), number(moment_[1], 4), number(moment_[2], 4), QStringLiteral("roll, pitch, yaw"));
  set_row(3, number(latest_[kRoll], 1), number(latest_[kPitch], 1), number(latest_[kHeading], 1),
          QStringLiteral("bank, pitch, heading"));
  set_row(4, number(latest_[kElevator], 1), number(latest_[kDifferential], 1), QStringLiteral(""),
          QStringLiteral("elevator, differential"));
  set_row(5, number(latest_[kWingAngle], 1) + QStringLiteral(" deg"), number(latest_[kFrequency], 2) + QStringLiteral(" Hz"),
          QStringLiteral(""), QStringLiteral("flap angle, frequency"));
  set_row(6, number(latest_[kLift], 3) + QStringLiteral(" N"), number(latest_[kThrust], 3) + QStringLiteral(" N"),
          number(latest_[kLift] / kWeight, 2), QStringLiteral("lift, thrust, lift / weight"));
  set_row(7, number(motor_torque_now_, 2), number(latest_[kTorque], 2), QStringLiteral(""),
          QStringLiteral("now, mean of the last wingbeat"));
}

void PanelWindow::updateTopicTable(double time)
{
  const double interval = time - topic_rate_time_;
  for (int topic = 0; topic < kTopicCount; ++topic)
  {
    const double rate = interval > 0.0 ? (topic_count_[topic] - topic_count_before_[topic]) / interval : 0.0;
    topic_count_before_[topic] = topic_count_[topic];
    ui->topicsTable->item(topic, 0)->setText(QString::number(topic_count_[topic]));
    ui->topicsTable->item(topic, 1)->setText(number(rate, 1));
    ui->topicsTable->item(topic, 2)->setText(topic_last_seen_[topic] < 0.0 ? QStringLiteral("never")
                                                                           : number(time - topic_last_seen_[topic], 1));
  }
  topic_rate_time_ = time;
}

void PanelWindow::updateTimePlots(double time)
{
  if (plots_paused_ || ui->tabWidget->currentWidget() != ui->tabView)
  {
    return;
  }
  for (int channel = 0; channel < kChannelCount; ++channel)
  {
    series_plot_[channel]->graph(series_graph_[channel])->setData(history_time_, history_[channel]);
  }
  const double window = ui->windowSpin->value();
  QCustomPlot *plots[3] = {ui->plotPath, ui->plotAttitude, ui->plotForces};
  for (QCustomPlot *plot : plots)
  {
    plot->xAxis->setRange(time - window, time);
    plot->yAxis->rescale(true);  // to the visible series
    plot->yAxis->scaleRange(1.15, plot->yAxis->range().center());
    plot->replot();
  }
}

// ---------------------------------------------------------------------------------------------- pilot

void PanelWindow::setMode(const QString &text)
{
  ui->modeLabel->setText(text);
}

void PanelWindow::commandFrequency(double hertz)
{
  height_hold_ = false;
  stick_height_ = false;
  ui->gaugeHeight->clearTarget();
  ui->gaugeFrequency->setTarget(hertz);
  ui->throttleValue->setText(number(hertz, 2) + QStringLiteral(" Hz"));
  setMode(QStringLiteral("MANUAL  %1 Hz").arg(hertz, 0, 'f', 2));
  emit frequencyCommanded(hertz);
}

void PanelWindow::setThrottle(double hertz)
{
  // Moves the slider without its signal and commands the frequency in any case (the slider may
  // already stand at this value while the height controller is flying the bird).
  {
    const QSignalBlocker blocker(ui->throttleSlider);
    ui->throttleSlider->setValue(static_cast<int>(std::lround(100.0 * hertz)));
  }
  commandFrequency(hertz);
}

void PanelWindow::start()
{
  start_animation_->setDuration(200);
  start_animation_->setStartValue(QColor("white"));
  start_animation_->setEndValue(QColor("green"));
  start_animation_->start();
  ui->stopButton->setColor(QColor("white"));

  flying_ = true;
  flight_started_ = now();
  // After "start" the flapping controller holds the start height until a frequency is commanded.
  height_hold_ = true;
  stick_height_ = false;
  height_target_ = 0.0;
  ui->gaugeFrequency->clearTarget();
  setMode(QStringLiteral("HEIGHT HOLD  (start height)"));
  statusBar()->showMessage(
      QStringLiteral("Launched.  W / S climb and descend, A / D turn.  Up / Down: flapping frequency by hand."));
  emit startRequested();
}

void PanelWindow::stop()
{
  stop_animation_->setDuration(200);
  stop_animation_->setStartValue(QColor("white"));
  stop_animation_->setEndValue(QColor("red"));
  stop_animation_->start();
  ui->startButton->setColor(QColor("white"));

  flying_ = false;
  stick_height_ = false;
  if (ui->sweepButton->isChecked())
  {
    ui->sweepButton->setChecked(false);
  }
  setMode(QStringLiteral("PAUSED"));
  statusBar()->showMessage(QStringLiteral("Simulation paused."));
  emit stopRequested();
}

void PanelWindow::throttleMoved(int value)
{
  commandFrequency(0.01 * value);
}

void PanelWindow::stickMoved(double roll, double pitch)
{
  // While the height controller is on, the pitch stick also commands climb (back) and descent
  // (forward): the flapping controller listens to the same stick and moves the height it holds.
  // After flapping by hand the stick first gives the height back to that controller, at the height
  // the bird has now.
  const bool commands_height = flying_ && std::fabs(pitch) > 0.05;
  if (commands_height && !height_hold_)
  {
    height_hold_ = true;
    height_target_ = latest_[kHeight];
    ui->gaugeFrequency->clearTarget();
    emit heightSetpointCommanded(height_target_);
  }
  emit rollStickChanged(roll);
  emit pitchStickChanged(pitch);

  if (commands_height)
  {
    stick_height_ = true;
    setMode(pitch > 0.0 ? QStringLiteral("CLIMB") : QStringLiteral("DESCEND"));
  }
  else if (stick_height_)
  {
    // Let go: the controller lets the climb run out and holds where the bird comes to rest, about
    // one second of its present climb rate further on (the number shown is this estimate).
    stick_height_ = false;
    height_target_ = latest_[kHeight] + 1.0 * velocity_[2];
    ui->gaugeHeight->setTarget(height_target_);
    setMode(QStringLiteral("HEIGHT HOLD  %1 m").arg(height_target_, 0, 'f', 1));
  }
}

void PanelWindow::headMoved(int value)
{
  head_stick_ = 0.01 * value;
  emit headStickChanged(head_stick_);
}

void PanelWindow::headReleased()
{
  ui->headSlider->setValue(0);  // springs back like the stick
}

void PanelWindow::holdHeight()
{
  height_hold_ = true;
  height_target_ = ui->heightSpin->value();
  ui->gaugeHeight->setTarget(height_target_);
  ui->gaugeFrequency->clearTarget();
  setMode(QStringLiteral("HEIGHT HOLD  %1 m").arg(height_target_, 0, 'f', 1));
  emit heightSetpointCommanded(height_target_);
}

void PanelWindow::keyPressEvent(QKeyEvent *event)
{
  switch (event->key())
  {
    case Qt::Key_A:
      ui->stickPad->setStick(-1.0, ui->stickPad->pitch());
      break;
    case Qt::Key_D:
      ui->stickPad->setStick(1.0, ui->stickPad->pitch());
      break;
    case Qt::Key_W:
      ui->stickPad->setStick(ui->stickPad->roll(), 1.0);
      break;
    case Qt::Key_S:
      ui->stickPad->setStick(ui->stickPad->roll(), -1.0);
      break;
    case Qt::Key_Up:
      ui->throttleSlider->setValue(ui->throttleSlider->value() + 50);
      break;
    case Qt::Key_Down:
      ui->throttleSlider->setValue(ui->throttleSlider->value() - 50);
      break;
    case Qt::Key_H:
      showHelp();
      break;
    default:
      QMainWindow::keyPressEvent(event);
      break;
  }
}

void PanelWindow::keyReleaseEvent(QKeyEvent *event)
{
  if (event->isAutoRepeat())
  {
    QMainWindow::keyReleaseEvent(event);
    return;
  }
  switch (event->key())
  {
    case Qt::Key_A:
    case Qt::Key_D:
      ui->stickPad->setStick(0.0, ui->stickPad->pitch());
      break;
    case Qt::Key_W:
    case Qt::Key_S:
      ui->stickPad->setStick(ui->stickPad->roll(), 0.0);
      break;
    default:
      QMainWindow::keyReleaseEvent(event);
      break;
  }
}

void PanelWindow::showHelp()
{
  QMessageBox::information(
      this, QStringLiteral("bird2 flight lab"),
      QStringLiteral("Flying\n"
                     "  start / stop\t\trun and launch / pause the simulation\n"
                     "  W / S\t\t\tclimb / descend: nose up / down, and the height\n"
                     "  \t\t\tcontroller flaps faster / slower; let go = hold this height\n"
                     "  \t\t\t(a descent levels out 1 m above the ground)\n"
                     "  A / D\t\t\tturn left / turn right\n"
                     "  Up / Down\t\tflapping frequency +/- 0.5 Hz by hand (height controller\n"
                     "  \t\t\toff; W or S give the height back to it)\n"
                     "  Hold height\t\tthe controller goes to the height set next to the button\n\n"
                     "Research\n"
                     "  REC\t\t\twrites every signal to a CSV file, 20 rows per second\n"
                     "  View\t\t\ttime plots; tick the series, pause, print, save\n"
                     "  Lab\t\t\tone dot per wingbeat: lift, thrust and motor torque against\n"
                     "  \t\t\tfrequency; Run sweep steps through the frequencies by itself\n"
                     "  More\t\t\tall numbers, and whether every topic is alive"));
}

// ------------------------------------------------------------------------------- recorder, plots, files

bool PanelWindow::writeTable(const QString &path, const QStringList &header, const QVector<QStringList> &rows)
{
  QFile file(path);
  if (!file.open(QIODevice::WriteOnly | QIODevice::Text))
  {
    QMessageBox::warning(this, QStringLiteral("Save"), QStringLiteral("Cannot write %1").arg(path));
    return false;
  }
  QTextStream out(&file);
  out << header.join(',') << '\n';
  for (const QStringList &row : rows)
  {
    out << row.join(',') << '\n';
  }
  statusBar()->showMessage(QStringLiteral("Saved %1 (%2 rows)").arg(path).arg(rows.size()));
  return true;
}

void PanelWindow::toggleRecording(bool on)
{
  if (!on)
  {
    if (record_file_.isOpen())
    {
      record_file_.close();
      statusBar()->showMessage(
          QStringLiteral("Recording saved: %1 (%2 rows)").arg(record_file_.fileName()).arg(recorded_rows_));
    }
    return;
  }
  const QString name =
      QStringLiteral("bird2_log_%1.csv").arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss")));
  record_file_.setFileName(QDir::current().filePath(name));
  if (!record_file_.open(QIODevice::WriteOnly | QIODevice::Text))
  {
    statusBar()->showMessage(QStringLiteral("Cannot write %1").arg(record_file_.fileName()));
    ui->recordButton->setChecked(false);
    return;
  }
  recorded_rows_ = 0;
  QTextStream out(&record_file_);
  out << "time_s";
  for (int channel = 0; channel < kChannelCount; ++channel)
  {
    out << ',' << QString::fromLatin1(kSeries[channel].name).toLower().replace(' ', '_') << '_'
        << QString::fromLatin1(kSeries[channel].unit).replace(' ', '_').replace('/', QStringLiteral("_per_"));
  }
  out << ",vx_mps,vy_mps,vz_mps,ax_mps2,ay_mps2,az_mps2,moment_roll_Nm,moment_pitch_Nm,moment_yaw_Nm,"
         "throttle_command_hz,pitch_stick,roll_stick,head_stick\n";
  statusBar()->showMessage(QStringLiteral("Recording to %1").arg(record_file_.fileName()));
}

void PanelWindow::togglePlotPause(bool paused)
{
  plots_paused_ = paused;
  ui->pauseButton->setText(paused ? QStringLiteral("Resume") : QStringLiteral("Pause"));
}

void PanelWindow::clearPlots()
{
  history_time_.clear();
  for (int channel = 0; channel < kChannelCount; ++channel)
  {
    history_[channel].clear();
    series_plot_[channel]->graph(series_graph_[channel])->setData(history_time_, history_[channel]);
  }
  ui->plotPath->replot();
  ui->plotAttitude->replot();
  ui->plotForces->replot();
}

void PanelWindow::printPlots()
{
  const QString path = QFileDialog::getSaveFileName(this, QStringLiteral("Print the plots"), QStringLiteral("bird2_plots.png"),
                                                    QStringLiteral("PNG image (*.png);;PDF document (*.pdf)"));
  if (path.isEmpty())
  {
    return;
  }
  // One file per plot: <name>_path, <name>_angles, <name>_forces.
  const int dot = path.lastIndexOf('.');
  const QString stem = dot > 0 ? path.left(dot) : path;
  const bool pdf = path.endsWith(QStringLiteral(".pdf"), Qt::CaseInsensitive);
  const QString extension = pdf ? QStringLiteral(".pdf") : QStringLiteral(".png");
  QCustomPlot *plots[3] = {ui->plotPath, ui->plotAttitude, ui->plotForces};
  const char *const suffixes[3] = {"_path", "_angles", "_forces"};
  bool saved = true;
  for (int index = 0; index < 3; ++index)
  {
    const QString file = stem + QString::fromLatin1(suffixes[index]) + extension;
    saved = (pdf ? plots[index]->savePdf(file) : plots[index]->savePng(file)) && saved;
  }
  statusBar()->showMessage(saved ? QStringLiteral("Plots saved as %1_*%2").arg(stem, extension)
                                 : QStringLiteral("Could not save the plots to %1").arg(stem));
}

void PanelWindow::saveHistory()
{
  const QString path = QFileDialog::getSaveFileName(this, QStringLiteral("Save the plotted history"),
                                                    QStringLiteral("bird2_history.csv"), QStringLiteral("CSV (*.csv)"));
  if (path.isEmpty())
  {
    return;
  }
  QStringList header = {QStringLiteral("time_s")};
  for (int channel = 0; channel < kChannelCount; ++channel)
  {
    header << QStringLiteral("%1 [%2]").arg(QString::fromLatin1(kSeries[channel].name),
                                            QString::fromLatin1(kSeries[channel].unit));
  }
  QVector<QStringList> rows;
  rows.reserve(history_time_.size());
  for (int index = 0; index < history_time_.size(); ++index)
  {
    QStringList row = {number(history_time_[index], 3)};
    for (int channel = 0; channel < kChannelCount; ++channel)
    {
      row << QString::number(history_[channel][index], 'g', 8);
    }
    rows.append(row);
  }
  writeTable(path, header, rows);
}

// ------------------------------------------------------------------------------------- frequency sweep

void PanelWindow::toggleSweep(bool on)
{
  sweep_running_ = on;
  ui->sweepButton->setText(on ? QStringLiteral("Stop sweep") : QStringLiteral("Run sweep"));
  if (!on)
  {
    ui->sweepStatus->setText(QStringLiteral("idle"));
    return;
  }
  sweep_frequency_ = ui->sweepFromSpin->value();
  sweep_step_started_ = now();
  setThrottle(sweep_frequency_);
  ui->sweepStatus->setText(QStringLiteral("at %1 Hz ...").arg(sweep_frequency_, 0, 'f', 2));
}

void PanelWindow::stepSweep(double time)
{
  if (!sweep_running_ || time - sweep_step_started_ < ui->sweepDwellSpin->value())
  {
    return;
  }
  finishSweepStep(time);
  const double step = std::max(0.05, ui->sweepStepSpin->value());
  const double last = ui->sweepToSpin->value();
  const bool rising = last >= ui->sweepFromSpin->value();
  sweep_frequency_ += rising ? step : -step;
  const bool done = rising ? sweep_frequency_ > last + 1e-9 : sweep_frequency_ < last - 1e-9;
  if (done)
  {
    ui->sweepButton->setChecked(false);  // -> toggleSweep(false)
    ui->sweepStatus->setText(QStringLiteral("finished: %1 steps").arg(ui->sweepTable->rowCount()));
    return;
  }
  sweep_step_started_ = time;
  setThrottle(sweep_frequency_);
  ui->sweepStatus->setText(QStringLiteral("at %1 Hz ...").arg(sweep_frequency_, 0, 'f', 2));
}

void PanelWindow::finishSweepStep(double time)
{
  // Mean over the wingbeats of the second half of the step: the first half is left for settling.
  const double from = sweep_step_started_ + 0.5 * (time - sweep_step_started_);
  double frequency = 0.0;
  double lift = 0.0;
  double thrust = 0.0;
  double torque = 0.0;
  int count = 0;
  for (const Beat &beat : beats_)
  {
    if (beat.time >= from)
    {
      frequency += beat.frequency;
      lift += beat.lift;
      thrust += beat.thrust;
      torque += beat.torque;
      ++count;
    }
  }
  const double divisor = count > 0 ? count : 1;
  const int row = ui->sweepTable->rowCount();
  ui->sweepTable->setRowCount(row + 1);
  const QString cells[6] = {number(sweep_frequency_, 2), number(frequency / divisor, 3), number(lift / divisor, 3),
                            number(thrust / divisor, 3), number(torque / divisor, 2), QString::number(count)};
  for (int column = 0; column < 6; ++column)
  {
    ui->sweepTable->setItem(row, column, new QTableWidgetItem(cells[column]));
  }
  ui->sweepTable->scrollToBottom();
}

void PanelWindow::clearSweep()
{
  ui->sweepTable->setRowCount(0);
  beats_.clear();
  for (int graph = 1; graph <= 3; ++graph)
  {
    ui->sweepPlot->graph(graph)->setData(QVector<double>(), QVector<double>());
  }
  ui->sweepPlot->replot();
}

void PanelWindow::saveSweep()
{
  const QString path = QFileDialog::getSaveFileName(this, QStringLiteral("Save the sweep"), QStringLiteral("bird2_sweep.csv"),
                                                    QStringLiteral("CSV (*.csv)"));
  if (path.isEmpty())
  {
    return;
  }
  // With sweep rows: the table.  Without: every wingbeat seen so far.
  QVector<QStringList> rows;
  if (ui->sweepTable->rowCount() > 0)
  {
    for (int row = 0; row < ui->sweepTable->rowCount(); ++row)
    {
      QStringList cells;
      for (int column = 0; column < ui->sweepTable->columnCount(); ++column)
      {
        cells << ui->sweepTable->item(row, column)->text();
      }
      rows.append(cells);
    }
    writeTable(path,
               QStringList{"commanded_frequency_hz", "measured_frequency_hz", "lift_N", "thrust_N",
                           "motor_torque_mean_mNm", "wingbeats_averaged"},
               rows);
    return;
  }
  for (const Beat &beat : beats_)
  {
    rows.append(QStringList{number(beat.time, 3), number(beat.frequency, 4), number(beat.lift, 4),
                            number(beat.thrust, 4), number(beat.torque, 3)});
  }
  writeTable(path, QStringList{"panel_time_s", "frequency_hz", "lift_N", "thrust_N", "motor_torque_mean_mNm"}, rows);
}
