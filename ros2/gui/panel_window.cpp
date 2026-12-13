#include "panel_window.h"

#include <algorithm>
#include <cmath>

#include <QApplication>
#include <QCheckBox>
#include <QDateTime>
#include <QDir>
#include <QFileDialog>
#include <QHeaderView>
#include <QFormLayout>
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
#include "ui_flight_lab.h"

namespace
{
const double kRadToDeg = 57.29577951308232;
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
    {"Pitch mix", "deg", 1, QColor(0xE7, 0x1D, 0x36), false},
    {"Roll mix", "deg", 1, QColor(0x9B, 0x5D, 0xE5), false},
    {"Wing angle", "deg", 1, QColor(0x5B, 0x8D, 0xEF), false},
    {"Lift", "N", 2, QColor(0x2E, 0xC4, 0xB6), true},
    {"Thrust", "N", 2, QColor(0xFF, 0x9F, 0x1C), true},
    {"Crank rate", "Hz", 2, QColor(0xA8, 0xA8, 0xA8), true},
    {"Cycle torque", "mN m", 2, QColor(0xE7, 0x1D, 0x36), false},
    {"Drive power", "W", 2, QColor(0x94, 0xD2, 0xBD), false},
    {"Motor current", "A", 2, QColor(0x9B, 0x5D, 0xE5), false},
    {"Battery", "%", 2, QColor(0x5B, 0x8D, 0xEF), false},
};

const char *const kTopicNames[] = {
    "height", "airspeed", "flap_frequency", "electrical_power", "current", "state_of_charge",
    "wing_angle", "lift", "thrust", "motor_torque", "frequency_setpoint", "height_setpoint",
    "velocity", "acceleration", "moment", "attitude", "mixer", "height_hold", "wingbeat"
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
  plot->axisRect()->insetLayout()->setInsetAlignment(0, Qt::AlignTop | Qt::AlignLeft);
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

PanelWindow::PanelWindow(const PanelProfile &profile, QWidget *parent)
    : QMainWindow(parent), profile_(profile), ui(new Ui::MainWindow)
{
  static_assert(sizeof(kTopicNames) / sizeof(*kTopicNames) == kTopicCount);
  static_assert(sizeof(kSeries) / sizeof(*kSeries) == kChannelCount);
  ui->setupUi(this);
  setWindowTitle(tr("%1 — Ornithopter flight lab").arg(profile_.model));
  ui->titleLabel->setText(tr("Flight lab   /   %1").arg(profile_.model));
  ui->readoutBox->setTitle(tr("Flight data   ·   %1 g").arg(number(profile_.weight * 1000.0 / 9.81, 1)));
  ui->throttleSlider->setMaximum(static_cast<int>(std::lround(100 * profile_.max_frequency)));
  ui->captionPower->setText(tr("power (cycle)"));
  ui->captionCurrent->setText(tr("motor current (now)"));
  ui->throttleSlider->setValue(static_cast<int>(std::lround(100 * profile_.trim_frequency)));
  ui->throttleValue->setText(number(profile_.trim_frequency, 2) + " Hz");
  ui->throttleSlider->setSingleStep(10);
  ui->throttleSlider->setPageStep(50);
  ui->throttleSlider->setFocusPolicy(Qt::NoFocus);
  ui->yawSlider->setFocusPolicy(Qt::NoFocus);
  ui->yawSlider->setInvertedAppearance(true);  // positive ROS yaw is left
  ui->yawCaption->setText(profile_.yaw_mix ? tr("Yaw    + left   /   − right") : tr("Yaw   ·   no rudder mix"));
  ui->yawSlider->setToolTip(tr("Yaw stick (+ left); response depends on the loaded control mixer."));
  ui->heightSpin->setValue(profile_.launch_height);
  auto *limits = new QGroupBox(tr("Airframe"), ui->pilotBox);
  auto *details = new QFormLayout(limits);
  details->setLabelAlignment(Qt::AlignLeft);
  const auto row = [details](const QString &label, const QString &value) {
    auto *field = new QLabel(value);
    field->setAlignment(Qt::AlignRight);
    field->setProperty("role", "value");
    details->addRow(label, field);
  };
  row(tr("Launch"), tr("%1 m/s  ·  %2 m").arg(number(profile_.launch_speed, 1), number(profile_.launch_height, 1)));
  row(tr("Frequency trim"), profile_.powered ? number(profile_.trim_frequency, 3) + " Hz" : tr("glider"));
  row(tr("Frequency limit"), profile_.powered ? number(profile_.max_frequency, 2) + " Hz" : tr("—"));
  row(tr("Weight"), number(profile_.weight, 3) + " N");
  ui->pilotLayout->addWidget(limits);
  ui->holdToggleButton->setToolTip(tr("Capture the current height, or return to the manual frequency."));
  ui->sweepToSpin->setMaximum(profile_.max_frequency);
  ui->sweepFromSpin->setMaximum(profile_.max_frequency);
  ui->sweepFromSpin->setValue(std::max(0.5, profile_.trim_frequency - 0.5));
  ui->sweepToSpin->setValue(std::min(profile_.max_frequency, profile_.trim_frequency + 0.5));
  ui->sweepStepSpin->setValue(0.5);
  ui->sweepTable->setMinimumWidth(464);
  connect(ui->tabWidget, &QTabWidget::currentChanged, this, [this] {
    releaseSticks();
    if (ui->tabWidget->currentWidget() == ui->tabLab)
      ui->sweepPlot->replot(QCustomPlot::rpQueuedReplot);
  });
  ui->stopButton->setToolTip(tr("Pause or resume the entire Gazebo world without relaunching."));
  ui->startButton->setToolTip(tr("Reset the model and launch at its configured speed and height."));
  qApp->setStyleSheet(panel_style::kStyleSheet);
  setFocusPolicy(Qt::StrongFocus);
  clock_.start();

  // start / stop with the animated colours of the original panel
  start_animation_ = new QPropertyAnimation(ui->startButton, "color", this);
  stop_animation_ = new QPropertyAnimation(ui->stopButton, "color", this);
  connect(ui->startButton, &QPushButton::clicked, this, &PanelWindow::start);
  connect(ui->stopButton, &QPushButton::clicked, this, &PanelWindow::togglePause);
  connect(ui->helpButton, &QAbstractButton::clicked, this, &PanelWindow::showHelp);
  connect(ui->recordButton, &QPushButton::toggled, this, &PanelWindow::toggleRecording);

  // pilot controls
  connect(ui->throttleSlider, &QSlider::valueChanged, this, [this](int value) {
    ui->sweepButton->setChecked(false);
    commandFrequency(0.01 * value);
  });
  connect(ui->stickPad, &StickPad::moved, this, &PanelWindow::commandSticks);
  connect(ui->yawSlider, &QSlider::valueChanged, this, &PanelWindow::commandSticks);
  connect(ui->yawSlider, &QSlider::sliderReleased, this, [this] { ui->yawSlider->setValue(0); });
  connect(ui->holdButton, &QPushButton::clicked, this, &PanelWindow::holdHeight);
  connect(ui->heightSpin, &QDoubleSpinBox::editingFinished, this, [this] { setFocus(); });
  connect(ui->holdToggleButton, &QPushButton::clicked, this, [this] {
    ui->sweepButton->setChecked(false);
    if (height_hold_)
    {
      // Avoid a surprise motor cut when the first action after launch is
      // switching from hold to manual: take over at the current setpoint.
      setThrottle(frequency_target_);
    }
    emit heightHoldCommanded(!height_hold_);
  });
  connect(ui->glideButton, &QPushButton::clicked, this, [this] {
    ui->sweepButton->setChecked(false);
    setThrottle(0.0);
  });

  // gauges
  ui->gaugeSpeed->configure(QStringLiteral("airspeed"), QStringLiteral("m/s"), 0.0, std::max(15.0, profile_.launch_speed * 1.5), 1);
  ui->gaugeHeight->configure(QStringLiteral("height"), QStringLiteral("m"), 0.0, 10.0, 2);
  ui->gaugeFrequency->configure(QStringLiteral("flapping"), QStringLiteral("Hz"), 0.0, profile_.max_frequency, 2);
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
  setMode(tr("IDLE"));
  updateControls();
  statusBar()->showMessage(tr("Waiting for /%1/telemetry and the ROS bridge…").arg(profile_.model));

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
    if (channel == kCharge && !profile_.battery)
    {
      box->setEnabled(false);
      box->setToolTip(tr("This airframe does not simulate battery discharge."));
    }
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
                            "Mixer [deg]", "Wings", "Forces (cycle)", "Motor torque [mN m]",
                            "Drive", "Targets"};
  ui->numbersTable->setColumnCount(4);
  ui->numbersTable->setRowCount(rows.size());
  ui->numbersTable->setHorizontalHeaderLabels({"x / first", "y / second", "z / third", "norm / note"});
  ui->numbersTable->setVerticalHeaderLabels(rows);
  ui->numbersTable->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  ui->numbersTable->horizontalHeader()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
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
  ui->topicsTable->setHorizontalHeaderLabels({"Count", "Hz", "Age (s)"});
  ui->topicsTable->horizontalHeader()->setMinimumSectionSize(54);
  ui->topicsTable->verticalHeader()->setDefaultSectionSize(26);
  ui->topicsBox->setTitle(tr("Telemetry   /%1/telemetry/").arg(profile_.model));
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
  for (int row = 0; row < kTopicCount; ++row)
    ui->topicsTable->verticalHeaderItem(row)->setToolTip(topicName(static_cast<Topic>(row)));

  // "Lab": results of the frequency sweep
  ui->sweepTable->setColumnCount(7);
  ui->sweepTable->setHorizontalHeaderLabels(
      {"Set\nHz", "Mean\nHz", "Lift\nN", "Thrust\nN", "Torque\nmN m", "Power\nW", "Beats"});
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
  sweep->xAxis->setRange(0.0, profile_.max_frequency + 0.5);
  sweep->yAxis->setRange(-1.0, std::max(11.0, profile_.weight * 2.0));
  sweep->yAxis2->setRange(0.0, 40.0);

  QVector<double> table_frequency;
  QVector<double> table_lift;
  for (int index = 0; index < 8; ++index)
  {
    table_frequency << index + 1.0;
    table_lift << kOldLiftTable[index];
  }
  QCPGraph *reference = sweep->addGraph();
  reference->setName(tr("v2 lift table (reference)"));
  auto *referenceToggle = new QCheckBox(tr("Overlay original v2 lift table"), ui->sweepBox);
  ui->sweepForm->addWidget(referenceToggle, ui->sweepForm->rowCount(), 0, 1, 2);
  reference->setVisible(false);
  reference->removeFromLegend();
  connect(referenceToggle, &QCheckBox::toggled, this, [sweep, reference](bool on) {
    reference->setVisible(on);
    if (on)
      reference->addToLegend();
    else
      reference->removeFromLegend();
    sweep->replot();
  });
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
  weight->setName(tr("%1 weight").arg(profile_.model));
  weight->setPen(QPen(panel_style::kGood, 1.0, Qt::DotLine));
  weight->setData(QVector<double>() << 0.0 << profile_.max_frequency + 0.5, QVector<double>() << profile_.weight << profile_.weight);
  sweep->replot();
}

// ------------------------------------------------------------------------------------------ telemetry

QString PanelWindow::topicName(Topic topic) const
{
  return QStringLiteral("/%1/telemetry/%2").arg(profile_.model, QString::fromLatin1(kTopicNames[topic]));
}

double PanelWindow::wallTime() const
{
  return 0.001 * static_cast<double>(clock_.elapsed());
}

void PanelWindow::touch(Topic topic)
{
  ++topic_count_[topic];
  topic_last_seen_[topic] = wallTime();
}

void PanelWindow::simulationTime(double time)
{
  // Clock rewinds after a world reset. Never append decreasing times to QCustomPlot.
  if (clock_seen_ && time < sim_time_ - 1e-6)
  {
    ui->sweepButton->setChecked(false);
    ui->recordButton->setChecked(false);
    clearPlots();
    clearSweep();
    flying_ = false;
    last_sample_ = -1.0;
    flight_started_ = time;
    setMode(tr("IDLE"));
  }
  sim_time_ = time;
  clock_seen_ = true;
}

void PanelWindow::telemetry(Topic topic, double x, double y, double z)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
    return;
  touch(topic);
  const auto store = [x,y,z](double *v) {
    v[0] = x;
    v[1] = y;
    v[2] = z;
  };
  switch (topic)
  {
    case kTopicHeight:
      latest_[kHeight] = x;
      fresh_ = true;
      break;
    case kTopicAirspeed: latest_[kAirspeed] = x; break;
    case kTopicFlapFrequency: latest_[kFrequency] = x; break;
    case kTopicPower: latest_[kPower] = x; break;
    case kTopicCurrent: latest_[kCurrent] = x; break;
    case kTopicCharge: latest_[kCharge] = 100 * x; break;
    case kTopicWingAngle: latest_[kWingAngle] = x * kRadToDeg; break;
    case kTopicLift: latest_[kLift] = x; break;
    case kTopicThrust: latest_[kThrust] = x; break;
    case kTopicMotorTorque: motor_torque_now_ = x * 1000; break;
    case kTopicFrequencyTarget: frequency_target_ = x; break;
    case kTopicHeightTarget: height_target_ = x; break;
    case kTopicVelocity:
      store(velocity_);
      latest_[kClimb] = z;
      break;
    case kTopicAcceleration: store(acceleration_); break;
    case kTopicMoment: store(moment_); break;
    case kTopicAttitude:
      latest_[kRoll] = x * kRadToDeg;
      latest_[kPitch] = y * kRadToDeg;
      latest_[kHeading] = z * kRadToDeg;
      break;
    case kTopicMixer:
      latest_[kElevator] = x * kRadToDeg;
      latest_[kDifferential] = y * kRadToDeg;
      yaw_command_ = z * kRadToDeg;
      break;
    case kTopicHeightHold: height_hold_ = (x != 0.0); break;
    default: break;
  }
}

void PanelWindow::wingbeat(double time, double frequency, double lift, double thrust, double torque, double power)
{
  if (frequency <= 0 || (!beats_.isEmpty() && time <= beats_.last().time))
    return;
  touch(kTopicWingbeat);
  latest_[kTorque] = torque * 1000.0;
  const Beat beat{time, frequency, lift, thrust, latest_[kTorque], power};
  beats_.append(beat);
  if (beats_.size() > 20000)
  {
    beats_.remove(0, 5000);
    // Keep the Lab graph bounded as well as its CSV buffer.
    for (int i = 1; i <= 3; ++i)
      ui->sweepPlot->graph(i)->data()->clear();
    for (const auto &old : beats_)
    {
      ui->sweepPlot->graph(1)->addData(old.frequency, old.lift);
      ui->sweepPlot->graph(2)->addData(old.frequency, old.thrust);
      ui->sweepPlot->graph(3)->addData(old.frequency, old.torque);
    }
  }
  else
  {
    ui->sweepPlot->graph(1)->addData(beat.frequency, beat.lift);
    ui->sweepPlot->graph(2)->addData(beat.frequency, beat.thrust);
    ui->sweepPlot->graph(3)->addData(beat.frequency, beat.torque);
  }
  // Include the zero-force line. Keep y ranges stable when only one cycle has arrived.
  const double force_hi = std::max({lift, thrust, profile_.weight});
  const double force_lo = std::min({lift, thrust, 0.0});
  const auto current_range = ui->sweepPlot->yAxis->range();
  if (force_hi > current_range.upper || force_lo < current_range.lower)
    ui->sweepPlot->yAxis->setRange(std::min(current_range.lower, 1.15 * force_lo),
                                   std::max(current_range.upper, 1.15 * force_hi));
  if (beat.torque > ui->sweepPlot->yAxis2->range().upper)
    ui->sweepPlot->yAxis2->setRange(0.0, 1.3 * beat.torque);
  if (ui->tabWidget->currentWidget() == ui->tabLab)
    ui->sweepPlot->replot(QCustomPlot::rpQueuedReplot);
}

// The wall clock measures transport health only. A paused or slow simulator must
// not advance the recorder, experiment dwell periods or flight clock.
void PanelWindow::refresh()
{
  ++tick_;
  const double wall = wallTime();
  const bool live = topic_last_seen_[kTopicHeight] >= 0 && wall - topic_last_seen_[kTopicHeight] < 1.5;
  const QString lamp = paused_ ? tr("PAUSED") : !live ? tr("NO DATA") : !clock_seen_ ? tr("NO CLOCK") : tr("LIVE");
  if (ui->linkLabel->text() != lamp)
  {
    ui->linkLabel->setText(lamp);
    const auto colour = paused_ ? panel_style::kWarm : live && clock_seen_ ? panel_style::kGood : panel_style::kBad;
    ui->linkLabel->setStyleSheet(QStringLiteral("color: %1;").arg(colour.name()));
  }
  if (wall - topic_rate_time_ >= 1.0)
    updateTopicTable(wall);
  if (tick_ % 2 == 0)
    updateNumbers();
  if (!fresh_ || !live || paused_ || !clock_seen_ || sim_time_ <= last_sample_)
    return;
  fresh_ = false;
  last_sample_ = sim_time_;
  const double time = sim_time_;
  sampleHistories(time);
  updateInstruments();
  stepSweep(time);
  if (tick_ % 2 == 0)
    updateTimePlots(time);
  if (flying_)
  {
    const int seconds = static_cast<int>(std::max(0.0, time - flight_started_));
    ui->clockLabel->setText(QStringLiteral("%1:%2").arg(seconds / 60, 2, 10, QChar('0')).arg(seconds % 60, 2, 10, QChar('0')));
  }
  if (record_file_.isOpen())
  {
    QTextStream out(&record_file_);
    out << number(time, 4);
    for (int channel = 0; channel < kChannelCount; ++channel)
    {
      out << ',';
      if (channel != kCharge || profile_.battery)
        out << QString::number(latest_[channel], 'g', 8);
    }
    for (const double *vector : {velocity_, acceleration_, moment_})
      for (int axis = 0; axis < 3; ++axis)
        out << ',' << QString::number(vector[axis], 'g', 8);
    out << ',' << number(frequency_target_, 3) << ',' << number(ui->stickPad->pitch(), 2) << ','
        << number(ui->stickPad->roll(), 2) << ',' << number(0.01 * ui->yawSlider->value(), 2)
        << ',' << int(height_hold_) << ',' << number(height_target_, 3) << '\n';
    ++recorded_rows_;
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
  // The tail is a visualisation of mixer demands, not a measured surface sensor.
  ui->birdView->setSurfaces(latest_[kWingAngle] / kRadToDeg, latest_[kElevator] / kRadToDeg,
                            latest_[kDifferential] / kRadToDeg, 0.0);
  const bool recent = !beats_.isEmpty() && beats_.last().time >= flight_started_ && sim_time_ - beats_.last().time <
                      std::max(1.0, 2.0 / beats_.last().frequency);
  const double frequency = recent ? beats_.last().frequency : latest_[kFrequency];
  const double lift = recent ? latest_[kLift] : 0.0;
  const double thrust = recent ? latest_[kThrust] : 0.0;
  ui->birdView->setForces(lift / profile_.weight, thrust, frequency);
  ui->gaugeSpeed->setValue(latest_[kAirspeed]);
  if (height_hold_)
    ui->gaugeHeight->setTarget(height_target_);
  else
    ui->gaugeHeight->clearTarget();
  ui->gaugeFrequency->setTarget(frequency_target_);
  ui->holdToggleButton->setText(height_hold_ ? tr("Manual") : tr("Hold here"));
  if (!height_hold_ && !ui->throttleSlider->isSliderDown())
  {
    const QSignalBlocker blocker(ui->throttleSlider);
    ui->throttleSlider->setValue(static_cast<int>(std::lround(100 * frequency_target_)));
    ui->throttleValue->setText(number(frequency_target_, 2) + " Hz");
  }
  else if (height_hold_)
    ui->throttleValue->setText(tr("AUTO"));
  if (!profile_.powered)
    setMode(tr("GLIDER"));
  else if (height_hold_)
    setMode(tr("HOLD  %1 m").arg(number(height_target_, 1)));
  else if (frequency_target_ > 0.0)
    setMode(tr("MANUAL  %1 Hz").arg(number(frequency_target_, 2)));
  else
    setMode(flying_ ? tr("MOTOR OFF") : tr("IDLE"));
  // The height scale follows the flight: 10 m, 20 m, 50 m ...
  double height_scale = 10.0;
  const double height_shown = std::min(1.0e5, std::max(latest_[kHeight], height_target_) * 1.15);
  while (height_scale < height_shown)
  {
    height_scale *= (height_scale < 15.0 || height_scale > 40.0) ? 2.0 : 2.5;
  }
  ui->gaugeHeight->configure(QStringLiteral("height"), QStringLiteral("m"), 0.0, height_scale, 2);
  ui->gaugeHeight->setValue(latest_[kHeight]);
  ui->gaugeFrequency->setValue(frequency);
  ui->gaugeLift->setValue(lift / profile_.weight);

  const double speed = std::sqrt(velocity_[0] * velocity_[0] + velocity_[1] * velocity_[1] + velocity_[2] * velocity_[2]);
  const double acceleration = std::sqrt(acceleration_[0] * acceleration_[0] + acceleration_[1] * acceleration_[1] +
                                        acceleration_[2] * acceleration_[2]);
  ui->valueHeight->setText(number(latest_[kHeight], 3) + QStringLiteral(" m"));
  ui->valueVelocity->setText(number(speed, 2) + QStringLiteral(" m/s"));
  ui->valueAcceleration->setText(number(acceleration, 2) + QStringLiteral(" m/s2"));
  ui->valueFrequency->setText(number(frequency, 2) + " Hz");
  ui->valueLift->setText(recent ? number(lift, 2) + " N" : tr("—"));
  ui->valueThrust->setText(recent ? number(thrust, 2) + " N" : tr("—"));
  ui->valueTorque->setText(recent ? number(latest_[kTorque], 1) + " mN m" : tr("—"));
  ui->valuePower->setText(number(recent ? beats_.last().power : latest_[kPower], 2) + " W");
  ui->valueCurrent->setText(number(latest_[kCurrent], 2) + " A");
  ui->valueCharge->setText(profile_.battery ? number(latest_[kCharge], 1) + " %" : tr("No pack model"));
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
  set_row(4, number(latest_[kElevator], 1), number(latest_[kDifferential], 1), number(yaw_command_, 1),
          tr("pitch / roll / yaw demand"));
  set_row(5, number(latest_[kWingAngle], 1) + QStringLiteral(" deg"), number(latest_[kFrequency], 2) + QStringLiteral(" Hz"),
          QStringLiteral(""), QStringLiteral("flap angle, frequency"));
  set_row(6, number(latest_[kLift], 3) + QStringLiteral(" N"), number(latest_[kThrust], 3) + QStringLiteral(" N"),
          number(latest_[kLift] / profile_.weight, 2), QStringLiteral("lift, thrust, lift / weight"));
  set_row(7, number(motor_torque_now_, 2), number(latest_[kTorque], 2), QStringLiteral(""),
          tr("now / last cycle"));
  set_row(8, number(latest_[kPower], 2) + " W", number(latest_[kCurrent], 2) + " A",
          profile_.battery ? number(latest_[kCharge], 1) + " %" : tr("—"), tr("power / motor / charge"));
  set_row(9, number(frequency_target_, 2) + " Hz", height_hold_ ? number(height_target_, 2) + " m" : tr("—"),
          height_hold_ ? tr("Hold") : tr("Manual"), tr("controller setpoints"));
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
    const double age = time - topic_last_seen_[topic];
    ui->topicsTable->item(topic, 2)->setForeground(age < 1.5 && topic_count_[topic] ? panel_style::kGood : panel_style::kDimText);
    ui->topicsTable->item(topic, 2)->setText(topic_last_seen_[topic] < 0.0 ? QStringLiteral("never")
                                                                           : number(time - topic_last_seen_[topic], 1));
  }
  topic_rate_time_ = time;
}

void PanelWindow::updateTimePlots(double time)
{
  if (history_time_.isEmpty() || plots_paused_ || ui->tabWidget->currentWidget() != ui->tabView)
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
    const double start = std::max(history_time_.first(), time - window);
    plot->xAxis->setRange(start, std::max(time, start + 1.0));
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

void PanelWindow::setConnection(bool commands, bool service)
{
  if (commands_ready_ == commands && service_ready_ == service)
    return;
  commands_ready_ = commands;
  service_ready_ = service;
  if (!commands_ready_)
  {
    ui->sweepButton->setChecked(false);
    releaseSticks();
  }
  statusBar()->showMessage(commands_ready_
      ? tr("/%1  ·  W/S pitch or climb, A/D roll, Q/E yaw, ↑/↓ manual frequency. H for help.").arg(profile_.model)
      : tr("Waiting for the ROS command bridge for /%1…").arg(profile_.model));
  updateControls();
}

void PanelWindow::updateControls()
{
  const bool active = commands_ready_ && !pause_pending_ && !paused_;
  ui->pilotBox->setEnabled(active);
  ui->startButton->setEnabled(commands_ready_ && !pause_pending_);
  ui->stopButton->setEnabled(service_ready_ && !pause_pending_);
  ui->stopButton->setText(paused_ ? tr("Resume") : tr("Pause"));
  ui->throttleSlider->setEnabled(profile_.powered);
  ui->holdButton->setEnabled(profile_.powered);
  ui->holdToggleButton->setEnabled(profile_.powered);
  ui->glideButton->setEnabled(profile_.powered);
  ui->sweepButton->setEnabled(active && profile_.powered);
}

void PanelWindow::commandFrequency(double hertz)
{
  if (!ui->throttleSlider->isEnabled())
    return;
  const double command = std::clamp(hertz, 0.0, profile_.max_frequency);
  ui->throttleValue->setText(number(command, 2) + " Hz");
  emit frequencyCommanded(command); // v3 automatically exits height hold
}

void PanelWindow::setThrottle(double hertz)
{
  const QSignalBlocker blocker(ui->throttleSlider);
  ui->throttleSlider->setValue(static_cast<int>(std::lround(100.0 * hertz)));
  commandFrequency(0.01 * ui->throttleSlider->value());
}

void PanelWindow::start()
{
  if (!commands_ready_ || pause_pending_)
    return;
  if (paused_)
  {
    start_after_resume_ = true;
    togglePause();
    return;
  }
  ui->sweepButton->setChecked(false);
  releaseSticks();
  start_animation_->setDuration(200);
  start_animation_->setStartValue(QColor("white"));
  start_animation_->setEndValue(panel_style::kGood);
  start_animation_->start();
  ui->stopButton->setColor(QColor("white"));
  flying_ = true;
  flight_started_ = sim_time_;
  height_hold_ = profile_.start_hold;
  height_target_ = profile_.launch_height;
  ui->heightSpin->setValue(height_target_);
  {
    const QSignalBlocker blocker(ui->throttleSlider);
    ui->throttleSlider->setValue(static_cast<int>(std::lround(100 * profile_.trim_frequency)));
  }
  latest_[kTorque] = 0.0;
  setMode(tr("LAUNCH"));
  setFocus();
  emit startRequested(); // exactly one event; no trailing manual frequency command
}

void PanelWindow::togglePause()
{
  if (pause_pending_ || !service_ready_)
    return;
  releaseSticks();
  pause_pending_ = true;
  updateControls();
  emit pauseRequested(!paused_);
}

void PanelWindow::worldResult(bool success, bool paused)
{
  pause_pending_ = false;
  const bool relaunch = start_after_resume_;
  start_after_resume_ = false;
  if (success)
  {
    paused_ = paused;
    stop_animation_->setDuration(150);
    stop_animation_->setStartValue(QColor("white"));
    stop_animation_->setEndValue(paused_ ? panel_style::kWarm : QColor("white"));
    stop_animation_->start();
    statusBar()->showMessage(paused_ ? tr("Gazebo world paused. Resume continues without resetting.")
                                      : tr("Gazebo world running."));
  }
  else
    statusBar()->showMessage(tr("World control failed. Check the Gazebo service bridge."));
  updateControls();
  if (success && !paused_ && relaunch)
    start();
}

void PanelWindow::commandSticks()
{
  if (commands_ready_ && !paused_)
    emit sticksChanged(ui->stickPad->roll(), ui->stickPad->pitch(), 0.01 * ui->yawSlider->value());
}

void PanelWindow::releaseSticks()
{
  if (ui->stickPad->roll() == 0.0 && ui->stickPad->pitch() == 0.0 && ui->yawSlider->value() == 0)
    return;
  const QSignalBlocker pad(ui->stickPad);
  const QSignalBlocker yaw(ui->yawSlider);
  ui->stickPad->setStick(0.0, 0.0);
  ui->yawSlider->setValue(0);
  commandSticks();
}

bool PanelWindow::event(QEvent *event)
{
  if (event->type() == QEvent::WindowDeactivate || event->type() == QEvent::Close)
    releaseSticks();
  return QMainWindow::event(event);
}

void PanelWindow::holdHeight()
{
  ui->sweepButton->setChecked(false);
  emit heightSetpointCommanded(ui->heightSpin->value());
  setFocus();
}

void PanelWindow::keyPressEvent(QKeyEvent *event)
{
  if (event->key() == Qt::Key_H)
  {
    showHelp();
    return;
  }
  if (!ui->pilotBox->isEnabled() || event->modifiers() != Qt::NoModifier)
  {
    QMainWindow::keyPressEvent(event);
    return;
  }
  switch (event->key())
  {
    case Qt::Key_A: ui->stickPad->setStick(-1.0, ui->stickPad->pitch()); break;
    case Qt::Key_D: ui->stickPad->setStick(1.0, ui->stickPad->pitch()); break;
    case Qt::Key_W: ui->stickPad->setStick(ui->stickPad->roll(), 1.0); break;
    case Qt::Key_S: ui->stickPad->setStick(ui->stickPad->roll(), -1.0); break;
    case Qt::Key_Q: ui->yawSlider->setValue(100); break;
    case Qt::Key_E: ui->yawSlider->setValue(-100); break;
    case Qt::Key_Up:
    case Qt::Key_Down:
      ui->sweepButton->setChecked(false);
      setThrottle(frequency_target_ + (event->key() == Qt::Key_Up ? 0.5 : -0.5));
      break;
    default: QMainWindow::keyPressEvent(event); break;
  }
}

void PanelWindow::keyReleaseEvent(QKeyEvent *event)
{
  if (event->isAutoRepeat())
    return;
  switch (event->key())
  {
    case Qt::Key_A:
    case Qt::Key_D: ui->stickPad->setStick(0.0, ui->stickPad->pitch()); break;
    case Qt::Key_W:
    case Qt::Key_S: ui->stickPad->setStick(ui->stickPad->roll(), 0.0); break;
    case Qt::Key_Q:
    case Qt::Key_E: ui->yawSlider->setValue(0); break;
    default: QMainWindow::keyReleaseEvent(event); break;
  }
}

void PanelWindow::showHelp()
{
  releaseSticks();
  QMessageBox::information(this, windowTitle(),
      tr("Launch resets and starts %1. Pause and Resume affect the entire world.\n"
         "W / S: climb or descend in height hold; pitch in manual. A / D: bank.\n"
         "Q / E: yaw left or right, where the airframe has yaw control.\n"
         "↑ / ↓: change manual frequency by 0.5 Hz. Motor off: glide.\n"
         "Set height enters hold at the selected altitude. Hold here captures the current altitude.\n\n"
         "REC writes a time-stamped CSV to the working directory. More shows topic health in wall time.\n"
         "View pauses plots only. Lab uses complete wingbeats, with dwell in simulation seconds.\n"
         "Sweeps command the actual simulated aircraft, not a static test stand.").arg(profile_.model));
}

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
      QStringLiteral("%1_log_%2.csv").arg(profile_.model, QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz"));
  record_file_.setFileName(QDir::current().filePath(name));
  if (!record_file_.open(QIODevice::WriteOnly | QIODevice::Text | QIODevice::NewOnly))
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
         "frequency_setpoint_hz,pitch_stick,roll_stick,yaw_stick,height_hold,height_setpoint_m\n";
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
  const QString path = QFileDialog::getSaveFileName(this, QStringLiteral("Print the plots"), profile_.model + "_plots.png",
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
                                                    profile_.model + "_history.csv", QStringLiteral("CSV (*.csv)"));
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
      row << (channel == kCharge && !profile_.battery ? QString() : QString::number(history_[channel][index], 'g', 8));
    }
    rows.append(row);
  }
  writeTable(path, header, rows);
}

// ------------------------------------------------------------------------------------- frequency sweep

void PanelWindow::toggleSweep(bool on)
{
  sweep_running_ = on;
  for (auto *spin : {ui->sweepFromSpin, ui->sweepToSpin, ui->sweepStepSpin, ui->sweepDwellSpin})
    spin->setEnabled(!on);
  ui->sweepClearButton->setEnabled(!on);
  ui->sweepButton->setText(on ? QStringLiteral("Stop sweep") : QStringLiteral("Run sweep"));
  if (!on)
  {
    ui->sweepStatus->setText(QStringLiteral("idle"));
    return;
  }
  sweep_frequency_ = ui->sweepFromSpin->value();
  sweep_step_started_ = sim_time_;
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
  double power = 0.0;
  int count = 0;
  for (const Beat &beat : beats_)
  {
    if (beat.time >= from && beat.time <= time)
    {
      frequency += beat.frequency;
      lift += beat.lift;
      thrust += beat.thrust;
      torque += beat.torque;
      power += beat.power;
      ++count;
    }
  }
  const double divisor = count > 0 ? count : 1;
  const int row = ui->sweepTable->rowCount();
  ui->sweepTable->setRowCount(row + 1);
  const QString cells[7] = {number(sweep_frequency_, 2), number(frequency / divisor, 3), number(lift / divisor, 3),
                            number(thrust / divisor, 3), number(torque / divisor, 2), number(power / divisor, 2), QString::number(count)};
  for (int column = 0; column < 7; ++column)
  {
    ui->sweepTable->setItem(row, column, new QTableWidgetItem(count == 0 && column > 0 && column < 6 ? QString() : cells[column]));
  }
  ui->sweepTable->scrollToBottom();
}

void PanelWindow::clearSweep()
{
  ui->sweepTable->setRowCount(0);
  ui->sweepPlot->yAxis->setRange(-1.0, std::max(11.0, profile_.weight * 2.0));
  ui->sweepPlot->yAxis2->setRange(0.0, 40.0);
  beats_.clear();
  for (int graph = 1; graph <= 3; ++graph)
  {
    ui->sweepPlot->graph(graph)->setData(QVector<double>(), QVector<double>());
  }
  ui->sweepPlot->replot();
}

void PanelWindow::saveSweep()
{
  const QString path = QFileDialog::getSaveFileName(this, QStringLiteral("Save the sweep"), profile_.model + "_sweep.csv",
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
                           "motor_torque_mean_mNm", "electrical_power_W", "wingbeats_averaged"},
               rows);
    return;
  }
  for (const Beat &beat : beats_)
  {
    rows.append(QStringList{number(beat.time, 3), number(beat.frequency, 4), number(beat.lift, 4),
                            number(beat.thrust, 4), number(beat.torque, 3), number(beat.power, 3)});
  }
  writeTable(path, QStringList{"sim_time_s", "frequency_hz", "lift_N", "thrust_N", "motor_torque_mean_mNm", "electrical_power_W"}, rows);
}
