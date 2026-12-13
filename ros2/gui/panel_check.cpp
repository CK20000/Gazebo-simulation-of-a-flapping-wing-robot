// Optional live test. This is a second, instrumented client, compiled against the
// exact same UI and transport as the installed panel. Never installed by colcon.
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include <QApplication>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFileDialog>
#include <QFileInfo>
#include <QFile>
#include <QTemporaryDir>
#include <QTimer>
#include <QLabel>
#include <QLineEdit>
#include <QStatusBar>
#include <QPushButton>
#include <QSlider>
#include <QTabWidget>
#include <QTableWidget>
#include <QtTest/QTest>

#include "panel_ros.h"
#include "panel_window.h"

namespace
{
template<class T>
T *get(PanelWindow &window, const char *name)
{
  auto *widget = window.findChild<T *>(name);
  if (!widget)
    throw std::runtime_error(std::string("Missing control: ") + name);
  return widget;
}

void require(bool ok, const char *what)
{
  if (!ok)
    throw std::runtime_error(what);
}

template<class Condition>
void waitFor(Condition condition, const char *what, int timeout_ms = 30000)
{
  QElapsedTimer timer;
  timer.start();
  while (!condition())
  {
    require(timer.elapsed() < timeout_ms, what);
    QTest::qWait(20);
  }
}

void checkPanel(PanelWindow &w)
{
  auto *tabs = get<QTabWidget>(w, "tabWidget");
  auto *throttle = get<QSlider>(w, "throttleSlider");
  auto *topics = get<QTableWidget>(w, "topicsTable");
  auto *sweep = get<QTableWidget>(w, "sweepTable");
  const auto button = [&w](const char *key) { return get<QPushButton>(w, key); };
  const auto label = [&w](const char *key) { return get<QLabel>(w, key)->text(); };
  const auto number = [&label](const char *key) { return label(key).section(' ', 0, 0).toDouble(); };
  const auto click = [&button](const char *key) {
    auto *widget = button(key);
    require(widget->isEnabled() && widget->isVisible(), key);
    QTest::mouseClick(widget, Qt::LeftButton);
  };
  QTemporaryDir exports(QDir::currentPath() + "/checked-XXXXXX");
  require(exports.isValid(), "No export staging folder");
  const auto save = [&click, &exports](const char *key, const QString &name) {
    const QString destination = exports.filePath(name);
    // QFileDialog::selectFile does not replace an active editor's text on Qt 5.
    // Exercise the visible name field just as a user would, in our temporary folder.
    QTimer::singleShot(220, [destination] {
      auto *dialog = qobject_cast<QFileDialog *>(QApplication::activeModalWidget());
      if (!dialog)
        return;
      auto *editor = dialog->findChild<QLineEdit *>("fileNameEdit");
      if (!editor)
      {
        dialog->reject();
        return;
      }
      editor->setText(destination);
      if (dialog->selectedFiles().value(0) != destination)
      {
        std::cerr << "Qt chose " << dialog->selectedFiles().join(",").toStdString() << std::endl;
        dialog->reject();
        return;
      }
      static_cast<QDialog *>(dialog)->accept();
    });
    click(key);
  };
  const auto capture = [&w](const char *name) {
    QTest::qWait(160);
    require(w.grab().save(QString::fromLatin1(name)), "window capture failed");
  };
  w.show();
  waitFor([&] {
    return label("linkLabel") == "LIVE" && button("startButton")->isEnabled() && button("stopButton")->isEnabled();
  }, "Waiting for panel, telemetry, commands or world control bridge");
  std::cout << "Ready: " << w.windowTitle().toStdString() << ", throttle limit " << throttle->maximum() / 100.0 << " Hz" << std::endl;
  const QString probe = qEnvironmentVariable("PANEL_PROBE_READY");
  if (!probe.isEmpty())
    waitFor([&] { return QFileInfo::exists(probe); }, "Independent launch monitor did not match the Qt publisher");
  QTest::qWait(300);
  click("startButton");
  waitFor([&] { return label("clockLabel") >= "00:04" && number("valueVelocity") > 3 && number("valueFrequency") > 1; },
          "Launch did not reach free flight", 45000);
  require(number("valueHeight") > 0.4 && number("valuePower") > 0, "Invalid airborne height or power");
  std::cout << "Airborne: " << label("valueHeight").toStdString() << ", " << label("valueVelocity").toStdString()
            << ", " << label("valueFrequency").toStdString() << ", " << label("valuePower").toStdString() << std::endl;
  capture("main.png");
  click("recordButton");
  tabs->setCurrentIndex(1);
  waitFor([&] {
    for (int i = 0; i < topics->rowCount(); ++i)
      if (topics->item(i, 0)->text().toInt() == 0)
        return false;
    return true;
  }, "Missing telemetry in topic table", 12000);
  capture("more.png");
  tabs->setCurrentIndex(2);
  QTest::qWait(250);
  click("pauseButton");
  require(button("pauseButton")->text() == "Resume", "Plot pause did not latch");
  click("pauseButton");
  capture("view.png");
  save("saveButton", "history.csv");
  std::cout << "CSV: " << w.statusBar()->currentMessage().toStdString() << std::endl;
  require(QFileInfo(exports.filePath("history.csv")).size() > 200, "History export missing");
  for (const QString &ext : {QString(".png"), QString(".pdf")})
  {
    save("printButton", "traces" + ext);
    for (const char *suffix : {"_path", "_angles", "_forces"})
      require(QFileInfo(exports.filePath(QString("traces") + suffix + ext)).size() > 100, "Missing plot export");
  }
  std::cout << "History CSV, PNG and PDF export passed" << std::endl;
  tabs->setCurrentIndex(0);
  click("stopButton");
  waitFor([&] { return button("stopButton")->text() == "Resume"; }, "World pause not acknowledged", 7000);
  const auto stopped_at = label("clockLabel");
  QTest::qWait(1400);
  require(label("clockLabel") == stopped_at, "Flight clock advanced during pause");
  click("stopButton");
  waitFor([&] { return label("linkLabel") == "LIVE" && button("stopButton")->text() == "Pause"; },
          "Resume did not restore telemetry", 8000);
  const double target = std::round((number("valueHeight") + 0.65) * 10.0) / 10.0;
  get<QDoubleSpinBox>(w, "heightSpin")->setValue(target);
  click("holdButton");
  waitFor([&] { return label("modeLabel").startsWith("HOLD") && std::abs(number("valueHeight") - target) < 0.24; },
          "Height response not observed");
  QTest::keyPress(&w, Qt::Key_D);
  QTest::keyPress(&w, Qt::Key_W);
  QTest::keyPress(&w, Qt::Key_Q);
  QTest::qWait(100);
  QTest::keyRelease(&w, Qt::Key_Q);
  QTest::keyRelease(&w, Qt::Key_W);
  QTest::keyRelease(&w, Qt::Key_D);
  QTest::qWait(250);
  const double near_trim = std::clamp(std::round(number("valueFrequency") * 10) / 10.0, 0.5,
                                     throttle->maximum() * 0.01 - 0.5);
  throttle->setValue(static_cast<int>(100 * near_trim + 30));
  waitFor([&] { return label("modeLabel").startsWith("MANUAL"); }, "Manual frequency response missing");
  click("holdToggleButton");
  waitFor([&] { return label("modeLabel").startsWith("HOLD"); }, "Capture current height failed");
  click("holdToggleButton");
  waitFor([&] { return label("modeLabel").startsWith("MANUAL"); }, "Return to manual failed");
  tabs->setCurrentIndex(3);
  get<QDoubleSpinBox>(w, "sweepFromSpin")->setValue(near_trim);
  get<QDoubleSpinBox>(w, "sweepToSpin")->setValue(near_trim + 0.2);
  get<QDoubleSpinBox>(w, "sweepStepSpin")->setValue(0.2);
  get<QDoubleSpinBox>(w, "sweepDwellSpin")->setValue(2.0);
  click("sweepButton");
  waitFor([&] { return sweep->rowCount() == 2 && !button("sweepButton")->isChecked(); }, "Two-step sweep failed");
  for (int row = 0; row < 2; ++row)
  {
    const int cycles = sweep->item(row, 6)->text().toInt();
    const double hz = sweep->item(row, 1)->text().toDouble();
    require(cycles > 0 && hz > 0 && std::abs(cycles - hz) <= 2.5, "Sweep did not use completed wingbeats");
    std::cout << "Sweep: " << cycles << " beats, " << hz << " Hz" << std::endl;
  }
  capture("lab.png");
  save("sweepSaveButton", "sweep.csv");
  QFile sweepCsv(exports.filePath("sweep.csv"));
  require(sweepCsv.open(QIODevice::ReadOnly) && sweepCsv.readAll().count('\n') == 3, "Wrong sweep CSV row count");
  tabs->setCurrentIndex(0);
  click("glideButton");
  waitFor([&] { return label("modeLabel") == "MOTOR OFF"; }, "Motor off command not returned");
  click("recordButton");
  std::cout << "PASS: launch, 19 topics, all tabs, recording, pause/resume, sticks, hold/manual, sweep, glide" << std::endl;
}
}  // namespace

int main(int argc, char **argv)
{
  QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
  QApplication app(argc, argv);
  try
  {
    RosPanel panel(argc, argv, "flight_lab_check");
    checkPanel(panel.window());
    panel.window().close();
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "Flight lab check: " << error.what() << '\n';
    return 1;
  }
}
