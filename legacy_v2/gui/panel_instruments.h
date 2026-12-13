// Painted widgets of the bird2 control panel.  Plain Qt, no ROS: the same widgets serve the ROS 1
// panel, the ROS 2 panel and the stand-alone panel.
#ifndef BIRD2_PANEL_INSTRUMENTS_H
#define BIRD2_PANEL_INSTRUMENTS_H

#include <QColor>
#include <QPointF>
#include <QPushButton>
#include <QRectF>
#include <QString>
#include <QVector>
#include <QWidget>

/// Push button whose background colour can be animated (the start / stop buttons of the original panel).
class ColorButton : public QPushButton
{
  Q_OBJECT
  Q_PROPERTY(QColor color READ color WRITE setColor)

public:
  explicit ColorButton(QWidget *parent = nullptr);
  QColor color() const;
  void setColor(const QColor &color);

private:
  QColor m_color;
};

/// Two-axis stick: left-right = roll, up-down = pitch (the two sliders of the original panel in one
/// control).  Dragged with the mouse; springs back to the centre when released.
class StickPad : public QWidget
{
  Q_OBJECT

public:
  explicit StickPad(QWidget *parent = nullptr);
  double roll() const { return roll_; }
  double pitch() const { return pitch_; }
  QSize sizeHint() const override;

public slots:
  /// Sets the stick from outside (keyboard): both -1 .. +1.  Emits moved() when the value changes.
  void setStick(double roll, double pitch);

signals:
  void moved(double roll, double pitch);

protected:
  void paintEvent(QPaintEvent *event) override;
  void mousePressEvent(QMouseEvent *event) override;
  void mouseMoveEvent(QMouseEvent *event) override;
  void mouseReleaseEvent(QMouseEvent *event) override;

private:
  QRectF padRect() const;
  void moveTo(const QPointF &position);

  double roll_{0.0};
  double pitch_{0.0};
  bool dragging_{false};
};

/// Artificial horizon: bank, pitch (with the pitch the controller aims at) and heading.
class AttitudeIndicator : public QWidget
{
  Q_OBJECT

public:
  explicit AttitudeIndicator(QWidget *parent = nullptr);
  QSize sizeHint() const override;
  /// Angles in radians: roll positive = right wing down, pitch positive = nose up, heading positive = left.
  void setAttitude(double roll, double pitch, double heading);

protected:
  void paintEvent(QPaintEvent *event) override;

private:
  double roll_{0.0};
  double pitch_{0.0};
  double heading_{0.0};
};

/// The bird seen from behind, moving as the simulated one does: wings at their flap angle with a
/// fading trail, tail halves, head, and the cycle-averaged lift as an arrow against the weight.
class BirdView : public QWidget
{
  Q_OBJECT

public:
  explicit BirdView(QWidget *parent = nullptr);
  QSize sizeHint() const override;
  /// Angles in radians, "up" positive; head positive = turned to the left.
  void setSurfaces(double wing_angle, double elevator, double differential, double head);
  /// Lift as a fraction of the weight, thrust in newtons, flapping frequency in hertz.
  void setForces(double lift_fraction, double thrust, double frequency);

protected:
  void paintEvent(QPaintEvent *event) override;

private:
  double wing_angle_{0.0};
  double elevator_{0.0};
  double differential_{0.0};
  double head_{0.0};
  double lift_fraction_{0.0};
  double thrust_{0.0};
  double frequency_{0.0};
  QVector<double> trail_;  // recent wing angles, newest last
};

/// Arc gauge with a number in the middle and an optional target mark.
class GaugeWidget : public QWidget
{
  Q_OBJECT

public:
  explicit GaugeWidget(QWidget *parent = nullptr);
  QSize sizeHint() const override;
  void configure(const QString &title, const QString &unit, double minimum, double maximum, int decimals);
  void setValue(double value);
  /// Shows a target mark on the scale; call clearTarget() to remove it.
  void setTarget(double target);
  void clearTarget();

protected:
  void paintEvent(QPaintEvent *event) override;

private:
  QString title_;
  QString unit_;
  double minimum_{0.0};
  double maximum_{1.0};
  int decimals_{1};
  double value_{0.0};
  double target_{0.0};
  bool has_target_{false};
};

#endif
