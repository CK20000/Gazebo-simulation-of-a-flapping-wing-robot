#include "panel_instruments.h"

#include <algorithm>
#include <cmath>

#include <QFont>
#include <QMouseEvent>
#include <QPaintEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QPolygonF>

#include "panel_style.h"

namespace
{
const double kRadToDeg = 57.29577951308232;

double clampUnit(double value)
{
  return std::min(1.0, std::max(-1.0, value));
}
}  // namespace

// ------------------------------------------------------------------------------------------ ColorButton

ColorButton::ColorButton(QWidget *parent) : QPushButton(parent)
{
  setColor(QColor("white"));
}

QColor ColorButton::color() const
{
  return m_color;
}

void ColorButton::setColor(const QColor &color)
{
  m_color = color;
  setStyleSheet(QString("background-color: %1;").arg(color.name()));
}

// --------------------------------------------------------------------------------------------- StickPad

StickPad::StickPad(QWidget *parent) : QWidget(parent)
{
  setMinimumSize(170, 170);
  setFocusPolicy(Qt::NoFocus);  // the keys belong to the window, not to the pad
}

QSize StickPad::sizeHint() const
{
  return QSize(220, 220);
}

QRectF StickPad::padRect() const
{
  const double side = std::min(width(), height()) - 6.0;
  return QRectF(0.5 * (width() - side), 0.5 * (height() - side), side, side);
}

void StickPad::setStick(double roll, double pitch)
{
  const double new_roll = clampUnit(roll);
  const double new_pitch = clampUnit(pitch);
  if (std::fabs(new_roll - roll_) < 1e-9 && std::fabs(new_pitch - pitch_) < 1e-9)
  {
    return;
  }
  roll_ = new_roll;
  pitch_ = new_pitch;
  update();
  emit moved(roll_, pitch_);
}

void StickPad::moveTo(const QPointF &position)
{
  const QRectF pad = padRect();
  const double reach = 0.43 * pad.width();  // the knob stays inside the pad
  setStick((position.x() - pad.center().x()) / reach, -(position.y() - pad.center().y()) / reach);
}

void StickPad::mousePressEvent(QMouseEvent *event)
{
  dragging_ = true;
  moveTo(event->pos());
}

void StickPad::mouseMoveEvent(QMouseEvent *event)
{
  if (dragging_)
  {
    moveTo(event->pos());
  }
}

void StickPad::mouseReleaseEvent(QMouseEvent *)
{
  dragging_ = false;
  setStick(0.0, 0.0);  // spring back, as the sliders of the original panel did
  update();
}

void StickPad::paintEvent(QPaintEvent *)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);
  const QRectF pad = padRect();
  const QPointF centre = pad.center();

  painter.setPen(QPen(panel_style::kRaised, 1.5));
  painter.setBrush(panel_style::kPanel);
  painter.drawRoundedRect(pad, 12.0, 12.0);

  painter.setPen(QPen(panel_style::kRaised, 1.0));
  painter.setBrush(Qt::NoBrush);
  painter.drawLine(QPointF(centre.x(), pad.top() + 8.0), QPointF(centre.x(), pad.bottom() - 8.0));
  painter.drawLine(QPointF(pad.left() + 8.0, centre.y()), QPointF(pad.right() - 8.0, centre.y()));
  painter.drawEllipse(centre, 0.215 * pad.width(), 0.215 * pad.height());
  painter.drawEllipse(centre, 0.43 * pad.width(), 0.43 * pad.height());

  painter.setPen(panel_style::kDimText);
  const QRectF text_area = pad.adjusted(8.0, 6.0, -8.0, -6.0);
  painter.drawText(text_area, Qt::AlignTop | Qt::AlignHCenter, QStringLiteral("climb / pitch up  W"));
  painter.drawText(text_area, Qt::AlignBottom | Qt::AlignHCenter, QStringLiteral("descend / pitch down  S"));
  painter.drawText(text_area, Qt::AlignVCenter | Qt::AlignLeft, QStringLiteral("A"));
  painter.drawText(text_area, Qt::AlignVCenter | Qt::AlignRight, QStringLiteral("D"));

  const double reach = 0.43 * pad.width();
  const QPointF knob(centre.x() + roll_ * reach, centre.y() - pitch_ * reach);
  painter.setPen(QPen(panel_style::kAccent, 2.0));
  painter.drawLine(centre, knob);
  painter.setPen(Qt::NoPen);
  painter.setBrush(dragging_ ? panel_style::kWarm : panel_style::kAccent);
  painter.drawEllipse(knob, 11.0, 11.0);
}

// ------------------------------------------------------------------------------------ AttitudeIndicator

AttitudeIndicator::AttitudeIndicator(QWidget *parent) : QWidget(parent)
{
  setMinimumSize(200, 200);
}

QSize AttitudeIndicator::sizeHint() const
{
  return QSize(280, 280);
}

void AttitudeIndicator::setAttitude(double roll, double pitch, double heading)
{
  roll_ = roll;
  pitch_ = pitch;
  heading_ = heading;
  update();
}

void AttitudeIndicator::paintEvent(QPaintEvent *)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);
  const double radius = 0.5 * std::min(width(), height()) - 6.0;
  const QPointF centre(0.5 * width(), 0.5 * height());
  const double pixels_per_degree = radius / 32.0;

  // ---- the world behind the instrument: turns against the bank, slides with the pitch ----
  QPainterPath window;
  window.addEllipse(centre, radius, radius);
  painter.save();
  painter.setClipPath(window);
  painter.translate(centre);
  painter.rotate(-roll_ * kRadToDeg);  // right wing down: the horizon rises on the right
  painter.translate(0.0, pitch_ * kRadToDeg * pixels_per_degree);
  painter.fillRect(QRectF(-3.0 * radius, -6.0 * radius, 6.0 * radius, 6.0 * radius), panel_style::kSky);
  painter.fillRect(QRectF(-3.0 * radius, 0.0, 6.0 * radius, 6.0 * radius), panel_style::kGround);
  painter.setPen(QPen(Qt::white, 2.0));
  painter.drawLine(QPointF(-3.0 * radius, 0.0), QPointF(3.0 * radius, 0.0));
  QFont small_font = painter.font();
  small_font.setPointSizeF(8.0);
  painter.setFont(small_font);
  painter.setPen(QPen(Qt::white, 1.2));
  for (int mark = -60; mark <= 60; mark += 10)
  {
    if (mark == 0)
    {
      continue;
    }
    const double y = -mark * pixels_per_degree;
    const double half = (mark % 20 == 0) ? 0.30 * radius : 0.16 * radius;
    painter.drawLine(QPointF(-half, y), QPointF(half, y));
    painter.drawText(QPointF(half + 5.0, y + 4.0), QString::number(mark));
  }
  painter.restore();

  // ---- fixed parts: the bird symbol, the bank scale and its pointer ----
  painter.setPen(QPen(panel_style::kWarm, 3.0));
  painter.drawLine(QPointF(centre.x() - 0.45 * radius, centre.y()), QPointF(centre.x() - 0.14 * radius, centre.y()));
  painter.drawLine(QPointF(centre.x() + 0.14 * radius, centre.y()), QPointF(centre.x() + 0.45 * radius, centre.y()));
  painter.drawLine(QPointF(centre.x() - 0.14 * radius, centre.y()), QPointF(centre.x(), centre.y() + 0.08 * radius));
  painter.drawLine(QPointF(centre.x() + 0.14 * radius, centre.y()), QPointF(centre.x(), centre.y() + 0.08 * radius));

  painter.setPen(QPen(panel_style::kText, 1.5));
  painter.setBrush(Qt::NoBrush);
  painter.drawEllipse(centre, radius, radius);
  for (int bank : {-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60})
  {
    const double angle = (90.0 - bank) / kRadToDeg;  // 0 deg of bank is straight up
    const double inner = (bank % 30 == 0) ? 0.88 * radius : 0.93 * radius;
    painter.drawLine(QPointF(centre.x() + inner * std::cos(angle), centre.y() - inner * std::sin(angle)),
                     QPointF(centre.x() + radius * std::cos(angle), centre.y() - radius * std::sin(angle)));
  }
  // Pointer of the bank scale: moves to the side the bird banks to.
  const double pointer_angle = (90.0 - roll_ * kRadToDeg) / kRadToDeg;
  const QPointF tip(centre.x() + 0.86 * radius * std::cos(pointer_angle),
                    centre.y() - 0.86 * radius * std::sin(pointer_angle));
  const QPointF base_left(centre.x() + 0.76 * radius * std::cos(pointer_angle + 0.07),
                          centre.y() - 0.76 * radius * std::sin(pointer_angle + 0.07));
  const QPointF base_right(centre.x() + 0.76 * radius * std::cos(pointer_angle - 0.07),
                           centre.y() - 0.76 * radius * std::sin(pointer_angle - 0.07));
  painter.setPen(Qt::NoPen);
  painter.setBrush(panel_style::kWarm);
  painter.drawPolygon(QPolygonF() << tip << base_left << base_right);

  // ---- numbers ----
  QFont value_font = painter.font();
  value_font.setPointSizeF(9.0);
  painter.setFont(value_font);
  const double half = std::min(97.0, radius * 0.78);
  const QRectF caption(centre.x() - half, centre.y() + 0.48 * radius, 2.0 * half, 42.0);
  painter.setPen(Qt::NoPen);
  painter.setBrush(QColor(28, 32, 38, 225));
  painter.drawRoundedRect(caption, 6, 6);
  painter.setPen(panel_style::kText);
  painter.drawText(caption, Qt::AlignCenter,
                   QStringLiteral("pitch %1°   bank %2°\nbearing %3°")
                       .arg(pitch_ * kRadToDeg, 0, 'f', 1)
                       .arg(roll_ * kRadToDeg, 0, 'f', 1)
                       .arg((360 - static_cast<int>(std::lround(heading_ * kRadToDeg)) % 360) % 360));
}

// ----------------------------------------------------------------------------------------------- BirdView

BirdView::BirdView(QWidget *parent) : QWidget(parent)
{
  setMinimumSize(260, 170);
}

QSize BirdView::sizeHint() const
{
  return QSize(380, 230);
}

void BirdView::setSurfaces(double wing_angle, double elevator, double differential, double head)
{
  wing_angle_ = wing_angle;
  elevator_ = elevator;
  differential_ = differential;
  head_ = head;
  trail_.append(wing_angle);
  while (trail_.size() > 10)
  {
    trail_.removeFirst();
  }
  update();
}

void BirdView::setForces(double lift_fraction, double thrust, double frequency)
{
  lift_fraction_ = lift_fraction;
  thrust_ = thrust;
  frequency_ = frequency;
  update();
}

void BirdView::paintEvent(QPaintEvent *)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);
  const QRectF frame = QRectF(rect()).adjusted(3.0, 3.0, -3.0, -3.0);
  painter.setPen(QPen(panel_style::kRaised, 1.5));
  painter.setBrush(panel_style::kPanel);
  painter.drawRoundedRect(frame, 12.0, 12.0);

  const QPointF body(frame.center().x(), frame.center().y() + 0.10 * frame.height());
  const double wing_length = 0.40 * frame.width();
  const double root_offset = 0.035 * frame.width();
  const double dihedral = 0.10;  // rad, as on the airframe

  // One wing as a tapered blade from its hinge; `side` = -1 left, +1 right (seen from behind).
  const auto draw_wing = [&](double side, double angle, const QColor &colour) {
    const double total = dihedral + angle;
    const QPointF hinge(body.x() + side * root_offset, body.y() - 6.0);
    const QPointF tip(hinge.x() + side * wing_length * std::cos(total), hinge.y() - wing_length * std::sin(total));
    const QPointF thickness(side * 7.0 * std::sin(total), 7.0 * std::cos(total));
    painter.setPen(Qt::NoPen);
    painter.setBrush(colour);
    painter.drawPolygon(QPolygonF() << hinge - thickness << hinge + thickness << tip);
  };

  // Fading trail of the last wing positions: shows the stroke while the bird flaps.
  for (int index = 0; index < trail_.size() - 1; ++index)
  {
    QColor ghost = panel_style::kAccent;
    ghost.setAlphaF(0.05 + 0.25 * index / std::max(1, trail_.size() - 1));
    draw_wing(-1.0, trail_[index], ghost);
    draw_wing(1.0, trail_[index], ghost);
  }
  draw_wing(-1.0, wing_angle_, panel_style::kAccent);
  draw_wing(1.0, wing_angle_, panel_style::kAccent);

  // Tail halves: a trailing edge that goes up shows as a bar raised above the neutral line.
  const double tail_y = body.y() + 0.20 * frame.height();
  const double tail_span = 0.11 * frame.width();
  const double tail_gain = 0.60 * frame.height();  // pixels per radian
  const double left_up = elevator_ - differential_;
  const double right_up = elevator_ + differential_;
  painter.setPen(QPen(panel_style::kRaised, 1.0, Qt::DashLine));
  painter.drawLine(QPointF(body.x() - tail_span - 6.0, tail_y), QPointF(body.x() + tail_span + 6.0, tail_y));
  painter.setPen(QPen(panel_style::kWarm, 4.0, Qt::SolidLine, Qt::RoundCap));
  painter.drawLine(QPointF(body.x() - 4.0, tail_y - 0.3 * tail_gain * left_up),
                   QPointF(body.x() - tail_span, tail_y - tail_gain * left_up));
  painter.drawLine(QPointF(body.x() + 4.0, tail_y - 0.3 * tail_gain * right_up),
                   QPointF(body.x() + tail_span, tail_y - tail_gain * right_up));

  // Body and head (the head moves sideways when it is turned; seen from behind, left is left).
  painter.setPen(Qt::NoPen);
  painter.setBrush(panel_style::kText);
  painter.drawEllipse(body, 0.030 * frame.width(), 0.075 * frame.height());
  painter.setBrush(panel_style::kDimText);
  painter.drawEllipse(QPointF(body.x() - 60.0 * head_, body.y() - 0.085 * frame.height()), 6.0, 6.0);

  // Lift against the weight: the arrow reaches the "1 g" mark when the lift carries the bird.
  const double weight_length = 0.30 * frame.height();
  const double arrow = std::min(2.2, std::max(-1.0, lift_fraction_)) * weight_length;
  const QPointF arrow_base(frame.right() - 34.0, frame.bottom() - 30.0);
  painter.setPen(QPen(panel_style::kDimText, 1.0));
  painter.drawLine(QPointF(arrow_base.x() - 10.0, arrow_base.y() - weight_length),
                   QPointF(arrow_base.x() + 10.0, arrow_base.y() - weight_length));
  painter.drawText(QPointF(arrow_base.x() - 30.0, arrow_base.y() - weight_length - 4.0), QStringLiteral("weight"));
  const QColor lift_colour = lift_fraction_ >= 0.97 ? panel_style::kGood : panel_style::kWarm;
  painter.setPen(QPen(lift_colour, 4.0, Qt::SolidLine, Qt::RoundCap));
  painter.drawLine(arrow_base, QPointF(arrow_base.x(), arrow_base.y() - arrow));

  painter.setPen(panel_style::kText);
  painter.drawText(frame.adjusted(12.0, 8.0, -12.0, -8.0), Qt::AlignTop | Qt::AlignLeft,
                   QStringLiteral("wings %1°   %2 Hz")
                       .arg(wing_angle_ * kRadToDeg, 0, 'f', 0)
                       .arg(frequency_, 0, 'f', 2));
  painter.drawText(frame.adjusted(12.0, 8.0, -12.0, -8.0), Qt::AlignBottom | Qt::AlignLeft,
                   QStringLiteral("lift / weight %1    thrust %2 N")
                       .arg(lift_fraction_, 0, 'f', 2)
                       .arg(thrust_, 0, 'f', 2));
}

// -------------------------------------------------------------------------------------------- GaugeWidget

GaugeWidget::GaugeWidget(QWidget *parent) : QWidget(parent)
{
  setMinimumSize(120, 110);
}

QSize GaugeWidget::sizeHint() const
{
  return QSize(160, 140);
}

void GaugeWidget::configure(const QString &title, const QString &unit, double minimum, double maximum, int decimals)
{
  title_ = title;
  unit_ = unit;
  minimum_ = minimum;
  maximum_ = maximum > minimum ? maximum : minimum + 1.0;
  decimals_ = decimals;
  update();
}

void GaugeWidget::setValue(double value)
{
  value_ = value;
  update();
}

void GaugeWidget::setTarget(double target)
{
  target_ = target;
  has_target_ = true;
  update();
}

void GaugeWidget::clearTarget()
{
  has_target_ = false;
  update();
}

void GaugeWidget::paintEvent(QPaintEvent *)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);
  const double side = std::min(double(width()), height() - 18.0) - 14.0;
  const QRectF dial(0.5 * (width() - side), 8.0, side, side);
  const QPointF centre = dial.center();

  // The scale runs clockwise over 270 degrees, from the lower left to the lower right.
  const auto fraction_of = [this](double value) {
    return std::min(1.0, std::max(0.0, (value - minimum_) / (maximum_ - minimum_)));
  };
  painter.setBrush(Qt::NoBrush);
  painter.setPen(QPen(panel_style::kRaised, 9.0, Qt::SolidLine, Qt::RoundCap));
  painter.drawArc(dial, 225 * 16, -270 * 16);
  const double fraction = fraction_of(value_);
  painter.setPen(QPen(panel_style::kAccent, 9.0, Qt::SolidLine, Qt::RoundCap));
  painter.drawArc(dial, 225 * 16, static_cast<int>(-270.0 * 16.0 * fraction));

  if (has_target_)
  {
    const double angle = (225.0 - 270.0 * fraction_of(target_)) / kRadToDeg;
    const double outer = 0.5 * side + 7.0;
    const double inner = 0.5 * side - 9.0;
    painter.setPen(QPen(panel_style::kWarm, 3.0, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(QPointF(centre.x() + inner * std::cos(angle), centre.y() - inner * std::sin(angle)),
                     QPointF(centre.x() + outer * std::cos(angle), centre.y() - outer * std::sin(angle)));
  }

  QFont value_font = painter.font();
  value_font.setPointSizeF(std::max(9.0, 0.16 * side));
  value_font.setBold(true);
  painter.setFont(value_font);
  painter.setPen(panel_style::kText);
  painter.drawText(dial, Qt::AlignCenter, QString::number(value_, 'f', decimals_));

  QFont small_font = painter.font();
  small_font.setPointSizeF(8.5);
  small_font.setBold(false);
  painter.setFont(small_font);
  painter.setPen(panel_style::kDimText);
  painter.drawText(QRectF(dial.left(), centre.y() + 0.20 * side, side, 0.2 * side), Qt::AlignCenter, unit_);
  painter.drawText(QRectF(0.0, dial.bottom() - 4.0, width(), 20.0), Qt::AlignCenter, title_);
}
