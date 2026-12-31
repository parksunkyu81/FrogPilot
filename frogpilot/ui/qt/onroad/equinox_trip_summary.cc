#include "frogpilot/ui/qt/onroad/equinox_trip_summary.h"

#include <algorithm>
#include <cmath>

#include <QLocale>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>

#include "common/timing.h"
#include "selfdrive/ui/ui.h"
#include "frogpilot/ui/equinox_drive_rating.h"
#include "frogpilot/ui/frogpilot_ui.h"

static constexpr int PAD = 30;
static constexpr int LABEL_W = 240;
static constexpr int TRIP_W = 310;
static constexpr int PERIOD_W = 230;               // this week, this month
static constexpr int BOX_W = 2 * PAD + LABEL_W + TRIP_W + 2 * PERIOD_W;
static constexpr int HEAD_H = 72;
static constexpr int COLUMN_H = 52;                // the columns' names
static constexpr int ROW_H = 70;                   // with all nine rows it still ends below the CAPTURE button
static constexpr int LINE_H = 44;                  // what the memories do, below the rows
static constexpr int RADIUS = 24;
static constexpr int BOTTOM_MARGIN = 53;           // the speed panel's, before the HUD has said where

static constexpr double PARK_DELAY_MS = 1000.0;    // not for a P that is only passed over
static constexpr double AFTER_OFF_MS = 30000.0;
static constexpr float MIN_DISTANCE_M = 50.0f;     // not in P before setting off
static constexpr float MIN_FUEL_L = 0.005f;

// The rating: only for a drive that openpilot had a part in
static constexpr float RATE_DISTANCE_M = 1000.0f;
static constexpr double RATE_OPENPILOT_MS = 60000.0;
static constexpr int STAR_W = 120;                 // a finger's width and more
static constexpr int CLEAR_W = 150;

static const char *const ROWS[] = {"총 운행 시간", "정지 시간", "운행 시간", "주행 거리", "연비", "연료비", "퓨얼컷", "브레이크 /10km", "DPF 재생"};
static constexpr int N_ROWS = 9;
static constexpr int DPF_ROW = N_ROWS - 1;
static constexpr int MAX_H = HEAD_H + COLUMN_H + N_ROWS * ROW_H;

bool EquinoxTripSummary::on_screen_ = false;
QPoint EquinoxTripSummary::bottom_centre_;

EquinoxTripSummary::EquinoxTripSummary(QWidget *parent, QWidget *sidebar) : QWidget(parent), sidebar_(sidebar) {
  setFixedSize(BOX_W, HEAD_H + COLUMN_H + DPF_ROW * ROW_H);
  setVisible(false);
  QObject::connect(uiState(), &UIState::uiUpdate, this, [this]() { updateState(); });
}

static QString minutesText(int minutes) {
  if (minutes < 60) return QString("%1분").arg(minutes);
  return QString("%1시간 %2분").arg(minutes / 60).arg(minutes % 60);
}

// Seconds too while short: a drive across town has only a minute or two of fuel cut
static QString cutText(int seconds) {
  if (seconds >= 600) return minutesText(seconds / 60);
  return seconds < 60 ? QString("%1초").arg(seconds) : QString("%1분 %2초").arg(seconds / 60).arg(seconds % 60);
}

QStringList EquinoxTripSummary::valuesOf(const Trip &trip, int won_per_liter) {
  // Whole minutes that add up: stopped is what the other two leave
  const int total = trip.total_s / 60;
  const int moving = std::min(total, static_cast<int>(std::lround(trip.moving_s / 60.0f)));
  const bool fuel_known = trip.fuel_l >= MIN_FUEL_L;
  const QString cost = won_per_liter > 0
    ? QLocale(QLocale::English).toString(static_cast<int>(std::lround(trip.fuel_l * won_per_liter))) + "원" : QString("--");
  // The share of the moving time, as in the 페달 상태 tile
  const int cut_pct = trip.moving_s > 0.0f ? std::clamp(static_cast<int>(std::lround(100.0f * trip.fuel_cut_s / trip.moving_s)), 0, 99) : 0;
  QStringList values = {
    minutesText(total),
    minutesText(total - moving),
    minutesText(moving),
    QString::number(trip.distance_m / 1000.0f, 'f', 1) + " km",
    fuel_known ? QString::number(trip.distance_m / 1000.0f / trip.fuel_l, 'f', 1) + " km/L" : QString("--"),
    fuel_known ? QString("%1(%2 L)").arg(cost, QString::number(trip.fuel_l, 'f', 1)) : QString("--"),
    QString("%1(%2%)").arg(cutText(static_cast<int>(trip.fuel_cut_s))).arg(cut_pct),
    equinoxTimes(trip.distance_m > 0.0f ? 10000.0f * trip.brakes / trip.distance_m : -1.0f),
  };
  if (trip.dpf_s > 0.0f) {
    const int minutes = static_cast<int>(trip.dpf_s / 60.0f);
    values << (trip.dpf_on ? equinoxDpfLeft(trip.dpf_left) : QString("동작함(%1)").arg(minutes > 0 ? minutesText(minutes) : QString("1분 미만")));
  }
  return values;
}

QStringList EquinoxTripSummary::valuesOf(const EquinoxTripTotals::Period &period) {
  if (period.drives == 0) return QStringList(QVector<QString>(N_ROWS, "--").toList());
  const int total = static_cast<int>(period.total_s / 60.0f);
  const int moving = std::min(total, static_cast<int>(std::lround(period.moving_s / 60.0f)));
  return {
    minutesText(total),
    minutesText(total - moving),
    minutesText(moving),
    QString::number(period.distance_m / 1000.0f, 'f', period.distance_m < 100000.0f ? 1 : 0) + " km",
    equinoxKmPerLiter(period.km_l),
    equinoxWon(period.won),
    equinoxPercent(period.cut_pct),
    equinoxTimes(period.brakes_10km),
    minutesText(static_cast<int>(period.dpf_s / 60.0f)),
  };
}

void EquinoxTripSummary::updateState() {
  const UIState &s = *uiState();
  const SubMaster &sm = *(s.sm);
  const SubMaster &fpsm = *(frogpilotUIState()->sm);
  const double now = millis_since_boot();
  bool shown = false;

  if (s.scene.started) {
    if (!was_started_) {
      trip_ = Trip();
      parked_ = dismissed_ = false;
      openpilot_ms_ = 0.0;
      route_.clear();
      stars_ = 0;
    }
    off_since_ = -1.0;
    equinox_ = frogpilotUIState()->frogpilot_scene.frogpilot_toggles.value(QLatin1String("equinox_hud")).toBool();

    const bool fresh = sm.rcv_frame("carState") >= s.scene.started_frame && fpsm.rcv_frame("frogpilotCarState") > 0 &&
                       nanos_since_boot() - fpsm.rcv_time("frogpilotCarState") <= 1000000000ULL;
    if (fresh) {
      const auto &fp_car_state = fpsm["frogpilotCarState"].getFrogpilotCarState();
      trip_.moving_s = fp_car_state.getEquinoxTripMovingTime();
      trip_.distance_m = fp_car_state.getEquinoxTripDistance();
      trip_.fuel_l = fp_car_state.getEquinoxTripFuel();
      trip_.fuel_cut_s = fp_car_state.getEquinoxTripFuelCutTime();
      trip_.brakes = fp_car_state.getEquinoxTripBrakes();
      trip_.dpf_s = fp_car_state.getEquinoxTripDpfTime();
      trip_.dpf_on = fp_car_state.getEquinoxDpfRegen() == 2;
      trip_.dpf_left = fp_car_state.getEquinoxDpfRegenLeft();
      // startedMonoTime is hardwared's time.monotonic(), 0 while offroad
      const uint64_t started_ns = sm["deviceState"].getDeviceState().getStartedMonoTime();
      const uint64_t now_ns = nanos_monotonic();
      if (started_ns > 0 && now_ns > started_ns) trip_.total_s = static_cast<int>((now_ns - started_ns) / 1000000000ULL);

      const auto car_control = fpsm["carControl"].getCarControl();
      if (was_started_ && !sm["carState"].getCarState().getStandstill() && (car_control.getLatActive() || car_control.getLongActive())) {
        openpilot_ms_ += std::min(now - updated_at_, 1000.0);
      }

      const bool parked = inPark();
      if (parked && !parked_) park_since_ = now;
      if (!parked) dismissed_ = false;
      parked_ = parked;
    }

    const bool alert = sm["selfdriveState"].getSelfdriveState().getAlertSize() != cereal::SelfdriveState::AlertSize::NONE ||
                       fpsm["frogpilotSelfdriveState"].getFrogpilotSelfdriveState().getAlertSize() != cereal::FrogPilotSelfdriveState::AlertSize::NONE;
    shown = parked_ && now - park_since_ >= PARK_DELAY_MS && !alert;
  } else {
    if (was_started_) off_since_ = now;
    trip_.dpf_on = false;
    shown = parked_ && off_since_ >= 0.0 && now - off_since_ < AFTER_OFF_MS;
  }
  was_started_ = s.scene.started;
  updated_at_ = now;

  shown &= equinox_ && !dismissed_ && trip_.distance_m >= MIN_DISTANCE_M;
  if (shown) present();
  setVisible(shown);
  on_screen_ = shown;
}

int EquinoxTripSummary::rowHeight() const {
  const int rows = std::max(1, static_cast<int>(values_.size()));
  return std::min(ROW_H, (MAX_H - HEAD_H - COLUMN_H - static_cast<int>(auto_.lines.size()) * LINE_H - noticeHeight() - ratingHeight()) / rows);
}

bool EquinoxTripSummary::inPark() const {
  return (*uiState()->sm)["carState"].getCarState().getGearShifter() == cereal::CarState::GearShifter::PARK;
}

bool EquinoxTripSummary::ratingShown() const {
  // One given at a stop before stays in sight
  return !route_.empty() && (stars_ > 0 || (trip_.distance_m >= RATE_DISTANCE_M && openpilot_ms_ >= RATE_OPENPILOT_MS));
}

QRect EquinoxTripSummary::ratingRect() const { return QRect(0, height() - noticeHeight() - RATING_H, width(), RATING_H); }
QRect EquinoxTripSummary::starRect(int star) const { return QRect(PAD + LABEL_W + (star - 1) * STAR_W, ratingRect().top(), STAR_W, RATING_H); }
QRect EquinoxTripSummary::clearRect() const { return QRect(width() - PAD - CLEAR_W, ratingRect().top(), CLEAR_W, RATING_H); }

void EquinoxTripSummary::rate(int stars) {
  save_failed_ = !equinox_drive_rating::save(route_, stars, trip_.distance_m / 1000.0f);
  if (!save_failed_) stars_ = stars;
  update();
}

void EquinoxTripSummary::present() {
  // Read once per showing: the price is only changed in the settings
  if (!isVisible()) {
    won_per_liter_ = params_.getInt("EquinoxFuelPrice");
    // loggerd's: kept after the ignition goes off, until the next drive
    route_ = params_.get("CurrentRoute");
    stars_ = equinox_drive_rating::read(route_);
    save_failed_ = false;
  }

  const QStringList values = valuesOf(trip_, won_per_liter_);

  // The car writes them down again as it comes into P, a moment before this shows
  const double now = millis_since_boot();
  bool changed = false;
  if (!isVisible() || now - totals_read_ >= 1000.0) {
    totals_read_ = now;
    changed = totals_.refresh();
    if (changed || week_.isEmpty()) {
      week_ = valuesOf(totals_.week);
      month_ = valuesOf(totals_.month);
    }
    changed |= auto_.refresh();   // decided anew a few seconds after the ignition goes off, while this is still up
  }
  changed |= values != values_;
  values_ = values;
  const int h = HEAD_H + COLUMN_H + values_.size() * rowHeight() + auto_.lines.size() * LINE_H + noticeHeight() + ratingHeight();
  if (h != height()) setFixedSize(BOX_W, h);

  const int left = sidebar_->isVisible() ? sidebar_->width() : 0;
  const int bottom = bottom_centre_.isNull() ? parentWidget()->height() - BOTTOM_MARGIN : parentWidget()->mapFromGlobal(bottom_centre_).y();
  // In the middle of the screen, not of the turn-info box: that one moves with what stands beside it
  move((left + parentWidget()->width() - width()) / 2, bottom - height());

  // Switching between the driving screen and home raises that page
  if (parentWidget()->children().last() != this) raise();

  if (changed) update();
}

void EquinoxTripSummary::mousePressEvent(QMouseEvent *event) {
  // The stars count in P only: this can be up for a frame after the gear has changed
  if (ratingShown() && ratingRect().contains(event->pos()) && (!uiState()->scene.started || inPark())) {
    for (int star = 1; star <= 5; star++) {
      if (starRect(star).contains(event->pos())) rate(star);
    }
    if (stars_ > 0 && clearRect().contains(event->pos())) rate(0);
    event->accept();   // beside a star: nothing, and the summary stays
    return;
  }

  dismissed_ = true;
  on_screen_ = false;
  setVisible(false);
  event->accept();   // not HomeWindow's sidebar toggle
}

static QPainterPath starPath(const QPointF &centre, double radius) {
  QPolygonF points;
  for (int i = 0; i < 10; i++) {
    const double r = i % 2 == 0 ? radius : 0.42 * radius, angle = M_PI * i / 5.0;
    points << centre + QPointF(r * std::sin(angle), -r * std::cos(angle));
  }
  QPainterPath path;
  path.addPolygon(points);
  path.closeSubpath();
  return path;
}

void EquinoxTripSummary::drawRating(QPainter &p) {
  const QRect band = ratingRect();
  const QColor gold(255, 196, 0), grey(201, 206, 211);
  auto text = [&p](const QRect &r, int size, const QColor &color, const QString &s, int flags) {
    QFont f("Noto Sans KR");
    f.setPixelSize(size);
    f.setStyleName("Bold");
    p.setFont(f);
    p.setPen(color);
    p.drawText(r, flags, s);
  };

  p.fillRect(band, QColor(28, 32, 38));
  p.fillRect(QRect(0, band.top(), width(), 2), QColor(255, 255, 255, 45));
  text(QRect(PAD, band.top() + 8, LABEL_W, 52), 36, Qt::white, "주행 평가", Qt::AlignLeft | Qt::AlignVCenter);
  text(QRect(PAD, band.top() + 58, LABEL_W, 40), 26, save_failed_ ? QColor(255, 110, 90) : stars_ > 0 ? QColor(124, 255, 124) : grey,
       save_failed_ ? "저장하지 못했습니다" : stars_ > 0 ? QString("%1점 저장됨").arg(stars_) : QString("별을 눌러 주세요"), Qt::AlignLeft | Qt::AlignVCenter);

  for (int star = 1; star <= 5; star++) {
    const QPainterPath path = starPath(QRectF(starRect(star)).center() + QPointF(0, 3), 42.0);
    const bool on = star <= stars_;
    p.setPen(QPen(on ? gold : QColor(150, 156, 163), 4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.setBrush(on ? QBrush(gold) : QBrush(Qt::NoBrush));
    p.drawPath(path);
  }
  p.setBrush(Qt::NoBrush);

  if (stars_ > 0) {
    const QRect button = clearRect().adjusted(0, 24, 0, -20);
    p.setPen(QPen(QColor(110, 116, 123), 2));
    p.drawRoundedRect(button, 12, 12);
    text(button, 28, grey, "지우기", Qt::AlignCenter);
  }
}

void EquinoxTripSummary::paintEvent(QPaintEvent *event) {
  QPainter p(this);
  p.setRenderHints(QPainter::Antialiasing | QPainter::TextAntialiasing);
  p.setPen(Qt::NoPen);

  QPainterPath box;
  box.addRoundedRect(QRectF(rect()), RADIUS, RADIUS);
  p.setClipPath(box);
  p.fillRect(rect(), Qt::black);
  p.fillRect(QRect(0, 0, width(), HEAD_H), QColor(25, 75, 165));

  auto font = [](int size) {
    QFont f("Noto Sans KR");
    f.setPixelSize(size);
    f.setStyleName("Bold");
    return f;
  };
  p.setFont(font(42));
  p.setPen(Qt::white);
  p.drawText(QRect(0, 0, width(), HEAD_H), Qt::AlignCenter, "운행 요약");

  const QColor value_colors[N_ROWS] = {Qt::white, QColor(255, 185, 15), QColor(124, 255, 124), Qt::white, Qt::white, Qt::white,
                                        QColor(124, 255, 124), Qt::white, QColor(255, 150, 30)};
  const QColor grey(201, 206, 211);
  const int trip_left = PAD + LABEL_W, week_left = trip_left + TRIP_W, month_left = week_left + PERIOD_W;
  auto cell = [&p](int left, int w, int top, int h, const QString &text) {
    p.drawText(QRect(left, top, w, h), Qt::AlignCenter, text);
  };
  p.setFont(font(32));
  p.setPen(grey);
  cell(trip_left, TRIP_W, HEAD_H, COLUMN_H, "이번 운행");
  cell(week_left, PERIOD_W, HEAD_H, COLUMN_H, "이번 주");
  cell(month_left, PERIOD_W, HEAD_H, COLUMN_H, "이번 달");

  const int row_h = rowHeight();
  const int value_size = std::min(40, row_h * 4 / 5);   // smaller only where the stars, the memories and the filter come together
  for (int i = 0; i < N_ROWS && i < values_.size(); i++) {
    const int top = HEAD_H + COLUMN_H + i * row_h;
    p.fillRect(QRect(PAD, top, width() - 2 * PAD, 2), QColor(255, 255, 255, 45));
    p.setFont(font(std::min(34, value_size)));
    p.setPen(grey);
    p.drawText(QRect(PAD, top, LABEL_W, row_h), Qt::AlignLeft | Qt::AlignVCenter, ROWS[i]);
    p.setFont(font(value_size));
    p.setPen(value_colors[i]);
    cell(trip_left, TRIP_W, top, row_h, values_[i]);
    p.setFont(font(std::min(36, value_size)));
    p.setPen(QColor(225, 228, 231));
    cell(week_left, PERIOD_W, top, row_h, week_[i]);
    cell(month_left, PERIOD_W, top, row_h, month_[i]);
  }

  const int lines_top = HEAD_H + COLUMN_H + values_.size() * row_h;
  for (int i = 0; i < auto_.lines.size(); i++) {
    const EquinoxAutoSwitch::Line &line = auto_.lines[i];
    const int top = lines_top + i * LINE_H;
    if (i == 0) p.fillRect(QRect(PAD, top, width() - 2 * PAD, 2), QColor(255, 255, 255, 45));
    p.setFont(font(28));
    p.setPen(grey);
    p.drawText(QRect(PAD, top, LABEL_W, LINE_H), Qt::AlignLeft | Qt::AlignVCenter, line.name);
    p.setPen(line.state == "on" ? QColor(124, 255, 124) : line.state == "ended" ? QColor(255, 185, 15) : QColor(225, 228, 231));
    p.drawText(QRect(trip_left, top, width() - trip_left - PAD, LINE_H), Qt::AlignLeft | Qt::AlignVCenter, line.text);
  }

  if (ratingShown()) drawRating(p);

  if (trip_.dpf_on) {
    const QRect notice(PAD, height() - NOTICE_H + 4, width() - 2 * PAD, NOTICE_H - 14);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(255, 196, 0));
    p.drawRoundedRect(notice, 12, 12);
    p.setFont(font(32));
    p.setPen(QColor(15, 15, 15));
    p.drawText(notice, Qt::AlignCenter, "DPF 재생 중 · 끝날 때까지 시동을 끄지 마세요");
  }
}
