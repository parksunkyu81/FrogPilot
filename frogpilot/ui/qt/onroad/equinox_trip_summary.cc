#include "frogpilot/ui/qt/onroad/equinox_trip_summary.h"

#include <algorithm>
#include <cmath>

#include <QLocale>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>

#include "common/timing.h"
#include "selfdrive/ui/ui.h"
#include "frogpilot/ui/frogpilot_ui.h"

static constexpr int BOX_W = 640;
static constexpr int HEAD_H = 78;
static constexpr int ROW_H = 88;
static constexpr int PAD = 38;
static constexpr int RADIUS = 24;
static constexpr int BOTTOM_MARGIN = 53;           // the speed panel's, before the HUD has said where

static constexpr double PARK_DELAY_MS = 1000.0;    // not for a P that is only passed over
static constexpr double AFTER_OFF_MS = 30000.0;
static constexpr float MIN_DISTANCE_M = 50.0f;     // not in P before setting off
static constexpr float MIN_FUEL_L = 0.005f;

static const char *const ROWS[] = {"총 운행 시간", "정지 시간", "운행 시간", "주행 거리", "연비", "연료비", "퓨얼컷", "DPF 재생"};
static constexpr int N_ROWS = 8;
static constexpr int DPF_ROW = N_ROWS - 1;

bool EquinoxTripSummary::on_screen_ = false;
QPoint EquinoxTripSummary::bottom_centre_;

EquinoxTripSummary::EquinoxTripSummary(QWidget *parent, QWidget *sidebar) : QWidget(parent), sidebar_(sidebar) {
  setFixedSize(BOX_W, HEAD_H + DPF_ROW * ROW_H);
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
  };
  if (trip.dpf_s > 0.0f) {
    const int minutes = static_cast<int>(trip.dpf_s / 60.0f);
    values << QString(trip.dpf_on ? "동작 중(%1)" : "동작함(%1)").arg(minutes > 0 ? minutesText(minutes) : QString("1분 미만"));
  }
  return values;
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
      trip_.dpf_s = fp_car_state.getEquinoxTripDpfTime();
      trip_.dpf_on = fp_car_state.getEquinoxDpfRegen() == 2;
      // startedMonoTime is hardwared's time.monotonic(), 0 while offroad
      const uint64_t started_ns = sm["deviceState"].getDeviceState().getStartedMonoTime();
      const uint64_t now_ns = nanos_monotonic();
      if (started_ns > 0 && now_ns > started_ns) trip_.total_s = static_cast<int>((now_ns - started_ns) / 1000000000ULL);

      const bool parked = sm["carState"].getCarState().getGearShifter() == cereal::CarState::GearShifter::PARK;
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

  shown &= equinox_ && !dismissed_ && trip_.distance_m >= MIN_DISTANCE_M;
  if (shown) present();
  setVisible(shown);
  on_screen_ = shown;
}

void EquinoxTripSummary::present() {
  // Read once per showing: the price is only changed in the settings
  if (!isVisible()) won_per_liter_ = params_.getInt("EquinoxFuelPrice");

  const QStringList values = valuesOf(trip_, won_per_liter_);
  if (values.size() != values_.size()) setFixedSize(BOX_W, HEAD_H + values.size() * ROW_H);

  const int left = sidebar_->isVisible() ? sidebar_->width() : 0;
  QPoint at((left + parentWidget()->width()) / 2, parentWidget()->height() - BOTTOM_MARGIN);
  if (!bottom_centre_.isNull()) at = parentWidget()->mapFromGlobal(bottom_centre_);
  move(std::clamp(at.x() - width() / 2, left, parentWidget()->width() - width()), at.y() - height());

  // Switching between the driving screen and home raises that page
  if (parentWidget()->children().last() != this) raise();

  if (values != values_) {
    values_ = values;
    update();
  }
}

void EquinoxTripSummary::mousePressEvent(QMouseEvent *event) {
  dismissed_ = true;
  on_screen_ = false;
  setVisible(false);
  event->accept();   // not HomeWindow's sidebar toggle
}

void EquinoxTripSummary::paintEvent(QPaintEvent *event) {
  QPainter p(this);
  p.setRenderHints(QPainter::Antialiasing | QPainter::TextAntialiasing);
  p.setPen(Qt::NoPen);

  QPainterPath box;
  box.addRoundedRect(QRectF(rect()), RADIUS, RADIUS);
  p.setClipPath(box);
  p.fillRect(rect(), QColor(17, 17, 17, 240));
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
                                        QColor(124, 255, 124), QColor(255, 150, 30)};
  for (int i = 0; i < N_ROWS && i < values_.size(); i++) {
    const QRect row(PAD, HEAD_H + i * ROW_H, width() - 2 * PAD, ROW_H);
    if (i > 0) p.fillRect(QRect(PAD, row.top(), row.width(), 2), QColor(255, 255, 255, 45));
    p.setFont(font(38));
    p.setPen(QColor(201, 206, 211));
    p.drawText(row, Qt::AlignLeft | Qt::AlignVCenter, ROWS[i]);
    p.setFont(font(48));
    p.setPen(value_colors[i]);
    p.drawText(row, Qt::AlignRight | Qt::AlignVCenter, values_[i]);
  }
}
