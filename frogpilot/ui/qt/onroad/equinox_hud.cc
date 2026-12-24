#include "frogpilot/ui/qt/onroad/equinox_hud.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <iterator>

#include <QDateTime>
#include <QFontMetrics>
#include <QFontMetricsF>
#include <QHash>
#include <QLinearGradient>
#include <QLocale>
#include <QPainterPath>
#include <QTransform>

#include "common/timing.h"
#include "frogpilot/ui/qt/onroad/equinox_card_colors.h"
#include "frogpilot/ui/qt/onroad/equinox_paint_profile.h"

// Ported from the 0.8.14 EON fork's selfdrive/ui/qt/onroad.cc (NvgWindow::
// drawHud, drawSpeed, drawSpeedLimit, drawBottomIcons, drawLead). The layout
// rules and their history are in that file; only what changed for FrogPilot is
// commented here. Removed on request: the temperature strip, the traffic light,
// the steering bar and the confidence gauge (design §3, TASK-086/088/089).

// 0.8.14 ui.h / onroad.h
static constexpr int bdr_s = 20;
static constexpr int header_h = 420;
static constexpr int footer_h = 280;
static constexpr int radius = 116;

static constexpr int BOTTOM_ROW_DROP = 43;
static constexpr qreal SPEED_GROUP_K = 0.85;
static constexpr int SPEED_GROUP_X = 15;
static constexpr int SPEED_BOARD_W = 210;   // before SPEED_GROUP_K
static constexpr int SPEED_BOARD_PANEL_GAP = 15;
static constexpr qreal SPEED_PANEL_W_1 = 220.0 * 1.10 * 0.8 * 1.2;
static constexpr qreal SPEED_PANEL_W = SPEED_PANEL_W_1 * SPEED_GROUP_K;
static constexpr int SPEED_BOARD_DRAWN_W = (int)(SPEED_BOARD_W * SPEED_GROUP_K + 0.5);
static constexpr int SPEED_BOARD_X = SPEED_GROUP_X + (int)SPEED_PANEL_W + SPEED_BOARD_PANEL_GAP;
static constexpr int TILE_BADGE_GAP = 39;

static constexpr int SPEED_BUMP_CAM_TYPE = 22;
static constexpr int PARKING_CAM_TYPE = 17;

// Gap on each side of the wheel card (the speed-limit board left of it, the CEM
// box right of it): the same as between the speed panel and the board.
static constexpr int WHEEL_GAP = SPEED_BOARD_PANEL_GAP;
// The CEM box's bottom sits this many widget pixels above the wheel card's;
// 0 keeps them level (it was 3 above the old angle badge, TASK-093).
static constexpr int CEM_BADGE_LIFT = 0;
// Gap between the turn-info box and what keeps left of it (the road name)
static constexpr int CSC_TURN_GAP = 22;
// The CSC box sits on the CEM box, this many widget pixels above it (TASK-362)
static constexpr int CSC_CEM_GAP = 16;

// Status tiles: the panel's left edge and one cell. The device strip (TEMP /
// CPU / MEM, TASK-208) sits DEVICE_STRIP_GAP above the panel at its left edge,
// two cells wide. With the device column shown the panel has a fifth column,
// 기어 over RPM, after 페달 상태 / 페달 강도 (TASK-275).
static constexpr int TILE_LEFT = 30;
static constexpr int CELL_W = 139;
static constexpr int CELL_H = 136;
static constexpr int DEVICE_STRIP_W = 2 * CELL_W;   // 278
static constexpr int DEVICE_STRIP_H = 92;
static constexpr int DEVICE_STRIP_HEAD = 33;
static constexpr int DEVICE_STRIP_GAP = 12;
// Narrower than this a sidebar is open (full screen 2141, with it 1835)
static constexpr int DEVICE_COL_MIN_WIDTH = 2000;
// The one green and the one red of every tile and the device strip
static const QColor TILE_GREEN(120, 255, 120, 200);
static const QColor TILE_RED(255, 80, 40, 255);   // orange-red, brighter than the old (254, 32, 32, 200), which read dark on the panel

// Right column (0.8.14 onroad.h): the turn-info box and the route map above it,
// RIGHT_COLUMN_W wide, everything in the box scaled by RIGHT_COLUMN_K.
static constexpr float RIGHT_COLUMN_K = 1.15f;
static constexpr int RIGHT_COLUMN_W = 634;   // 551 * 1.15
static constexpr int RIGHT_COLUMN_MARGIN = 21;
// Turn-info box: low enough that its three rows sit about 21 px apart and from
// the edges (242 tall in 0.8.14); the icon shrinks with it (161 there)
static constexpr int TURN_BOX_H = 205;
static constexpr int TURN_ICON = 132;
// The blinker label's height on the old turn arrow (0.8.14 TURN_ARROW_H)
static constexpr int TURN_ARROW_H = 64;
// Route map: 510 tall over the turn box, 12 px clear, and kept RECORDER_GAP
// clear under FrogPilot's experimental mode button (0.8.14: its record button)
static constexpr int ROUTE_MAP_H = 510;
static constexpr int ROUTE_MAP_BOX_GAP = 12;
static constexpr int RECORDER_GAP = 19;

// 0.8.14 util.cc configFont: each (family, size, style) built once.
static void configFont(QPainter &p, const QString &family, int size, const QString &style) {
  static auto *cache = new QHash<QString, QFont>;
  const QString key = family + QChar(0x1f) + QString::number(size) + QChar(0x1f) + style;
  auto it = cache->find(key);
  if (it == cache->end()) {
    QFont f(family);
    f.setPixelSize(size);
    f.setStyleName(style);
    it = cache->insert(key, f);
  }
  p.setFont(it.value());
}

// Centred on x with float maths, baseline at y (0.8.14 drawCenteredText).
static void drawTextWithColor(QPainter &p, int x, int y, const QString &text, const QColor &color) {
  static auto *widths = new QHash<QString, qreal>;
  const QString key = p.font().key() + QChar(0x1f) + text;
  auto it = widths->find(key);
  if (it == widths->end()) {
    if (widths->size() >= 4096) widths->clear();
    it = widths->insert(key, QFontMetricsF(p.font()).boundingRect(text).width());
  }
  p.setPen(color);
  p.drawText(QPointF(x - it.value() / 2.0, y), text);
}

static QRect getRect(QPainter &p, int flags, const QString &text) {
  QFontMetrics fm(p.font());
  QRect init_rect = fm.boundingRect(text);
  return fm.boundingRect(init_rect, flags, text);
}

static QString ndaSafetyLabel(int cam_type) {
  switch (cam_type) {
    case 1: case 8: return "단속카메라";
    case 2: case 3: case 4: return "구간단속";
    case 6: return "신호단속";
    case 7: return "이동식카메라";
    case 9: return "버스전용";
    case 11: return "갓길감시";
    case 12: return "끼어들기";
    case 13: return "교통정보수집";
    case 15: return "과적단속";
    case 16: return "적재불량";
    case 17: return "주차단속";
    case 19: return "철길건널목";
    case 20: return "스쿨존";
    case 22: return "방지턱";
    case 25: return "휴게소";
    case 26: return "톨게이트";
    case 27: return "안개주의";
    case 29: return "사고다발";
    case 30: return "급커브";
    case 32: return "급경사";
    case 33: return "야생동물";
    case 90: return "사고발생";
    case 91: return "공사중";
    case 92: return "재난발생";
    default: return "안전정보";
  }
}

// Speed bump warning sign, vectors in a 1920 x 1695 design box fitted into area.
static void drawSpeedBumpSign(QPainter &p, const QRectF &area) {
  const qreal DW = 1920.0, DH = 1695.0;
  const qreal s = std::min(area.width() / DW, area.height() / DH);
  const QPointF o(area.center().x() - DW * s / 2, area.center().y() - DH * s / 2);
  auto P = [&](qreal px, qreal py) { return QPointF(o.x() + px * s, o.y() + py * s); };

  p.save();
  p.setRenderHint(QPainter::Antialiasing, true);

  const QPolygonF red_tri(QVector<QPointF>{P(960, 147), P(120, 1600), P(1800, 1600)});
  auto rounded = [&](const QColor &fill, qreal pen_w) {
    QPen pen(fill, pen_w * s, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    p.setPen(pen);
    p.setBrush(fill);
    p.drawPolygon(red_tri);
  };
  rounded(Qt::white, 230);
  rounded(QColor(0xD3, 0x1F, 0x25), 180);

  p.setPen(Qt::NoPen);
  p.setBrush(QColor(0xF8, 0xA7, 0x0F));
  p.drawPolygon(QPolygonF(QVector<QPointF>{P(960, 259), P(240, 1505), P(1680, 1505)}));

  QPainterPath bump;
  bump.moveTo(P(452, 1321));
  bump.lineTo(P(590, 1321));
  bump.cubicTo(P(700, 1175), P(830, 1135), P(960, 1135));
  bump.cubicTo(P(1090, 1135), P(1220, 1175), P(1329, 1321));
  bump.lineTo(P(1468, 1321));
  bump.lineTo(P(1468, 1413));
  bump.lineTo(P(452, 1413));
  bump.closeSubpath();
  p.setBrush(Qt::black);
  p.drawPath(bump);

  p.restore();
}

// Parking enforcement sign, vectors in a 512 x 512 design box fitted into area.
static void drawParkingSign(QPainter &p, const QRectF &area) {
  const qreal D = 512.0;
  const qreal s = std::min(area.width(), area.height()) / D;
  const QColor face(0xF8, 0xF8, 0xF8);
  const QColor red(0xFF, 0x2D, 0x2D);

  p.save();
  p.setRenderHint(QPainter::Antialiasing, true);
  p.translate(area.center().x() - D * s / 2, area.center().y() - D * s / 2);
  p.scale(s, s);

  p.setPen(Qt::NoPen);
  p.setBrush(face);
  p.drawEllipse(QPointF(256, 256), 226, 226);

  p.setPen(QPen(red, 36, Qt::SolidLine, Qt::FlatCap));
  p.drawLine(QPointF(112, 124), QPointF(388, 400));

  QFont font("Inter");
  font.setPixelSize(300);
  font.setBold(true);
  QPainterPath glyph;
  glyph.addText(0, 0, font, "P");
  const QRectF g = glyph.boundingRect();
  const QRectF box(190, 140, 175, 225);
  QTransform fit;
  fit.translate(box.left(), box.top());
  fit.scale(box.width() / g.width(), box.height() / g.height());
  fit.translate(-g.left(), -g.top());
  glyph = fit.map(glyph);

  p.setPen(QPen(face, 56, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  p.setBrush(face);
  p.drawPath(glyph);
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(0x1E, 0x1E, 0x1E));
  p.drawPath(glyph);

  p.setPen(QPen(red, 36));
  p.setBrush(Qt::NoBrush);
  p.drawEllipse(QPointF(256, 256), 190, 190);

  p.restore();
}

EquinoxHud::EquinoxHud() {
  // 0.85 of the wheel disc less a 7 px rim, as in 0.8.14 (wheel_d below).
  constexpr int WHEEL_FACE_RING = 7;
  const int wheel_icon_size = radius * 6 / 5 * 11 / 10 - 2 * WHEEL_FACE_RING;
  ic_wheel = QPixmap("../../frogpilot/assets/other_images/equinox/equinox_wheel_chevy.png")
               .scaled(wheel_icon_size, wheel_icon_size, Qt::KeepAspectRatio, Qt::SmoothTransformation);

  // Turn-info box icons, xTurnInfo 1..7 (0.8.14 ic_nav_*)
  static const char *const NAV_ICONS[7] = {
    "direction_turn_left", "direction_turn_right", "direction_fork_slight_left", "direction_fork_slight_right",
    "direction_rotary", "direction_tollgate", "direction_turn_uturn",
  };
  for (int i = 0; i < 7; i++) {
    ic_nav_[i] = QPixmap(QString("../../frogpilot/assets/other_images/equinox/equinox_%1.png").arg(NAV_ICONS[i]))
                   .scaled(TURN_ICON, TURN_ICON, Qt::KeepAspectRatio, Qt::SmoothTransformation);
  }
}

void EquinoxHud::updateState(const UIState &s, const FrogPilotUIState &fs, const QJsonObject &toggles) {
  fillEquinoxHudData(data_, s, fs, toggles);
  fpsm_ = fs.sm.get();
  updatePedalIcon();

  // Lead readout (0.8.14 drawHud)
  lead_info_.clear();
  if (data_.lead_status) {
    const float d_rel = std::max(data_.lead_d, 0.0f);
    const float v_lead = std::max(data_.lead_v, 0.0f);
    if (data_.v_ego > 1.0f) {
      lead_info_ = QString::asprintf("%.0f meters | %.0f km/h | %.2f s", d_rel, v_lead * MS_TO_KPH, d_rel / data_.v_ego);
    } else {
      lead_info_ = QString::asprintf("%.0f meters | %.0f km/h | -- s", d_rel, v_lead * MS_TO_KPH);
    }
  }

  // Danger level for the lead box: 0 cyan, 1 orange, 2 red. Time gap under
  // 1.2 / 0.8 s or time to collision under 4 / 2.5 s; near standstill orange
  // inside 2 m. A drop to a safer colour holds 0.5 s, a rise shows at once.
  {
    int raw = 0;
    bool have = false;
    float d = 0.0f, v_lead = 0.0f;
    if (data_.lead_status) {
      d = data_.lead_d;
      v_lead = data_.lead_v;
      have = true;
    } else if (data_.model_lead) {
      d = data_.model_lead_d;
      v_lead = data_.model_lead_v;
      have = true;
    }
    if (have) {
      d = std::max(d, 0.0f);
      const float closing = data_.v_ego - v_lead;
      const float ttc = closing > 0.5f ? d / closing : 1e3f;
      if (data_.v_ego > 1.0f) {
        const float gap = d / data_.v_ego;
        if (gap < 0.8f || ttc < 2.5f) raw = 2;
        else if (gap < 1.2f || ttc < 4.0f) raw = 1;
      } else if (d < 2.0f) {
        raw = 1;
      }
    }
    const double now = millis_since_boot();
    if (raw >= lead_shown_level_ || now - lead_hold_since_ >= 500.0) {
      lead_shown_level_ = raw;
      lead_hold_since_ = now;
    }
    lead_danger_ = lead_shown_level_;
  }

  if (frogpilot_nvg != nullptr) {
    // HudRenderer::drawSetSpeed sets these for FrogPilot's CSC box; it does
    // not run under this HUD.
    frogpilot_nvg->isCruiseSet = data_.cruise_set;
    frogpilot_nvg->speed = data_.is_metric ? data_.v_ego_kph : static_cast<float>(data_.v_ego_kph * KM_TO_MILE);
  }
}

// 페달 상태: what the car is doing. The driver's brake, the launch assist, the
// pedal command actually sent (or the driver's gas), otherwise 감속 (coasting).
// 엔진브레이크 while the engine-brake ceiling is on the pedal; the driver's gas ends it, so 가속 wins.
// 가속 -> 감속 waits 500 ms so a brief dip does not flash the red arrow.
// drawBottomIcons shows 감속 as AUTO HOLD (A) while the electric park brake is on in D, and as PARK in P.
void EquinoxHud::updatePedalIcon() {
  constexpr float PEDAL_ON = 0.03f, PEDAL_OFF = 0.015f;
  constexpr double PEDAL_DECEL_HOLD_MS = 500.;
  const double now = millis_since_boot();
  if (data_.pedal_out > PEDAL_OFF) {
    pedal_low_since_ = -1.;
  } else if (pedal_low_since_ < 0.) {
    pedal_low_since_ = now;
  }
  if (data_.brake_pressed) {
    pedal_state_ = PedalIcon::Brake;
  } else if (data_.launch_active) {
    pedal_state_ = PedalIcon::Boost;
  } else if (data_.gas_pressed) {
    pedal_state_ = PedalIcon::Accel;
  } else if (data_.engine_brake) {
    pedal_state_ = PedalIcon::EngineBrake;
  } else if (data_.pedal_out > PEDAL_ON) {
    pedal_state_ = PedalIcon::Accel;
  } else if (pedal_state_ == PedalIcon::Accel || pedal_state_ == PedalIcon::Boost) {
    if (pedal_low_since_ >= 0. && now - pedal_low_since_ >= PEDAL_DECEL_HOLD_MS) {
      pedal_state_ = PedalIcon::Decel;
    }
  } else {
    pedal_state_ = PedalIcon::Decel;
  }
}

void EquinoxHud::draw(QPainter &p, const QRect &surface_rect) {
  if (surface_rect.height() <= 0) return;
  scale_ = surface_rect.height() / static_cast<float>(LOGICAL_H);
  logical_w_ = static_cast<int>(std::lround(surface_rect.width() / scale_));

  p.save();
  origin_ = surface_rect.topLeft();
  p.translate(origin_);
  p.scale(scale_, scale_);
  p.setRenderHint(QPainter::Antialiasing);
  p.setPen(Qt::NoPen);
  p.setOpacity(1.0);

  namespace pp = equinox_paint_profile;
  pp::sub_begin();
  drawHeader(p);
  pp::sub_mark(pp::H_HEADER);
  if (data_.started) {
    // 0.8.14 drawHud order. drawSpeed first: drawSpeedLimit and drawBottomIcons place off its panel.
    drawSpeed(p);
    pp::sub_mark(pp::H_SPEED);
    drawSpeedLimit(p);
    pp::sub_mark(pp::H_SPEED_LIMIT);
    drawTurnSignalLabel(p);
    pp::sub_mark(pp::H_TURN_LABEL);
    drawBottomIcons(p);
    pp::sub_mark(pp::H_BOTTOM_ICONS);
    drawTurnInfo(p);   // after the CEM box is placed: turnBoxCentred keeps right of it
    pp::sub_mark(pp::H_TURN_INFO);
    drawSteerGauges(p);
    pp::sub_mark(pp::H_STEER_GAUGES);
    drawRouteMap(p);
    pp::sub_mark(pp::H_ROUTE_MAP);
    // Last, over everything: under the turn box and the map the glow barely showed
    drawBlindSpot(p);
    pp::sub_mark(pp::H_BLIND_SPOT);
  }

  p.restore();
}

void EquinoxHud::drawHeader(QPainter &p) {
  QLinearGradient bg(0, header_h - (header_h / 2.5), 0, header_h);
  bg.setColorAt(0, QColor::fromRgbF(0, 0, 0, 0.45));
  bg.setColorAt(1, QColor::fromRgbF(0, 0, 0, 0));
  p.fillRect(0, 0, width(), header_h, bg);

  // Wall-clock time, fixed at KST, so a screenshot matches its log frame.
  static QString cached_ts;
  static qint64 cached_sec = -1;
  const qint64 sec = QDateTime::currentSecsSinceEpoch();
  if (sec != cached_sec) {
    cached_sec = sec;
    cached_ts = QDateTime::currentDateTimeUtc().toOffsetFromUtc(9 * 3600).toString("yyyy-MM-dd HH:mm:ss");
  }
  configFont(p, "Open Sans", 40, "Bold");
  p.setPen(QColor(255, 255, 255, 220));
  p.drawText(bdr_s, 55, cached_ts);

  // LatA / Fri / SR right of the clock on its baseline. The per-core CPU part
  // is gone (D3). Reformatted only when a value changes.
  static int info_x = -1;
  if (info_x < 0) {
    info_x = bdr_s + QFontMetrics(p.font()).horizontalAdvance("8888-88-88 88:88:88") + 30;
  }
  constexpr int INFO_FONT_MAX = 40;
  constexpr int INFO_FONT_MIN = 24;
  constexpr int INFO_MARGIN = 20;
  static QString info_text;
  static int info_font_size = INFO_FONT_MAX;
  static float last_values[3] = {};
  static int last_width = -1;
  const float values[3] = {data_.lat_accel_factor, data_.friction, data_.steer_ratio};
  if (info_text.isEmpty() || last_width != width() ||
      !std::equal(std::begin(values), std::end(values), std::begin(last_values))) {
    std::copy(std::begin(values), std::end(values), std::begin(last_values));
    last_width = width();
    info_text = QString::asprintf("(LatA:%.3f,Fri:%.3f) SR(%.2f)", values[0], values[1], values[2]);
    const int avail = width() - INFO_MARGIN - info_x;
    info_font_size = INFO_FONT_MAX;
    while (info_font_size > INFO_FONT_MIN) {
      configFont(p, "Open Sans", info_font_size, "Regular");
      if (QFontMetrics(p.font()).horizontalAdvance(info_text) <= avail) break;
      info_font_size--;
    }
  }
  configFont(p, "Open Sans", info_font_size, "Regular");
  p.setPen(QColor(0, 255, 0, 255));
  p.drawText(info_x, 55, info_text);
}

void EquinoxHud::drawSpeed(QPainter &p) {
  p.save();

  const float cur_speed = data_.v_ego_kph;
  const float accel = data_.a_ego;

  QColor speedColor(255, 255, 255, 230);
  if (accel > 0) {
    int a = (int)(255.f - (180.f * (accel / 2.f)));
    a = std::clamp(a, 80, 255);
    speedColor = QColor(a, a, 255, 230);
  } else {
    int a = (int)(255.f - (255.f * (-accel / 3.f)));
    a = std::clamp(a, 60, 255);
    speedColor = QColor(255, a, a, 230);
  }

  // The panel's height comes from the old big-speed text box (templates at
  // fixed positions), measured once.
  const int x = (width() - 1) / 2 - 150;
  const int y_speed = 460 + 400;
  const int y_unit = 540 + 400;
  static int bg_for_x = INT_MIN;
  static QRectF bgBase;
  if (x != bg_for_x) {
    bg_for_x = x;
    configFont(p, "Open Sans", 176, "Bold");
    QFontMetricsF fmSpeed(p.font());
    QRectF rSpeedT = fmSpeed.boundingRect("888");
    QRectF speedRectT(x - rSpeedT.width() / 2.0, y_speed - fmSpeed.ascent(), rSpeedT.width(), fmSpeed.height());

    configFont(p, "Open Sans", 66, "Regular");
    QFontMetricsF fmUnit(p.font());
    QRectF rUnitT = fmUnit.boundingRect("km/h");
    QRectF unitRectT(x - rUnitT.width() / 2.0, y_unit - fmUnit.ascent(), rUnitT.width(), fmUnit.height());

    bgBase = speedRectT.united(unitRectT).adjusted(-28, -18, 28, 18);
  }
  const qreal bgW = bgBase.width() * 1.2;
  const qreal bgH = bgBase.height();
  const QPointF bgC = bgBase.center();
  const QRectF bgFixed(bgC.x() - bgW / 2.0, bgC.y() - bgH / 2.0, bgW, bgH);

  // The speed-limit board's and the wheel card's background, so the three cards match (was 77, 77, 77, 144)
  const QColor panelBgColor(0, 0, 0, 166);

  // Top: the cruise set speed. Middle: the current speed. Bottom: the target
  // FrogPilot is actually driving to (vCruise: SLC / CSC applied), 0.8.14's
  // applyMaxSpeed.
  const bool is_cruise_set = data_.cruise_set;
  auto to_display_speed = [](float kph) -> int {
    if (kph <= 0.f) return 0;
    return (int)(kph + 0.5f);
  };

  const qreal panel_bg_w = SPEED_PANEL_W;
  const qreal panel_content_w = panel_bg_w / 1.2;
  const qreal group_drop = BOTTOM_ROW_DROP;

  const qreal NDA_BADGE_H = std::lround(54 * SPEED_GROUP_K), NDA_PANEL_CLEAR = std::lround(10 * SPEED_GROUP_K);
  const qreal panel_bottom = bgFixed.bottom() + group_drop;
  qreal panel_top = bgFixed.top() + group_drop;
  if (nda_badge_top_ > 0) {
    panel_top = std::max(panel_top, nda_badge_top_ + NDA_BADGE_H + NDA_PANEL_CLEAR);
  }
  const qreal panel_bg_h = panel_bottom - panel_top;

  const QRectF panelBg(SPEED_GROUP_X, panel_top, panel_bg_w, panel_bg_h);
  const QRectF panelContent(panelBg.center().x() - panel_content_w / 2.0, panelBg.top(), panel_content_w, panel_bg_h);

  speed_panel_top_ = (int)panelBg.top();
  speed_panel_right_ = SPEED_BOARD_X + SPEED_BOARD_DRAWN_W;
  speed_panel_bottom_ = (int)std::lround(panelBg.top() + panelBg.height());

  p.setPen(Qt::NoPen);
  p.setBrush(panelBgColor);
  p.drawRoundedRect(panelBg, 32 * SPEED_GROUP_K, 32 * SPEED_GROUP_K);   // the board's corner

  const int panel_cx = (int)panelContent.center().x();
  // The current speed on a light grey band across the middle third, a little
  // larger than the cruise speed above and the applied speed below it, which
  // keep off the band; one too wide for the panel ("MAX") alone is shrunk to fit.
  const int row_font[3] = {81, 89, 81};
  const qreal third = panelBg.height() / 3.0;
  const int ROW_OUT = 5;   // rows 1 and 3 sit this far outward from their third's middle
  const qreal row_cy[3] = {panelBg.top() + third / 2 - ROW_OUT, panelBg.center().y(), panelBg.bottom() - third / 2 + ROW_OUT};
  const int max_text_w = (int)panelBg.width() - 24;

  p.setPen(Qt::NoPen);
  p.setBrush(QColor(75, 78, 84));
  p.drawRect(QRectF(panelBg.left(), panelBg.top() + third, panelBg.width(), third));

  // drawTextWithColor takes a baseline: centre each number by the ink of "8".
  static auto *eight_mid = new QHash<QString, qreal>;   // its middle, from the baseline
  static auto *fit_pt = new QHash<QString, int>;
  auto drawRow = [&](int row, const QString &text, const QColor &color) {
    const QString fit_key = QString("%1:%2").arg(row_font[row]).arg(text);
    auto it = fit_pt->find(fit_key);
    if (it == fit_pt->end()) {
      int pt = row_font[row];
      for (; pt > 20; pt--) {
        configFont(p, "Inter", pt, "Bold");
        if (QFontMetrics(p.font()).horizontalAdvance(text) <= max_text_w) break;
      }
      it = fit_pt->insert(fit_key, pt);
    }
    configFont(p, "Inter", it.value(), "Bold");
    const QString font_key = p.font().key();
    auto mid = eight_mid->find(font_key);
    if (mid == eight_mid->end()) mid = eight_mid->insert(font_key, QFontMetricsF(p.font()).tightBoundingRect("8").center().y());
    drawTextWithColor(p, panel_cx, (int)std::lround(row_cy[row] - mid.value()), text, color);
  };

  const QColor cruiseGreen(120, 255, 120, 200);
  const QColor naWhite(255, 255, 255, 180);
  const QColor applyOrange(255, 127, 0, 200);

  if (is_cruise_set) {
    drawRow(0, QString::number(to_display_speed(data_.cruise_kph)), cruiseGreen);
  } else {
    drawRow(0, "N/A", naWhite);
  }
  drawRow(1, QString::number((int)(cur_speed + 0.5f)), speedColor);
  const QString strApply = (is_cruise_set && data_.apply_kph > 0.f) ? QString::number(to_display_speed(data_.apply_kph)) : QString("MAX");
  drawRow(2, strApply, applyOrange);

  p.restore();
}

// One board right of the speed panel: speed bump / parking sign, else camera
// or section limit, else the road limit. With no TmapNDA road limit the board shows
// FrogPilot's speed limit (frogpilotPlan.slcSpeedLimit) instead.
void EquinoxHud::drawSpeedLimit(QPainter &p) {
  p.save();

  const int activeNDA = data_.nda_active;
  const int roadLimit_Speed = data_.road_limit > 0 ? data_.road_limit : data_.slc_limit_kph;
  const int camType = data_.cam_type;
  const int camLimitSpeed = data_.cam_limit;
  const int camLimitSpeedLeftDist = data_.cam_dist;
  const int sectionLimitSpeed = data_.sec_limit;
  const int sectionLeftDist = data_.sec_dist;

  int limit_speed = 0;
  int left_dist = 0;
  const bool cam_is_bump = camType == SPEED_BUMP_CAM_TYPE;
  if (!cam_is_bump && camLimitSpeed > 0 && camLimitSpeedLeftDist > 0) {
    limit_speed = camLimitSpeed;
    left_dist = camLimitSpeedLeftDist;
  } else if (sectionLimitSpeed > 0 && sectionLeftDist > 0) {
    limit_speed = sectionLimitSpeed;
    left_dist = sectionLeftDist;
  }

  const bool show_bump = data_.bump_dist > 0;
  const bool show_parking = !show_bump && activeNDA > 0 && camType == PARKING_CAM_TYPE && camLimitSpeedLeftDist > 0;
  const bool show_sign = show_bump || show_parking;
  const int sign_dist = show_bump ? data_.bump_dist : camLimitSpeedLeftDist;
  const bool show_cam_or_section = !show_sign && (limit_speed > 0 && left_dist > 0);
  const bool show_road = (roadLimit_Speed > 0 && roadLimit_Speed < 200);

  const qreal k = SPEED_GROUP_K;
  auto S = [&](int v) -> int { return (int)std::lround(v * k); };
  auto toGroupBottom = [&](int gy) -> int {
    return speed_panel_bottom_ > 0 ? (int)std::lround(speed_panel_bottom_ - (speed_panel_bottom_ - gy) * k) : gy;
  };

  const int x_start = SPEED_BOARD_X;
  const int base_y_start = 70;
  const int corner_radius = S(32);
  const QColor bgColor(0, 0, 0, 166);

  const int desired_shift = (int)std::lround(height() * 0.20f) + 400 + BOTTOM_ROW_DROP;

  // Where the NDA / HDA icon's full-size box was (the icon is gone, 2026-12-23):
  // the tiles and the speed panel still place off it.
  int road_y_start = 0;
  {
    const int road_max_shift = std::max(0, height() - (base_y_start + 275) - 20);
    const int road_y_start_1 = base_y_start + std::clamp(desired_shift, 0, road_max_shift);
    tile_anchor_top_ = std::max(0, road_y_start_1 - 54 - 10);
    road_y_start = toGroupBottom(road_y_start_1);
    nda_badge_top_ = std::max(0, road_y_start - S(54) - S(10));
    speed_board_top_ = road_y_start;
  }

  if (!show_sign && !show_cam_or_section && !show_road) {
    p.restore();
    return;
  }

  int needed_h = 0;
  if (show_sign) {
    needed_h = S(210) + S(110);
  } else if (show_cam_or_section) {
    needed_h = S(SPEED_BOARD_W) + S(110);
  } else {
    needed_h = S(275);
  }

  const int max_shift = std::max(0, height() - (base_y_start + needed_h) - S(20));
  const int y_shift = std::clamp(desired_shift, 0, max_shift);
  int y_start = base_y_start + y_shift;
  if (!show_sign && !show_cam_or_section) y_start = road_y_start;

  // Every board is one card level with the speed panel's top and bottom, like
  // the wheel card: a sign or camera board keeps its square sign at the top and
  // its distance in the card below it; the road limit sign fills the card.
  const bool panel_known = speed_panel_top_ > 0 && speed_panel_bottom_ > speed_panel_top_;
  const int card_h = panel_known ? speed_panel_bottom_ - speed_panel_top_ : 0;
  if (panel_known) y_start = speed_panel_top_;
  speed_board_top_ = y_start;

  p.setOpacity(1.f);

  auto draw_dist_pill = [&](int pill_board_w, int pill_board_h, int dist) {
    const QString s_dist = dist < 1000 ? QString("%1m").arg(dist) : QString::number(dist / 1000.f, 'f', 1) + "km";
    configFont(p, "Inter", S(55), "Bold");
    if (card_h > pill_board_h) {
      // In the card under the sign, where the wheel card has its angle
      const QRect rc(x_start, y_start + pill_board_h, pill_board_w, card_h - pill_board_h);
      p.setBrush(Qt::NoBrush);
      p.setPen(QColor(255, 255, 255, 230));
      p.drawText(rc, Qt::AlignCenter, s_dist);
      return;
    }
    const int w_txt = QFontMetrics(p.font()).horizontalAdvance(s_dist);
    const int pad = S(10);
    const int center_x = x_start + pill_board_w / 2;
    QRect rc(center_x - w_txt / 2, y_start + pill_board_h + S(15), w_txt, S(55) + S(10));
    rc.adjust(-pad * 2, -pad, pad * 2, pad);

    p.setPen(Qt::NoPen);
    p.setBrush(bgColor);
    p.drawRoundedRect(rc, S(20), S(20));
    p.setBrush(Qt::NoBrush);
    p.setPen(QColor(255, 255, 255, 230));
    p.drawText(rc, Qt::AlignCenter | Qt::AlignVCenter, s_dist);
  };

  if (show_sign) {
    const int board_width = S(210);
    const int board_height = board_width;
    p.setPen(Qt::NoPen);
    p.setBrush(bgColor);
    p.drawRoundedRect(QRectF(x_start, y_start, board_width, std::max(board_height, card_h)), corner_radius, corner_radius);

    const int pad = S(14);
    const QRectF sign_rect(x_start + pad, y_start + pad, board_width - 2 * pad, board_height - 2 * pad);
    if (show_bump) drawSpeedBumpSign(p, sign_rect);
    else drawParkingSign(p, sign_rect);

    draw_dist_pill(board_width, board_height, sign_dist);
  } else if (show_cam_or_section) {
    const int board_width = S(SPEED_BOARD_W);
    const int board_height = board_width;
    p.setPen(Qt::NoPen);
    p.setBrush(bgColor);
    p.drawRoundedRect(QRectF(x_start, y_start, board_width, std::max(board_height, card_h)), corner_radius, corner_radius);

    QRect board_rect(x_start, y_start, board_width, board_width);
    int padding = S(14);
    board_rect.adjust(padding, padding, -padding, -padding);
    p.setBrush(QBrush(Qt::white));
    p.drawEllipse(board_rect);

    padding = S(18);
    board_rect.adjust(padding, padding, -padding, -padding);
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(Qt::red, S(25)));
    p.drawEllipse(board_rect);

    p.setPen(QPen(Qt::black, padding));
    const QString str = QString::number(limit_speed);
    configFont(p, "Inter", S(limit_speed < 100 ? 70 : 58), "Bold");
    QRect text_rect = getRect(p, Qt::AlignCenter, str);
    text_rect.moveCenter({board_rect.center().x(), 0});
    text_rect.moveTop(board_rect.top() + (board_rect.height() - text_rect.height()) / 2);
    p.drawText(text_rect, Qt::AlignCenter, str);

    draw_dist_pill(board_width, board_height, left_dist);
  } else if (show_road) {
    const int board_width = S(210);
    const int board_height = card_h > 0 ? card_h : S(275);
    p.setPen(Qt::NoPen);
    p.setBrush(bgColor);
    p.drawRoundedRect(QRectF(x_start, y_start, board_width, std::max(board_height, card_h)), corner_radius, corner_radius);

    QRectF board_rect(x_start, y_start, board_width, board_height);
    int padding = S(14);
    board_rect.adjust(padding, padding, -padding, -padding);
    p.setBrush(QBrush(Qt::white));
    p.drawRoundedRect(board_rect, corner_radius - padding / 2, corner_radius - padding / 2);

    padding = S(10);
    board_rect.adjust(padding, padding, -padding, -padding);
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(Qt::black, padding));
    p.drawRoundedRect(board_rect, corner_radius - S(12), corner_radius - S(12));

    {
      const QString str = "SPEED\nLIMIT";
      configFont(p, "Inter", S(35), "Bold");
      QRect text_rect = getRect(p, Qt::AlignCenter, str);
      QRect b_rect(board_rect.x(), board_rect.y(), board_rect.width(), board_rect.height() / 2);
      text_rect.moveCenter({b_rect.center().x(), 0});
      text_rect.moveTop(b_rect.top() + S(20));
      p.setPen(QColor(0, 0, 0, 255));
      p.drawText(text_rect, Qt::AlignCenter, str);
    }
    {
      const QString str = QString::number(roadLimit_Speed);
      configFont(p, "Inter", S(75), "Bold");
      QRect text_rect = getRect(p, Qt::AlignCenter, str);
      QRect b_rect(board_rect.x(), board_rect.y() + board_rect.height() / 2, board_rect.width(), board_rect.height() / 2);
      text_rect.moveCenter({b_rect.center().x(), 0});
      text_rect.moveTop(b_rect.top() + std::max(S(3), (b_rect.height() - text_rect.height()) / 2 - S(8)));   // centred in the taller card
      p.setPen(QColor(0, 0, 0, 255));
      p.drawText(text_rect, Qt::AlignCenter, str);
    }
  }

  p.setOpacity(1.f);
  p.restore();
}

// 가속 / 감속 / BOOST as Material Design arrows, fitted to a box s wide centred
// on c; 브레이크 as a bold disc brake (solid rotor with holes and a caliper,
// TASK-319) in a box s wide: the ISO tell-tale and the line-drawn disc
// (TASK-282) were hard to make out at tile size. 엔진브레이크: a pedal outline
// with three treads and an arrow up beside it, "the foot eases off". 오토홀드:
// the (A) tell-tale, an A in a ring between two side arcs. 파킹: a P over a
// blue PARK strip.
static void drawPedalIcon(QPainter &p, QPointF c, float s, int kind, const QColor &color) {
  static const QPointF ARROW_UP[] = {{4, 12}, {5.41, 13.41}, {11, 7.83}, {11, 20}, {13, 20},
                                     {13, 7.83}, {18.58, 13.42}, {20, 12}, {12, 4}};
  static const QPointF ARROW_DOWN[] = {{4, 12}, {5.41, 10.59}, {11, 16.17}, {11, 4}, {13, 4},
                                       {13, 16.17}, {18.58, 10.58}, {20, 12}, {12, 20}};
  static const QPointF DOUBLE_UP_LOW[] = {{6, 17.59}, {7.41, 19}, {12, 14.42}, {16.59, 19},
                                          {18, 17.59}, {12, 11.59}};
  static const QPointF DOUBLE_UP_HIGH[] = {{6, 11}, {7.41, 12.41}, {12, 7.83}, {16.59, 12.41},
                                           {18, 11}, {12, 5}};
  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.setOpacity(1.0);
  const float cx = c.x(), cy = c.y();

  auto material = [&](const QPointF *pts, int n) {
    QPolygonF poly;
    for (int i = 0; i < n; i++) {
      poly << QPointF(cx + (pts[i].x() - 12) * s / 24, cy + (pts[i].y() - 12) * s / 24);
    }
    p.setPen(Qt::NoPen);
    p.setBrush(color);
    p.drawPolygon(poly);
  };

  switch (kind) {
    case 0: material(ARROW_UP, 9); break;
    case 1: material(ARROW_DOWN, 9); break;
    case 3:
      material(DOUBLE_UP_LOW, 6);
      material(DOUBLE_UP_HIGH, 6);
      break;
    case 4: {
      // In the 24-unit box (ink 3..21.5 x 2..22): a pedal leaning back with
      // three treads, and a solid arrow above its top right.
      auto pt = [&](float x, float y) { return QPointF(cx + (x - 12) * s / 24, cy + (y - 12) * s / 24); };
      const float lw = s * 1.4f / 24;
      p.setPen(QPen(color, lw, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      p.setBrush(Qt::NoBrush);
      QPolygonF pedal;
      pedal << pt(3, 22) << pt(6.5f, 7.5f) << pt(13, 7.5f) << pt(12, 22);
      p.drawPolygon(pedal);
      p.setPen(QPen(color, lw * 0.75f, Qt::SolidLine, Qt::FlatCap));
      for (float y : {11.4f, 14.9f, 18.4f}) {
        const float k = (y - 7.5f) / 14.5f;   // side to side, following the slanted sides
        p.drawLine(pt(6.5f - 3.5f * k, y), pt(13 - k, y));
      }
      p.setPen(Qt::NoPen);
      p.setBrush(color);
      QPolygonF arrow;
      arrow << pt(18, 2) << pt(21.5f, 6.8f) << pt(19.2f, 6.8f) << pt(19.2f, 11.5f)
            << pt(16.8f, 11.5f) << pt(16.8f, 6.8f) << pt(14.5f, 6.8f);
      p.drawPolygon(arrow);
      break;
    }
    case 5: {
      const float r = s * 0.33f, pen = s * 0.10f, ra = s * 0.50f;
      p.setPen(QPen(color, pen, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      p.setBrush(Qt::NoBrush);
      p.drawEllipse(c, r, r);
      const QRectF outer(cx - ra, cy - ra, 2 * ra, 2 * ra);
      p.drawArc(outer, 135 * 16, 90 * 16);
      p.drawArc(outer, -45 * 16, 90 * 16);
      const float ah = r * 0.58f, aw = r * 0.46f;
      QPainterPath a;
      a.moveTo(cx - aw, cy + ah);
      a.lineTo(cx, cy - ah);
      a.lineTo(cx + aw, cy + ah);
      a.moveTo(cx - aw * 0.52f, cy + ah * 0.22f);
      a.lineTo(cx + aw * 0.52f, cy + ah * 0.22f);
      p.setPen(QPen(color, pen * 0.9f, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      p.drawPath(a);
      break;
    }
    case 6: {
      // On a 176-unit grid centred on c, the tile's value area
      const float u = s / 176.f;
      auto pt = [&](float x, float y) { return QPointF(cx + x * u, cy + y * u); };
      QPainterPath letter;
      letter.moveTo(pt(-20, 18));
      letter.lineTo(pt(-20, -64));
      letter.lineTo(pt(7, -64));
      letter.arcTo(QRectF(pt(-18, -64), pt(32, -14)), 90, -180);
      letter.lineTo(pt(-20, -14));
      p.setPen(QPen(QColor(255, 255, 255), 19 * u, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      p.setBrush(Qt::NoBrush);
      p.drawPath(letter);
      p.setPen(Qt::NoPen);
      p.setBrush(color);
      p.drawRoundedRect(QRectF(pt(-73, 34), pt(73, 80)), 10 * u, 10 * u);
      configFont(p, "Open Sans", (int)std::lround(40 * u), "Bold");
      const int cap_h = QFontMetrics(p.font()).tightBoundingRect("PARK").height();
      drawTextWithColor(p, (int)std::lround(cx), (int)std::lround(cy + 57 * u + cap_h / 2.0), "PARK", QColor(255, 255, 255));
      break;
    }
    case 2:
    default: {
      // In a unit box [-1, 1]: a solid rotor with a hub hole and five bolt
      // holes, and a solid caliper over the top right cut out of the rotor by a
      // black gap. Few, large shapes, so it still reads at tile size (TASK-319).
      const float half = s / 2;
      auto at = [&](float r, float deg) {
        const float a = deg * M_PI / 180.f;
        return QPointF(cx + r * std::cos(a) * half, cy + r * std::sin(a) * half);
      };
      auto disc = [&](QPointF ctr, float r, const QColor &fill) {
        p.setBrush(fill);
        p.drawEllipse(ctr, r * half, r * half);
      };
      auto sector = [&](float r0, float r1, float a0, float a1, const QColor &fill) {
        QPolygonF poly;
        for (int k = 0; k <= 20; k++) poly << at(r1, a0 + (a1 - a0) * k / 20);
        for (int k = 0; k <= 20; k++) poly << at(r0, a1 - (a1 - a0) * k / 20);
        p.setBrush(fill);
        p.drawPolygon(poly);
      };
      const QColor bg(0, 0, 0);
      p.setPen(Qt::NoPen);
      disc(c, 0.86f, color);
      disc(c, 0.30f, bg);
      for (int i = 0; i < 5; i++) disc(at(0.58f, 90.f + i * 72.f), 0.11f, bg);
      sector(0.50f, 1.00f, -80.f, -10.f, bg);
      sector(0.58f, 0.94f, -74.f, -16.f, QColor(255, 90, 40));
      break;
    }
  }
  p.restore();
}

// Hidden beside an open sidebar, which shows the same three values.
bool EquinoxHud::deviceColumnShown() const {
  return data_.device_seen && width() >= DEVICE_COL_MIN_WIDTH;
}

void EquinoxHud::drawBottomIcons(QPainter &p) {
  // Rows of the old icon grid, which the wheel still keys off.
  const int y1 = (height() - 1) - footer_h / 2 - 10 + BOTTOM_ROW_DROP;
  const int y2 = y1 - radius - 25;
  const int wheel_row_cy = y2 + (y1 - y2) * 2 / 5;

  const int wheel_base_d = radius * 6 / 5;
  const int wheel_d = wheel_base_d * 11 / 10;
  configFont(p, "Open Sans", 43, "Bold");   // the angle badge's font, below
  const QFontMetrics angle_fm(p.font());
  const int angle_ref_w = angle_fm.horizontalAdvance("-888°");
  const int badge_min_w = angle_ref_w + 38;
  // The wheel and its angle share one card as wide as the speed-limit board
  const int wheel_unit_w = std::max({wheel_d, badge_min_w, SPEED_BOARD_DRAWN_W});
  const int wheel_cx = speed_panel_right_ + WHEEL_GAP + wheel_unit_w / 2;

  // 페달 신호: the comma pedal command (0..0.85).
  constexpr float comma_pedal_max = 0.85f;
  const float comma_pedal = std::clamp(data_.pedal_out, 0.0f, comma_pedal_max);
  const float comma_pedal_ratio = comma_pedal / comma_pedal_max;

  // 조향 신호: the torque sent to the EPS, 0..300.
  constexpr int STEER_MAX_COUNTS = 300;
  const float steer_ratio = data_.steer_out;
  const int steer_torque = static_cast<int>(std::lround(steer_ratio * STEER_MAX_COUNTS));

  // The car holding itself with no pedal pressed or sent: (A), not the red 감속
  // arrow. Auto Hold comes on about 0.5 s after the brake is let go at a stop in
  // D and drops as the car rolls off. The same bit in P is the park brake: PARK.
  PedalIcon pedal_icon = pedal_state_;
  if (pedal_state_ == PedalIcon::Decel && data_.park_brake) {
    using GS = cereal::CarState::GearShifter;
    if (data_.gear_shifter == static_cast<int>(GS::DRIVE)) pedal_icon = PedalIcon::Hold;
    else if (data_.gear_shifter == static_cast<int>(GS::PARK)) pedal_icon = PedalIcon::Park;
  }
  QColor pedalStatusColor;
  switch (pedal_icon) {
    case PedalIcon::Accel: pedalStatusColor = TILE_GREEN; break;
    case PedalIcon::Brake: pedalStatusColor = QColor(255, 185, 15, 255); break;
    case PedalIcon::Boost: pedalStatusColor = QColor(225, 255, 239, 255); break;
    case PedalIcon::EngineBrake: pedalStatusColor = QColor(60, 210, 240, 255); break;
    case PedalIcon::Hold: pedalStatusColor = data_.engaged ? QColor(61, 220, 107, 255) : QColor(200, 200, 200, 200); break;
    case PedalIcon::Park: pedalStatusColor = QColor(30, 120, 255, 255); break;
    case PedalIcon::Decel:
    default:
      pedalStatusColor = data_.engaged ? TILE_RED : QColor(200, 200, 200, 200);
      break;
  }

  // LKAS: carControl.latActive, the flag the GM controller steers on.
  const QString lkas_str = data_.lat_active ? "ON" : "OFF";
  // Same colours as the ACC tile: green ON, red OFF.
  const QColor lkas_color = data_.lat_active ? TILE_GREEN : TILE_RED;

  // 페달 강도: EquinoxPedalLevel; under AUTO the tile reads 페달 AUTO and shows
  // the level the learner picked.
  static const char *const LEVEL_NAMES[] = {"LOW", "MID", "HIGH"};
  const bool pedal_auto = data_.pedal_level_setting == 3;
  const int pedal_level = std::clamp(pedal_auto ? data_.pedal_level_live : data_.pedal_level_setting, 0, 2);
  const QString pedal_profile = LEVEL_NAMES[pedal_level];
  QColor aiProfileColor;
  if (pedal_level == 2) {
    aiProfileColor = TILE_RED;
  } else if (pedal_level == 1) {
    aiProfileColor = QColor(255, 185, 15, 220);
  } else {
    aiProfileColor = TILE_GREEN;
  }

  // TR: FrogPilot's following time, titled with the driving profile that sets it.
  const QString tr_label = data_.traffic_mode ? "Traffic" : data_.personality == 2 ? "Relaxed" : "Standard";
  const QString tr_str = QString::number(data_.t_follow, 'f', 2);

  // WHEEL: the live steering angle as a rotating wheel; green hands-off,
  // black hands-on, orange at the 300 torque cap. Wheel and angle sit on one
  // dark card in the speed-limit board's style, level with the speed panel
  // top and bottom; the wheel as far from the card's top as from its sides.
  int angle_badge_bottom = 0;
  {
    const float steer_angle_deg = data_.steering_angle;
    const int old_wheel_cy = wheel_row_cy + (y1 - y2) * 3 / 20;
    const bool panel_known = speed_panel_top_ > 0 && speed_panel_bottom_ > speed_panel_top_;
    const int card_top = panel_known ? speed_panel_top_ : old_wheel_cy - wheel_d / 2 - (wheel_unit_w - wheel_d) / 2;
    const int card_bottom = panel_known ? speed_panel_bottom_ : old_wheel_cy + wheel_base_d / 2 + 10 + angle_fm.height() + 24;
    const QRectF wheel_card(wheel_cx - wheel_unit_w / 2.0, card_top, wheel_unit_w, card_bottom - card_top);
    const int wheel_cy = card_top + (wheel_unit_w - wheel_d) / 2 + wheel_d / 2;

    p.setPen(Qt::NoPen);
    p.setBrush(QColor(0, 0, 0, 166));   // the speed-limit board's card
    p.drawRoundedRect(wheel_card, std::lround(32 * SPEED_GROUP_K), std::lround(32 * SPEED_GROUP_K));
    p.setBrush(steer_torque >= STEER_MAX_COUNTS ? QColor(255, 140, 0, 230)
               : data_.steering_pressed ? QColor(0, 0, 0, 220) : QColor(23, 134, 68, 220));
    p.drawEllipse(wheel_cx - wheel_d / 2, wheel_cy - wheel_d / 2, wheel_d, wheel_d);

    p.save();
    p.translate(wheel_cx, wheel_cy);
    p.rotate(-steer_angle_deg);
    p.setRenderHint(QPainter::SmoothPixmapTransform, true);
    p.drawPixmap(-ic_wheel.width() / 2, -ic_wheel.height() / 2, ic_wheel);
    p.restore();

    // The angle centred in the card under the wheel, where the board has its distance
    const QString angle_text = QString("%1°").arg(static_cast<int>(std::lround(steer_angle_deg)));
    configFont(p, "Open Sans", 43, "Bold");
    const int angle_top = wheel_cy + wheel_d / 2;
    const int angle_h = angle_fm.height() + 24;   // the NDA badge below keeps the old badge height
    const QRect angle_rect(static_cast<int>(wheel_card.left()), angle_top, wheel_unit_w, card_bottom - angle_top);
    angle_badge_bottom = card_bottom;

    p.setPen(QColor(0, 255, 0, 255));
    p.drawText(angle_rect, Qt::AlignCenter, angle_text);
    p.setPen(Qt::NoPen);

    // NDA badge over the speed panel, from its left edge: the event ahead and its distance
    // in yellow, or the road class in green.
    if (data_.nda_fresh && data_.nda_active > 0) {
      auto dist_text = [](int m) {
        return m < 1000 ? QString("%1m").arg(m) : QString::number(m / 1000.0, 'f', 1) + "km";
      };

      QString nda_text;
      bool event = true;
      if (data_.bump_dist > 0) {
        nda_text = ndaSafetyLabel(SPEED_BUMP_CAM_TYPE) + " " + dist_text(data_.bump_dist);
      } else if (data_.cam_dist > 0 && data_.cam_type != SPEED_BUMP_CAM_TYPE && (data_.cam_type != 0 || data_.cam_limit > 0)) {
        nda_text = ndaSafetyLabel(data_.cam_type == 0 ? 1 : data_.cam_type) + " " + dist_text(data_.cam_dist);
      } else if (data_.sec_limit > 0 && data_.sec_dist > 0) {
        nda_text = "구간단속 " + dist_text(data_.sec_dist);
      } else {
        nda_text = data_.is_highway ? "고속도로" : "일반도로";
        event = false;
      }

      const int nda_w = std::max(badge_min_w, angle_fm.horizontalAdvance(nda_text) + 38);
      const int nda_left = SPEED_GROUP_X;   // level with the speed panel's left edge
      const int board_top = speed_board_top_ > 0 ? speed_board_top_ : wheel_cy - wheel_d / 2;
      QRect nda_rect(nda_left, board_top - 10 - angle_h, nda_w, angle_h);
      // Kept clear of the CSC box over the CEM box (TASK-362): a line long
      // enough to reach it keeps its place and gets a smaller font instead
      // (moving it up would cover the status tiles).
      bool nda_shrunk = false;
      {
        const float ws = widget_size / scale_;
        const float csc_bottom = angle_badge_bottom - (CEM_BADGE_LIFT + widget_size + CSC_CEM_GAP) / scale_;
        const QRectF csc_rect(wheel_cx + wheel_unit_w / 2 + WHEEL_GAP, csc_bottom - ws, ws, ws);
        if (QRectF(nda_rect).intersects(csc_rect)) {
          const int max_w = static_cast<int>(csc_rect.left()) - 12 - nda_rect.left();
          int w = nda_w;
          for (int size = 42; size >= 26 && w > max_w; size--) {
            configFont(p, "Open Sans", size, "Bold");
            w = QFontMetrics(p.font()).horizontalAdvance(nda_text) + 38;
          }
          nda_rect.setWidth(std::max(std::min(w, max_w), badge_min_w));
          nda_shrunk = true;
        }
      }

      p.setBrush(QColor(0, 0, 0, 160));
      p.drawRoundedRect(nda_rect, 10, 10);
      p.setPen(event ? QColor(255, 200, 0, 255) : QColor(0, 255, 0, 255));
      p.drawText(nda_rect, Qt::AlignCenter, nda_text);
      p.setPen(Qt::NoPen);
      if (nda_shrunk) configFont(p, "Open Sans", 43, "Bold");
    }
  }

  // FrogPilot's CEM box goes right of the wheel unit, its bottom by the angle
  // badge's; the CSC box on top of it (TASK-362; it was left of the turn-info
  // box), and the road name keeps left of the turn-info box. Widget pixels.
  cem_right_ = wheel_cx + wheel_unit_w / 2 + WHEEL_GAP + static_cast<int>(std::lround(widget_size / scale_));
  if (frogpilot_nvg != nullptr) {
    frogpilot_nvg->equinoxRoadNameInCard = false;   // drawSteerGauges sets it while its card is there
    const int cem_left = static_cast<int>(std::lround((wheel_cx + wheel_unit_w / 2 + WHEEL_GAP) * scale_));
    const int cem_bottom = static_cast<int>(std::lround(angle_badge_bottom * scale_)) - CEM_BADGE_LIFT;
    frogpilot_nvg->equinoxCemPosition = QPoint(cem_left, cem_bottom - widget_size);
    frogpilot_nvg->equinoxCscPosition = QPoint(cem_left, cem_bottom - 2 * widget_size - CSC_CEM_GAP);
    frogpilot_nvg->equinoxRoadNameRight = static_cast<int>(std::lround((rightTurnBox().left() - CSC_TURN_GAP) * scale_));
  }

  // The eight status tiles: one panel of 139 x 136 cells, a blue title band
  // across each row, values as large as their cell allows.
  constexpr int HEAD_H = 48;
  constexpr int PANEL_R = 12;
  const QColor TITLE_BAND(25, 75, 165, 250);
  const QColor TITLE_COLOR(255, 255, 255);
  const QString TITLE_FONT = "Noto Sans KR";

  auto fitPt = [&](const QString &text, int ceiling, int max_w) {
    static auto *fit_cache = new QHash<QString, int>;
    const QString fit_key = text + QChar(0x1f) + QString::number(ceiling) + QChar(0x1f) + QString::number(max_w);
    const auto fit_it = fit_cache->constFind(fit_key);
    if (fit_it != fit_cache->constEnd()) return *fit_it;
    int fit_pt = ceiling;
    for (; fit_pt > 12; fit_pt--) {
      configFont(p, "Open Sans", fit_pt, "Bold");
      if (QFontMetrics(p.font()).horizontalAdvance(text) <= max_w) break;
    }
    fit_cache->insert(fit_key, fit_pt);
    return fit_pt;
  };
  constexpr int VALUE_PAD = 8;
  constexpr int BAR_ROOM = 19;
  struct ValueFit { int pt; int ink_h; };
  auto valueFit = [&](const QString &widest, int max_ink_h) -> ValueFit {
    static auto *value_cache = new QHash<QString, ValueFit>;
    const QString value_key = widest + QChar(0x1f) + QString::number(max_ink_h);
    const auto value_it = value_cache->constFind(value_key);
    if (value_it != value_cache->constEnd()) return *value_it;
    int value_pt = fitPt(widest, 140, CELL_W - 2 * VALUE_PAD);
    int value_ink_h = 0;
    for (; value_pt > 12; value_pt--) {
      configFont(p, "Open Sans", value_pt, "Bold");
      value_ink_h = QFontMetrics(p.font()).tightBoundingRect("8").height();
      if (value_ink_h <= max_ink_h) break;
    }
    const ValueFit vf{value_pt, value_ink_h};
    value_cache->insert(value_key, vf);
    return vf;
  };

  // Titles filled from cached glyph paths (no stroke, which blotted the Hangul).
  auto cellTitle = [&](const QRect &cell_rect, const QString &label) {
    static auto *title_fit = new QHash<QString, int>;
    if (!title_fit->contains(label)) {
      int title_pt = 33;
      for (; title_pt > 12; title_pt--) {
        configFont(p, TITLE_FONT, title_pt, "Bold");
        if (QFontMetrics(p.font()).horizontalAdvance(label) <= CELL_W - 6) break;
      }
      title_fit->insert(label, title_pt);
    }
    const int pt = title_fit->value(label);
    configFont(p, TITLE_FONT, pt, "Bold");
    static auto *title_ink = new QHash<int, QRect>;
    if (!title_ink->contains(pt)) {
      title_ink->insert(pt, QFontMetrics(p.font()).tightBoundingRect("페AM"));
    }
    const QRect ink = title_ink->value(pt);
    struct TitlePath { QPainterPath path; int advance; };
    static auto *title_paths = new QHash<QString, TitlePath>;
    const QString path_key = label + QChar(0x1f) + QString::number(pt);
    auto path_it = title_paths->constFind(path_key);
    if (path_it == title_paths->constEnd()) {
      QPainterPath path;
      path.addText(0, 0, p.font(), label);
      path_it = title_paths->insert(path_key, TitlePath{path, QFontMetrics(p.font()).horizontalAdvance(label)});
    }
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    p.translate(cell_rect.center().x() - path_it->advance / 2.0, cell_rect.top() + HEAD_H / 2 - (ink.top() + ink.height() / 2));
    p.setPen(Qt::NoPen);
    p.setBrush(TITLE_COLOR);
    p.drawPath(path_it->path);
    p.restore();
  };
  auto cellValue = [&](const QRect &cell_rect, const QString &value, const QColor &color, const QString &widest, bool bar = false) {
    const int top = cell_rect.top() + HEAD_H + VALUE_PAD;
    const int bottom = cell_rect.top() + cell_rect.height() - VALUE_PAD - (bar ? BAR_ROOM : 0);
    const ValueFit vf = valueFit(widest, bottom - top);
    configFont(p, "Open Sans", vf.pt, "Bold");
    drawTextWithColor(p, cell_rect.center().x(), (top + bottom) / 2 + vf.ink_h / 2, value, color);
  };
  auto cellBar = [&](const QRect &cell_rect, float ratio) {
    const QRectF track(cell_rect.left() + 16, cell_rect.bottom() - 19, cell_rect.width() - 32, 8);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(118, 126, 139, 200));
    p.drawRoundedRect(track, 4, 4);
    p.setBrush(QColor(255, 0, 0, 255));
    p.drawRoundedRect(QRectF(track.left(), track.top(), track.width() * std::clamp(ratio, 0.0f, 1.0f), track.height()), 4, 4);
  };

  if (tile_anchor_top_ <= 0) return;

  static const QColor LEVEL_COLORS[] = {TILE_GREEN, QColor(255, 200, 0), TILE_RED};
  // 기어 / RPM column (TASK-250, TASK-275) only with the device column: with a
  // sidebar open the wider panel would reach the centre alert box.
  const bool gear_col = deviceColumnShown();
  const int n_cols = gear_col ? 5 : 4;
  const int after_gear = gear_col ? 1 : 0;

  // Panel above the old NDA / HDA icon's full-size box, at the left margin.
  const int tp_bottom = tile_anchor_top_ - TILE_BADGE_GAP + (2 * 126 * 13 + 50) / 100;
  const int tp_top = tp_bottom - 2 * CELL_H;
  const int tp_left = TILE_LEFT;
  auto cell = [&](int col, int row) { return QRect(tp_left + col * CELL_W, tp_top + row * CELL_H, CELL_W, CELL_H); };
  const QRect panel(tp_left, tp_top, n_cols * CELL_W, 2 * CELL_H);

  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  QPainterPath panel_path;
  panel_path.addRoundedRect(QRectF(panel), PANEL_R, PANEL_R);
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(0, 0, 0, 200));
  p.drawPath(panel_path);
  p.setClipPath(panel_path);
  for (int band = 0; band < 2; band++) {
    p.fillRect(QRect(tp_left, tp_top + band * CELL_H, n_cols * CELL_W, HEAD_H), TITLE_BAND);
  }
  p.setPen(QPen(QColor(255, 255, 255, 45), 2));
  for (int line_row = 0; line_row < 2; line_row++) {
    for (int line_col = 1; line_col < n_cols; line_col++) {
      const int line_x = tp_left + line_col * CELL_W;
      p.drawLine(line_x, tp_top + line_row * CELL_H + 6, line_x, tp_top + (line_row + 1) * CELL_H - 6);
    }
  }
  p.setClipping(false);
  p.restore();

  // Row 1: 페달 신호, 페달 상태, (기어,) 조향 신호, ACC.
  const QRect c_pedal_sig = cell(0, 0);
  cellTitle(c_pedal_sig, "페달 신호");
  cellValue(c_pedal_sig, QString::number(comma_pedal * 100.0f, 'f', 0), QColor(255, 255, 255, 245), "100", true);
  cellBar(c_pedal_sig, comma_pedal_ratio);

  const QRect c_state = cell(1, 0);
  cellTitle(c_state, "페달 상태");
  {
    constexpr int ICON_PAD = 8;
    const float icon_ink_h = (CELL_H - HEAD_H) - 2 * ICON_PAD;
    float box = icon_ink_h * 24.f / 16.f;
    if (pedal_icon == PedalIcon::Boost) box = icon_ink_h * 24.f / 14.f;
    else if (pedal_icon == PedalIcon::Hold) box = (CELL_H - HEAD_H) + 8;   // its ring is 0.76 of the box tall
    else if (pedal_icon == PedalIcon::Park) box = CELL_H - HEAD_H;
    else if (pedal_icon == PedalIcon::Brake) box = (CELL_H - HEAD_H) - 8;   // nearly the whole value area, a size up on the arrows
    else if (pedal_icon == PedalIcon::EngineBrake) box = icon_ink_h * 24.f / 20.f;   // the drawing fills 2..22 of its 24 units
    const int kind = pedal_icon == PedalIcon::Accel ? 0 : pedal_icon == PedalIcon::Decel ? 1
                     : pedal_icon == PedalIcon::Brake ? 2 : pedal_icon == PedalIcon::EngineBrake ? 4
                     : pedal_icon == PedalIcon::Hold ? 5 : pedal_icon == PedalIcon::Park ? 6 : 3;
    drawPedalIcon(p, QPointF(c_state.center().x(), c_state.top() + HEAD_H + (CELL_H - HEAD_H) / 2.0), box, kind, pedalStatusColor);
  }

  if (gear_col) {
    // P and N white, R orange, D with the gear green ("D-3"), a shift under way
    // yellow ("3→4", while the gear being shifted to differs); RPM green, yellow
    // from 3,000, red from 4,500; "--" grey without frogpilotCarState.
    using GS = cereal::CarState::GearShifter;
    const QColor GEAR_WHITE(245, 245, 245), GEAR_ORANGE(255, 150, 30), GEAR_GREY(150, 150, 150);
    QString gear_str = "--";
    QColor gear_color = GEAR_GREY;
    QString rpm_str = "--";
    QColor rpm_color = GEAR_GREY;
    if (data_.gear_seen) {
      const auto shifter = static_cast<GS>(data_.gear_shifter);
      const bool gear_ok = data_.gear >= 1 && data_.gear <= 10;
      if (shifter == GS::PARK || shifter == GS::NEUTRAL) {
        gear_str = shifter == GS::PARK ? "P" : "N";
        gear_color = GEAR_WHITE;
      } else if (shifter == GS::REVERSE) {
        gear_str = "R";
        gear_color = GEAR_ORANGE;
      } else if (shifter != GS::UNKNOWN) {
        if (gear_ok && data_.gear_target >= 1 && data_.gear_target <= 10 && data_.gear_target != data_.gear) {
          gear_str = QString("%1→%2").arg(data_.gear).arg(data_.gear_target);
          gear_color = LEVEL_COLORS[1];
        } else {
          gear_str = gear_ok ? QString("D-%1").arg(data_.gear) : QString("D");
          gear_color = LEVEL_COLORS[0];
        }
      }
      rpm_str = QLocale(QLocale::English).toString(std::max(0, data_.engine_rpm));
      rpm_color = LEVEL_COLORS[data_.engine_rpm >= 4500 ? 2 : data_.engine_rpm >= 3000 ? 1 : 0];
    }
    // One size for "D-4" and "3→4", so a shift does not resize the gear
    static QString gear_widest;
    if (gear_widest.isEmpty()) {
      configFont(p, "Open Sans", 60, "Bold");
      const QFontMetrics gear_fm(p.font());
      gear_widest = gear_fm.horizontalAdvance("D-8") >= gear_fm.horizontalAdvance("8→8") ? "D-8" : "8→8";
    }
    const QRect c_gear = cell(2, 0);
    cellTitle(c_gear, "기어");
    cellValue(c_gear, gear_str, gear_color, gear_widest);
    const QRect c_rpm = cell(2, 1);
    cellTitle(c_rpm, "RPM");
    cellValue(c_rpm, rpm_str, rpm_color, "8,888");
  }

  const QRect c_steer = cell(2 + after_gear, 0);
  if (steer_torque >= STEER_MAX_COUNTS) {
    p.fillRect(QRect(c_steer.left() + 1, c_steer.top() + HEAD_H, c_steer.width() - 2, c_steer.height() - HEAD_H),
               QColor(255, 140, 0, 230));
  }
  cellTitle(c_steer, "조향 신호");
  cellValue(c_steer, QString::number(steer_torque), QColor(255, 255, 255, 245), "300", true);
  cellBar(c_steer, steer_ratio);

  const QRect c_acc = cell(3 + after_gear, 0);
  cellTitle(c_acc, "ACC");
  cellValue(c_acc, data_.long_active ? "ON" : "OFF",
            data_.long_active ? TILE_GREEN : TILE_RED, "OFF");

  // Row 2: TR, 페달 강도, (RPM,) 자동 출발, LKAS. The first three take a tap (FrogPilotAnnotatedCameraWidget).
  const QRect c_tr = cell(0, 1);
  cellTitle(c_tr, tr_label);
  cellValue(c_tr, tr_str, TILE_GREEN, "8.88");

  const QRect c_profile = cell(1, 1);
  cellTitle(c_profile, pedal_auto ? "페달 AUTO" : "페달 강도");
  cellValue(c_profile, pedal_profile, aiProfileColor, "HIGH");

  const QRect c_launch = cell(2 + after_gear, 1);
  cellTitle(c_launch, "자동 출발");
  cellValue(c_launch, data_.launch_boost ? "ON" : "OFF",
            data_.launch_boost ? TILE_GREEN : TILE_RED, "OFF");

  const QRect c_lkas = cell(3 + after_gear, 1);
  cellTitle(c_lkas, "LKAS");
  cellValue(c_lkas, lkas_str, lkas_color, "OFF");

  // The strip above the tiles: TEMP / CPU / MEM.
  if (deviceColumnShown()) {
    struct StripCol { const char *name; QString value; QColor color; };
    constexpr int COL_PAD = 5;
    const int strip_top = tp_top - DEVICE_STRIP_GAP - DEVICE_STRIP_H;
    // Name and value fitted to one of its three columns
    const int temp_text_w = DEVICE_STRIP_W / 3 - 2 * COL_PAD;
    int name_pt = 21;
    for (; name_pt > 12; name_pt--) {
      configFont(p, TITLE_FONT, name_pt, "Bold");
      if (QFontMetrics(p.font()).horizontalAdvance("TEMP") <= temp_text_w) break;
    }
    // Sized for two digits; a rare 100 °C+ shrinks only its own column
    const int value_pt = fitPt("88°C", 36, temp_text_w);
    configFont(p, TITLE_FONT, name_pt, "Bold");
    const QRect name_ink = QFontMetrics(p.font()).tightBoundingRect("TEMP");
    configFont(p, "Open Sans", value_pt, "Bold");
    const QRect value_ink = QFontMetrics(p.font()).tightBoundingRect("88");
    const int name_base = strip_top + DEVICE_STRIP_HEAD / 2 - (name_ink.top() + name_ink.height() / 2);
    const int value_mid = strip_top + DEVICE_STRIP_HEAD + (DEVICE_STRIP_H - DEVICE_STRIP_HEAD) / 2;
    const int value_base = value_mid - (value_ink.top() + value_ink.height() / 2);

    auto drawStrip = [&](const QRect &strip, const StripCol *cols, int n) {
      p.setPen(Qt::NoPen);
      p.setBrush(QColor(0, 0, 0, 200));
      p.drawRoundedRect(strip, PANEL_R, PANEL_R);
      p.setBrush(TITLE_BAND);
      p.drawRoundedRect(QRect(strip.left(), strip.top(), strip.width(), DEVICE_STRIP_HEAD), PANEL_R, PANEL_R);
      p.drawRect(QRect(strip.left(), strip.top() + PANEL_R, strip.width(), DEVICE_STRIP_HEAD - PANEL_R));
      const int col_w = strip.width() / n;
      const int text_w = col_w - 2 * COL_PAD;
      for (int i = 0; i < n; i++) {
        const int cx = strip.left() + col_w * i + col_w / 2;
        if (i > 0) {
          p.fillRect(QRect(strip.left() + col_w * i - 1, strip.top() + DEVICE_STRIP_HEAD + 8, 2,
                           DEVICE_STRIP_H - DEVICE_STRIP_HEAD - 16), QColor(255, 255, 255, 50));
        }
        configFont(p, TITLE_FONT, name_pt, "Bold");
        p.setPen(TITLE_COLOR);
        p.drawText(QPointF(cx - QFontMetricsF(p.font()).horizontalAdvance(cols[i].name) / 2, name_base), cols[i].name);
        configFont(p, "Open Sans", fitPt(cols[i].value, value_pt, text_w), "Bold");
        p.setPen(cols[i].color);
        p.drawText(QPointF(cx - QFontMetricsF(p.font()).horizontalAdvance(cols[i].value) / 2, value_base), cols[i].value);
      }
      p.setPen(Qt::NoPen);
    };

    // TEMP / CPU / MEM (TASK-208): a strip half the panel wide, just above it at
    // the left, in the tiles' look: a blue title band, the value below in the
    // status colour (green, yellow at 70 %, red at 85 % or hot).
    const StripCol device_cols[] = {
      {"TEMP", QString::number(data_.temp_c) + "°C", LEVEL_COLORS[std::clamp(data_.temp_level, 0, 2)]},
      {"CPU", QString::number(data_.cpu_pct) + "%", LEVEL_COLORS[std::clamp(data_.cpu_level, 0, 2)]},
      {"MEM", QString::number(data_.memory_pct) + "%", LEVEL_COLORS[std::clamp(data_.memory_level, 0, 2)]},
    };
    drawStrip(QRect(TILE_LEFT, strip_top, DEVICE_STRIP_W, DEVICE_STRIP_H), device_cols, 3);

  }

  // Where the tappable tiles are, in widget pixels, for FrogPilotAnnotatedCameraWidget::mousePressEvent
  if (frogpilot_nvg != nullptr) {
    QTransform to_widget;
    to_widget.translate(origin_.x(), origin_.y());
    to_widget.scale(scale_, scale_);
    frogpilot_nvg->equinoxTileRects[0] = to_widget.mapRect(c_tr);
    frogpilot_nvg->equinoxTileRects[1] = to_widget.mapRect(c_profile);
    frogpilot_nvg->equinoxTileRects[2] = to_widget.mapRect(c_launch);
    frogpilot_nvg->equinoxTilesDrawnMs = millis_since_boot();
  }

  p.setPen(Qt::NoPen);
  p.setBrush(Qt::NoBrush);
}

// ***** Torque bar and confidence ball (0.8.14 drawSteerGauge, drawConfidenceGauge) *****

static constexpr int STEER_BAR_W = 60;        // track stroke width; its round caps reach half of it past the ends
static constexpr int STEER_BAR_LEN = 422;     // the whole bar, caps included
static constexpr int CONF_BALL_D = 64;
static constexpr int CONF_BALL_PEN = 10;      // black rim, half of it outside the ball
static constexpr int CONF_TRACK_W = 41;
static constexpr int CONF_TRACK_H = 226;     // 14 clear of the card's top and bottom
static constexpr int GAUGE_GAP = 22;

// Green -> amber -> red: t = 0 is green (plenty of headroom), t = 1 red (at the limit).
static QColor gaugeColor(float t) {
  t = std::clamp(t, 0.0f, 1.0f);
  const QColor safe(90, 200, 110), mid(230, 165, 40), danger(230, 55, 55);
  const QColor &a = t < 0.5f ? safe : mid;
  const QColor &b = t < 0.5f ? mid : danger;
  const float u = t < 0.5f ? t / 0.5f : (t - 0.5f) / 0.5f;
  return QColor(a.red() + (b.red() - a.red()) * u,
                a.green() + (b.green() - a.green()) * u,
                a.blue() + (b.blue() - a.blue()) * u);
}

// Both in one card in the wheel card's shape, level with it top and bottom,
// centred between the CEM / CSC boxes and the turn-info box (0.8.14 had them
// right of the wheel, where the CEM box is now). The bar is shorter beside an
// open sidebar. FrogPilot's road name, whose place is this gap, goes in the
// card under the bar, along the card's bottom, the bar centred in the room
// above it whether or not a name is known, so it never moves while driving.
// With the pair hidden the name keeps its place, on a strip of its own, but not
// while the turn-info box has that place (turnBoxCentred): its third row has it.
void EquinoxHud::drawSteerGauges(QPainter &p) {
  constexpr int BALL_W = CONF_BALL_D + CONF_BALL_PEN;
  constexpr int CARD_PAD = 22;
  constexpr int MIN_BAR_LEN = 200;
  if (cem_right_ <= 0 || speed_panel_top_ <= 0 || speed_panel_bottom_ <= speed_panel_top_) return;
  const int left = cem_right_ + WHEEL_GAP;
  const int right = rightTurnBox().left() - WHEEL_GAP;
  constexpr int REST_W = GAUGE_GAP + BALL_W + 2 * CARD_PAD;
  const int bar_len = std::min(STEER_BAR_LEN, right - left - REST_W);
  if (bar_len < MIN_BAR_LEN) return;

  QString road_name;
  bool name_row = false;
  if (frogpilot_nvg != nullptr) {
    frogpilot_nvg->equinoxRoadNameInCard = true;
    name_row = frogpilot_nvg->frogpilot_toggles.value(QLatin1String("road_name_ui")).toBool();
    if (name_row) road_name = frogpilot_nvg->roadName;
  }
  if (!data_.steer_gauges && (road_name.isEmpty() || (turnBoxCentred() && turnInfoShown()))) return;

  const int card_w = bar_len + REST_W;
  const QRect card(left + (right - left - card_w) / 2, speed_panel_top_, card_w, speed_panel_bottom_ - speed_panel_top_);
  p.setPen(Qt::NoPen);
  p.setBrush(EQUINOX_CARD_COLORS[data_.steer_gauges_bg]);
  const int card_r = std::lround(32 * SPEED_GROUP_K);
  const int cy = card.top() + card.height() / 2;
  const int x0 = card.left() + CARD_PAD;

  constexpr int BAR_H = STEER_BAR_W + 16;   // its ends hang 16 below its middle
  constexpr int NAME_H = 56, NAME_BOTTOM = 8;
  const int name_top = card.top() + card.height() - NAME_BOTTOM - NAME_H;
  if (data_.steer_gauges) {
    p.drawRoundedRect(card, card_r, card_r);
    const int bar_top = (name_row ? (card.top() + name_top) / 2 : cy) - BAR_H / 2;
    drawSteerBar(p, x0 + bar_len / 2, bar_top + STEER_BAR_W / 2, bar_len - STEER_BAR_W);
    drawConfidenceBall(p, x0 + bar_len + GAUGE_GAP + BALL_W / 2, cy);
  }
  if (!road_name.isEmpty()) {
    p.setFont(InterFont(44, QFont::DemiBold));
    const QString name = p.fontMetrics().elidedText(road_name, Qt::ElideRight, bar_len);
    if (!data_.steer_gauges) {
      const int strip_w = p.fontMetrics().horizontalAdvance(name) + 2 * CARD_PAD;
      p.drawRoundedRect(QRect(x0 + (bar_len - strip_w) / 2, name_top - NAME_BOTTOM, strip_w, NAME_H + 2 * NAME_BOTTOM), card_r, card_r);
    }
    p.setPen(QColor(255, 255, 255));
    p.drawText(QRect(x0, name_top, bar_len, NAME_H), Qt::AlignCenter, name);
  }
}

// The steering command as a bowed bar filling from its centre toward the side
// openpilot steers to, green -> amber -> red up to the 300 torque cap (the
// 조향 신호 tile's value). Hands on the wheel: empty and dimmed. The red
// outline is where the car sits between its two lane lines, faint without them.
void EquinoxHud::drawSteerBar(QPainter &p, int cx, int cy, int w) {
  constexpr int BOW = 16;      // how much the bar bows up in the middle
  constexpr int FILL_W = 39;
  constexpr int REF_W = 52, REF_H = 39;
  constexpr int MARK = 42, MARK_PEN = 10;

  const bool active = data_.lat_active && !data_.steering_pressed;
  steer_shown_ = active ? steer_shown_ + (data_.steer_cmd - steer_shown_) * 0.18f : 0.0f;
  lane_shown_ += ((data_.lane_valid ? data_.lane_offset : 0.0f) - lane_shown_) * 0.18f;

  // A quadratic bezier: t = 0 the left end, 0.5 the centre, 1 the right end
  const int x0 = cx - w / 2, x1 = cx + w / 2;
  const int y_end = cy + BOW;
  auto bar_point = [&](float t) {
    const float mt = 1.0f - t;
    return QPointF(mt * mt * x0 + 2.0f * mt * t * cx + t * t * x1,
                   mt * mt * y_end + 2.0f * mt * t * (cy - BOW) + t * t * y_end);
  };

  p.save();
  p.setOpacity(1.0);

  QPainterPath bar;
  bar.moveTo(x0, y_end);
  bar.quadTo(cx, cy - BOW, x1, y_end);
  p.strokePath(bar, QPen(QColor(255, 255, 255, active ? 210 : 110), STEER_BAR_W, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));

  const float ratio = std::abs(steer_shown_);
  if (active && ratio > 0.01f) {
    constexpr int STEPS = 24;
    QPainterPath fill;
    fill.moveTo(bar_point(0.5f));
    for (int i = 1; i <= STEPS; i++) {
      fill.lineTo(bar_point(0.5f - 0.5f * steer_shown_ * i / STEPS));   // + is left
    }
    p.strokePath(fill, QPen(gaugeColor(ratio), FILL_W, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  }

  // The centre, over the fill so its round cap never bulges past it
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(40, 44, 48, active ? 235 : 110));
  p.drawRoundedRect(QRectF(cx - REF_W / 2.0, cy - REF_H / 2.0, REF_W, REF_H), 5, 5);

  const QPointF mark = bar_point((lane_shown_ + 1.0f) / 2.0f);
  p.setBrush(Qt::NoBrush);
  p.setPen(QPen(QColor(254, 32, 32, data_.lane_valid ? 255 : 120), MARK_PEN, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  p.drawRoundedRect(QRectF(mark.x() - MARK / 2.0, mark.y() - MARK / 2.0, MARK, MARK), 7, 7);

  p.restore();
}

// How clearly the lane lines are seen: the ball rises and goes red -> amber -> green.
void EquinoxHud::drawConfidenceBall(QPainter &p, int cx, int cy) {
  confidence_shown_ += (data_.lane_confidence - confidence_shown_) * 0.15f;

  const qreal top = cy - CONF_TRACK_H / 2.0;
  const qreal ball_r = (CONF_BALL_D + CONF_BALL_PEN) / 2.0;   // to the rim's edge
  const qreal ball_y = top + ball_r + (1.0 - confidence_shown_) * (CONF_TRACK_H - 2 * ball_r);

  p.save();
  p.setOpacity(1.0);
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(255, 255, 255, 90));
  p.drawRoundedRect(QRectF(cx - CONF_TRACK_W / 2.0, top, CONF_TRACK_W, CONF_TRACK_H), CONF_TRACK_W / 2.0, CONF_TRACK_W / 2.0);
  p.setPen(QPen(QColor(0, 0, 0), CONF_BALL_PEN));
  p.setBrush(gaugeColor(1.0f - confidence_shown_));
  p.drawEllipse(QPointF(cx, ball_y), CONF_BALL_D / 2.0, CONF_BALL_D / 2.0);
  p.restore();
}

// The lead as a rectangle outline in its danger colour, with the distance /
// speed / gap pill in the middle (0.8.14 drawLead). Widget pixels.
void EquinoxHud::drawLeadBox(QPainter &p, const QPointF &vd, float px_per_m, const QRect &surface_rect, bool primary) const {
  const float bw = std::clamp(px_per_m * 2.4f, 90.0f, 760.0f);
  const float bh = std::clamp(px_per_m * 1.9f, 70.0f, 600.0f);
  const float cx = std::clamp(static_cast<float>(vd.x()), bw / 2, std::max(bw / 2, surface_rect.width() - bw / 2));
  // vd is the lead's rear on the road: the box's bottom edge.
  const float bottom = std::fmin(surface_rect.height() - 8.0f, static_cast<float>(vd.y()));
  const float top = bottom - bh;
  const float left = cx - bw / 2;

  static const QColor kColors[3] = {QColor(0, 220, 230), QColor(255, 150, 0), QColor(255, 45, 45)};
  static const int kWidths[3] = {9, 10, 13};
  const int danger = primary ? std::clamp(lead_danger_, 0, 2) : 0;

  p.save();
  p.setBrush(Qt::NoBrush);
  p.setPen(QPen(kColors[danger], kWidths[danger], Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  p.drawRoundedRect(QRectF(left, top, bw, bh), 6, 6);

  if (primary && !lead_info_.isEmpty()) {
    configFont(p, "Open Sans", 40, "Bold");
    const QFontMetrics metrics(p.font());
    const int pill_w = metrics.horizontalAdvance(lead_info_) + 47;
    const int pill_h = metrics.height() + 17;
    QRect pill(static_cast<int>(cx - pill_w / 2.0f), static_cast<int>((top + bottom) / 2.0f - pill_h / 2.0f), pill_w, pill_h);
    pill.moveLeft(std::clamp(pill.left(), 12, std::max(12, surface_rect.width() - pill.width() - 12)));

    p.setPen(QPen(QColor(255, 255, 255, 200), 2));
    p.setBrush(QColor(0, 125, 60, 235));
    p.drawRoundedRect(pill, pill_h / 2.0, pill_h / 2.0);
    p.setPen(QColor(255, 255, 255));
    p.drawText(pill, Qt::AlignCenter, lead_info_);
  }
  p.restore();
}

// ***** U3: right side *****

// 0.8.14 rightColumnLayout: the turn-info box, bottom right
QRect EquinoxHud::rightTurnBox() const {
  constexpr int INFO_CLEAR = 50 - BOTTOM_ROW_DROP;
  return QRect(width() - RIGHT_COLUMN_MARGIN - RIGHT_COLUMN_W, height() - 10 - TURN_BOX_H - INFO_CLEAR,
               RIGHT_COLUMN_W, TURN_BOX_H);
}

// With the torque bar and the confidence ball hidden the turn-info box takes
// their place and the route map drops to the bottom right, both level with the
// speed panel's bottom. Not beside an open sidebar: the gap is too narrow.
bool EquinoxHud::turnBoxCentred() const {
  if (data_.steer_gauges || cem_right_ <= 0 || speed_panel_bottom_ <= 0) return false;
  return rightTurnBox().left() - cem_right_ - 2 * WHEEL_GAP >= RIGHT_COLUMN_W;
}

QRect EquinoxHud::turnBox() const {
  const QRect right_box = rightTurnBox();
  if (!turnBoxCentred()) return right_box;
  return QRect((cem_right_ + right_box.left() - RIGHT_COLUMN_W) / 2, speed_panel_bottom_ - TURN_BOX_H, RIGHT_COLUMN_W, TURN_BOX_H);
}

// Only while a route is guided
bool EquinoxHud::turnInfoShown() const {
  return data_.nda_fresh && data_.go_pos_dist > 0 && data_.go_pos_time > 0 && width() >= 1200;
}

// 0.8.14 drawTurnSignals: the blinker's lane-change stage as a label in a dark
// box edged in the stage colour, centred on the screen. The blinking strip is
// FrogPilot's border (FrogPilotOnroadWindow::paintEquinoxBlinkBorder).
void EquinoxHud::drawTurnSignalLabel(QPainter &p) {
  if (frogpilot_nvg == nullptr) return;
  const EquinoxBlink &blink = frogpilot_nvg->equinoxBlink;
  if (blink.label.isEmpty()) return;
  const QString &label = blink.label;
  const QColor color = equinoxLaneStageColor(blink.stage);
  const int cy = height() / 2;
  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.setOpacity(1.0);

  constexpr qreal PAD_X = 40, PAD_Y = 22;
  configFont(p, "Open Sans", 80, "Bold");
  // A long label (회전 자동 시작) gets a smaller font rather than a box that
  // reaches the tile group on the left
  const qreal max_w = width() - 2. * 650;
  const qreal tw80 = QFontMetricsF(p.font()).horizontalAdvance(label);
  if (tw80 + 2 * PAD_X > max_w && tw80 > 0) {
    configFont(p, "Open Sans", std::max(40, int(80 * (max_w - 2 * PAD_X) / tw80)), "Bold");
  }
  const QFontMetricsF fm(p.font());
  const qreal ink = fm.tightBoundingRect("차선변경").height();
  const qreal tw = fm.horizontalAdvance(label);
  const qreal mid_y = cy - TURN_ARROW_H - 30 - 30;
  const QRectF box(width() / 2. - tw / 2 - PAD_X, mid_y - ink / 2 - PAD_Y, tw + 2 * PAD_X, ink + 2 * PAD_Y);
  p.setPen(QPen(color, 5));
  p.setBrush(QColor(0, 0, 0, 190));
  p.drawRoundedRect(box, 18, 18);
  p.setPen(color);
  p.drawText(QPointF(width() / 2. - tw / 2, mid_y + ink / 2 - 2), label);
  p.restore();
}

// Text with a dark drop shadow. y is the baseline; centre = true centres it on x.
static void drawShadowText(QPainter &p, qreal x, qreal y, const QString &text, const QColor &color, bool centre) {
  if (text.isEmpty()) return;
  const qreal w = centre ? QFontMetricsF(p.font()).horizontalAdvance(text) : 0.;
  const QPointF pos(x - w / 2., y);
  p.setPen(QColor(0, 0, 0, 200));
  p.drawText(pos + QPointF(3, 3), text);
  p.setPen(color);
  p.drawText(pos, text);
}

// At most two lines no wider than avail, broken at a space or before '(' in
// reach, else anywhere; the second line elided if it still does not fit.
static QStringList wrapTwoLines(const QFontMetricsF &fm, const QString &text, qreal avail) {
  if (fm.horizontalAdvance(text) <= avail) return {text};
  int fit = 1;
  while (fit < text.size() && fm.horizontalAdvance(text.left(fit + 1)) <= avail) fit++;
  int cut = fit;
  for (int i = fit; i > fit / 2; i--) {
    if (i < text.size() && (text[i] == ' ' || text[i] == '(')) { cut = i; break; }
  }
  const QString first = text.left(cut).trimmed();
  const QString rest = text.mid(cut).trimmed();
  return {first, fm.elidedText(rest, Qt::ElideRight, avail)};
}

// 0.8.14 drawTurnInfo: shown only while a route is guided. Left column the
// turn icon (ATC backdrop) and its distance; beside it three rows:
//   1  the guidance text as a 방면, then the turn in words ("초량2동 방면 좌회전")
//   2  "도착: 75분(13:19)" and the distance to the destination
//   3  the camera description (green tag), else the road name
void EquinoxHud::drawTurnInfo(QPainter &p) {
  if (!turnInfoShown()) return;
  const int go_dist = data_.go_pos_dist;
  const int go_time = data_.go_pos_time;

  auto K = [](qreal v) { return v * RIGHT_COLUMN_K; };
  auto KF = [](int px) { return (int)std::lround(px * RIGHT_COLUMN_K); };
  const QRect box = turnBox();
  const qreal x0 = box.left(), y0 = box.top();
  const qreal box_w = box.width(), box_h = box.height();

  const qreal COL_PAD = K(8), COL_W = K(160);
  const qreal col_cx = x0 + COL_PAD + COL_W / 2;
  const qreal icon_cy = y0 + 78;
  const qreal dist_base = y0 + box_h - 16;
  const qreal tx = x0 + COL_PAD + COL_W + K(16);
  const qreal tr = x0 + box_w - K(18);
  const qreal avail = tr - tx;
  const qreal row1_base = y0 + 60;
  const qreal row2_base = y0 + 118;
  const qreal row3_base = y0 + 181;

  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.setOpacity(1.0);

  p.setPen(QPen(QColor(255, 255, 255), 2));
  p.setBrush(QColor(0, 0, 0, 120));
  p.drawRoundedRect(QRectF(x0, y0, box_w, box_h), K(30), K(30));

  const QColor white(255, 255, 255);

  const int turn_info = data_.turn_info;
  if (turn_info > 0) {
    const QString &atc = data_.atc_type;
    if (!atc.isEmpty() && !atc.startsWith("none")) {
      QColor fill(0, 228, 48);                                       // acting
      if (atc.contains("prepare")) fill = QColor(20, 110, 230);     // not yet in range
      else if (atc.contains("canceled")) fill = QColor(150, 150, 150, 170);
      p.setPen(QPen(QColor(0, 0, 0), 1));
      p.setBrush(fill);
      p.drawRoundedRect(QRectF(x0 + COL_PAD, y0 + K(6), COL_W, box_h - K(12)), K(15), K(15));
    }

    const QPixmap *icon = turn_info >= 1 && turn_info <= 7 ? &ic_nav_[turn_info - 1] : nullptr;
    if (icon != nullptr && !icon->isNull()) {
      p.drawPixmap(QPointF(col_cx - icon->width() / 2., icon_cy - icon->height() / 2.), *icon);
    } else {
      const QString t = turn_info == 6 ? QString("TG")
                      : turn_info == 8 ? QString("목적지")
                      : QString("감속:%1").arg(turn_info);
      configFont(p, "Open Sans", KF(42), "Bold");
      drawShadowText(p, col_cx, icon_cy + K(14), t, white, true);
    }

    const int dist = (int)data_.dist_to_turn;
    if (dist > 0) {
      const QString d = dist < 1000 ? QString("%1 m").arg(dist)
                                    : QString("%1 km").arg(dist / 1000.0, 0, 'f', 1);
      int dist_px = KF(46);
      for (; dist_px > KF(34); dist_px -= 2) {
        configFont(p, "Open Sans", dist_px, "Bold");
        if (QFontMetricsF(p.font()).horizontalAdvance(d) <= COL_W - K(10)) break;
      }
      configFont(p, "Open Sans", dist_px, "Bold");
      drawShadowText(p, col_cx, dist_base, d, white, true);
    }
  }

  constexpr float TEXT_K = 0.85f;
  auto TF = [&](int px) { return (int)std::lround(px * RIGHT_COLUMN_K * TEXT_K); };
  constexpr qreal PAIR_GAP = 16;

  // `left` from tx and `right` ending at tr, both at the largest size from
  // `from` down to `floor` that keeps them PAIR_GAP apart; left elided if even
  // the floor does not fit.
  auto pairRow = [&](qreal base, const QString &left, const QString &right, int from, int floor) {
    int px = from;
    for (; px > floor; px--) {
      configFont(p, "Open Sans", px, "Bold");
      const QFontMetricsF fm(p.font());
      if (fm.horizontalAdvance(left) + PAIR_GAP + fm.horizontalAdvance(right) <= avail) break;
    }
    configFont(p, "Open Sans", px, "Bold");
    const QFontMetricsF fm(p.font());
    const qreal right_w = right.isEmpty() ? 0 : fm.horizontalAdvance(right);
    if (!right.isEmpty()) drawShadowText(p, tr - right_w, base, right, white, false);
    const qreal left_w = avail - (right.isEmpty() ? 0 : right_w + PAIR_GAP);
    drawShadowText(p, tx, base, fm.elidedText(left, Qt::ElideRight, left_w), white, false);
  };

  const QDateTime eta = QDateTime::currentDateTimeUtc().toOffsetFromUtc(9 * 3600).addSecs(go_time);
  const QString km = go_dist < 10000 ? QString("%1km").arg(go_dist / 1000.0, 0, 'f', 1)
                                     : QString("%1km").arg(go_dist / 1000);
  const QString dur = QString("%1분").arg((go_time + 59) / 60);
  QString tbt = data_.tbt_text;
  const QString BANGMYEON = QString::fromUtf8("방면");
  if (!tbt.isEmpty() && turn_info != 8 && !tbt.endsWith(BANGMYEON)) tbt += " " + BANGMYEON;
  QString turn_word;
  switch (turn_info) {
    case 1: turn_word = "좌회전"; break;
    case 2: turn_word = "우회전"; break;
    case 3: turn_word = "왼쪽 분기"; break;
    case 4: turn_word = "오른쪽 분기"; break;
    case 5: turn_word = "회전교차로"; break;
    case 6: turn_word = "톨게이트"; break;
    case 7: turn_word = "유턴"; break;
    default: break;   // 8, the destination: the icon column already says 목적지
  }
  // Row 1: the 방면 (elided if need be) and the turn word right after it, one
  // size from TF(52) down to TF(40) until they fit
  auto row1 = [&]() {
    const qreal GAP = 14;
    int px = TF(52);
    for (; px > TF(40); px--) {
      configFont(p, "Open Sans", px, "Bold");
      const QFontMetricsF fm(p.font());
      qreal need = fm.horizontalAdvance(tbt);
      if (!turn_word.isEmpty()) need += (tbt.isEmpty() ? 0 : GAP) + fm.horizontalAdvance(turn_word);
      if (need <= avail) break;
    }
    configFont(p, "Open Sans", px, "Bold");
    const QFontMetricsF fm(p.font());
    const qreal turn_w = turn_word.isEmpty() ? 0 : fm.horizontalAdvance(turn_word) + (tbt.isEmpty() ? 0 : GAP);
    const QString shown = fm.elidedText(tbt, Qt::ElideRight, std::max<qreal>(0, tr - tx - turn_w));
    if (!shown.isEmpty()) drawShadowText(p, tx, row1_base, shown, white, false);
    if (!turn_word.isEmpty()) {
      const qreal x = tx + (shown.isEmpty() ? 0 : fm.horizontalAdvance(shown) + GAP);
      drawShadowText(p, x, row1_base, turn_word, white, false);
    }
  };
  const QString &sdi = data_.sdi_descr;
  const QString &road = data_.road_name;

  // Row 3: the road name, or the camera tag in its place. A tag that does not
  // fit one line down to TF(40) wraps onto rows 2-3 at TF(50), hiding row 2.
  bool tag_two_lines = false;
  if (sdi.isEmpty()) {
    pairRow(row3_base, road, QString(), TF(50), TF(40));
  } else {
    const qreal tag_avail = avail - K(10);
    int px = TF(50);
    for (; px > TF(40); px--) {
      configFont(p, "Open Sans", px, "Bold");
      if (QFontMetricsF(p.font()).horizontalAdvance(sdi) <= tag_avail) break;
    }
    configFont(p, "Open Sans", px, "Bold");
    QStringList lines{sdi};
    if (QFontMetricsF(p.font()).horizontalAdvance(sdi) > tag_avail) {
      configFont(p, "Open Sans", TF(50), "Bold");
      lines = wrapTwoLines(QFontMetricsF(p.font()), sdi, tag_avail);
    }
    tag_two_lines = lines.size() > 1;
    const QFontMetricsF fm(p.font());
    const qreal LINE = row3_base - row2_base;
    const qreal INK_UP = K(48) * TEXT_K, INK_DOWN = K(12) * TEXT_K;
    const qreal first_base = row3_base - LINE * (lines.size() - 1);
    qreal tw = 0;
    for (const auto &l : lines) tw = std::max(tw, fm.horizontalAdvance(l));
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(0, 228, 48));
    p.drawRoundedRect(QRectF(tx - K(10), first_base - INK_UP, tw + K(20), row3_base + INK_DOWN - (first_base - INK_UP)), K(10), K(10));
    for (int i = 0; i < lines.size(); i++) drawShadowText(p, tx, first_base + LINE * i, lines[i], white, false);
  }
  // A 방면 too long to share row 1 with the turn word even at TF(40) gets row 1
  // to itself and the turn word takes row 2 (the 도착 row hidden meanwhile).
  bool split_turn = false;
  if (!tag_two_lines && !tbt.isEmpty() && !turn_word.isEmpty()) {
    configFont(p, "Open Sans", TF(40), "Bold");
    const QFontMetricsF fm(p.font());
    split_turn = fm.horizontalAdvance(tbt) + 14 + fm.horizontalAdvance(turn_word) > avail;
  }
  if (split_turn) {
    pairRow(row1_base, tbt, QString(), TF(52), TF(34));
    pairRow(row2_base, turn_word, QString(), TF(52), TF(40));
  } else {
    row1();
    if (!tag_two_lines) {
      pairRow(row2_base, QString("도착: %1(%2)").arg(dur, eta.toString("HH:mm")), km, TF(52), TF(34));
    }
  }

  p.restore();
}

// 0.8.14 drawRouteMap: the whole route (or the zoomed lane change) right on
// top of the turn-info box, same edges, 12 px clear, never above RECORDER_GAP
// under FrogPilot's experimental mode button. At the bottom of the column while
// the box is in the centre (turnBoxCentred).
QRect EquinoxHud::routeMapBox() const {
  const QRect turn_box = rightTurnBox();
  int min_top = 10;
  if (frogpilot_nvg != nullptr && scale_ > 0.0f) {
    const int btn_bottom = static_cast<int>(std::ceil((frogpilot_nvg->experimentalButtonPosition.y() + btn_size) / scale_));
    min_top = std::max(min_top, btn_bottom + RECORDER_GAP);
  }
  const int bottom = turnBoxCentred() ? speed_panel_bottom_ : turn_box.top() - ROUTE_MAP_BOX_GAP;
  const int top = std::max(min_top, bottom - ROUTE_MAP_H);
  return QRect(turn_box.left(), top, turn_box.width(), bottom - top);
}

void EquinoxHud::drawRouteMap(QPainter &p) {
  if (!data_.nda_fresh || fpsm_ == nullptr) return;
  route_map_.draw(p, routeMapBox(), (*fpsm_)["equinoxNavi"].getEquinoxNavi(), data_.lc_state, data_.lc_dir);
}

// 0.8.14 drawBlindSpot: Side Blind Zone Alert (carState.left/rightBlindspot)
// as a red glow fading in from that screen edge and a small car marker low on
// that edge.
void EquinoxHud::drawBlindSpot(QPainter &p) {
  const bool sides[2] = {data_.blindspot_left, data_.blindspot_right};
  if (!sides[0] && !sides[1]) return;
  constexpr int GLOW_W = 150;
  constexpr int CAR_W = 44, CAR_H = 70, CAR_MARGIN = 26;
  const int top = header_h;
  const int h = height() - top;
  p.save();
  p.setPen(Qt::NoPen);
  for (int i = 0; i < 2; i++) {
    if (!sides[i]) continue;
    const bool left = i == 0;
    const int x0 = left ? 0 : width() - GLOW_W;
    QLinearGradient glow(left ? 0 : width(), 0, left ? GLOW_W : width() - GLOW_W, 0);
    glow.setColorAt(0.0, QColor(235, 30, 30, 200));
    glow.setColorAt(1.0, QColor(235, 30, 30, 0));
    p.setBrush(glow);
    p.drawRect(x0, top, GLOW_W, h);

    const int cx = left ? CAR_MARGIN : width() - CAR_MARGIN - CAR_W;
    const int cy = height() * 2 / 3 - CAR_H / 2;
    p.setBrush(QColor(255, 255, 255, 235));
    p.drawRoundedRect(cx, cy, CAR_W, CAR_H, 12, 12);
    p.setBrush(QColor(235, 30, 30, 235));
    p.drawRoundedRect(cx + 7, cy + 10, CAR_W - 14, 18, 5, 5);           // windscreen
    p.drawRoundedRect(cx + 7, cy + CAR_H - 22, CAR_W - 14, 12, 4, 4);   // rear window
  }
  p.restore();
}
