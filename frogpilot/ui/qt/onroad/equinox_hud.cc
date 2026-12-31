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
#include <QPixmap>
#include <QPolygonF>
#include <QTransform>

#include "common/timing.h"
#include "frogpilot/ui/qt/onroad/equinox_paint_profile.h"
#include "frogpilot/ui/qt/onroad/equinox_trip_summary.h"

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
static constexpr int DEVICE_STRIP_H = 104;
static constexpr int DEVICE_STRIP_HEAD = 33;
static constexpr int DEVICE_TEMP_W = 100;           // TEMP's column, wider for its °C; CPU and MEM share the rest
static constexpr int DEVICE_PCT_W = (DEVICE_STRIP_W - DEVICE_TEMP_W) / 2;
static constexpr int DEVICE_STRIP_GAP = 12;
// Tire pressures right of the strip, as tall as it and as the car drawn in it. Below TIRE_LOW_PSI orange, below TIRE_DANGER_PSI red.
static constexpr int TIRE_BOX_W = 202;
static constexpr int TIRE_BOX_H = DEVICE_STRIP_H;
static constexpr int TIRE_LOW_PSI = 30;
static constexpr int TIRE_DANGER_PSI = 26;
// Particulate filter right of the tires, up to the tile panel's right edge. From DPF_HIGH_PCT its gauge is yellow.
static constexpr int DPF_BOX_X = TILE_LEFT + DEVICE_STRIP_W + DEVICE_STRIP_GAP + TIRE_BOX_W + DEVICE_STRIP_GAP;
static constexpr int DPF_BOX_W = TILE_LEFT + 5 * CELL_W - DPF_BOX_X;
static constexpr int DPF_BOX_H = DEVICE_STRIP_H;
static constexpr int DPF_HIGH_PCT = 80;
static constexpr int TANK_LITERS = 52;
// Drive info over the speed panel while no camera or bump is ahead: from the panel's left edge to the speed-limit
// board's right one, four cells, the last one wider for "10(42)". From FUEL_LOW_L the litres left are yellow.
static constexpr int DRIVE_INFO_W = SPEED_BOARD_X + SPEED_BOARD_DRAWN_W - SPEED_GROUP_X;   // 391
static constexpr int DRIVE_INFO_CELLS[3] = {82, 92, 88};
static constexpr int FUEL_LOW_L = 10;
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

// The RPM tile's title: a tap on the tile bookmarks the moment, so an amber flag is beside the name and,
// after the first one, how many this drive has.
static void drawMarkTitle(QPainter &p, const QRect &head, const QString &font, int count) {
  constexpr int NAME_PX = 33, FLAG_W = 21, FLAG_H = 27;
  const int COUNT_PX = count > 9 ? 25 : 29, GAP = count > 9 ? 4 : 7;   // two digits just fit the tile
  const QColor AMBER(255, 176, 0);
  const QString number = count > 0 ? QString::number(std::min(count, 99)) : QString();

  configFont(p, font, COUNT_PX, "Bold");
  const int number_w = number.isEmpty() ? 0 : GAP - 2 + QFontMetrics(p.font()).horizontalAdvance(number);
  configFont(p, font, NAME_PX, "Bold");
  const QFontMetrics fm(p.font());
  const int name_w = fm.horizontalAdvance("RPM");
  const int base = head.top() + head.height() / 2 + fm.tightBoundingRect("M").height() / 2;
  int x = head.left() + (head.width() - name_w - GAP - FLAG_W - number_w) / 2;

  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.setPen(Qt::white);
  p.drawText(x, base, "RPM");
  x += name_w + GAP;

  const int top = head.top() + (head.height() - FLAG_H) / 2;
  p.setPen(Qt::NoPen);
  p.setBrush(AMBER);
  p.drawRect(x, top, 4, FLAG_H);
  const QPoint cloth[3] = {{x + 4, top}, {x + FLAG_W, top + 8}, {x + 4, top + 16}};
  p.drawPolygon(cloth, 3);

  if (!number.isEmpty()) {
    configFont(p, font, COUNT_PX, "Bold");
    p.setPen(AMBER);
    p.drawText(x + FLAG_W + GAP - 2, base, number);
  }
  p.restore();
}

// The whole RPM tile right after the tap: seen from the corner of the eye
static void drawMarked(QPainter &p, const QRect &cell, const QString &font) {
  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.fillRect(cell.adjusted(1, 0, -1, 0), QColor(0, 165, 80));
  const int cx = cell.center().x(), cy = cell.top() + 44;
  p.setBrush(Qt::NoBrush);
  p.setPen(QPen(Qt::white, 11, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  const QPoint tick[3] = {{cx - 26, cy}, {cx - 7, cy + 19}, {cx + 26, cy - 19}};
  p.drawPolyline(tick, 3);
  configFont(p, font, 40, "Bold");
  p.drawText(QRect(cell.left(), cell.top() + 74, cell.width(), cell.height() - 78), Qt::AlignCenter, "기록됨");
  p.restore();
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
    // "60 미터 (목표: 64) | 98 km | 1.54 s"; no target while the planner has none
    lead_info_ = QString::asprintf("%.0f 미터", d_rel);
    if (data_.lead_target_d > 0) lead_info_ += QString::asprintf(" (목표: %d)", data_.lead_target_d);
    lead_info_ += QString::asprintf(" | %.0f km | ", v_lead * MS_TO_KPH);
    lead_info_ += data_.v_ego > 1.0f ? QString::asprintf("%.2f s", d_rel / data_.v_ego) : QString("-- s");
  }

  // Danger level for the lead's colour: 0 yellow, 1 orange, 2 red. Time gap under
  // 1.2 / 0.8 s or time to collision under 4 / 2.5 s; near standstill orange
  // inside 2 m. A drop to a safer colour holds 0.5 s, a rise shows at once.
  {
    int raw = 0;
    if (data_.lead_status) {
      const float d = std::max(data_.lead_d, 0.0f);
      const float closing = data_.v_ego - data_.lead_v;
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
    if (raw >= lead_danger_ || now - lead_hold_since_ >= 500.0) {
      lead_danger_ = raw;
      lead_hold_since_ = now;
    }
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
// 엔진브레이크 only while the engine-brake ceiling really holds the pedal down; the driver's gas ends it, so 가속 wins.
// 가속 -> 감속 waits 500 ms so a brief dip does not flash the red arrow.
// drawBottomIcons shows 감속 as AUTO HOLD (A) while the electric park brake is on in D, and a leaf with the drive's fuel cut
// share during fuel cut unless the driver is on a pedal; in P the tile shows the fuel left instead. A pin of the remembered
// braking places (equinox_brake_places.py) stands in for any of them but BOOST while there is one.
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
    if (frogpilot_nvg != nullptr) {
      const QRect box = turnBox();
      EquinoxTripSummary::setBottomCentre(frogpilot_nvg->mapToGlobal(
        origin_ + QPoint(std::lround((box.left() + box.width() / 2.0) * scale_), std::lround((box.top() + box.height()) * scale_))));
    }
    pp::sub_mark(pp::H_TURN_INFO);
    drawRoadName(p);
    pp::sub_mark(pp::H_ROAD_NAME);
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
// the (A) tell-tale, an A in a ring between two side arcs.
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

// The remembered braking places in the 페달 상태 tile, a map pin in a box s high centred on c: solid with a plus for a brake just
// saved, an outline for a known place ahead, solid with an arrow down while the place eases the pedal
static void drawPlacePin(QPainter &p, QPointF c, float s, int place, const QColor &color) {
  auto pt = [&](qreal x, qreal y) { return QPointF(c.x() + (x - 12) * s / 24, c.y() + (y - 12) * s / 24); };
  // Round on top, r about (12, cy), and pointed at the bottom
  auto pin = [&](qreal r, qreal cy, qreal shoulder, qreal tip) {
    const QRectF round(pt(12 - r, cy - r), pt(12 + r, cy + r));
    QPainterPath path(pt(12, cy - r));
    path.arcTo(round, 90, 90);
    path.cubicTo(pt(12 - r, shoulder), pt(12, tip), pt(12, tip));
    path.cubicTo(pt(12, tip), pt(12 + r, shoulder), pt(12 + r, cy));
    path.arcTo(round, 0, 90);
    path.closeSubpath();
    return path;
  };
  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.setOpacity(1.0);
  if (place == 2) {
    p.setPen(QPen(color, s * 2.2 / 24, Qt::SolidLine, Qt::FlatCap, Qt::MiterJoin));
    p.setBrush(Qt::NoBrush);
    p.drawPath(pin(6.8, 9.3, 14.3, 21.3));
    p.setPen(Qt::NoPen);
    p.setBrush(color);
    p.drawEllipse(pt(12, 9.3), s * 2 / 24, s * 2 / 24);
  } else {
    p.setPen(Qt::NoPen);
    p.setBrush(color);
    p.drawPath(pin(8.5, 9.5, 15.5, 23.3));
    p.setPen(QPen(Qt::black, s * 2.1 / 24, Qt::SolidLine, Qt::FlatCap, Qt::MiterJoin));
    p.setBrush(Qt::NoBrush);
    p.drawLine(pt(12, 5.7), pt(12, 13.3));
    if (place == 1) {
      p.drawLine(pt(8.2, 9.5), pt(15.8, 9.5));
    } else {
      p.drawPolyline(QPolygonF() << pt(8.6, 10.1) << pt(12, 13.5) << pt(15.4, 10.1));
    }
  }
  p.restore();
}

// Fuel cut in the 페달 상태 tile around c: a leaf and "13%"
static void drawFuelCut(QPainter &p, QPointF c, int pct) {
  constexpr qreal LEAF = 0.62;
  constexpr int NUMBER_PX = 41, SIGN_PX = 25, GAP = 2;
  auto pt = [&](qreal x, qreal y) { return QPointF(c.x() - 38 + x * LEAF, c.y() + y * LEAF); };
  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.setOpacity(1.0);

  const QColor green(97, 208, 103);
  QPainterPath leaf(pt(-26, 28));
  leaf.cubicTo(pt(-46, -14), pt(-14, -36), pt(34, -34));
  leaf.cubicTo(pt(40, 16), pt(8, 44), pt(-26, 28));
  p.setPen(Qt::NoPen);
  p.setBrush(green);
  p.drawPath(leaf);
  // The vein is cut out of the leaf, the stalk goes on outside it
  p.setBrush(Qt::NoBrush);
  QPainterPath vein(pt(-29, 28));
  vein.cubicTo(pt(-18, 12), pt(-3, 1), pt(17, -16));
  p.setPen(QPen(QColor(0, 0, 0), 5.5 * LEAF, Qt::SolidLine, Qt::RoundCap));
  p.drawPath(vein);
  p.setPen(QPen(green, 5.5 * LEAF, Qt::SolidLine, Qt::RoundCap));
  p.drawLine(pt(-36, 38), pt(-28, 27));

  const QColor white(255, 255, 255, 245);
  const QString number = QString::number(pct);
  configFont(p, "Noto Sans KR", SIGN_PX, "Bold");
  const int sign_w = QFontMetrics(p.font()).horizontalAdvance("%");
  configFont(p, "Noto Sans KR", NUMBER_PX, "Bold");
  const int number_w = QFontMetrics(p.font()).horizontalAdvance(number);
  const QPointF at(c.x() + 25 - (number_w + GAP + sign_w) / 2.0, c.y() + 0.36 * NUMBER_PX);
  p.setPen(white);
  p.drawText(at, number);
  configFont(p, "Noto Sans KR", SIGN_PX, "Bold");
  p.setPen(white);
  p.drawText(at + QPointF(number_w + GAP, 0), "%");
  p.restore();
}

// The car from above with each wheel's pressure beside it, whole psi, no title.
// Wheels green, numbers white; both orange, then red, when low; grey "--" unknown.
static void drawTireBox(QPainter &p, const QRectF &box, const int (&psi)[4]) {
  constexpr qreal BODY_W = 52, BODY_H = TIRE_BOX_H, WHEEL_W = 13, WHEEL_H = 29;
  const QPointF c = box.center();

  p.setPen(Qt::NoPen);
  p.setBrush(QColor(0, 0, 0, 200));
  p.drawRoundedRect(box, 12, 12);

  p.setBrush(QColor(201, 206, 211));
  p.drawRoundedRect(QRectF(c.x() - BODY_W / 2, c.y() - BODY_H / 2, BODY_W, BODY_H), 18, 18);
  p.setBrush(QColor(44, 58, 70));   // windscreen and rear window
  p.drawRoundedRect(QRectF(c.x() - 19, c.y() - 28, 38, 19), 5, 5);
  p.drawRoundedRect(QRectF(c.x() - 19, c.y() + 23, 38, 12), 5, 5);

  // Numbers as large as fits between the box's edge and the wheels
  constexpr qreal WHEEL_OUT = BODY_W / 2 + 4 + WHEEL_W / 2;
  constexpr int TEXT_PAD = 4;
  static int text_size = 0;
  if (text_size == 0) {
    for (text_size = 48; text_size > 12; text_size--) {
      configFont(p, "Open Sans", text_size, "Bold");
      if (QFontMetricsF(p.font()).horizontalAdvance("88") <= box.width() / 2 - WHEEL_OUT - 2 * TEXT_PAD) break;
    }
  }
  configFont(p, "Open Sans", text_size, "Bold");
  static const QRect ink = QFontMetrics(p.font()).tightBoundingRect("8");
  for (int i = 0; i < 4; i++) {
    const int side = i % 2 == 0 ? -1 : 1, end = i < 2 ? -1 : 1;
    QColor wheel_color = TILE_GREEN, text_color(255, 255, 255, 245);
    if (psi[i] <= 0) {
      wheel_color = text_color = QColor(150, 150, 150);
    } else if (psi[i] < TIRE_DANGER_PSI) {
      wheel_color = text_color = TILE_RED;
    } else if (psi[i] < TIRE_LOW_PSI) {
      wheel_color = text_color = QColor(255, 150, 30);
    }
    p.setPen(Qt::NoPen);
    p.setBrush(wheel_color);
    p.drawRoundedRect(QRectF(c.x() + side * (BODY_W / 2 + 4) - WHEEL_W / 2, c.y() + end * 29 - WHEEL_H / 2, WHEEL_W, WHEEL_H), 4, 4);
    const qreal text_x = c.x() + side * (box.width() / 2 + WHEEL_OUT) / 2;
    const qreal text_mid = c.y() + end * box.height() * 0.22;
    // Centred by its ink: the room is too tight for the side bearings
    const QString text = psi[i] > 0 ? QString::number(psi[i]) : QString("--");
    const QRectF text_ink = QFontMetricsF(p.font()).tightBoundingRect(text);
    p.setPen(text_color);
    p.drawText(QPointF(text_x - text_ink.center().x(), text_mid - ink.top() - ink.height() / 2.0), text);
  }
  p.setPen(Qt::NoPen);
}

// The exhaust filter's can with its honeycomb filled up to soot %, green, yellow from DPF_HIGH_PCT, empty while unknown.
// Regenerating: the whole can glows orange. In a 191 x 104 box, without the text.
static void paintDpfCan(QPainter &p, const QRectF &box, bool regen, int soot) {
  p.translate(box.topLeft());
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(0, 0, 0, 200));
  p.drawRoundedRect(QRectF(0, 0, box.width(), box.height()), 12, 12);

  const qreal w = box.width();
  const QPolygonF can({{0, 28}, {18, 28}, {38, 5}, {149, 5}, {169, 28}, {w, 28}, {w, 46}, {169, 46}, {149, 69}, {38, 69}, {18, 46}, {0, 46}});
  QPainterPath inside;
  inside.addRoundedRect(QRectF(0, 0, box.width(), box.height()), 12, 12);
  p.setClipPath(inside);
  if (regen) {
    // Glow: ever wider, ever fainter outlines
    p.setBrush(Qt::NoBrush);
    for (int i = 1; i <= 6; i++) {
      p.setPen(QPen(QColor(255, 110, 20, 34), 5 * i, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      p.drawPolygon(can);
    }
    p.setPen(Qt::NoPen);
  }
  QLinearGradient metal(0, 0, 0, box.height());
  metal.setColorAt(0, regen ? QColor(255, 196, 80) : QColor(196, 202, 208));
  metal.setColorAt(1, regen ? QColor(232, 84, 24) : QColor(96, 102, 110));
  p.setBrush(metal);
  p.drawPolygon(can);

  p.setBrush(regen ? QColor(74, 22, 6) : QColor(24, 28, 32));
  p.drawRoundedRect(QRectF(44, 10, 99, 54), 6, 6);

  constexpr qreal CELL_R = 5.5, CELL_DX = 10.9, CELL_DY = 9.45;
  const QRectF window(47, 10, 93, 54);
  auto cells = [&](const QRectF &area, bool full) {
    p.setClipRect(area);
    for (int row = 0; row < 7; row++) {
      for (int k = -1; k < 9; k++) {
        const QPointF c(50.5 + k * CELL_DX + (row % 2 ? CELL_DX / 2 : 0), 9.5 + row * CELL_DY);
        QPolygonF hexagon;
        for (int i = 0; i < 6; i++) {
          const qreal a = (60 * i + 30) * M_PI / 180;
          hexagon << c + CELL_R * QPointF(std::cos(a), std::sin(a));
        }
        p.setBrush(!full ? QColor(66, 73, 80)
                   : regen ? ((row + k) % 3 == 0 ? QColor(255, 232, 140) : QColor(255, 190, 70))
                   : soot >= DPF_HIGH_PCT ? QColor(255, 200, 0) : QColor(97, 208, 103));
        p.drawPolygon(hexagon);
      }
    }
  };
  cells(window, regen);
  if (!regen && soot > 0) {
    const qreal h = window.height() * std::min(soot, 100) / 100.0;
    cells(QRectF(window.left(), window.bottom() - h, window.width(), h), true);
  }
}

// "DPF 45%", or "약 4분 남음" while it regenerates
static void drawDpfBox(QPainter &p, const QRectF &box, bool regen, int minutes_left, int soot) {
  // The can only changes with these: painted once into a pixmap of the screen's own pixels
  static QPixmap can;
  static int can_key = -1;
  static qreal can_scale = 0;
  const qreal scale = p.worldTransform().m11() * p.device()->devicePixelRatioF();
  const int key = regen ? 1000 : soot;
  if (key != can_key || scale != can_scale) {
    can = QPixmap(QSize(std::ceil(box.width() * scale), std::ceil(box.height() * scale)));
    can.fill(Qt::transparent);
    QPainter cp(&can);
    cp.setRenderHint(QPainter::Antialiasing);
    cp.scale(can.width() / box.width(), can.height() / box.height());
    paintDpfCan(cp, QRectF(QPointF(0, 0), box.size()), regen, soot);
    can_key = key;
    can_scale = scale;
  }
  p.drawPixmap(box, can, QRectF(can.rect()));

  const int y = box.top() + 95;
  const int x = box.left();
  if (regen) {
    configFont(p, "Noto Sans KR", 25, "Bold");
    drawTextWithColor(p, box.center().x(), y, equinoxDpfLeft(minutes_left), QColor(255, 150, 30));
  } else {
    configFont(p, "Noto Sans KR", 25, "Bold");
    drawTextWithColor(p, x + 62, y, "DPF", QColor(170, 176, 183));
    configFont(p, "Open Sans", 29, "Bold");
    drawTextWithColor(p, x + 126, y, soot > 0 ? QString("%1%").arg(soot) : QString("--"),
                      soot <= 0 ? QColor(150, 150, 150) : soot >= DPF_HIGH_PCT ? QColor(255, 200, 0) : TILE_GREEN);
  }
  p.setPen(Qt::NoPen);
}

static int litersLeft(float level_pct) {
  return std::clamp(static_cast<int>(std::lround(level_pct / 100.0f * TANK_LITERS)), 0, TANK_LITERS);
}

// Filter soot %, this drive's km/L and litres used, litres left in the tank (and missing to a full one). "--" unknown.
static void drawDriveInfo(QPainter &p, const QRect &box, const EquinoxHudData &d) {
  const QColor white(255, 255, 255, 245), yellow(255, 200, 0), grey(150, 150, 150);
  const int left = litersLeft(d.fuel_level_pct);
  const bool fuel_seen = d.fuel_level_pct > 0.0f;
  struct Cell { QString title, value; QColor color; };
  const Cell cells[4] = {
    {"DPF%", d.dpf_regen ? QString("재생") : d.dpf_soot > 0 ? QString::number(d.dpf_soot) : QString("--"),
     d.dpf_regen ? QColor(255, 150, 30) : d.dpf_soot <= 0 ? grey : d.dpf_soot >= DPF_HIGH_PCT ? yellow : TILE_GREEN},
    {"연비", d.trip_km_per_l > 0.0f ? QString::number(std::min(d.trip_km_per_l, 99.9f), 'f', 1) : QString("--"),
     d.trip_km_per_l > 0.0f ? white : grey},
    {"사용L", d.trip_fuel_l > 0.0f ? QString::number(d.trip_fuel_l, 'f', 1) : QString("--"), d.trip_fuel_l > 0.0f ? white : grey},
    {"남음L", fuel_seen ? QString("%1(%2)").arg(left).arg(TANK_LITERS - left) : QString("--"),
     !fuel_seen ? grey : left <= FUEL_LOW_L ? yellow : TILE_GREEN},
  };

  p.setPen(Qt::NoPen);
  p.setBrush(QColor(0, 0, 0, 160));
  p.drawRoundedRect(box, 10, 10);
  int x = box.left();
  for (int i = 0; i < 4; i++) {
    const int w = i < 3 ? DRIVE_INFO_CELLS[i] : box.left() + box.width() - x;
    if (i > 0) p.fillRect(QRect(x - 1, box.top() + 14, 2, box.height() - 28), QColor(255, 255, 255, 50));
    configFont(p, "Noto Sans KR", 23, "Bold");
    drawTextWithColor(p, x + w / 2, box.top() + 30, cells[i].title, QColor(201, 206, 211));
    if (i == 0 && d.dpf_regen) configFont(p, "Noto Sans KR", 31, "Bold");
    else configFont(p, "Open Sans", 34, "Bold");
    drawTextWithColor(p, x + w / 2, box.top() + 68, cells[i].value, cells[i].color);
    x += w;
  }
  p.setPen(Qt::NoPen);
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
  // D and drops as the car rolls off.
  PedalIcon pedal_icon = pedal_state_;
  if (pedal_state_ == PedalIcon::Decel && data_.park_brake &&
      data_.gear_shifter == static_cast<int>(cereal::CarState::GearShifter::DRIVE)) {
    pedal_icon = PedalIcon::Hold;
  } else if (data_.fuel_cut && !data_.gas_pressed && pedal_state_ != PedalIcon::Brake && pedal_state_ != PedalIcon::Boost) {
    // Also over 가속: a light pedal command can still leave the engine without fuel
    pedal_icon = PedalIcon::FuelCut;
  }
  // The planner ends a pin on the driver's pedal too, a moment later than carState shows it
  if (!data_.gas_pressed && pedal_state_ != PedalIcon::Boost) {
    if (data_.brake_place == 1) pedal_icon = PedalIcon::PlaceSaved;
    else if (data_.brake_place == 2 && !data_.brake_pressed) pedal_icon = PedalIcon::PlaceAhead;
    else if (data_.brake_place == 3 && !data_.brake_pressed) pedal_icon = PedalIcon::PlaceEasing;
  }
  QColor pedalStatusColor;
  switch (pedal_icon) {
    case PedalIcon::Accel: pedalStatusColor = TILE_GREEN; break;
    case PedalIcon::PlaceSaved:
    case PedalIcon::Brake: pedalStatusColor = QColor(255, 185, 15, 255); break;
    case PedalIcon::PlaceAhead: pedalStatusColor = QColor(200, 200, 200, 255); break;
    case PedalIcon::Boost: pedalStatusColor = QColor(225, 255, 239, 255); break;
    case PedalIcon::PlaceEasing:
    case PedalIcon::EngineBrake: pedalStatusColor = QColor(60, 210, 240, 255); break;
    case PedalIcon::Hold: pedalStatusColor = data_.engaged ? QColor(61, 220, 107, 255) : QColor(200, 200, 200, 200); break;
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

    // Over the speed panel, from its left edge: the event ahead and its distance in yellow
    // (NDA badge), else the drive info, which needs no phone.
    const int nda_left = SPEED_GROUP_X;   // level with the speed panel's left edge
    const int board_top = speed_board_top_ > 0 ? speed_board_top_ : wheel_cy - wheel_d / 2;
    const int nda_top = board_top - 10 - angle_h;
    QString nda_text;
    if (data_.nda_fresh && data_.nda_active > 0) {
      auto dist_text = [](int m) {
        return m < 1000 ? QString("%1m").arg(m) : QString::number(m / 1000.0, 'f', 1) + "km";
      };

      if (data_.bump_dist > 0) {
        nda_text = ndaSafetyLabel(SPEED_BUMP_CAM_TYPE) + " " + dist_text(data_.bump_dist);
      } else if (data_.cam_dist > 0 && data_.cam_type != SPEED_BUMP_CAM_TYPE && (data_.cam_type != 0 || data_.cam_limit > 0)) {
        nda_text = ndaSafetyLabel(data_.cam_type == 0 ? 1 : data_.cam_type) + " " + dist_text(data_.cam_dist);
      } else if (data_.sec_limit > 0 && data_.sec_dist > 0) {
        nda_text = "구간단속 " + dist_text(data_.sec_dist);
      }
    }

    if (nda_text.isEmpty()) {
      drawDriveInfo(p, QRect(nda_left, nda_top, DRIVE_INFO_W, angle_h), data_);
      configFont(p, "Open Sans", 43, "Bold");
    } else {
      const int nda_w = std::max(badge_min_w, angle_fm.horizontalAdvance(nda_text) + 38);
      QRect nda_rect(nda_left, nda_top, nda_w, angle_h);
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
      p.setPen(QColor(255, 200, 0, 255));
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
    frogpilot_nvg->equinoxRoadNameInHud = false;   // drawRoadName sets it while it has room for the name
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
  if (data_.gear_shifter == static_cast<int>(cereal::CarState::GearShifter::PARK)) {
    // The pedals do nothing in P: litres left in the tank and, in brackets, litres missing to a full one
    cellTitle(c_state, "연료 잔량");
    if (data_.fuel_level_pct > 0.0f) {
      const int left = litersLeft(data_.fuel_level_pct);
      cellValue(c_state, QString("%1(%2)L").arg(left).arg(TANK_LITERS - left), QColor(255, 255, 255, 245), "88(88)L");
    } else {
      cellValue(c_state, "--", QColor(150, 150, 150), "88(88)L");
    }
  } else if (pedal_icon == PedalIcon::FuelCut) {
    cellTitle(c_state, "페달 상태");
    drawFuelCut(p, QPointF(c_state.center().x(), c_state.top() + HEAD_H + (CELL_H - HEAD_H) / 2.0), data_.fuel_cut_pct);
  } else if (pedal_icon == PedalIcon::PlaceSaved || pedal_icon == PedalIcon::PlaceAhead || pedal_icon == PedalIcon::PlaceEasing) {
    cellTitle(c_state, "페달 상태");
    drawPlacePin(p, QPointF(c_state.center().x(), c_state.top() + HEAD_H + (CELL_H - HEAD_H) / 2.0), (CELL_H - HEAD_H) - 8, data_.brake_place, pedalStatusColor);
  } else {
    cellTitle(c_state, "페달 상태");
    constexpr int ICON_PAD = 8;
    const float icon_ink_h = (CELL_H - HEAD_H) - 2 * ICON_PAD;
    float box = icon_ink_h * 24.f / 16.f;
    if (pedal_icon == PedalIcon::Boost) box = icon_ink_h * 24.f / 14.f;
    else if (pedal_icon == PedalIcon::Hold) box = (CELL_H - HEAD_H) + 8;   // its ring is 0.76 of the box tall
    else if (pedal_icon == PedalIcon::Brake) box = (CELL_H - HEAD_H) - 8;   // nearly the whole value area, a size up on the arrows
    else if (pedal_icon == PedalIcon::EngineBrake) box = icon_ink_h * 24.f / 20.f;   // the drawing fills 2..22 of its 24 units
    const int kind = pedal_icon == PedalIcon::Accel ? 0 : pedal_icon == PedalIcon::Decel ? 1
                     : pedal_icon == PedalIcon::Brake ? 2 : pedal_icon == PedalIcon::EngineBrake ? 4
                     : pedal_icon == PedalIcon::Hold ? 5 : 3;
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
    constexpr double MARKED_MS = 1500.0;
    const FrogPilotUIState *fs = frogpilotUIState();
    if (millis_since_boot() - fs->bookmark_ms < MARKED_MS) {
      drawMarked(p, c_rpm, TITLE_FONT);
    } else {
      drawMarkTitle(p, QRect(c_rpm.left(), c_rpm.top(), CELL_W, HEAD_H), TITLE_FONT, fs->bookmark_count);
      cellValue(c_rpm, rpm_str, rpm_color, "8,888");
    }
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

  // Row 2: TR, 페달 강도, (RPM,) 자동 출발, LKAS. All but LKAS take a tap (FrogPilotAnnotatedCameraWidget).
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
    struct StripCol { const char *name; QString value; QColor color; int w; };
    constexpr int COL_PAD = 3;
    const int strip_top = tp_top - DEVICE_STRIP_GAP - DEVICE_STRIP_H;
    // One name size and one value size for all three columns
    const int temp_text_w = DEVICE_TEMP_W - 2 * COL_PAD;
    int name_pt = 21;
    for (; name_pt > 12; name_pt--) {
      configFont(p, TITLE_FONT, name_pt, "Bold");
      if (QFontMetrics(p.font()).horizontalAdvance("TEMP") <= temp_text_w) break;
    }
    // Sized for two digits; a rare 100 °C+ shrinks only its own column
    const int value_pt = std::min(fitPt("88°C", 41, temp_text_w), fitPt("88%", 41, DEVICE_PCT_W - 2 * COL_PAD));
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
      int left = strip.left();
      for (int i = 0; i < n; left += cols[i++].w) {
        const int cx = left + cols[i].w / 2;
        if (i > 0) {
          p.fillRect(QRect(left - 1, strip.top() + DEVICE_STRIP_HEAD + 8, 2,
                           DEVICE_STRIP_H - DEVICE_STRIP_HEAD - 16), QColor(255, 255, 255, 50));
        }
        configFont(p, TITLE_FONT, name_pt, "Bold");
        p.setPen(TITLE_COLOR);
        p.drawText(QPointF(cx - QFontMetricsF(p.font()).horizontalAdvance(cols[i].name) / 2, name_base), cols[i].name);
        configFont(p, "Open Sans", fitPt(cols[i].value, value_pt, cols[i].w - 2 * COL_PAD), "Bold");
        p.setPen(cols[i].color);
        p.drawText(QPointF(cx - QFontMetricsF(p.font()).horizontalAdvance(cols[i].value) / 2, value_base), cols[i].value);
      }
      p.setPen(Qt::NoPen);
    };

    // TEMP / CPU / MEM (TASK-208): a strip half the panel wide, just above it at
    // the left, in the tiles' look: a blue title band, the value below in the
    // status colour (green, yellow at 70 %, red at 85 % or hot).
    const StripCol device_cols[] = {
      {"TEMP", QString::number(data_.temp_c) + "°C", LEVEL_COLORS[std::clamp(data_.temp_level, 0, 2)], DEVICE_TEMP_W},
      {"CPU", QString::number(data_.cpu_pct) + "%", LEVEL_COLORS[std::clamp(data_.cpu_level, 0, 2)], DEVICE_PCT_W},
      {"MEM", QString::number(data_.memory_pct) + "%", LEVEL_COLORS[std::clamp(data_.memory_level, 0, 2)], DEVICE_PCT_W},
    };
    drawStrip(QRect(TILE_LEFT, strip_top, DEVICE_STRIP_W, DEVICE_STRIP_H), device_cols, 3);

    drawTireBox(p, QRectF(TILE_LEFT + DEVICE_STRIP_W + DEVICE_STRIP_GAP, tp_top - DEVICE_STRIP_GAP - TIRE_BOX_H, TIRE_BOX_W, TIRE_BOX_H),
                data_.tire_psi);
    drawDpfBox(p, QRectF(DPF_BOX_X, tp_top - DEVICE_STRIP_GAP - DPF_BOX_H, DPF_BOX_W, DPF_BOX_H),
               data_.dpf_regen, data_.dpf_minutes_left, data_.dpf_soot);
  }

  // Where the tappable tiles are, in widget pixels, for FrogPilotAnnotatedCameraWidget::mousePressEvent
  if (frogpilot_nvg != nullptr) {
    QTransform to_widget;
    to_widget.translate(origin_.x(), origin_.y());
    to_widget.scale(scale_, scale_);
    frogpilot_nvg->equinoxTileRects[0] = to_widget.mapRect(c_tr);
    frogpilot_nvg->equinoxTileRects[1] = to_widget.mapRect(c_profile);
    frogpilot_nvg->equinoxTileRects[2] = to_widget.mapRect(c_launch);
    frogpilot_nvg->equinoxTileRects[3] = gear_col ? to_widget.mapRect(cell(2, 1)) : QRect();  // RPM
    frogpilot_nvg->equinoxTilesDrawnMs = millis_since_boot();
  }

  p.setPen(Qt::NoPen);
  p.setBrush(Qt::NoBrush);
}

// FrogPilot's road name on a strip of its own, centred between the CEM / CSC
// boxes and the right column, level with the speed panel's bottom, or on top of
// the turn-info box while that has the place. It comes from the comma's own map
// and GPS; the box's third row is the phone's. Beside an open sidebar, where
// the route map is on top of the box, it is left out while a route is guided.
void EquinoxHud::drawRoadName(QPainter &p) {
  constexpr int PAD = 22;
  constexpr int NAME_H = 56, NAME_BOTTOM = 8;
  constexpr int MIN_NAME_W = 200;
  if (frogpilot_nvg == nullptr || cem_right_ <= 0 || speed_panel_bottom_ <= 0) return;
  const int left = cem_right_ + WHEEL_GAP;
  const int right = rightTurnBox().left() - WHEEL_GAP;
  const int max_name_w = right - left - 2 * PAD;
  if (max_name_w < MIN_NAME_W) return;

  frogpilot_nvg->equinoxRoadNameInHud = true;
  if (!frogpilot_nvg->frogpilot_toggles.value(QLatin1String("road_name_ui")).toBool()) return;
  if (EquinoxTripSummary::onScreen()) return;   // in P it covers this
  if (frogpilot_nvg->roadName.isEmpty() || (turnInfoShown() && !turnBoxCentred())) return;

  p.setFont(InterFont(44, QFont::DemiBold));
  const QString name = p.fontMetrics().elidedText(frogpilot_nvg->roadName, Qt::ElideRight, max_name_w);
  const int strip_w = p.fontMetrics().horizontalAdvance(name) + 2 * PAD;
  const int strip_h = NAME_H + 2 * NAME_BOTTOM;
  const int bottom = turnInfoShown() ? turnBox().top() - ROUTE_MAP_BOX_GAP : speed_panel_bottom_;
  const QRect strip((left + right - strip_w) / 2, bottom - strip_h, strip_w, strip_h);
  const int r = std::lround(32 * SPEED_GROUP_K);
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(24, 72, 120, 204));
  p.drawRoundedRect(strip, r, r);
  p.setPen(QColor(255, 255, 255));
  p.drawText(strip, Qt::AlignCenter, name);
}

// The chevron's colour: the danger level for the car ahead, yellow for the one beyond it
QColor EquinoxHud::leadColor(bool primary) const {
  static const QColor kColors[3] = {QColor(255, 214, 10), QColor(255, 150, 0), QColor(255, 45, 45)};
  return kColors[primary ? std::clamp(lead_danger_, 0, 2) : 0];
}

// The lead's distance / speed / gap in a black pill edged in its colour, under its chevron
// (ModelRenderer::drawLead). Where that would run into the road name or the
// turn-info box, drawn later on top, it goes above the chevron instead.
void EquinoxHud::drawLeadInfo(QPainter &p, const QRectF &marker, const QRect &surface_rect) {
  if (lead_info_.isEmpty()) return;
  constexpr int GAP = 10;
  constexpr int ROAD_NAME_H = 72;     // drawRoadName's strip
  constexpr int RETURN_ROOM = 30;     // back under the chevron only with this much to spare, so it does not flicker

  p.save();
  configFont(p, "Open Sans", 40, "Bold");
  const QFontMetrics metrics(p.font());
  const int pill_w = metrics.horizontalAdvance(lead_info_) + 47;
  const int pill_h = metrics.height() + 17;

  // Laid out by the last drawn frame
  int limit = surface_rect.bottom() - GAP;
  if (speed_panel_bottom_ > 0) {
    const int strip_bottom = turnInfoShown() ? turnBox().top() - ROUTE_MAP_BOX_GAP : speed_panel_bottom_;
    limit = std::min(limit, origin_.y() + static_cast<int>((strip_bottom - ROAD_NAME_H) * scale_) - GAP);
  }
  const int below = static_cast<int>(marker.bottom()) + GAP;
  lead_info_above_ = below + pill_h > limit - (lead_info_above_ ? RETURN_ROOM : 0);
  const int top = lead_info_above_ ? std::min(static_cast<int>(marker.top()) - GAP, limit) - pill_h : below;

  QRect pill(static_cast<int>(marker.center().x() - pill_w / 2.0), top, pill_w, pill_h);
  pill.moveLeft(std::clamp(pill.left(), 12, std::max(12, surface_rect.width() - pill.width() - 12)));

  p.setPen(QPen(leadColor(true), 4));
  p.setBrush(QColor(17, 17, 17, 235));
  p.drawRoundedRect(pill, pill_h / 2.0, pill_h / 2.0);
  p.setPen(QColor(255, 255, 255));
  p.drawText(pill, Qt::AlignCenter, lead_info_);
  p.restore();
}

// ***** U3: right side *****

// 0.8.14 rightColumnLayout: the turn-info box, bottom right
QRect EquinoxHud::rightTurnBox() const {
  constexpr int INFO_CLEAR = 50 - BOTTOM_ROW_DROP;
  return QRect(width() - RIGHT_COLUMN_MARGIN - RIGHT_COLUMN_W, height() - 10 - TURN_BOX_H - INFO_CLEAR,
               RIGHT_COLUMN_W, TURN_BOX_H);
}

// The turn-info box sits in the centre, between the CEM / CSC boxes and the
// right column, with the route map at the bottom right, both level with the
// speed panel's bottom. Beside an open sidebar that gap is too narrow: the box
// then goes to the bottom right with the map on top of it.
bool EquinoxHud::turnBoxCentred() const {
  if (cem_right_ <= 0 || speed_panel_bottom_ <= 0) return false;
  return rightTurnBox().left() - cem_right_ - 2 * WHEEL_GAP >= RIGHT_COLUMN_W;
}

QRect EquinoxHud::turnBox() const {
  const QRect right_box = rightTurnBox();
  if (!turnBoxCentred()) return right_box;
  return QRect((cem_right_ + right_box.left() - RIGHT_COLUMN_W) / 2, speed_panel_bottom_ - TURN_BOX_H, RIGHT_COLUMN_W, TURN_BOX_H);
}

// Only while a route is guided. In P the trip summary takes its place.
bool EquinoxHud::turnInfoShown() const {
  return !EquinoxTripSummary::onScreen() && data_.nda_fresh && data_.go_pos_dist > 0 && data_.go_pos_time > 0 && width() >= 1200;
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
// With no turn to show the left column would be empty: the rows start at the
// box's left edge instead, larger.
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
  const bool wide = data_.turn_info <= 0;
  const qreal tx = wide ? x0 + 26 : x0 + COL_PAD + COL_W + K(16);
  const qreal tr = x0 + box_w - K(18);
  const qreal avail = tr - tx;
  const qreal row1_base = y0 + 60;
  // Without a 방면 either, the two rows left share the height
  const bool two_rows = wide && data_.tbt_text.isEmpty();
  const qreal row2_base = y0 + (two_rows ? 86 : 118);
  const qreal row3_base = y0 + (two_rows ? 158 : 181);

  p.save();
  p.setRenderHint(QPainter::Antialiasing);
  p.setOpacity(1.0);

  p.setPen(QPen(QColor(255, 255, 255), 2));
  p.setBrush(QColor(0, 0, 0, 205));   // dark enough for the text over a sunlit road
  p.drawRoundedRect(QRectF(x0, y0, box_w, box_h), K(30), K(30));

  const QColor white(255, 255, 255);
  const QColor way_color(255, 214, 10);     // row 1, the 방면 and the turn
  const QColor road_color(120, 215, 255);   // row 3, the road name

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
  // Largest size of each row; a long text shrinks from there
  const int row1_px = wide ? 55 : TF(52);
  const int row2_px = wide ? 50 : TF(52);
  const int row3_px = wide ? 55 : TF(50);
  const int tag_px = TF(50);   // the green tag's height is made for this size

  // `left` from tx and `right` ending at tr, both at the largest size from
  // `from` down to `floor` that keeps them PAIR_GAP apart; left elided if even
  // the floor does not fit.
  auto pairRow = [&](qreal base, const QString &left, const QString &right, int from, int floor, const QColor &color) {
    int px = from;
    for (; px > floor; px--) {
      configFont(p, "Open Sans", px, "Bold");
      const QFontMetricsF fm(p.font());
      if (fm.horizontalAdvance(left) + PAIR_GAP + fm.horizontalAdvance(right) <= avail) break;
    }
    configFont(p, "Open Sans", px, "Bold");
    const QFontMetricsF fm(p.font());
    const qreal right_w = right.isEmpty() ? 0 : fm.horizontalAdvance(right);
    if (!right.isEmpty()) drawShadowText(p, tr - right_w, base, right, color, false);
    const qreal left_w = avail - (right.isEmpty() ? 0 : right_w + PAIR_GAP);
    drawShadowText(p, tx, base, fm.elidedText(left, Qt::ElideRight, left_w), color, false);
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
  // size from row1_px down to TF(40) until they fit
  auto row1 = [&]() {
    const qreal GAP = 14;
    int px = row1_px;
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
    if (!shown.isEmpty()) drawShadowText(p, tx, row1_base, shown, way_color, false);
    if (!turn_word.isEmpty()) {
      const qreal x = tx + (shown.isEmpty() ? 0 : fm.horizontalAdvance(shown) + GAP);
      drawShadowText(p, x, row1_base, turn_word, way_color, false);
    }
  };
  const QString &sdi = data_.sdi_descr;
  const QString &road = data_.road_name;

  // Row 3: the road name, or the camera tag in its place. A tag that does not
  // fit one line down to TF(40) wraps onto rows 2-3 at tag_px, hiding row 2.
  bool tag_two_lines = false;
  if (sdi.isEmpty()) {
    pairRow(row3_base, road, QString(), row3_px, TF(40), road_color);
  } else {
    const qreal tag_avail = avail - K(10);
    int px = tag_px;
    for (; px > TF(40); px--) {
      configFont(p, "Open Sans", px, "Bold");
      if (QFontMetricsF(p.font()).horizontalAdvance(sdi) <= tag_avail) break;
    }
    configFont(p, "Open Sans", px, "Bold");
    QStringList lines{sdi};
    if (QFontMetricsF(p.font()).horizontalAdvance(sdi) > tag_avail) {
      configFont(p, "Open Sans", tag_px, "Bold");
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
    p.setPen(QColor(17, 17, 17));   // white barely shows on this green
    for (int i = 0; i < lines.size(); i++) p.drawText(QPointF(tx, first_base + LINE * i), lines[i]);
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
    pairRow(row1_base, tbt, QString(), TF(52), TF(34), way_color);
    pairRow(row2_base, turn_word, QString(), TF(52), TF(40), way_color);
  } else {
    row1();
    if (!tag_two_lines) {
      pairRow(row2_base, QString("도착: %1(%2)").arg(dur, eta.toString("HH:mm")), km, row2_px, TF(34), white);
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
  if (EquinoxTripSummary::onScreen()) return;   // in P, with the other navigation boxes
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
