#include "selfdrive/ui/qt/onroad/alerts.h"

#include <QFontMetrics>
#include <QFontMetricsF>
#include <QHash>
#include <QPainter>
#include <QPainterPath>
#include <algorithm>
#include <map>

#include "selfdrive/ui/qt/util.h"

#include "frogpilot/ui/qt/onroad/equinox_alert_ko.h"

void OnroadAlerts::updateState(const UIState &s) {
  Alert a = getAlert(*(s.sm), s.scene.started_frame);

  // FrogPilot variables
  static const QSet<QString> informational_alerts = {"calibrationIncomplete/permanent", "laneChange/warning", "noLaneAvailable/warning", "personalityChanged/warning", "preLaneChangeLeft/warning", "preLaneChangeRight/warning", "turningLeft/warning", "turningRight/warning"};
  if (informational_alerts.contains(a.type) && frogpilot_toggles.value(QLatin1String("hide_alerts")).toBool()) {
    a = {};
  }

  // Equinox custom: show the alert in Korean when the UI is
  a.text1 = equinoxAlertText(a.text1);
  a.text2 = equinoxAlertText(a.text2);

  if (!alert.equal(a)) {
    alert = a;
    update();
  }
}

void OnroadAlerts::clear() {
  alert = {};
  update();
}

OnroadAlerts::Alert OnroadAlerts::getAlert(const SubMaster &sm, uint64_t started_frame) {
  const cereal::SelfdriveState::Reader &ss = sm["selfdriveState"].getSelfdriveState();
  const uint64_t selfdrive_frame = sm.rcv_frame("selfdriveState");

  // FrogPilot variables
  const SubMaster &fpsm = *(frogpilotUIState()->sm);
  const cereal::FrogPilotSelfdriveState::Reader &fpss = fpsm["frogpilotSelfdriveState"].getFrogpilotSelfdriveState();

  Alert a = {};
  if (selfdrive_frame >= started_frame) {  // Don't get old alert.
    a = {ss.getAlertText1().cStr(), ss.getAlertText2().cStr(),
         ss.getAlertType().cStr(), ss.getAlertSize(), ss.getAlertStatus()};

    // FrogPilot variables
    if (a.size == cereal::SelfdriveState::AlertSize::NONE || fpss.getHasPriorityAlert()) {
      a = {fpss.getAlertText1().cStr(), fpss.getAlertText2().cStr(),
           fpss.getAlertType().cStr(), static_cast<cereal::SelfdriveState::AlertSize>(fpss.getAlertSize()), static_cast<cereal::SelfdriveState::AlertStatus>(fpss.getAlertStatus())};
    }
  }

  // FrogPilot variables
  static QString crash_log_path = "/data/error_logs/error.txt";
  bool crashed = QFile::exists(crash_log_path);
  if (displayFerg && !crashed) {
    displayFerg = false;
    update();
  }

  bool stock_alert = selfdrive_frame >= started_frame && ss.getAlertSize() != cereal::SelfdriveState::AlertSize::NONE && !fpss.getHasPriorityAlert();
  if (crashed && !stock_alert && fpss.getAlertSize() != cereal::FrogPilotSelfdriveState::AlertSize::FULL) {
    bool random_events = frogpilot_toggles.value(QLatin1String("random_events")).toBool();
    if (random_events && enableFerg) {
      a = {};

      if (!displayFerg) {
        displayFerg = true;
        ferg = loadPixmap("../../frogpilot/assets/random_events/icons/ferg.svg", {1080, 720});
        update();
      }
    } else {
      a = {random_events ? tr("openpilot crashed 💩") : tr("openpilot crashed"),
           tr("Please post the \"Error Log\" in the FrogPilot Discord!"),
           random_events ? "openpilotCrashedRandomEvent" : "openpilotCrashed",
           cereal::SelfdriveState::AlertSize::MID,
           cereal::SelfdriveState::AlertStatus::CRITICAL};
    }
  }

  if (!sm.updated("selfdriveState") && (sm.frame - started_frame) > 5 * UI_FREQ && !frogpilot_toggles.value(QLatin1String("force_onroad")).toBool()) {
    const int SELFDRIVE_STATE_TIMEOUT = 5;
    const int ss_missing = (nanos_since_boot() - sm.rcv_time("selfdriveState")) / 1e9;

    // Handle selfdrive timeout
    if (selfdrive_frame < started_frame) {
      // car is started, but selfdriveState hasn't been seen at all
      a = {tr("openpilot Unavailable"), tr("Waiting to start"),
           "selfdriveWaiting", cereal::SelfdriveState::AlertSize::MID,
           cereal::SelfdriveState::AlertStatus::NORMAL};
    } else if (ss_missing > SELFDRIVE_STATE_TIMEOUT && !Hardware::PC()) {
      // car is started, but selfdrive is lagging or died
      if (ss.getEnabled() && (ss_missing - SELFDRIVE_STATE_TIMEOUT) < 10) {
        a = {tr("TAKE CONTROL IMMEDIATELY"), tr("System Unresponsive"),
             "selfdriveUnresponsive", cereal::SelfdriveState::AlertSize::FULL,
             cereal::SelfdriveState::AlertStatus::CRITICAL};
      } else {
        a = {tr("System Unresponsive"), tr("Reboot Device"),
             "selfdriveUnresponsivePermanent", cereal::SelfdriveState::AlertSize::MID,
             cereal::SelfdriveState::AlertStatus::NORMAL};
      }
    }
  }
  return a;
}

// 0.8.14 util.cc configFont (as in equinox_hud.cc): each font built once.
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

// Equinox custom: the lane arrow of a remembered place (events.py, equinox_lane_memory.py): two lanes and the way over, in a
// square of `size`, mirrored to the left. bg: the box's own colour, so that the arrow cuts the broken line.
static void drawMemoryLaneArrow(QPainter &p, const QPointF &topleft, qreal size, bool left, const QColor &ink, const QColor &bg) {
  p.save();
  p.translate(topleft.x() + (left ? size : 0), topleft.y());
  p.scale((left ? -1 : 1) * size / 100., size / 100.);
  auto line = [&](const QPainterPath &path, qreal width, const QColor &color) {
    p.setPen(QPen(color, width, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.setBrush(Qt::NoBrush);
    p.drawPath(path);
  };
  QPainterPath edges, middle, way;
  for (qreal x : {6., 94.}) {
    edges.moveTo(x, 3);
    edges.lineTo(x, 97);
  }
  for (qreal y : {4., 31., 85.}) {   // the arrow crosses where the third would be
    middle.moveTo(50, y);
    middle.lineTo(50, y + 11);
  }
  way.moveTo(28, 92);
  way.cubicTo(28, 52, 72, 62, 72, 30);
  line(edges, 5, ink);
  line(middle, 5, ink);
  line(way, 17, bg);
  line(way, 10, ink);
  p.setPen(Qt::NoPen);
  p.setBrush(ink);
  static const QPointF HEAD[] = {{72, 4}, {90, 34}, {54, 34}};
  p.drawPolygon(HEAD, 3);
  p.restore();
}

// 0.8.14 OnroadAlerts::paintEvent's centre box, on FrogPilot's event names.
// Sizes are 0.8.14's on its 1040 px high HUD, scaled to this widget's height
// like the Equinox HUD. Returns false for any other alert (bottom band).
bool OnroadAlerts::paintEquinoxCentreAlert() {
  const QString &t = alert.type;
  const bool atc = t.startsWith("equinoxAtcPromptLeft/") || t.startsWith("equinoxAtcPromptRight/");
  const bool slowdown = t.startsWith("equinoxAtcTurnSlowdown/");
  const bool lane_change = t.startsWith("laneChange/") || t.startsWith("preLaneChangeLeft/") ||
                           t.startsWith("preLaneChangeRight/") || t.startsWith("equinoxTurningLeft/") ||
                           t.startsWith("equinoxTurningRight/") || slowdown;
  // The steering about to switch off in a turn, the phone link lost / back, a camera that needs the brake, the
  // particulate filter's regeneration beginning / over: the bottom band would cover the speed, the wheel, the filter's
  // gauge and the turn info
  const bool notice = t.startsWith("equinoxHoldWheel/") || t.startsWith("equinoxNaviLink/") ||
                      t.startsWith("equinoxCameraBrake/") || t.startsWith("equinoxDpf");
  // A car in the blind zone on the change side: red
  const bool blocked = t.startsWith("laneChangeBlocked/") || t.startsWith("laneChangeBlockedLoud/");
  if (!atc && !lane_change && !notice && !blocked) return false;

  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  p.setRenderHint(QPainter::TextAntialiasing);

  const qreal k = height() / 1040.0;
  // 0.8.14: x 644..1236 on the 1880 px HUD, centred
  const int gap_w = qRound(592 * k);
  const int gap_l = (width() - gap_w) / 2;
  const int cy = height() / 2;

  // A remembered place, ahead (옮길 자리) or being used (기억한 자리): its arrow left of the text
  const bool place = (atc && alert.text1.endsWith("옮길 자리")) || (t.startsWith("laneChange/") && alert.text2 == "기억한 자리");
  const bool to_left = atc ? t.startsWith("equinoxAtcPromptLeft/")
                           : (*uiState()->sm)["modelV2"].getModelV2().getMeta().getLaneChangeDirection() == cereal::LaneChangeDirection::LEFT;
  const qreal arrow = 112 * k, arrow_x = 22 * k;
  const int text_l = place ? qRound(arrow_x + arrow + 12 * k) : 0;   // what the arrow takes from the text
  const int text_pad = qRound((place ? 18 : 40) * k);

  auto fitted = [&](const QString &text, int size, const QString &style) {
    for (; size > 28; size -= 2) {
      configFont(p, "Open Sans", qRound(size * k), style);
      if (QFontMetrics(p.font()).horizontalAdvance(text) <= gap_w - text_l - text_pad) break;
    }
    return size;
  };
  const bool two = !alert.text2.isEmpty();
  const int s1 = fitted(alert.text1, 64, "Bold");
  const int s2 = two ? fitted(alert.text2, 38, place ? "Bold" : "Regular") : 0;
  const int h1 = qRound((s1 + 26) * k), h2 = two ? qRound((s2 + 20) * k) : 0;
  const int pad = qRound(18 * k);
  // 0.8.14 centred the box on the screen, so a two-line box covered the
  // bottom of the blinker stage label (~27 px). Keep it 10 px below the
  // label's box (EquinoxHud::drawTurnSignalLabel: centre y 396, 80 px font,
  // 22 px padding, on the 1040 px HUD); it still ends above y 640.
  configFont(p, "Open Sans", qRound(80 * k), "Bold");
  const qreal label_ink = QFontMetricsF(p.font()).tightBoundingRect("차선변경").height();
  const int label_bottom = qRound(396 * k + label_ink / 2 + 22 * k);
  const int top = std::max(cy - (h1 + h2) / 2 - pad, label_bottom + qRound(10 * k));
  const QRect box(gap_l, top, gap_w, h1 + h2 + 2 * pad);

  // Navigation prompts and notices amber with black text, turn / lane change and the link's return green with
  // white text and a drop shadow, the blind-zone wait red
  const bool prompt = !blocked && (atc || slowdown || alert.status == cereal::SelfdriveState::AlertStatus::USER_PROMPT);
  p.setPen(QPen(QColor(0, 0, 0, 200), 3));
  const QColor fill = blocked ? QColor(210, 30, 30, 245) : prompt ? QColor(255, 196, 0, 245) : QColor(0, 175, 85, 245);
  p.setBrush(fill);
  p.drawRoundedRect(box, 24 * k, 24 * k);
  const QColor c1 = prompt ? QColor(15, 15, 15) : QColor(255, 255, 255);
  const QColor c2 = prompt ? QColor(40, 40, 40) : QColor(255, 255, 255, 230);
  if (place) {
    drawMemoryLaneArrow(p, QPointF(box.x() + arrow_x, box.y() + (box.height() - arrow) / 2), arrow, to_left, c1, QColor(fill.red(), fill.green(), fill.blue()));
  }
  const int text_x = box.x() + text_l, text_w = box.width() - text_l - (place ? text_pad : 0);
  auto boxText = [&](const QRect &r, const QString &text, const QColor &c) {
    if (!prompt) {
      p.setPen(QColor(0, 0, 0, 160));
      p.drawText(r.translated(2, 2), Qt::AlignCenter, text);
    }
    p.setPen(c);
    p.drawText(r, Qt::AlignCenter, text);
  };
  configFont(p, "Open Sans", qRound(s1 * k), "Bold");
  boxText(QRect(text_x, box.y() + pad, text_w, h1), alert.text1, c1);
  if (two) {
    configFont(p, "Open Sans", qRound(s2 * k), "Bold");
    boxText(QRect(text_x, box.y() + pad + h1, text_w, h2), alert.text2, c2);
  }
  return true;
}

void OnroadAlerts::paintEvent(QPaintEvent *event) {
  if (alert.size == cereal::SelfdriveState::AlertSize::NONE) {
    // FrogPilot variables
    alertHeight = 0;

    if (displayFerg) {
      QPainter p(this);
      p.drawPixmap(QPoint((width() - ferg.width()) / 2, (height() - ferg.height()) / 2), ferg);
    }

    return;
  }

  // Equinox custom: 0.8.14 OnroadAlerts -- the lane change, turn and ATC alerts
  // in a box at the centre of the screen, right under the blinker stage label
  // (EquinoxHud::drawTurnSignalLabel), so the bottom HUD stays in view.
  if (frogpilot_toggles.value(QLatin1String("equinox_hud")).toBool() && paintEquinoxCentreAlert()) {
    alertHeight = 0;
    return;
  }

  static std::map<cereal::SelfdriveState::AlertSize, const int> alert_heights = {
    {cereal::SelfdriveState::AlertSize::SMALL, 271},
    {cereal::SelfdriveState::AlertSize::MID, 420},
    {cereal::SelfdriveState::AlertSize::FULL, height()},
  };
  int h = alert_heights[alert.size];

  int margin = 40;
  int radius = 30;
  if (alert.size == cereal::SelfdriveState::AlertSize::FULL) {
    margin = 0;
    radius = 0;
  }

  // FrogPilot variables
  alertHeight = h - margin;

  QRect r = QRect(0 + margin, height() - h + margin, width() - margin*2, h - margin*2);

  QPainter p(this);

  // draw background + gradient
  p.setPen(Qt::NoPen);
  p.setCompositionMode(QPainter::CompositionMode_SourceOver);
  p.setBrush(QBrush(alert_colors[alert.status]));
  p.drawRoundedRect(r, radius, radius);

  QLinearGradient g(0, r.y(), 0, r.bottom());
  g.setColorAt(0, QColor::fromRgbF(0, 0, 0, 0.05));
  g.setColorAt(1, QColor::fromRgbF(0, 0, 0, 0.35));

  p.setCompositionMode(QPainter::CompositionMode_DestinationOver);
  p.setBrush(QBrush(g));
  p.drawRoundedRect(r, radius, radius);
  p.setCompositionMode(QPainter::CompositionMode_SourceOver);

  // text
  const QPoint c = r.center();
  p.setPen(QColor(0xff, 0xff, 0xff));
  p.setRenderHint(QPainter::TextAntialiasing);
  if (alert.size == cereal::SelfdriveState::AlertSize::SMALL) {
    p.setFont(fitInterFont(74, QFont::DemiBold, r.width(), {alert.text1}));
    p.drawText(r, Qt::AlignCenter, alert.text1);
  } else if (alert.size == cereal::SelfdriveState::AlertSize::MID) {
    p.setFont(fitInterFont(88, QFont::Bold, r.width(), {alert.text1}));
    p.drawText(QRect(0, c.y() - 125, width(), 150), Qt::AlignHCenter | Qt::AlignTop, alert.text1);
    p.setFont(fitInterFont(66, QFont::Normal, r.width(), {alert.text2}));
    p.drawText(QRect(0, c.y() + 21, width(), 90), Qt::AlignHCenter, alert.text2);
  } else if (alert.size == cereal::SelfdriveState::AlertSize::FULL) {
    bool l = alert.text1.length() > 15;
    p.setFont(InterFont(l ? 132 : 177, QFont::Bold));
    p.drawText(QRect(0, r.y() + (l ? 240 : 270), width(), 600), Qt::AlignHCenter | Qt::TextWordWrap, alert.text1);
    p.setFont(InterFont(88));
    p.drawText(QRect(0, r.height() - (l ? 361 : 420), width(), 300), Qt::AlignHCenter | Qt::TextWordWrap, alert.text2);
  }
}
