#include "frogpilot/ui/qt/widgets/equinox_trip_stats.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLocale>
#include <QPainter>
#include <QPainterPath>
#include <QTimer>

static QString logPath(const char *name) {
  const char *dir = std::getenv("EQUINOX_LOG_DIR");
  return QString(dir != nullptr ? dir : "/data/log/equinox") + "/" + name;
}

static QString totalsPath() { return logPath("trip_totals.json"); }

bool EquinoxAutoSwitch::refresh() {
  const QString path = logPath("auto_switch.json");
  const QDateTime changed = QFileInfo(path).lastModified();   // null without a file
  if (changed == read_) return false;
  read_ = changed;

  QFile file(path);
  const QJsonObject o = file.open(QIODevice::ReadOnly) ? QJsonDocument::fromJson(file.readAll()).object() : QJsonObject();
  lines.clear();
  for (const QJsonValue &v : o.value("lines").toArray()) {
    const QJsonArray line = v.toArray();
    if (line.size() == 3) lines.append(Line{line[0].toString(), line[1].toString(), line[2].toString()});
  }
  return true;
}

static EquinoxTripTotals::Period periodOf(const QJsonValue &value) {
  const QJsonObject o = value.toObject();
  // null is an unknown one
  auto number = [&o](const char *key, double other) { return static_cast<float>(o.value(QLatin1String(key)).toDouble(other)); };
  EquinoxTripTotals::Period p;
  p.drives = o.value(QLatin1String("drives")).toInt();
  p.total_s = number("total", 0);
  p.moving_s = number("moving", 0);
  p.distance_m = number("distance", 0);
  p.dpf_s = number("dpf", 0);
  p.km_l = number("km_l", -1);
  p.won = number("won", -1);
  p.cut_pct = number("cut_pct", -1);
  p.brakes_10km = number("brakes_10km", -1);
  return p;
}

bool EquinoxTripTotals::refresh() {
  const QDateTime changed = QFileInfo(totalsPath()).lastModified();   // null without a file
  if (changed == read_) return false;
  read_ = changed;

  QFile file(totalsPath());
  const QJsonObject o = file.open(QIODevice::ReadOnly) ? QJsonDocument::fromJson(file.readAll()).object() : QJsonObject();
  week = periodOf(o.value("week"));
  last_week = periodOf(o.value("last_week"));
  month = periodOf(o.value("month"));
  days.clear();
  for (const QJsonValue &v : o.value("days").toArray()) {
    days.append({v.toObject().value("day").toInt(), static_cast<float>(v.toObject().value("km_l").toDouble(-1))});
  }
  return true;
}

static QString grouped(float value) {
  return QLocale(QLocale::English).toString(static_cast<int>(std::lround(value)));
}

QString equinoxKmPerLiter(float km_l, const QString &unit) { return km_l < 0 ? QString("--") : QString::number(km_l, 'f', 1) + unit; }
QString equinoxWon(float won) { return won < 0 ? QString("--") : grouped(won) + "원"; }
QString equinoxPercent(float pct) { return pct < 0 ? QString("--") : QString("%1%").arg(std::clamp(static_cast<int>(std::lround(pct)), 0, 99)); }
QString equinoxTimes(float times) { return times < 0 ? QString("--") : grouped(times) + "회"; }

EquinoxTripStats::EquinoxTripStats(QWidget *parent) : QFrame(parent) {
  QTimer *timer = new QTimer(this);
  QObject::connect(timer, &QTimer::timeout, this, [this]() {
    if (isVisible() && totals_.refresh()) update();
  });
  timer->start(2000);
}

void EquinoxTripStats::showEvent(QShowEvent *event) {
  totals_.refresh();
}

void EquinoxTripStats::paintEvent(QPaintEvent *event) {
  static constexpr int PAD = 40, GAP = 24, TITLE_H = 70, TILE_H = 204, CHART_TITLE_H = 60, DAY_H = 44, VALUE_H = 44, BAR_W = 56;
  const QColor grey(170, 176, 182), tile(0x24, 0x24, 0x24), blue(51, 140, 237);

  QPainter p(this);
  p.setRenderHints(QPainter::Antialiasing | QPainter::TextAntialiasing);
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(0x33, 0x33, 0x33));
  p.drawRoundedRect(rect(), 10, 10);

  auto text = [&p](const QRect &r, int flags, int size, const QColor &color, const QString &s) {
    QFont f("Noto Sans KR");
    f.setPixelSize(size);
    f.setStyleName("Bold");
    p.setFont(f);
    p.setPen(color);
    p.drawText(r, flags, s);
    p.setPen(Qt::NoPen);
  };

  const QRect in = rect().adjusted(PAD, 26, -PAD, -26);
  const QRect title(in.left(), in.top(), in.width(), TITLE_H);
  const EquinoxTripTotals::Period &week = totals_.week, &last = totals_.last_week;
  text(title, Qt::AlignLeft | Qt::AlignVCenter, 48, Qt::white, "이번 주 운행 기록");
  text(title, Qt::AlignRight | Qt::AlignVCenter, 36, grey, QString("%1번 · %2 km").arg(week.drives).arg(grouped(week.distance_m / 1000.0f)));

  const QString tiles[4][3] = {
    {"연비", equinoxKmPerLiter(week.km_l), "지난주 " + equinoxKmPerLiter(last.km_l)},
    {"연료비", equinoxWon(week.won), "이번 달 " + equinoxWon(totals_.month.won)},
    {"퓨얼컷", equinoxPercent(week.cut_pct), "지난주 " + equinoxPercent(last.cut_pct)},
    {"브레이크 /10km", equinoxTimes(week.brakes_10km), "지난주 " + equinoxTimes(last.brakes_10km)},
  };
  const int tile_w = (in.width() - GAP) / 2, tiles_top = title.bottom() + 14;
  for (int i = 0; i < 4; i++) {
    const QRect box(in.left() + (i % 2) * (tile_w + GAP), tiles_top + (i / 2) * (TILE_H + GAP), tile_w, TILE_H);
    p.setBrush(tile);
    p.drawRoundedRect(box, 14, 14);
    const QRect inner = box.adjusted(26, 14, -20, -14);
    text(inner, Qt::AlignLeft | Qt::AlignTop, 34, grey, tiles[i][0]);
    text(inner, Qt::AlignLeft | Qt::AlignVCenter, 62, Qt::white, tiles[i][1]);
    text(inner, Qt::AlignLeft | Qt::AlignBottom, 32, grey, tiles[i][2]);
  }

  const int chart_top = tiles_top + 2 * TILE_H + GAP + 16;
  text(QRect(in.left(), chart_top, in.width(), CHART_TITLE_H), Qt::AlignLeft | Qt::AlignVCenter, 34, grey, "날짜별 연비 (km/L)");
  const int base = in.bottom() - DAY_H, highest = base - (chart_top + CHART_TITLE_H + VALUE_H);
  if (totals_.days.isEmpty() || highest < 20) return;
  float top = 1.0f;
  for (const auto &day : totals_.days) top = std::max(top, day.km_l);
  const int n = totals_.days.size();
  for (int i = 0; i < n; i++) {
    const auto &day = totals_.days[i];
    const int left = in.left() + in.width() * i / n, width = in.width() / n;
    const bool today = i == n - 1;
    text(QRect(left, base + 4, width, DAY_H), Qt::AlignCenter, 32, today ? QColor(Qt::white) : grey, today ? QString("오늘") : QString("%1일").arg(day.day));
    if (day.km_l < 0) continue;
    const int bar_left = left + (width - BAR_W) / 2, h = std::max(6, static_cast<int>(std::lround(highest * day.km_l / top)));
    QPainterPath bar;   // rounded at the top only
    bar.setFillRule(Qt::WindingFill);
    bar.addRoundedRect(QRectF(bar_left, base - h, BAR_W, h), 6, 6);
    bar.addRect(QRectF(bar_left, base - h / 2, BAR_W, h / 2));
    p.setBrush(blue);
    p.drawPath(bar);
    text(QRect(left, base - h - VALUE_H, width, VALUE_H), Qt::AlignCenter, 34, Qt::white, equinoxKmPerLiter(day.km_l, ""));
  }
}
