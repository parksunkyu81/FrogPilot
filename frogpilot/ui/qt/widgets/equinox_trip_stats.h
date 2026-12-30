#pragma once

#include <QDateTime>
#include <QFrame>
#include <QJsonObject>
#include <QStringList>
#include <QVector>

// Equinox custom: this week's and this month's drives, as frogpilot/controls/lib/equinox_trip_history.py adds them up in
// /data/log/equinox/trip_totals.json. For the trip summary in P (equinox_trip_summary.cc) and the home screen below.
struct EquinoxTripTotals {
  struct Period {
    int drives = 0;
    float total_s = 0.0f, moving_s = 0.0f, distance_m = 0.0f, dpf_s = 0.0f;
    // Negative: unknown
    float km_l = -1.0f, won = -1.0f, cut_pct = -1.0f, brakes_10km = -1.0f;
  };
  struct Day {
    int day = 0;          // of the month
    float km_l = -1.0f;   // negative without a drive
  };

  Period week, last_week, month;
  QVector<Day> days;      // the last seven, today at the end

  bool refresh();         // reads the file if it is another one than before: true

private:
  QDateTime read_;
};

// What the two memories with the setting Auto are doing, as frogpilot/controls/lib/equinox_auto_switch.py words it in
// /data/log/equinox/auto_switch.json. For the trip summary in P
struct EquinoxAutoSwitch {
  struct Line {
    QString name, text, state;   // state: log, on or ended
  };
  QVector<Line> lines;

  bool refresh();         // reads the file if it is another one than before: true

private:
  QDateTime read_;
};

QString equinoxKmPerLiter(float km_l, const QString &unit = " km/L");
QString equinoxWon(float won);
QString equinoxPercent(float pct);
QString equinoxTimes(float times);

// On the left of the home screen, in place of comma's drive statistics and FrogPilot's summary of the last drive
class EquinoxTripStats : public QFrame {
public:
  explicit EquinoxTripStats(QWidget *parent = nullptr);

protected:
  void paintEvent(QPaintEvent *event) override;
  void showEvent(QShowEvent *event) override;

private:
  EquinoxTripTotals totals_;
};
