#pragma once

#include <QPoint>
#include <QString>
#include <QStringList>
#include <QWidget>

#include "common/params.h"
#include "frogpilot/ui/qt/widgets/equinox_trip_stats.h"

// frogpilotCarState.equinoxDpfRegenLeft as text, here and in the HUD's filter box
inline QString equinoxDpfLeft(int minutes) {
  if (minutes < 0) return "DPF 재생 중";   // on since before it was first seen
  return minutes > 0 ? QString("약 %1분 남음").arg(minutes) : QString("곧 끝남");
}

// Equinox custom: this drive's times, distance, fuel economy, fuel cost, fuel cut and braking beside this week's and this month's, at the
// bottom in place of the HUD's turn-info box, road name and map while the car is in P, and for 30 s after the ignition goes
// off (the car is usually switched off within ten seconds of P). Gone at once in any
// other gear, under an alert, or with a tap until the next P. The totals are
// frogpilotCarState.equinoxTrip* (frogpilot/controls/lib/equinox_trip.py).
class EquinoxTripSummary : public QWidget {
public:
  EquinoxTripSummary(QWidget *parent, QWidget *sidebar);

  struct Trip {
    int total_s = 0;        // since the ignition came on
    float moving_s = 0.0f;
    float distance_m = 0.0f;
    float fuel_l = 0.0f;    // 0 unknown
    float fuel_cut_s = 0.0f;  // moving without fuel, part of moving_s
    int brakes = 0;           // times the driver pressed the brake
    float dpf_s = 0.0f;     // filter regeneration, 0 none
    bool dpf_on = false;    // and still going
    int dpf_left = -1;      // about so many more minutes, as equinoxDpfRegenLeft
  };
  static QStringList valuesOf(const Trip &trip, int won_per_liter);   // the last row, DPF, only after a regeneration
  static QStringList valuesOf(const EquinoxTripTotals::Period &period);        // the same rows, with DPF

  // Between this and EquinoxHud, which leaves out what stood here while this is up
  static bool onScreen() { return on_screen_; }
  static void setBottomCentre(const QPoint &global) { bottom_centre_ = global; }

protected:
  void mousePressEvent(QMouseEvent *event) override;
  void paintEvent(QPaintEvent *event) override;

private:
  void updateState();
  void present();
  int rowHeight() const;    // lower while the memories' lines or the filter's notice stand below the rows
  int noticeHeight() const { return trip_.dpf_on ? NOTICE_H : 0; }

  static constexpr int NOTICE_H = 68;   // leave the engine on: the filter regenerates

  static bool on_screen_;
  static QPoint bottom_centre_;   // global, null until the HUD has been drawn

  QWidget *sidebar_;
  Params params_;

  Trip trip_;
  EquinoxTripTotals totals_;
  EquinoxAutoSwitch auto_;
  QStringList values_, week_, month_;
  int won_per_liter_ = 0;
  bool was_started_ = false;
  bool equinox_ = false;
  bool parked_ = false;
  bool dismissed_ = false;
  double park_since_ = 0.0;
  double off_since_ = -1.0;
  double totals_read_ = 0.0;
};
