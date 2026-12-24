#pragma once

#include <QJsonObject>
#include <QPainter>
#include <QPixmap>
#include <QRect>
#include <QString>

#include "frogpilot/ui/qt/onroad/equinox_hud_data.h"
#include "frogpilot/ui/qt/onroad/equinox_route_map.h"
#include "frogpilot/ui/qt/onroad/frogpilot_annotated_camera.h"

// Equinox custom: the 0.8.14 onroad HUD (EON fork, selfdrive/ui/qt/onroad.cc)
// drawn in place of FrogPilot's HudRenderer when the EquinoxHud toggle is on
// (docs/equinox/hud_port_design.md). Not a widget: AnnotatedCameraWidget calls
// updateState / draw from paintGL, like HudRenderer.
//
// Everything is drawn on the 0.8.14 HUD's own logical canvas, 1040 tall
// (the EON's 1080 less its 20 px borders), scaled down to the widget's height
// (comma 3: 1020, x0.981, so the canvas is 2141 wide). The 0.8.14 pixel
// constants therefore hold unchanged.
//
// U2: the left side (clock and info line, status tiles, speed panel, speed
// limit board, NDA badge, wheel) and the lead box. The CEM and CSC boxes stay
// FrogPilot's, placed right of the wheel (CSC on top of CEM) through
// equinoxCemPosition / equinoxCscPosition.
// U3: the right side (route map, turn-info box), the blinker's lane-change
// label and the blind zone glow. The blinker strip itself is FrogPilot's
// border (FrogPilotOnroadWindow, EquinoxBlink).
class EquinoxHud {
public:
  EquinoxHud();
  void updateState(const UIState &s, const FrogPilotUIState &fs, const QJsonObject &toggles);
  void draw(QPainter &p, const QRect &surface_rect);
  // ModelRenderer, in widget pixels: the 0.8.14 lead box around the lead at
  // vd (its rear on the road), px_per_m wide per metre at that distance.
  void drawLeadBox(QPainter &p, const QPointF &vd, float px_per_m, const QRect &surface_rect, bool primary) const;

  FrogPilotAnnotatedCameraWidget *frogpilot_nvg = nullptr;

private:
  enum class PedalIcon { Accel, Decel, Brake, Boost, EngineBrake, Hold, Park };

  void drawHeader(QPainter &p);
  void drawSpeed(QPainter &p);
  void drawSpeedLimit(QPainter &p);
  void drawBottomIcons(QPainter &p);
  void drawSteerGauges(QPainter &p);
  void drawSteerBar(QPainter &p, int cx, int cy, int w);
  void drawConfidenceBall(QPainter &p, int cx, int cy);
  void drawTurnSignalLabel(QPainter &p);
  void drawTurnInfo(QPainter &p);
  void drawRouteMap(QPainter &p);
  void drawBlindSpot(QPainter &p);
  QRect rightTurnBox() const;
  bool turnBoxCentred() const;
  QRect turnBox() const;
  bool turnInfoShown() const;
  QRect routeMapBox() const;
  void updatePedalIcon();
  bool deviceColumnShown() const;

  int width() const { return logical_w_; }
  int height() const { return LOGICAL_H; }

  static constexpr int LOGICAL_H = 1040;

  EquinoxHudData data_;
  const SubMaster *fpsm_ = nullptr;   // equinoxNavi for the route map
  RouteMapView route_map_;
  int logical_w_ = 2141;
  float scale_ = 1.0f;
  QPoint origin_;   // surface_rect.topLeft(), widget pixels

  // Lead box readout and colour, worked out in updateState
  QString lead_info_;
  int lead_danger_ = 0;
  int lead_shown_level_ = 0;
  double lead_hold_since_ = 0.0;

  // 페달 상태 icon: 가속 at once, 가속 -> 감속 after a hold
  PedalIcon pedal_state_ = PedalIcon::Decel;
  double pedal_low_since_ = -1.0;

  // Layout published by one draw step for the next (0.8.14 members of the same names)
  int speed_panel_top_ = 0;
  int speed_panel_right_ = 0;
  int speed_panel_bottom_ = 0;
  int nda_badge_top_ = 0;
  int speed_board_top_ = 0;
  int tile_anchor_top_ = 0;
  int cem_right_ = 0;

  // Torque bar and confidence ball, smoothed per paint
  float steer_shown_ = 0.0f;
  float lane_shown_ = 0.0f;
  float confidence_shown_ = 0.0f;

  QPixmap ic_wheel;
  QPixmap ic_nav_[7];   // xTurnInfo 1..7: turn left / right, fork left / right, rotary, tollgate, U-turn
};
