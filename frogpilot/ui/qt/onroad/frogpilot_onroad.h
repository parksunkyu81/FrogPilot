#pragma once

#include "selfdrive/ui/qt/onroad/annotated_camera.h"

class FrogPilotOnroadWindow : public QWidget {
  Q_OBJECT

public:
  explicit FrogPilotOnroadWindow(QWidget *parent = 0);

  void updateState(const UIState &s, const FrogPilotUIState &fs);

  float fps = 0.0f;

  QColor bg;

  EquinoxBlink equinoxBlink;  // Equinox custom: from FrogPilotAnnotatedCameraWidget, EquinoxHud on

private:
  void paintEvent(QPaintEvent *event) override;
  void paintEquinoxBlinkBorder(QPainter &p);
  void paintFPS(QPainter &p);
  void paintSteeringTorqueBorder(QPainter &p);
  void paintTurnSignalBorder(QPainter &p);
  void resetFPSStats();
  void resizeEvent(QResizeEvent *event) override;

  bool showBlindspot = false;
  bool showEquinoxBlink = false;
  bool showFPS = false;
  bool showSignal = false;
  bool showSteering = false;

  float avgFPS = 0.0f;
  float maxFPS = 0.0f;
  float minFPS = 99.9f;
  float smoothedSteer = 0.0f;
  float torque = 0.0f;

  QColor leftBorderColor;
  QColor rightBorderColor;

  QElapsedTimer flickerTimer;

  QRect rect;

  QRegion marginRegion;

  QString fpsDisplayString;
};
