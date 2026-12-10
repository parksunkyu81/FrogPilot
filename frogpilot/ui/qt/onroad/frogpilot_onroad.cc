#include "frogpilot/ui/qt/onroad/frogpilot_onroad.h"

FrogPilotOnroadWindow::FrogPilotOnroadWindow(QWidget *parent) : QWidget(parent) {
  QObject::connect(uiState(), &UIState::offroadTransition, this, &FrogPilotOnroadWindow::resetFPSStats);
}

void FrogPilotOnroadWindow::resetFPSStats() {
  avgFPS = 0.0f;
  maxFPS = 0.0f;
  minFPS = 99.9f;
}

void FrogPilotOnroadWindow::resizeEvent(QResizeEvent *event) {
  rect = QWidget::rect();
  marginRegion = QRegion(rect) - QRegion(rect.marginsRemoved(QMargins(UI_BORDER_SIZE, UI_BORDER_SIZE, UI_BORDER_SIZE, UI_BORDER_SIZE)));
}

void FrogPilotOnroadWindow::updateState(const UIState &s, const FrogPilotUIState &fs) {
  const QJsonObject &frogpilot_toggles = fs.frogpilot_scene.frogpilot_toggles;

  const SubMaster &sm = *(s.sm);
  const SubMaster &fpsm = *(fs.sm);

  const cereal::CarState::Reader &carState = sm["carState"].getCarState();
  const cereal::CarControl::Reader &carControl = fpsm["carControl"].getCarControl();

  bool blindspotLeft = carState.getLeftBlindspot();
  bool blindspotRight = carState.getRightBlindspot();
  bool blinkerLeft = carState.getLeftBlinker();
  bool blinkerRight = carState.getRightBlinker();
  bool wasShown = showBlindspot || showEquinoxBlink || showFPS || showSignal || showSteering;
  // Equinox custom: with the 0.8.14 HUD the blinker blinks on the border's side in its lane-change
  // stage colour (0.8.14 OnroadWindow); FrogPilot's blinker and blind spot borders stay off.
  const bool equinoxHud = frogpilot_toggles.value(QLatin1String("equinox_hud")).toBool();
  showEquinoxBlink = equinoxHud && equinoxBlink.side != 0;

  torque = -carControl.getActuators().getTorque();

  showBlindspot = (blindspotLeft || blindspotRight) && frogpilot_toggles.value(QLatin1String("blind_spot_metrics")).toBool() && !equinoxHud;
  showFPS = frogpilot_toggles.value(QLatin1String("show_fps")).toBool();
  showSignal = (blinkerLeft || blinkerRight) && frogpilot_toggles.value(QLatin1String("signal_metrics")).toBool() && !equinoxHud;
  // Equinox custom: the HUD's 조향 신호 tile shows the steering torque instead
  showSteering = frogpilot_toggles.value(QLatin1String("steering_metrics")).toBool() && !equinoxHud;

  if (showSteering) {
    float absTorque = std::abs(torque);
    smoothedSteer = 0.25f * absTorque + 0.75f * smoothedSteer;
    if (std::abs(smoothedSteer - absTorque) < 0.01f) {
      smoothedSteer = absTorque;
    }
  }

  if (showBlindspot || showSignal) {
    if (!flickerTimer.isValid()) {
      flickerTimer.start();
    }

    int interval = showBlindspot ? 250 : 500;
    bool flickerActive = (flickerTimer.elapsed() / interval) % 2 == 1;

    std::function<QColor(bool, bool)> getBorderColor = [&](bool blindspot, bool blinker) {
      if (blinker && showSignal) {
        if (blindspot) {
          return flickerActive ? bg_colors[STATUS_TRAFFIC_MODE_ENABLED] : bg_colors[STATUS_CEM_DISABLED];
        } else {
          return flickerActive ? bg_colors[STATUS_CEM_DISABLED] : bg;
        }
      } else if (blindspot && showBlindspot) {
        return bg_colors[STATUS_TRAFFIC_MODE_ENABLED];
      } else {
        return bg;
      }
    };

    leftBorderColor = getBorderColor(blindspotLeft, blinkerLeft);
    rightBorderColor = getBorderColor(blindspotRight, blinkerRight);
  } else {
    flickerTimer.invalidate();
  }

  if (showFPS && fps > 0.0f) {
    if (avgFPS == 0.0f) {
      avgFPS = fps;
    }

    constexpr float alpha = 1.0f / (UI_FREQ * 60.0f);
    avgFPS = alpha * fps + (1.0f - alpha) * avgFPS;

    minFPS = std::min(minFPS, fps);
    maxFPS = std::max(maxFPS, fps);

    fpsDisplayString = tr("FPS: %1 | Min: %2 | Max: %3 | Avg: %4")
                          .arg(qRound(fps))
                          .arg(qRound(minFPS))
                          .arg(qRound(maxFPS))
                          .arg(qRound(avgFPS));
  }

  if (showBlindspot || showEquinoxBlink || showFPS || showSignal || showSteering || wasShown) {
    update();
  }
}

void FrogPilotOnroadWindow::paintEvent(QPaintEvent *event) {
  if (!showSteering && !showBlindspot && !showEquinoxBlink && !showSignal && !showFPS) {
    return;
  }

  QPainter p(this);

  p.setClipRegion(marginRegion);
  p.setRenderHints(QPainter::Antialiasing | QPainter::TextAntialiasing);

  if (showBlindspot || showSignal) {
    paintTurnSignalBorder(p);
  }

  if (showSteering) {
    paintSteeringTorqueBorder(p);
  }

  if (showEquinoxBlink) {
    paintEquinoxBlinkBorder(p);
  }

  if (showFPS) {
    paintFPS(p);
  }
}

// Equinox custom: 0.8.14's 30 px blinker strip is FrogPilot's whole 30 px side border
void FrogPilotOnroadWindow::paintEquinoxBlinkBorder(QPainter &p) {
  if (!equinoxBlink.lit) {
    return;
  }

  const QColor color = equinoxLaneStageColor(equinoxBlink.stage);
  if (equinoxBlink.side & 1) {
    p.fillRect(QRect(rect.x(), rect.y(), UI_BORDER_SIZE, rect.height()), color);
  }
  if (equinoxBlink.side & 2) {
    p.fillRect(QRect(rect.x() + rect.width() - UI_BORDER_SIZE, rect.y(), UI_BORDER_SIZE, rect.height()), color);
  }
}

void FrogPilotOnroadWindow::paintFPS(QPainter &p) {
  p.save();

  p.setFont(InterFont(28, QFont::DemiBold));
  p.setPen(Qt::white);

  int xPos = (rect.width() - p.fontMetrics().horizontalAdvance(fpsDisplayString)) / 2;
  int yPos = rect.bottom() - 5;

  FrogPilotAnnotatedCameraWidget::drawOutlinedText(p, QPointF(xPos, yPos), fpsDisplayString);

  p.restore();
}

void FrogPilotOnroadWindow::paintSteeringTorqueBorder(QPainter &p) {
  p.save();

  QLinearGradient gradient(rect.topLeft(), rect.bottomLeft());
  gradient.setColorAt(0.0, bg_colors[STATUS_TRAFFIC_MODE_ENABLED]);
  gradient.setColorAt(0.25, bg_colors[STATUS_EXPERIMENTAL_MODE_ENABLED]);
  gradient.setColorAt(0.5, bg_colors[STATUS_CEM_DISABLED]);
  gradient.setColorAt(0.75, bg_colors[STATUS_ENGAGED]);

  int visibleHeight = rect.height() * smoothedSteer;
  int xPos = (torque < 0) ? rect.x() : (rect.x() + rect.width() - UI_BORDER_SIZE);
  int yPos = rect.y() + rect.height() - visibleHeight;

  p.fillRect(QRect(xPos, yPos, UI_BORDER_SIZE, visibleHeight), gradient);

  p.restore();
}

void FrogPilotOnroadWindow::paintTurnSignalBorder(QPainter &p) {
  p.save();

  p.fillRect(rect.x(), rect.y(), rect.width() / 2, rect.height(), leftBorderColor);
  p.fillRect(rect.x() + rect.width() / 2, rect.y(), rect.width() / 2, rect.height(), rightBorderColor);

  p.restore();
}
