#pragma once

#include "frogpilot/ui/qt/offroad/frogpilot_settings.h"
#include "frogpilot/ui/qt/onroad/equinox_card_colors.h"

// Equinox custom: a row of round color swatches (EQUINOX_CARD_COLORS), the one
// in use ringed in white with its name beside the row. Saves like any ButtonParamControl.
class EquinoxColorControl : public ButtonParamControl {
public:
  EquinoxColorControl(const QString &param, const QString &title, const QString &desc, const QString &icon, const std::vector<QString> &names)
      : ButtonParamControl(param, title, desc, icon, std::vector<QString>(EQUINOX_CARD_COLOR_COUNT), 0), names(names) {
    for (int i = 0; i < EQUINOX_CARD_COLOR_COUNT; i++) {
      QAbstractButton *swatch = button_group->button(i);
      // 90 px across; a stylesheet's width and height leave the border out
      swatch->setStyleSheet(QString(
        "QPushButton { min-width: 82px; max-width: 82px; min-height: 82px; max-height: 82px; padding: 0; border-radius: 45px; border: 4px solid #6a6a6a; background-color: %1; }"
        "QPushButton:checked { min-width: 70px; max-width: 70px; min-height: 70px; max-height: 70px; border: 10px solid #ffffff; }").arg(EQUINOX_CARD_COLORS[i].name()));
    }
    QObject::connect(this, &MultiButtonControl::buttonClicked, [this](int) { showName(); });
    showName();
  }

  void showEvent(QShowEvent *event) override {
    ButtonParamControl::showEvent(event);
    showName();
  }

private:
  void showName() { setValue(names.at(button_group->checkedId())); }

  std::vector<QString> names;
};

class FrogPilotVisualsPanel : public FrogPilotListWidget {
  Q_OBJECT

public:
  explicit FrogPilotVisualsPanel(FrogPilotSettingsWindow *parent, bool forceOpen = false);

signals:
  void openSubPanel();

protected:
  void showEvent(QShowEvent *event) override;

private:
  void updateMetric(bool metric, bool bootRun);
  void updateToggles();

  bool forceOpenDescriptions = false;

  std::map<QString, AbstractControl*> toggles;

  QSet<QString> advancedCustomOnroadUIKeys = {"HideAlerts", "HideLeadMarker", "HideMaxSpeed", "HideSpeed", "HideSpeedLimit", "WheelSpeed"};
  QSet<QString> customOnroadUIKeys = {"AccelerationPath", "AdjacentPath", "BlindSpotPath", "Compass", "EquinoxSteerGauges", "EquinoxSteerGaugesBackground", "OnroadDistanceButton", "PedalsOnUI", "RotatingWheel"};
  QSet<QString> longitudinalKeys = {"AccelerationPath", "HideLeadMarker", "OnroadDistanceButton", "PedalsOnUI"};
  QSet<QString> modelUIKeys = {"DynamicPathWidth", "LaneLinesWidth", "PathEdgeWidth", "PathWidth", "RoadEdgesWidth"};
  QSet<QString> navigationUIKeys = {"RoadNameUI", "ShowSpeedLimits", "SLCMapboxFiller", "UseVienna"};
  QSet<QString> qualityOfLifeKeys = {"CameraView", "DriverCamera", "StoppedTimer"};

  QSet<QString> parentKeys;

  FrogPilotSettingsWindow *parent;

  Params params;
};
