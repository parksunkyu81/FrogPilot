#pragma once

#include <QColor>

// EquinoxSteerGaugesBackground: the torque bar card's colors, in the param's
// order. The setting's swatches and the driving screen both use this list; the
// names are in visual_settings.cc. The first is the wheel card's black. The
// others are more opaque so the white road name stays readable over a bright road.
static const QColor EQUINOX_CARD_COLORS[] = {
  QColor(0, 0, 0, 166),       // black
  QColor(45, 49, 54, 191),    // charcoal
  QColor(72, 77, 84, 204),    // gray
  QColor(105, 110, 117, 204), // light gray
  QColor(20, 38, 82, 204),    // navy
  QColor(24, 72, 120, 204),   // blue
  QColor(18, 66, 46, 204),    // green
  QColor(74, 50, 32, 204),    // brown
};
static constexpr int EQUINOX_CARD_COLOR_COUNT = sizeof(EQUINOX_CARD_COLORS) / sizeof(EQUINOX_CARD_COLORS[0]);
static constexpr int EQUINOX_CARD_COLOR_DEFAULT = 1;
