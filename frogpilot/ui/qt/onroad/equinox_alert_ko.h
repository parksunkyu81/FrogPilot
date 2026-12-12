#pragma once

#include <QString>

// Equinox custom: Korean text for the driving alerts. events.py writes them in English, and neither
// openpilot nor FrogPilot passes them through the UI's translations. Only the text on the screen
// changes: the messages, logs and everything that reads them keep the English original. Returns the
// text unchanged when the UI language is not Korean or the text has no entry.
QString equinoxAlertText(const QString &text);
