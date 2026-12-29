#pragma once

// Equinox custom: what the turn memory (equinox_turn_memory.py) is doing at the corner ahead, for the pin on top of
// the CEM box (FrogPilotAnnotatedCameraWidget::paintEquinoxTurnMemory). Shown only; nothing here reaches the steering.
enum class EquinoxTurnPinState {
  None,      // not a corner it knows
  Log,       // knows it but starts nothing: Log Only, or the car is not steering its turns
  Blinker,   // would start the turn, the driver's blinker is not on
  Near,      // on the way to it
  Turning,   // the turn has started
};

struct EquinoxTurnPinInput {
  int mode = 0;           // EquinoxTurnMemory: 0 off, 1 log only, 2 on
  bool can_start = false; // steering is on and navigation turns are steered
  int side = 0;           // xTurnInfo, equinoxTurnLatched: 1 left, 2 right
  float dist = 0.0f;      // turnMemoryDist: metres to where the turn begins, 0 unknown corner, below 0 past it
  bool blinker_left = false;
  bool blinker_right = false;
  int latched = 0;        // equinoxTurnLatched
};

inline EquinoxTurnPinState equinoxTurnPinState(const EquinoxTurnPinInput &in) {
  if (in.mode <= 0 || (in.side != 1 && in.side != 2) || in.dist == 0.0f) return EquinoxTurnPinState::None;
  const bool acts = in.mode == 2 && in.can_start;
  if (acts && in.latched == in.side) return EquinoxTurnPinState::Turning;
  if (in.dist < 0.0f) return EquinoxTurnPinState::None;
  if (!acts) return EquinoxTurnPinState::Log;
  // The hazards are no turn signal
  const bool blinker = in.side == 1 ? in.blinker_left && !in.blinker_right : in.blinker_right && !in.blinker_left;
  return blinker ? EquinoxTurnPinState::Near : EquinoxTurnPinState::Blinker;
}
