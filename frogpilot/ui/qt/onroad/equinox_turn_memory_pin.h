#pragma once

// Equinox custom: what the turn memory (equinox_turn_memory.py) is doing at the corner ahead, for the pin on top of
// the CEM box (FrogPilotAnnotatedCameraWidget::paintEquinoxTurnMemory). Shown only; nothing here reaches the steering.
// In the order of a turn.
enum class EquinoxTurnPinState {
  None,      // not a corner it knows
  Log,       // knows it but starts nothing: Log Only, or the car is not steering its turns
  Blinker,   // would start the turn, the driver's blinker is not on
  Near,      // on the way to it
  Turning,   // the turn is being made
};

struct EquinoxTurnPinInput {
  int mode = 0;           // EquinoxTurnMemory: 0 off, 1 log only, 2 on
  bool can_start = false; // steering is on and navigation turns are steered
  int side = 0;           // xTurnInfo or, without a navigation turn, the memory's own; equinoxTurnLatched: 1 left, 2 right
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

// What is on the screen. The signals alone are too quick to read: on 2026-12-29 the pin went out 1.2 s into a turn of 9 s, or 0.5 s
// before one of 7 s began, as the navigation goes on to the next instruction, and single frames without the place made it blink.
// So once a corner is shown, it stays through the whole turn and a little longer.
class EquinoxTurnPinHold {
public:
  static constexpr double LINGER_S = 3.0;     // after the last signal, or the end of the turn
  static constexpr double STATE_MIN_S = 2.0;  // no colour goes back sooner; on toward the turn it changes at once
  static constexpr double DIST_MIN_S = 1.0;   // nor a number
  static constexpr float DONE_M = 10.0f;      // a corner this close after its turn is the one just made

  EquinoxTurnPinState state = EquinoxTurnPinState::None;
  int side = 0;
  int dist = 0;   // metres to where the turn begins, in steps of 10

  void update(const EquinoxTurnPinInput &in, double now) {
    if (in.mode <= 0) {
      *this = EquinoxTurnPinHold();
      return;
    }

    EquinoxTurnPinState next = equinoxTurnPinState(in);
    int next_side = in.side;
    if (turned_ && next_side == side && next != EquinoxTurnPinState::Turning && in.dist < DONE_M) {
      next = EquinoxTurnPinState::None;
    } else if (state == EquinoxTurnPinState::None) {
      turned_ = false;
    }
    // The place is gone, the turn is not: the side is the one shown
    if (state != EquinoxTurnPinState::None && in.mode == 2 && in.can_start && in.latched == side) {
      next = EquinoxTurnPinState::Turning;
      next_side = side;
    }

    if (next == EquinoxTurnPinState::None) {
      if (now - seen_ >= LINGER_S) {
        state = EquinoxTurnPinState::None;   // side and turned_ are kept: the corner just made does not come back
      } else if (state == EquinoxTurnPinState::Blinker && (side == 1 ? in.blinker_left : in.blinker_right)) {
        state = EquinoxTurnPinState::Near;
      }
      return;
    }

    const bool other = state == EquinoxTurnPinState::None || next_side != side;
    seen_ = now;
    if (other || (next != state && (next > state || now - state_t_ >= STATE_MIN_S))) {
      state = next;
      side = next_side;
      state_t_ = now;
      turned_ = next == EquinoxTurnPinState::Turning;
    }
    if (in.dist > 0.0f && (other || now - dist_t_ >= DIST_MIN_S)) {
      const int rounded = in.dist < 15.0f ? 10 : 10 * static_cast<int>(in.dist / 10.0f + 0.5f);
      if (other || rounded != dist) {
        dist = rounded;
        dist_t_ = now;
      }
    }
  }

private:
  double seen_ = -1e9;     // the last signal
  double state_t_ = -1e9;  // when the state and the number were last changed
  double dist_t_ = -1e9;
  bool turned_ = false;    // the state shown is, or was last, the turn at this corner
};
