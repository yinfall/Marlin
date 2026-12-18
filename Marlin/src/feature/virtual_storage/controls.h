// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdint.h>

namespace VirtualStorage {
  enum class ResumeAction : uint8_t { Ignore, ConfirmPark, QueueM24 };

  // Don't acknowledge a filament change or another unrelated user prompt.
  constexpr ResumeAction resume_action(const bool parking, const bool waiting) {
    return parking && waiting ? ResumeAction::ConfirmPark
         : parking || waiting ? ResumeAction::Ignore : ResumeAction::QueueM24;
  }

  class Encoder {
    uint8_t previous = 0xFF;
    int8_t movement = 0;
    uint32_t changed = 0, press_time = 0;
    bool down = false, stable = false, long_fired = false;

  public:
    int8_t steps = 0;
    bool clicked = false;
    bool long_pressed = false;

    void clear() { steps = 0; clicked = false; long_pressed = false; }

    void sample(const uint32_t now, const uint8_t current, const bool pressed, const int8_t pulses) {
      static constexpr int8_t transitions[] = { 0,1,-1,0, -1,0,0,1, 1,0,0,-1, 0,-1,1,0 };
      if (previous != 0xFF) {
        if ((previous ^ current) == 3) movement = 0; // Missed edge, discard the partial detent
        else movement += transitions[previous * 4 + current];
      }
      previous = current;
      if (movement >= pulses || movement <= -pulses) {
        if (movement > 0 && steps < 32) ++steps;
        if (movement < 0 && steps > -32) --steps;
        movement = 0;
      }
      if (pressed != down) { down = pressed; changed = now; }
      if (down != stable && now - changed >= 30) {
        stable = down;
        if (stable) {
          press_time = now;
          long_fired = false;
        }
        else if (!long_fired) {
          clicked = true;
        }
      }
      if (stable && !long_fired && now - press_time >= 650) {
        long_fired = true;
        long_pressed = true;
      }
    }
  };
}
