#include "hal/button.h"

#include <Arduino.h>

#include "board_config.h"

namespace jensen {

static_assert(board::kButtonVeryLongPressMillis <= ButtonTiming{}.veryLongPressMillis,
              "lengthen the consent guard in hand_controller.cpp with this");

void Button::begin(int pin) {
    pin_ = pin;
    pinMode(pin_, INPUT_PULLUP);

    ButtonTiming timing;
    timing.debounceMillis = board::kButtonDebounceMillis;
    timing.doubleClickMillis = board::kButtonDoubleClickMillis;
    timing.longPressMillis = board::kButtonLongPressMillis;
    timing.veryLongPressMillis = board::kButtonVeryLongPressMillis;
    gestures_.configure(timing);
    gestures_.reset(millis());
}

ButtonEvent Button::poll(uint32_t nowMillis) {
    if (pin_ < 0) return ButtonEvent::None;
    return gestures_.update(digitalRead(pin_) == LOW, nowMillis);
}

}
