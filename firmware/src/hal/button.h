#pragma once

#include <cstdint>

#include "jensen/button_gestures.h"
#include "jensen/modes.h"

namespace jensen {

class Button {
public:
    void begin(int pin);

    ButtonEvent poll(uint32_t nowMillis);

    bool pressed() const { return gestures_.pressed(); }
    bool confirmedUp() const { return gestures_.confirmedUp(); }

private:
    int pin_ = -1;
    ButtonGestures gestures_{};
};

}
