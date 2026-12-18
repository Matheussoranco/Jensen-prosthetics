#pragma once

#include <cstdint>

#include "jensen/modes.h"

namespace jensen {

struct ButtonTiming {
    uint32_t debounceMillis = 25;
    uint32_t doubleClickMillis = 350;
    uint32_t longPressMillis = 1200;
    uint32_t veryLongPressMillis = 4000;
};

class ButtonGestures {
public:
    void configure(const ButtonTiming& timing);
    const ButtonTiming& timing() const { return timing_; }

    void reset(uint32_t nowMillis);

    ButtonEvent update(bool pressedRaw, uint32_t nowMillis);

    bool pressed() const { return debounced_; }

    bool confirmedUp() const { return confirmedUp_; }

private:
    ButtonTiming timing_{};

    bool raw_ = false;
    bool debounced_ = false;
    bool confirmedUp_ = false;
    uint32_t lastEdgeMillis_ = 0;

    uint32_t pressStartMillis_ = 0;
    bool holdConsumed_ = false;
    bool longFired_ = false;
    bool veryLongFired_ = false;

    bool clickPending_ = false;
    uint32_t clickPendingSinceMillis_ = 0;
};

}
