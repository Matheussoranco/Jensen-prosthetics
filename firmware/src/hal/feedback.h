#pragma once

#include <cstdint>

#include "jensen/hand_state.h"

namespace jensen {

class Haptics {
public:
    void begin(int pin, uint8_t ledcChannel);

    void setEnabled(bool enabled);
    bool enabled() const { return enabled_; }

    void play(HapticCue cue);

    void update(uint32_t nowMillis);

    bool busy() const { return step_ < stepCount_; }

private:
    void writeIntensity(uint8_t percent);

    int pin_ = -1;
    uint8_t channel_ = 0;
    bool enabled_ = true;

    struct Step {
        uint16_t millis;
        uint8_t intensity;
    };
    static constexpr uint8_t kMaxSteps = 8;
    Step steps_[kMaxSteps] = {};
    uint8_t stepCount_ = 0;
    uint8_t step_ = 0;
    uint32_t stepStartedMillis_ = 0;
};

class StatusLed {
public:
    void begin(int pin, uint8_t ledcChannel);

    void set(LedPattern pattern);
    LedPattern pattern() const { return pattern_; }

    void update(uint32_t nowMillis);

private:
    void writeBrightness(uint8_t percent);

    int pin_ = -1;
    uint8_t channel_ = 0;
    LedPattern pattern_ = LedPattern::Off;
    uint32_t patternStartedMillis_ = 0;
};

}
