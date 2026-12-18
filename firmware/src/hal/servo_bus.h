#pragma once

#include <Adafruit_PWMServoDriver.h>

#include <cstdint>

namespace jensen {

class ServoBus {
public:
    bool begin();

    bool poll();

    bool healthy() const { return healthy_; }

    bool resetPending() const { return resetPending_; }
    bool takeReset();
    bool takeOutage();
    bool readyForDirectControl() const { return healthy_ && !resetPending_ && !outagePending_; }

    void setRailEnabled(bool enabled);
    void setOutputEnabled(bool enabled);
    bool railEnabled() const { return railEnabled_; }
    bool outputEnabled() const { return outputEnabled_; }

    void write(uint8_t channel, uint16_t microseconds);

    void releaseAll();

private:
    bool readRegister(uint8_t reg, uint8_t& value);
    bool readConfiguration(bool& holds);
    void markUnhealthy();
    bool configure();

    Adafruit_PWMServoDriver driver_{};
    bool healthy_ = false;
    bool configured_ = false;
    bool resetPending_ = false;
    bool railEnabled_ = false;
    bool outputEnabled_ = false;
    uint16_t lastMicros_[16] = {0};
    uint8_t failedWrites_[16] = {0};
    bool outagePending_ = false;
};

}
