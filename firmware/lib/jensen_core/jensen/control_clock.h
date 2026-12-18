#pragma once

#include <cstdint>

namespace jensen {

class ControlClock {
public:
    explicit ControlClock(uint32_t periodMicros) : period_(periodMicros) {}

    void start(uint32_t nowMicros) {
        scheduled_ = nowMicros;
        ran_ = nowMicros;
    }

    bool tick(uint32_t nowMicros, float& dtSeconds) {
        if (nowMicros - scheduled_ < period_) return false;
        scheduled_ += period_;
        if (nowMicros - scheduled_ >= 5 * period_) scheduled_ = nowMicros;
        dtSeconds = static_cast<float>(nowMicros - ran_) * 1e-6f;
        ran_ = nowMicros;
        return true;
    }

private:
    uint32_t period_;
    uint32_t scheduled_ = 0;
    uint32_t ran_ = 0;
};

}
