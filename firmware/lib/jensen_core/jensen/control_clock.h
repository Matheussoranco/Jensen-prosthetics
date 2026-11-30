// Jensen Hand — fixed-rate schedule for the control tick.
//
// Here rather than in the sketch so the host tests can drive it with a fake
// microsecond counter.
#pragma once

#include <cstdint>

namespace jensen {

/// Decides when a control tick is due, from a free-running microsecond counter.
///
/// Two stamps, because they answer different questions. The schedule says when
/// the next tick is due and stays phase-locked; `dt` is measured from when the
/// previous tick actually ran. Measuring `dt` from the schedule counts any lag
/// again on every catch-up tick, so everything integrating it runs fast.
///
/// The counter wraps every ~71 minutes; unsigned subtraction handles the wrap,
/// which a naive `now > last + period` comparison would not.
class ControlClock {
public:
    explicit ControlClock(uint32_t periodMicros) : period_(periodMicros) {}

    void start(uint32_t nowMicros) {
        scheduled_ = nowMicros;
        ran_ = nowMicros;
    }

    /// True when a tick is due; `dtSeconds` is then the time since the previous
    /// one. After a stall, a catch-up tick can report much less than a period.
    bool tick(uint32_t nowMicros, float& dtSeconds) {
        if (nowMicros - scheduled_ < period_) return false;
        // Advance by the nominal period, not to `now`: stamping `last = now`
        // accumulates the scheduling jitter of every tick as drift, so the
        // 100 Hz loop slowly wanders. Catch-up keeps the phase; if we are
        // more than a few periods behind (long stall), resync to `now`
        // rather than executing a burst of back-to-back ticks.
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

}  // namespace jensen
