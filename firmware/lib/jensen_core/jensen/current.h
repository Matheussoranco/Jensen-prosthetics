#pragma once

#include <cstdint>

#include "jensen/digit.h"

namespace jensen {

struct MotorCurrentConfig {
    uint8_t presentMask = 0;
    float tripAmps = 2.2f;
    float clearAmps = 0.45f;
    float tripSeconds = 0.25f;
    float clearSeconds = 1.0f;
    float stallDutyThreshold = 0.85f;
    float stallTimeThreshold = 1.0f;
};

/**
 * MotorCurrentGuard provides two complementary stall detection mechanisms:
 *
 * 1. Current-based detection (preferred): Requires hardware current sensing
 *    (ACS712 or similar on kPinMotorCurrent). When presentMask has the bit set
 *    for a digit, update() is called with measured amps and the guard triggers
 *    on sustained overcurrent (tripAmps for tripSeconds).
 *
 * 2. Duty-cycle watchdog (fallback): Used when no current sensor is present.
 *    If the servo PWM duty cycle exceeds stallDutyThreshold (default 85%)
 *    continuously for stallTimeThreshold seconds (default 1.0s), the guard
 *    treats this as a stall. This is a heuristic — a servo holding against a
 *    hard stop at high duty will be detected, but a servo under moderate load
 *    may not. It does NOT measure temperature or actual current.
 *
 * LIMITATION: The reference hardware (Jensen forearm board v1) does not populate
 * the current-sense amplifiers. All seven kPinMotorCurrent entries in
 * board_config.h are -1. Without current sensing, stall detection relies
 * entirely on the duty-cycle watchdog, which cannot distinguish a stalled servo
 * from one legitimately holding high torque. Thermal protection is therefore
 * approximate: a servo stalled at 90% duty for >1s will be flagged and its
 * output disabled, but a servo at 70% duty indefinitely will not. For true
 * thermal protection, populate the current-sense hardware and set presentMask.
 */
class MotorCurrentGuard {
public:
    void configure(const MotorCurrentConfig& config, bool present);
    void reset();
    void update(float amps, bool energised, float dt);
    void updateDuty(float dutyCycle, bool energised, float dt);

    float amps() const { return amps_; }
    bool present() const { return present_; }
    bool stalled() const { return stalled_; }
    float highCurrentSeconds() const { return highTimer_; }
    uint32_t stallCount() const { return stallCount_; }

private:
    MotorCurrentConfig config_{};
    bool present_ = false;
    bool stalled_ = false;
    float amps_ = 0.0f;
    float highTimer_ = 0.0f;
    float clearTimer_ = 0.0f;
    float dutyTimer_ = 0.0f;
    uint32_t stallCount_ = 0;
};

}
