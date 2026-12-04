#include "hal/servo_bus.h"

#include <Arduino.h>
#include <Wire.h>

#include "board_config.h"
#include "jensen/pca9685.h"

namespace jensen {

namespace {
/// PCA9685 "full off" is bit 12 of the OFF register, which suppresses the
/// pulse entirely rather than emitting a zero-width one.
constexpr uint16_t kFullOff = 4096;
/// Never a pulse width, so the next write() of any value reaches the chip.
constexpr uint16_t kUnknown = 0xFFFF;
/// Control ticks a channel may refuse its write before the bus is given up on.
constexpr uint8_t kMaxFailedWrites = 3;

constexpr uint8_t kPrescale =
    pca9685Prescale(board::kPca9685OscillatorHz, board::kServoFrequencyHz);
}  // namespace

bool ServoBus::begin() {
    pinMode(board::kPinServoRailEnable, OUTPUT);
    pinMode(board::kPinServoOutputEnable, OUTPUT);
    // Assert safe torque off *before* the bus comes up, so a PCA9685 holding
    // stale registers from a watchdog reset cannot twitch the hand.
    setRailEnabled(false);
    setOutputEnabled(false);

    Wire.begin(board::kPinI2cSda, board::kPinI2cScl, board::kI2cFrequencyHz);

    healthy_ = false;
    configured_ = false;
    resetPending_ = false;
    outagePending_ = false;
    for (uint8_t& count : failedWrites_) count = 0;

    driver_ = Adafruit_PWMServoDriver(board::kPca9685Address, Wire);
    if (!driver_.begin()) return false;

    healthy_ = configure();
    return healthy_;
}

bool ServoBus::poll() {
    bool holds = false;
    // An outage costs the wearer a deliberate resume, so one corrupted
    // transaction is not enough: read again before declaring it.
    if (!readConfiguration(holds) && !readConfiguration(holds)) {
        markUnhealthy();  // off the bus: nothing is known about its state
        return false;
    }

    // A reset is persistent, a corrupted read is not: look twice before
    // leaving the wearer without a hand.
    if (configured_ && !holds && !readConfiguration(holds)) {
        markUnhealthy();
        return false;
    }

    if (configured_ && holds) {
        if (!healthy_) {
            // Writes made while the bus was away may never have arrived.
            for (uint16_t& value : lastMicros_) value = kUnknown;
        }
        healthy_ = true;
        return true;
    }

    if (configured_) {
        // The chip has forgotten what it was told, so it was reset.
        configured_ = false;
        resetPending_ = true;
    }

    // Never write to an unconfigured chip with torque available.
    setOutputEnabled(false);
    setRailEnabled(false);
    healthy_ = configure();
    return healthy_;
}

bool ServoBus::takeReset() {
    const bool pending = resetPending_;
    resetPending_ = false;
    return pending;
}

bool ServoBus::readRegister(uint8_t reg, uint8_t& value) {
    Wire.beginTransmission(board::kPca9685Address);
    Wire.write(reg);
    if (Wire.endTransmission() != 0) return false;
    if (Wire.requestFrom(board::kPca9685Address, static_cast<uint8_t>(1)) != 1) return false;
    value = static_cast<uint8_t>(Wire.read());
    return true;
}

bool ServoBus::readConfiguration(bool& holds) {
    uint8_t mode1 = 0;
    uint8_t prescale = 0;
    if (!readRegister(kPca9685RegMode1, mode1) || !readRegister(kPca9685RegPrescale, prescale)) {
        return false;
    }
    holds = pca9685Configured(mode1, prescale, kPrescale);
    return true;
}

bool ServoBus::configure() {
    // reset() wakes the chip. It must come first: setPWMFreq() restores the
    // MODE1 it found, so on a freshly powered, sleeping PCA9685 it would leave
    // the chip asleep.
    driver_.reset();
    driver_.setOscillatorFrequency(board::kPca9685OscillatorHz);
    driver_.setPWMFreq(board::kServoFrequencyHz);

    bool allChannelsOff = true;
    for (uint8_t channel = 0; channel < 16; ++channel) {
        if (driver_.setPWM(channel, 0, kFullOff) != 0) allChannelsOff = false;
    }

    // MODE1 and PRE_SCALE do not tell us whether the output writes succeeded.
    // Keep the bus unconfigured so the next poll retries with torque off.
    bool holds = false;
    configured_ = allChannelsOff && readConfiguration(holds) && holds;
    if (configured_) {
        for (uint16_t& value : lastMicros_) value = 0;
    }
    return configured_;
}

void ServoBus::setRailEnabled(bool enabled) {
    railEnabled_ = enabled;
    digitalWrite(board::kPinServoRailEnable, enabled ? HIGH : LOW);
}

void ServoBus::setOutputEnabled(bool enabled) {
    outputEnabled_ = enabled;
    // /OE is active low.
    digitalWrite(board::kPinServoOutputEnable, enabled ? LOW : HIGH);
}

void ServoBus::write(uint8_t channel, uint16_t microseconds) {
    if (channel >= 16 || !healthy_) return;
    if (microseconds == lastMicros_[channel]) return;

    // Not the library's writeMicroseconds(): it reads PRE_SCALE on every call,
    // and a failed read turns into a pulse of about half the width asked for.
    // kPrescale is the value poll() verifies on the chip.
    const uint16_t off =
        microseconds == 0
            ? kFullOff
            : pca9685PulseCounts(microseconds, board::kPca9685OscillatorHz, kPrescale);

    // A write the chip did not take must be sent again on the next call.
    if (driver_.setPWM(channel, 0, off) == 0) {
        lastMicros_[channel] = microseconds;
        failedWrites_[channel] = 0;
        return;
    }
    lastMicros_[channel] = kUnknown;
    // A channel that keeps refusing cannot be commanded: stop trusting the bus.
    // Torque is removed through /OE and the rail, which do not depend on I2C.
    if (++failedWrites_[channel] >= kMaxFailedWrites) {
        failedWrites_[channel] = 0;
        markUnhealthy();
    }
}

void ServoBus::markUnhealthy() {
    if (healthy_) outagePending_ = true;
    healthy_ = false;
}

bool ServoBus::takeOutage() {
    const bool pending = outagePending_;
    outagePending_ = false;
    return pending;
}

void ServoBus::releaseAll() {
    for (uint8_t channel = 0; channel < 16; ++channel) write(channel, 0);
    setOutputEnabled(false);
    setRailEnabled(false);
}

}  // namespace jensen
