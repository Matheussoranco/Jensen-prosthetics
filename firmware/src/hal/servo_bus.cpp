#include "hal/servo_bus.h"

#include <Arduino.h>
#include <Wire.h>

#include "board_config.h"
#include "jensen/pca9685.h"

namespace jensen {

namespace {
constexpr uint16_t kFullOff = 4096;
constexpr uint16_t kUnknown = 0xFFFF;
constexpr uint8_t kMaxFailedWrites = 3;

constexpr uint8_t kPrescale =
    pca9685Prescale(board::kPca9685OscillatorHz, board::kServoFrequencyHz);
}

bool ServoBus::begin() {
    pinMode(board::kPinServoRailEnable, OUTPUT);
    pinMode(board::kPinServoOutputEnable, OUTPUT);
    setRailEnabled(false);
    setOutputEnabled(false);

    Wire.begin(board::kPinI2cSda, board::kPinI2cScl, board::kI2cFrequencyHz);
    // ESP32 core API is setTimeOut(uint16_t ms) — capital O. A bound I2C
    // transaction keeps a stuck PCA9685 from blocking the 10 ms control tick.
    Wire.setTimeOut(10);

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
    if (!readConfiguration(holds) && !readConfiguration(holds)) {
        markUnhealthy();
        return false;
    }

    if (configured_ && !holds && !readConfiguration(holds)) {
        markUnhealthy();
        return false;
    }

    if (configured_ && holds) {
        if (!healthy_) {
            for (uint16_t& value : lastMicros_) value = kUnknown;
        }
        healthy_ = true;
        return true;
    }

    if (configured_) {
        configured_ = false;
        resetPending_ = true;
    }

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
    driver_.reset();
    driver_.setOscillatorFrequency(board::kPca9685OscillatorHz);
    driver_.setPWMFreq(board::kServoFrequencyHz);

    bool allChannelsOff = true;
    for (uint8_t channel = 0; channel < 16; ++channel) {
        if (driver_.setPWM(channel, 0, kFullOff) != 0) allChannelsOff = false;
    }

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
    digitalWrite(board::kPinServoOutputEnable, enabled ? LOW : HIGH);
}

void ServoBus::write(uint8_t channel, uint16_t microseconds) {
    if (channel >= 16 || !healthy_) return;
    if (microseconds == lastMicros_[channel]) return;

    const uint16_t off =
        microseconds == 0
            ? kFullOff
            : pca9685PulseCounts(microseconds, board::kPca9685OscillatorHz, kPrescale);

    if (driver_.setPWM(channel, 0, off) == 0) {
        lastMicros_[channel] = microseconds;
        failedWrites_[channel] = 0;
        return;
    }
    lastMicros_[channel] = kUnknown;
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

}
