#pragma once

#include <cstdint>

#include "jensen/util.h"

namespace jensen {

class Ema {
public:
    Ema() = default;
    explicit Ema(float timeConstantSeconds) { setTimeConstant(timeConstantSeconds); }

    void setTimeConstant(float seconds) { tau_ = seconds > 0.0f ? seconds : 0.0f; }
    float timeConstant() const { return tau_; }

    void reset(float value = 0.0f) {
        value_ = value;
        primed_ = true;
    }

    void clear() {
        value_ = 0.0f;
        primed_ = false;
    }

    float update(float sample, float dt) {
        if (!primed_) {
            value_ = sample;
            primed_ = true;
            return value_;
        }
        if (tau_ <= 0.0f || dt <= 0.0f) {
            value_ = sample;
            return value_;
        }
        const float alpha = dt / (tau_ + dt);
        value_ += alpha * (sample - value_);
        return value_;
    }

    float value() const { return value_; }
    bool primed() const { return primed_; }

private:
    float tau_ = 0.05f;
    float value_ = 0.0f;
    bool primed_ = false;
};

class Median3 {
public:
    float update(float sample) {
        a_ = b_;
        b_ = c_;
        c_ = sample;
        if (++filled_ > 3) filled_ = 3;
        if (filled_ < 3) return sample;
        const float lo = a_ < b_ ? a_ : b_;
        const float hi = a_ < b_ ? b_ : a_;
        return c_ < lo ? lo : (c_ > hi ? hi : c_);
    }

    void reset() {
        a_ = b_ = c_ = 0.0f;
        filled_ = 0;
    }

private:
    float a_ = 0.0f, b_ = 0.0f, c_ = 0.0f;
    uint8_t filled_ = 0;
};

/**
 * Envelope detector with asymmetric attack/release time constants.
 * Computes the absolute deviation from a baseline (full-wave rectification)
 * and applies a first-order low-pass filter with separate time constants for
 * rising (attack) and falling (release) edges.
 *
 * NOTE: This envelope detector assumes the input is already a rectified or
 * baseband signal. The Jensen firmware samples EMG at 100 Hz (10 ms control
 * period), which is BELOW the Nyquist rate for raw sEMG AC signals (20–450 Hz
 * bandwidth → Nyquist ≥ 900 Hz). The ADC reads are oversampled (8×) but still
 * represent instantaneous samples of the AC waveform, not a pre-rectified
 * envelope. This means aliasing will occur for frequency content above 50 Hz.
 * For accurate EMG envelope extraction, either:
 *   a) Add analog envelope detection hardware (precision rectifier + LPF) before
 *      the ADC, so the MCU samples a baseband signal, OR
 *   b) Sample at ≥1 kHz and implement digital rectification + filtering in firmware.
 * The current Envelope::update() applies absf(sample - baseline) which performs
 * digital full-wave rectification on the aliased samples — this is a pragmatic
 * approximation, not a physiologically correct envelope.
 */
class Envelope {
public:
    void configure(float attackSeconds, float releaseSeconds) {
        attack_ = attackSeconds > 0.0f ? attackSeconds : 0.0f;
        release_ = releaseSeconds > 0.0f ? releaseSeconds : 0.0f;
    }

    void setBaseline(float baseline) { baseline_ = baseline; }
    float baseline() const { return baseline_; }

    void reset(float value = 0.0f) { value_ = value; }

    float update(float sample, float dt) {
        const float rectified = absf(sample - baseline_);
        const float tau = (rectified > value_) ? attack_ : release_;
        if (tau <= 0.0f || dt <= 0.0f) {
            value_ = rectified;
        } else {
            value_ += (dt / (tau + dt)) * (rectified - value_);
        }
        return value_;
    }

    float value() const { return value_; }

private:
    float attack_ = 0.020f;
    float release_ = 0.120f;
    float baseline_ = 0.0f;
    float value_ = 0.0f;
};

class RateLimiter {
public:
    RateLimiter() = default;
    explicit RateLimiter(float unitsPerSecond) : rate_(unitsPerSecond) {}

    void setRate(float unitsPerSecond) { rate_ = unitsPerSecond > 0.0f ? unitsPerSecond : 0.0f; }
    float rate() const { return rate_; }

    void reset(float value) { value_ = value; }

    float update(float target, float dt) {
        value_ = approach(value_, target, rate_ * (dt > 0.0f ? dt : 0.0f));
        return value_;
    }

    float value() const { return value_; }

private:
    float rate_ = 1.0f;
    float value_ = 0.0f;
};

class Schmitt {
public:
    Schmitt() = default;
    Schmitt(float rising, float falling) { configure(rising, falling); }

    void configure(float rising, float falling) {
        if (falling > rising) {
            const float t = rising;
            rising = falling;
            falling = t;
        }
        rising_ = rising;
        falling_ = falling;
    }

    bool update(float value) {
        if (state_) {
            if (value < falling_) state_ = false;
        } else {
            if (value > rising_) state_ = true;
        }
        return state_;
    }

    bool state() const { return state_; }
    void reset(bool state = false) { state_ = state; }

private:
    float rising_ = 0.6f;
    float falling_ = 0.4f;
    bool state_ = false;
};

class Derivative {
public:
    void configure(float smoothingSeconds) { smooth_.setTimeConstant(smoothingSeconds); }

    void reset(float value = 0.0f) {
        previous_ = value;
        primed_ = false;
        smooth_.reset(0.0f);
    }

    float update(float value, float dt) {
        if (!primed_) {
            previous_ = value;
            primed_ = true;
            return 0.0f;
        }
        const float raw = (dt > 0.0f) ? (value - previous_) / dt : 0.0f;
        previous_ = value;
        return smooth_.update(raw, dt);
    }

    float value() const { return smooth_.value(); }

private:
    Ema smooth_{0.030f};
    float previous_ = 0.0f;
    bool primed_ = false;
};

}
