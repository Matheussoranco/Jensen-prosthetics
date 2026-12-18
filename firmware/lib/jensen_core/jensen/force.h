#pragma once

#include <cstdint>

#include "jensen/filter.h"
#include "jensen/util.h"

namespace jensen {

struct ForceCalibration {
    uint16_t zeroCounts = 60;
    uint16_t spanCounts = 2600;
    float referenceNewtons = 20.0f;
    float exponent = 0.85f;
    bool present = false;

    float newtons(float rawCounts) const;
    bool isValid() const;
};

struct ForceSensorConfig {
    float smoothingSeconds = 0.020f;
    float derivativeSeconds = 0.030f;
    float contactOnNewtons = 1.0f;
    float contactOffNewtons = 0.5f;
    float slipRateNewtonsPerSec = -30.0f;
};

class ForceSensor {
public:
    static constexpr uint8_t kTareSamples = 8;

    void configure(const ForceSensorConfig& config);
    void setCalibration(const ForceCalibration& calibration);
    const ForceCalibration& calibration() const { return calibration_; }

    void reset();

    float update(float rawCounts, float dt);

    float force() const { return force_; }
    float rate() const { return rate_; }
    float raw() const { return raw_; }
    bool present() const { return calibration_.present; }
    bool contact() const { return contact_.state(); }

    bool consumeSlip();

    void tare();

private:
    ForceSensorConfig config_{};
    ForceCalibration calibration_{};
    Ema smooth_{};
    Derivative derivative_{};
    Schmitt contact_{};

    float raw_ = 0.0f;
    float force_ = 0.0f;
    float rate_ = 0.0f;
    bool slipEvent_ = false;

    float rawHistory_[kTareSamples] = {};
    uint8_t rawHistoryCount_ = 0;
    uint8_t rawHistoryHead_ = 0;
};

struct GripForceConfig {
    float targetNewtons = 12.0f;
    float maxNewtons = 22.0f;
    float integralGain = 0.05f;
    float proportionalGain = 0.01f;
    float slipTightenStep = 0.05f;
    float releasePerSecond = 1.5f;
    float minLimit = 0.05f;
    float windupMargin = 0.08f;
};

class GripForceController {
public:
    void configure(const GripForceConfig& config);
    const GripForceConfig& config() const { return config_; }

    void reset();

    void setTargetScale(float scale);
    float targetNewtons() const { return config_.targetNewtons * targetScale_; }

    void update(ForceSensor* sensors, uint8_t count, float currentClosure, float dt);

    float closureLimit() const { return limit_; }
    float peakForce() const { return peakForce_; }
    bool contact() const { return contact_; }
    bool overForce() const { return overForce_; }
    uint32_t slipCount() const { return slipCount_; }

private:
    GripForceConfig config_{};
    float targetScale_ = 1.0f;
    float limit_ = 1.0f;
    float peakForce_ = 0.0f;
    bool contact_ = false;
    bool overForce_ = false;
    uint32_t slipCount_ = 0;
    float prevError_ = 0.0f;
};

}
