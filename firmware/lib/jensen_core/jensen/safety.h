#pragma once

#include <cstdint>
#include <limits>

#include "jensen/filter.h"
#include "jensen/util.h"

namespace jensen {

enum FaultFlag : uint16_t {
    kFaultNone = 0,
    kFaultBatteryLow = 1u << 0,
    kFaultBatteryCritical = 1u << 1,
    kFaultServoBus = 1u << 2,
    kFaultEmgCalibration = 1u << 3,
    kFaultDigitCalibration = 1u << 4,
    kFaultOverForce = 1u << 5,
    kFaultSustainedLoad = 1u << 6,
    kFaultLoopOverrun = 1u << 7,
    kFaultSensorRange = 1u << 8,
    kFaultMotorStall = 1u << 9,
    kFaultServoReset = 1u << 10,
    kFaultServoOutage = 1u << 11,
};

struct BatteryConfig {
    uint8_t cellCount = 2;
    float warnCellVolts = 3.45f;
    float criticalCellVolts = 3.20f;
    float hysteresisVolts = 0.06f;
    float smoothingSeconds = 1.5f;
};

class BatteryMonitor {
public:
    void configure(const BatteryConfig& config);
    void reset(float packVolts = 0.0f);

    void update(float packVolts, float dt);

    bool valid() const { return smoothed_.primed(); }

    float packVolts() const {
        return smoothed_.primed() ? smoothed_.value()
                                  : std::numeric_limits<float>::quiet_NaN();
    }
    float cellVolts() const;
    float stateOfCharge() const;

    bool low() const { return low_; }
    bool critical() const { return critical_; }

private:
    BatteryConfig config_{};
    Ema smoothed_{};
    bool low_ = false;
    bool critical_ = false;
};

struct HoldGuardConfig {
    float engageNewtons = 8.0f;
    float holdSeconds = 25.0f;
    float coolSeconds = 12.0f;
    float backoffScale = 0.65f;
};

class HoldGuard {
public:
    void configure(const HoldGuardConfig& config);
    void reset();

    void update(float peakForceNewtons, float dt);

    bool backedOff() const { return backedOff_; }
    float forceScale() const { return backedOff_ ? config_.backoffScale : 1.0f; }
    float loadSeconds() const { return loadTimer_; }

private:
    HoldGuardConfig config_{};
    float loadTimer_ = 0.0f;
    float coolTimer_ = 0.0f;
    bool backedOff_ = false;
};

class LoopMonitor {
public:
    void configure(float nominalSeconds, float overrunFactor = 2.5f);
    void reset();

    void update(float dt);

    bool overrun() const { return overrun_; }
    float worstSeconds() const { return worst_; }
    float averageSeconds() const { return average_.value(); }
    uint32_t overrunCount() const { return overruns_; }

private:
    float nominal_ = 0.010f;
    float threshold_ = 0.025f;
    float worst_ = 0.0f;
    Ema average_{0.5f};
    bool overrun_ = false;
    uint32_t overruns_ = 0;
};

class SafetySupervisor {
public:
    void reset();

    void set(FaultFlag flag, bool asserted);
    bool isSet(FaultFlag flag) const { return (faults_ & flag) != 0; }
    uint16_t faults() const { return faults_; }
    bool any() const { return faults_ != kFaultNone; }

    bool requiresSafeTorqueOff() const;
    bool requiresSafeTorqueOffDebounced(uint32_t nowMs, uint32_t confirmMs = 50) const;
    bool requiresWarning() const;

    const char* worstFaultName() const;

private:
    uint16_t faults_ = kFaultNone;
    mutable uint32_t severeSinceMs_ = 0;
    mutable bool severeTiming_ = false;
};

const char* faultName(FaultFlag flag);

}
