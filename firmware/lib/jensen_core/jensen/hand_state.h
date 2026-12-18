#pragma once

#include <cstdint>

#include "jensen/digit.h"
#include "jensen/grip.h"
#include "jensen/modes.h"
#include "jensen/pattern.h"

namespace jensen {

struct HandInputs {
    float emgFlexorCounts = 0.0f;
    float emgExtensorCounts = 0.0f;
    float emgAuxCounts[kPatternSiteCount - 2] = {0.0f, 0.0f};
    float fsrCounts[kGraspDigitCount] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    float motorCurrentAmps[kDigitCount] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

    bool contactDigital[kGraspDigitCount] = {false, false, false, false, false, false};

    float batteryVolts = 0.0f;

    ButtonEvent button = ButtonEvent::None;
    bool buttonReleased = false;

    bool servoBusOk = true;

    bool servoDriverReset = false;
};

enum class HapticCue : uint8_t {
    None = 0,
    Tick,
    DoubleTick,
    Contact,
    Slip,
    Warning,
    Confirm,
};

enum class LedPattern : uint8_t {
    Off = 0,
    Solid,
    Breathe,
    SlowBlink,
    FastBlink,
    DoubleBlink,
    SosBlink,
};

struct HandOutputs {
    uint16_t pulseUs[kDigitCount] = {0, 0, 0, 0, 0, 0, 0};

    bool servoRailEnabled = false;
    bool servoOutputEnabled = false;

    LedPattern led = LedPattern::Off;
    HapticCue haptic = HapticCue::None;
};

struct DigitTelemetry {
    float closure = 0.0f;
    float target = 0.0f;
    uint16_t pulseUs = 0;
    bool locked = false;
    bool released = false;
};

enum class WearerWait : uint8_t {
    None = 0,
    Boot,
    ServoReset,
    BusOutage,
};

struct HandTelemetry {
    ControlMode mode = ControlMode::Boot;
    GripId grip = GripId::Power;
    const char* gripName = "";

    float aperture = 0.0f;
    float velocity = 0.0f;

    float emgFlexor = 0.0f;
    float emgExtensor = 0.0f;
    float emgFlexorEnvelope = 0.0f;
    float emgExtensorEnvelope = 0.0f;
    float patternSite[kPatternSiteCount] = {0.0f, 0.0f, 0.0f, 0.0f};
    float patternRaw[kPatternSiteCount] = {0.0f, 0.0f, 0.0f, 0.0f};
    float patternEnvelope[kPatternSiteCount] = {0.0f, 0.0f, 0.0f, 0.0f};
    const char* patternCandidate = nullptr;
    float patternConfidence = 0.0f;
    bool patternTraining = false;
    float patternTrainingProgress = 0.0f;

    float motorCurrentAmps[kDigitCount] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    bool motorStalled[kDigitCount] = {false, false, false, false, false, false, false};
    uint32_t motorStallCount[kDigitCount] = {0, 0, 0, 0, 0, 0, 0};

    float force[kGraspDigitCount] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    bool contactDigital[kGraspDigitCount] = {false, false, false, false, false, false};
    float peakForce = 0.0f;
    float forceTarget = 0.0f;
    float closureLimit = 1.0f;
    bool contact = false;
    uint32_t slipCount = 0;

    bool awaitingWearer = false;
    WearerWait waitReason = WearerWait::None;
    uint32_t servoResetCount = 0;

    float batteryVolts = 0.0f;
    float batteryCellVolts = 0.0f;
    float stateOfCharge = 0.0f;

    uint16_t faults = 0;
    const char* faultName = nullptr;

    const char* calibrationStep = nullptr;
    float calibrationProgress = 0.0f;

    DigitTelemetry digits[kDigitCount];

    float loopSeconds = 0.0f;
    uint32_t loopCount = 0;
    uint32_t uptimeSeconds = 0;
};

}
