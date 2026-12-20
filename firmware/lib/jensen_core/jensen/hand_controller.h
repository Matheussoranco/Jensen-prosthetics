#pragma once

#include <cstdint>

#include "jensen/calibration.h"
#include "jensen/current.h"
#include "jensen/digit.h"
#include "jensen/emg.h"
#include "jensen/force.h"
#include "jensen/grip.h"
#include "jensen/hand_config.h"
#include "jensen/hand_state.h"
#include "jensen/modes.h"
#include "jensen/pattern.h"
#include "jensen/safety.h"

namespace jensen {

class HandController {
public:
    void begin(const HandConfig& config);

    void applyConfig(const HandConfig& config);
    const HandConfig& config() const { return config_; }

    const HandOutputs& update(const HandInputs& inputs, float dt);

    const HandOutputs& outputs() const { return outputs_; }
    const HandTelemetry& telemetry() const { return telemetry_; }


    void selectGrip(GripId grip);
    void nextGrip();
    void previousGrip();
    GripId grip() const { return grips_.current(); }

    void setHold(bool hold);
    void park(bool parked);

    bool acknowledgeWearerWait();

    void startEmgCalibration();
    void abortCalibration();
    bool calibrating() const { return emgRunner_.running(); }

    void commandAperture(float aperture);
    void clearApertureCommand() { apertureCommandActive_ = false; }

    void setWristTarget(float closure);

    bool startPatternTraining(GripId grip);
    void cancelPatternTraining() { pattern_.cancelTraining(); }
    const PatternRecognizer& patternRecognizer() const { return pattern_; }

    void tareForceSensors();

    bool consumeConfigDirty();

    const ModeMachine& modes() const { return modes_; }
    const SafetySupervisor& safety() const { return safety_; }
    const EmgCalibrationRunner& calibrationRunner() const { return emgRunner_; }
    const BatteryMonitor& battery() const { return battery_; }
    const LoopMonitor& loop() const { return loop_; }

private:
    void configureFromConfig();
    void resetMotion();
    void onServoDriverReset();
    void holdForWearer(WearerWait reason);
    bool releaseHold(float minLimpSeconds);

    void updateSensors(const HandInputs& inputs, float dt);
    void updateFaults(const HandInputs& inputs, float dt);
    void updateCalibration(const HandInputs& inputs, float dt);
    void updateDrive(float dt);
    void updateGripBlend(float dt);
    void applyPose(float dt);
    void updateOutputs();
    void updateTelemetry(float dt);

    void requestHaptic(HapticCue cue);
    static uint8_t hapticPriority(HapticCue cue);

    HandConfig config_ = HandConfig::defaults(HandSide::Right);

    EmgChannel flexor_{};
    EmgChannel extensor_{};
    EmgChannel aux_[kPatternSiteCount - 2]{};
    ProportionalDrive drive_{};
    PatternRecognizer pattern_{};
    ForceSensor force_[kGraspDigitCount]{};
    GripForceController gripForce_{};
    DigitController digits_[kDigitCount]{};
    MotorCurrentGuard current_[kDigitCount]{};
    GripSelector grips_{};

    ModeMachine modes_{};
    SafetySupervisor safety_{};
    BatteryMonitor battery_{};
    HoldGuard holdGuard_{};
    LoopMonitor loop_{};
    EmgCalibrationRunner emgRunner_{};

    HandOutputs outputs_{};
    HandTelemetry telemetry_{};

    float aperture_ = 0.0f;
    float wristTarget_ = 0.5f;
    float commandedAperture_ = 0.0f;
    bool apertureCommandActive_ = false;

    float digitLimit_[kGraspDigitCount] = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f};

    GripId blendFrom_ = GripId::Power;
    float blendTimer_ = 0.0f;
    float blendDuration_ = 0.30f;

    bool contactDigital_[kGraspDigitCount] = {false, false, false, false, false, false};
    float patternSite_[kPatternSiteCount] = {0.0f, 0.0f, 0.0f, 0.0f};
    float motorCurrentAmps_[kDigitCount] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

    bool configDirty_ = false;
    bool previousContact_ = false;
    bool previousWarning_ = false;
    uint32_t previousSlipCount_ = 0;
    ControlMode lastMode_ = ControlMode::Boot;

    float emgStuckTimer_ = 0.0f;
    bool emgFrozen_ = false;

    float selfTestTimer_ = 0.0f;
    WearerWait waitReason_ = WearerWait::None;
    float awaitingSeconds_ = 0.0f;
    bool releasedSinceWait_ = false;
    uint32_t servoResetCount_ = 0;
    float uptimeSeconds_ = 0.0f;
    uint32_t loopCount_ = 0;

    HapticCue pendingHaptic_ = HapticCue::None;
};

}
