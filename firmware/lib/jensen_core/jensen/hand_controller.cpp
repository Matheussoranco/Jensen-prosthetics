#include "jensen/hand_controller.h"

#include "jensen/button_gestures.h"

namespace jensen {

namespace {

constexpr float kAdcFullScale = 4095.0f;
constexpr float kRailMarginCounts = 4.0f;
constexpr float kStuckSeconds = 2.0f;

constexpr float kNominalLoopSeconds = 0.010f;

constexpr float kEmgStuckFreezeThreshold = 0.5f;

constexpr float kCommandedApertureRate = 1.5f;
constexpr float kRelaxRate = 0.6f;

constexpr float kSelfTestSeconds = 0.4f;

constexpr float kButtonConsentSeconds =
    static_cast<float>(ButtonTiming{}.veryLongPressMillis) / 1000.0f;
constexpr float kDisplayConsentSeconds = 1.0f;

LedPattern ledFor(ControlMode mode) {
    switch (mode) {
        case ControlMode::Active:        return LedPattern::Solid;
        case ControlMode::Idle:          return LedPattern::Breathe;
        case ControlMode::Hold:          return LedPattern::SlowBlink;
        case ControlMode::Calibrating:   return LedPattern::FastBlink;
        case ControlMode::Fault:         return LedPattern::DoubleBlink;
        case ControlMode::SafeTorqueOff: return LedPattern::SosBlink;
        case ControlMode::Boot:
        case ControlMode::SelfTest:
        default:                         return LedPattern::FastBlink;
    }
}

}


void HandController::begin(const HandConfig& config) {
    config_ = config;
    configureFromConfig();

    modes_.reset();
    modes_.dispatch(SystemEvent::AwaitWearer);
    waitReason_ = WearerWait::Boot;
    safety_.reset();
    loop_.configure(kNominalLoopSeconds);
    loop_.reset();
    battery_.reset();
    holdGuard_.reset();

    resetMotion();

    selfTestTimer_ = 0.0f;
    awaitingSeconds_ = 0.0f;
    releasedSinceWait_ = false;
    servoResetCount_ = 0;
    uptimeSeconds_ = 0.0f;
    loopCount_ = 0;
    configDirty_ = false;
    previousContact_ = false;
    previousWarning_ = false;
    previousSlipCount_ = 0;
    emgStuckTimer_ = 0.0f;
    pendingHaptic_ = HapticCue::None;
    lastMode_ = ControlMode::Boot;
}

void HandController::configureFromConfig() {
    flexor_.configure(config_.emg);
    extensor_.configure(config_.emg);
    flexor_.setCalibration(config_.emgFlexor);
    extensor_.setCalibration(config_.emgExtensor);
    for (uint8_t i = 0; i < kPatternSiteCount - 2; ++i) {
        aux_[i].configure(config_.emg);
        aux_[i].setCalibration(config_.emgAux[i]);
    }
    pattern_.configure(config_.pattern);
    DriveConfig driveConfig = config_.drive;
    driveConfig.coContractionEnabled = !config_.pattern.enabled;
    drive_.configure(driveConfig);

    for (uint8_t i = 0; i < kGraspDigitCount; ++i) {
        force_[i].configure(config_.forceSensor);
        force_[i].setCalibration(config_.force[i]);
    }
    gripForce_.configure(config_.gripForce);

    for (uint8_t i = 0; i < kDigitCount; ++i) {
        digits_[i].setCalibration(config_.digits[i]);
        digits_[i].setSpeed(config_.digitSpeed[i]);
        const bool allowRelease =
            config_.idleReleaseEnabled && (i != index(Digit::Wrist));
        digits_[i].setIdleRelease(allowRelease);
        current_[i].configure(config_.motorCurrent,
                              (config_.motorCurrent.presentMask & (1u << i)) != 0);
    }

    grips_.setEnabledMask(config_.enabledGrips);
    grips_.select(config_.defaultGrip);
    blendFrom_ = grips_.current();
    blendTimer_ = blendDuration_;

    battery_.configure(config_.battery);
    holdGuard_.configure(config_.holdGuard);
    modes_.setIdleTimeout(config_.idleTimeoutSeconds);
    emgRunner_.configure(CalibrationTiming{});
}

void HandController::applyConfig(const HandConfig& config) {
    const GripId active = grips_.current();
    config_ = config;
    configureFromConfig();
    if (grips_.enabled(active)) {
        grips_.select(active);
    } else if (modes_.awaitingWearer() && waitReason_ != WearerWait::Boot) {
        grips_.keep(active);
    }
    blendFrom_ = grips_.current();
    blendTimer_ = blendDuration_;
}

void HandController::resetMotion() {
    aperture_ = 0.0f;
    commandedAperture_ = 0.0f;
    apertureCommandActive_ = false;
    drive_.reset();
    gripForce_.reset();
    flexor_.reset();
    extensor_.reset();
    for (EmgChannel& channel : aux_) channel.reset();
    pattern_.reset();
    for (uint8_t i = 0; i < kGraspDigitCount; ++i) {
        force_[i].reset();
        digitLimit_[i] = 1.0f;
    }
    for (uint8_t i = 0; i < kDigitCount; ++i) {
        digits_[i].snapTo(0.0f);
        current_[i].reset();
        motorCurrentAmps_[i] = 0.0f;
    }
    digits_[index(Digit::Wrist)].snapTo(wristTarget_);
}


const HandOutputs& HandController::update(const HandInputs& inputs, float dt) {
    if (dt <= 0.0f) dt = kNominalLoopSeconds;
    ++loopCount_;
    uptimeSeconds_ += dt;
    loop_.update(dt);

    updateSensors(inputs, dt);
    if (inputs.servoDriverReset) {
        onServoDriverReset();
    } else if (modes_.awaitingWearer()) {
        awaitingSeconds_ += dt;
    }
    if (!inputs.servoBusOk && modes_.mode() != ControlMode::Boot &&
        modes_.mode() != ControlMode::SelfTest) {
        if (waitReason_ == WearerWait::None) holdForWearer(WearerWait::BusOutage);
        awaitingSeconds_ = 0.0f;
        releasedSinceWait_ = false;
    }
    if (modes_.awaitingWearer() && inputs.servoBusOk && inputs.buttonReleased) {
        releasedSinceWait_ = true;
    }

    updateCalibration(inputs, dt);
    updateDrive(dt);

    const bool active = (flexor_.activation() > 0.0f) || (extensor_.activation() > 0.0f) ||
                        (aperture_ > 0.02f) || gripForce_.contact() || apertureCommandActive_;
    modes_.update(dt, active);

    updateGripBlend(dt);
    applyPose(dt);

    updateFaults(inputs, dt);

    const uint32_t nowMs = static_cast<uint32_t>(uptimeSeconds_ * 1000.0f);
    const bool severeDebounced = safety_.requiresSafeTorqueOffDebounced(nowMs, 50);
    modes_.setFaults(safety_.any(), severeDebounced);

    if (modes_.mode() == ControlMode::Boot) {
        modes_.update(dt, false);
    }

    if (!modes_.selfTestSettled()) {
        selfTestTimer_ = inputs.servoBusOk ? selfTestTimer_ + dt : 0.0f;
        if (selfTestTimer_ >= kSelfTestSeconds) {
            modes_.dispatch(config_.isValid() ? SystemEvent::SelfTestPassed
                                              : SystemEvent::SelfTestFailed);
        }
    }

    if (inputs.button == ButtonEvent::VeryLongPress && modes_.awaitingWearer() &&
        modes_.mode() == ControlMode::SafeTorqueOff) {
        if (releasedSinceWait_) releaseHold(kButtonConsentSeconds);
    } else if (inputs.button != ButtonEvent::None) {
        modes_.dispatch(inputs.button);
        if (inputs.button == ButtonEvent::Click && modes_.acceptsUserInput()) nextGrip();
    }

    const ControlMode mode = modes_.mode();
    if (mode != lastMode_) {
        if (mode == ControlMode::Hold || lastMode_ == ControlMode::Hold) {
            requestHaptic(HapticCue::DoubleTick);
        }
        if (mode == ControlMode::Calibrating) {
            emgRunner_.begin(flexor_, extensor_, config_.drive.mode == DriveMode::DualChannel);
        } else if (lastMode_ == ControlMode::Calibrating && emgRunner_.running()) {
            emgRunner_.abort(flexor_, extensor_);
        }
        lastMode_ = mode;
    }

    updateOutputs();
    updateTelemetry(dt);
    return outputs_;
}

void HandController::updateSensors(const HandInputs& inputs, float dt) {
    if (!emgRunner_.running() && !emgFrozen_) {
        flexor_.update(inputs.emgFlexorCounts, dt);
        extensor_.update(inputs.emgExtensorCounts, dt);
        for (uint8_t i = 0; i < kPatternSiteCount - 2; ++i) {
            aux_[i].update(inputs.emgAuxCounts[i], dt);
        }
    }

    if (emgFrozen_) {
        flexor_.reset();
        extensor_.reset();
        for (EmgChannel& channel : aux_) channel.reset();
    }

    patternSite_[0] = flexor_.activation();
    patternSite_[1] = extensor_.activation();
    for (uint8_t i = 0; i < kPatternSiteCount - 2; ++i) patternSite_[i + 2] = aux_[i].activation();
    pattern_.update(patternSite_, dt);
    PatternConfig trained{};
    if (pattern_.consumeTrainingResult(trained)) {
        config_.pattern = trained;
        configDirty_ = true;
        requestHaptic(HapticCue::Confirm);
    }

    for (uint8_t i = 0; i < kGraspDigitCount; ++i) {
        force_[i].update(inputs.fsrCounts[i], dt);
        contactDigital_[i] = inputs.contactDigital[i];
    }

    battery_.update(inputs.batteryVolts, dt);
    for (uint8_t i = 0; i < kDigitCount; ++i) motorCurrentAmps_[i] = inputs.motorCurrentAmps[i];
}

void HandController::updateFaults(const HandInputs& inputs, float dt) {
    safety_.set(kFaultServoBus, !inputs.servoBusOk);
    safety_.set(kFaultServoReset, waitReason_ == WearerWait::ServoReset);
    safety_.set(kFaultServoOutage, waitReason_ == WearerWait::BusOutage);
    safety_.set(kFaultBatteryLow, battery_.low());
    safety_.set(kFaultBatteryCritical, battery_.critical());
    safety_.set(kFaultDigitCalibration, !config_.digitsCalibrated());
    safety_.set(kFaultOverForce, gripForce_.overForce());
    safety_.set(kFaultSustainedLoad, holdGuard_.backedOff());
    bool motorStalled = false;
    for (const MotorCurrentGuard& guard : current_) motorStalled = motorStalled || guard.stalled();
    safety_.set(kFaultMotorStall, motorStalled);

    const bool calibrating = emgRunner_.running();
    safety_.set(kFaultEmgCalibration, !calibrating && !config_.emgCalibrated());

    const float flex = inputs.emgFlexorCounts;
    const float ext = inputs.emgExtensorCounts;
    const bool flexStuck = (flex <= kRailMarginCounts) ||
                           (flex >= kAdcFullScale - kRailMarginCounts);
    const bool extStuck = (ext <= kRailMarginCounts) ||
                          (ext >= kAdcFullScale - kRailMarginCounts);

    const bool singleChannel = config_.drive.mode == DriveMode::SingleChannel;
    const bool anyStuck = singleChannel ? flexStuck : (flexStuck || extStuck);

    if (anyStuck && !calibrating) {
        emgStuckTimer_ += dt;
    } else {
        emgStuckTimer_ = 0.0f;
    }

    const bool sensorRangeFault = emgStuckTimer_ >= kStuckSeconds;
    safety_.set(kFaultSensorRange, sensorRangeFault);

    if (sensorRangeFault && !emgFrozen_) {
        emgFrozen_ = true;
    } else if (!safety_.isSet(kFaultSensorRange) && emgFrozen_) {
        emgFrozen_ = false;
        emgStuckTimer_ = 0.0f;
    }

    safety_.set(kFaultLoopOverrun, loop_.averageSeconds() > 2.0f * kNominalLoopSeconds);
}

void HandController::updateCalibration(const HandInputs& inputs, float dt) {
    if (!emgRunner_.running()) return;

    const HapticCue cue = emgRunner_.update(flexor_, extensor_, inputs.emgFlexorCounts,
                                            inputs.emgExtensorCounts, dt);
    requestHaptic(cue);

    if (!emgRunner_.finished()) return;

    if (emgRunner_.succeeded()) {
        config_.emgFlexor = emgRunner_.flexorResult();
        flexor_.setCalibration(config_.emgFlexor);
        if (config_.drive.mode == DriveMode::DualChannel) {
            config_.emgExtensor = emgRunner_.extensorResult();
            extensor_.setCalibration(config_.emgExtensor);
        }
        configDirty_ = true;
        modes_.dispatch(SystemEvent::CalibrationComplete);
    } else {
        modes_.dispatch(SystemEvent::CalibrationAborted);
    }
}

void HandController::updateDrive(float dt) {
    const float velocity = drive_.update(flexor_.activation(), extensor_.activation(), dt);

    if (drive_.consumeCoContraction() && modes_.acceptsUserInput()) {
        modes_.dispatch(SystemEvent::CoContraction);
        nextGrip();
    }

    GripId recognized = GripId::Rest;
    if (pattern_.consumeGrip(recognized) && modes_.acceptsUserInput()) selectGrip(recognized);

    if (flexor_.activation() > 0.0f || extensor_.activation() > 0.0f) {
        apertureCommandActive_ = false;
    }

    switch (modes_.mode()) {
        case ControlMode::Active:
        case ControlMode::Fault:
            if (apertureCommandActive_) {
                aperture_ = approach(aperture_, commandedAperture_, kCommandedApertureRate * dt);
                if (approxEqual(aperture_, commandedAperture_, 1e-3f)) apertureCommandActive_ = false;
            } else {
                aperture_ = clamp01(aperture_ + velocity * dt);
            }
            break;

        case ControlMode::Idle:
        case ControlMode::Calibrating:
            aperture_ = approach(aperture_, 0.0f, kRelaxRate * dt);
            break;

        case ControlMode::Hold:
            break;

        case ControlMode::Boot:
        case ControlMode::SelfTest:
        case ControlMode::SafeTorqueOff:
        default:
            aperture_ = approach(aperture_, 0.0f, kRelaxRate * dt);
            break;
    }
}

void HandController::updateGripBlend(float dt) {
    if (blendTimer_ < blendDuration_) blendTimer_ += dt;
}

void HandController::applyPose(float dt) {
    const uint8_t gripIdx = static_cast<uint8_t>(grips_.current());
    const float configuredScale =
        (gripIdx < kGripCount && config_.gripForceScale[gripIdx] > 0.0f)
            ? config_.gripForceScale[gripIdx]
            : 1.0f;
    gripForce_.setTargetScale(configuredScale * holdGuard_.forceScale());
    gripForce_.update(force_, kGraspDigitCount, aperture_, dt);
    holdGuard_.update(gripForce_.peakForce(), dt);

    if (aperture_ > gripForce_.closureLimit()) aperture_ = gripForce_.closureLimit();
    const float effectiveAperture = aperture_;

    const GraspPose pose =
        (blendTimer_ < blendDuration_)
            ? GripLibrary::blend(blendFrom_, grips_.current(), blendTimer_ / blendDuration_,
                                 effectiveAperture)
            : GripLibrary::pose(grips_.current(), effectiveAperture);

    const bool hold = (modes_.mode() == ControlMode::Hold);
    const float digitTarget = gripForce_.targetNewtons();

    for (uint8_t i = 0; i < kGraspDigitCount; ++i) {
        if (force_[i].present() && force_[i].force() > digitTarget) {
            digitLimit_[i] = approach(digitLimit_[i], digits_[i].closure(), 2.0f * dt);
        } else {
            digitLimit_[i] = approach(digitLimit_[i], 1.0f, config_.gripForce.releasePerSecond * dt);
        }

        DigitController& digit = digits_[i];
        current_[i].update(motorCurrentAmps_[i], modes_.drivesServos(), dt);
        const float dutyCycle = outputs_.pulseUs[i] > 0
            ? static_cast<float>(outputs_.pulseUs[i] - 500) / 2000.0f
            : 0.0f;
        current_[i].updateDuty(dutyCycle, modes_.drivesServos(), dt);
        digit.setLocked(hold || current_[i].stalled());
        digit.setClosureLimit(digitLimit_[i]);
        digit.setTarget(pose.closure[i]);
        digit.update(dt);
    }

    DigitController& wrist = digits_[index(Digit::Wrist)];
    current_[index(Digit::Wrist)].update(motorCurrentAmps_[index(Digit::Wrist)],
                                        modes_.drivesServos(), dt);
    const float wristDuty = outputs_.pulseUs[index(Digit::Wrist)] > 0
        ? static_cast<float>(outputs_.pulseUs[index(Digit::Wrist)] - 500) / 2000.0f
        : 0.0f;
    current_[index(Digit::Wrist)].updateDuty(wristDuty, modes_.drivesServos(), dt);
    wrist.setLocked(hold || current_[index(Digit::Wrist)].stalled());
    wrist.setClosureLimit(1.0f);
    wrist.setTarget(wristTarget_);
    wrist.update(dt);

    const bool contact = gripForce_.contact();
    if (contact && !previousContact_) requestHaptic(HapticCue::Contact);
    previousContact_ = contact;

    if (gripForce_.slipCount() != previousSlipCount_) {
        previousSlipCount_ = gripForce_.slipCount();
        requestHaptic(HapticCue::Slip);
    }

    const bool warning = safety_.any();
    if (warning && !previousWarning_) requestHaptic(HapticCue::Warning);
    previousWarning_ = warning;
}

void HandController::updateOutputs() {
    const bool energised = modes_.drivesServos() && !safety_.requiresSafeTorqueOff();

    outputs_.servoRailEnabled = energised;
    outputs_.servoOutputEnabled = energised;
    for (uint8_t i = 0; i < kDigitCount; ++i) {
        outputs_.pulseUs[i] = (energised && !current_[i].stalled()) ? digits_[i].pulseUs() : 0;
    }

    outputs_.led = ledFor(modes_.mode());
    outputs_.haptic = config_.hapticsEnabled ? pendingHaptic_ : HapticCue::None;
    pendingHaptic_ = HapticCue::None;
}

void HandController::updateTelemetry(float dt) {
    HandTelemetry& t = telemetry_;
    t.mode = modes_.mode();
    t.grip = grips_.current();
    t.gripName = GripLibrary::name(grips_.current());
    t.aperture = aperture_;
    t.velocity = drive_.velocity();

    t.emgFlexor = flexor_.activation();
    t.emgExtensor = extensor_.activation();
    t.emgFlexorEnvelope = flexor_.envelope();
    t.emgExtensorEnvelope = extensor_.envelope();
    for (uint8_t i = 0; i < kPatternSiteCount; ++i) t.patternSite[i] = patternSite_[i];
    t.patternRaw[0] = flexor_.raw();
    t.patternRaw[1] = extensor_.raw();
    t.patternEnvelope[0] = flexor_.envelope();
    t.patternEnvelope[1] = extensor_.envelope();
    for (uint8_t i = 0; i < kPatternSiteCount - 2; ++i) {
        t.patternRaw[i + 2] = aux_[i].raw();
        t.patternEnvelope[i + 2] = aux_[i].envelope();
    }
    t.patternCandidate = GripLibrary::name(pattern_.candidate());
    t.patternConfidence = pattern_.confidence();
    t.patternTraining = pattern_.training();
    t.patternTrainingProgress = pattern_.trainingProgress();

    for (uint8_t i = 0; i < kDigitCount; ++i) {
        t.motorCurrentAmps[i] = current_[i].amps();
        t.motorStalled[i] = current_[i].stalled();
        t.motorStallCount[i] = current_[i].stallCount();
    }

    for (uint8_t i = 0; i < kGraspDigitCount; ++i) {
        t.force[i] = force_[i].force();
        t.contactDigital[i] = contactDigital_[i];
    }
    t.peakForce = gripForce_.peakForce();
    t.forceTarget = gripForce_.targetNewtons();
    t.closureLimit = gripForce_.closureLimit();
    t.contact = gripForce_.contact();
    t.slipCount = gripForce_.slipCount();

    t.batteryVolts = battery_.packVolts();
    t.batteryCellVolts = battery_.cellVolts();
    t.stateOfCharge = battery_.stateOfCharge();

    t.faults = safety_.faults();
    t.faultName = safety_.worstFaultName();
    t.awaitingWearer = modes_.awaitingWearer();
    t.waitReason = waitReason_;
    t.servoResetCount = servoResetCount_;

    t.calibrationStep = emgRunner_.running() ? emgRunner_.stepName() : nullptr;
    t.calibrationProgress = emgRunner_.progress();

    for (uint8_t i = 0; i < kDigitCount; ++i) {
        t.digits[i].closure = digits_[i].closure();
        t.digits[i].target = digits_[i].target();
        t.digits[i].pulseUs = outputs_.pulseUs[i];
        t.digits[i].locked = digits_[i].locked();
        t.digits[i].released = digits_[i].released();
    }

    t.loopSeconds = dt;
    t.loopCount = loopCount_;
    t.uptimeSeconds = static_cast<uint32_t>(uptimeSeconds_);
}


void HandController::selectGrip(GripId grip) {
    if (modes_.awaitingWearer()) return;
    if (grip == grips_.current() || !grips_.enabled(grip)) return;
    blendFrom_ = grips_.current();
    blendTimer_ = 0.0f;
    grips_.select(grip);
    requestHaptic(HapticCue::Tick);
}

void HandController::nextGrip() {
    if (modes_.awaitingWearer()) return;
    if (grips_.enabledCount() <= 1) return;
    blendFrom_ = grips_.current();
    blendTimer_ = 0.0f;
    grips_.next();
    requestHaptic(HapticCue::Tick);
}

void HandController::previousGrip() {
    if (modes_.awaitingWearer()) return;
    if (grips_.enabledCount() <= 1) return;
    blendFrom_ = grips_.current();
    blendTimer_ = 0.0f;
    grips_.previous();
    requestHaptic(HapticCue::Tick);
}

void HandController::setHold(bool hold) {
    const bool holding = (modes_.mode() == ControlMode::Hold);
    if (hold != holding) modes_.dispatch(ButtonEvent::DoubleClick);
}

void HandController::park(bool parked) {
    const bool isParked = (modes_.mode() == ControlMode::SafeTorqueOff);
    if (parked != isParked) modes_.dispatch(ButtonEvent::VeryLongPress);
}


void HandController::holdForWearer(WearerWait reason) {
    modes_.dispatch(SystemEvent::AwaitWearer);
    waitReason_ = reason;
    awaitingSeconds_ = 0.0f;
    releasedSinceWait_ = false;
    apertureCommandActive_ = false;
    requestHaptic(HapticCue::Warning);
}

void HandController::onServoDriverReset() {
    ++servoResetCount_;
    holdForWearer(WearerWait::ServoReset);
}

bool HandController::releaseHold(float minLimpSeconds) {
    if (awaitingSeconds_ < minLimpSeconds || !modes_.releaseByWearer()) return false;
    waitReason_ = WearerWait::None;
    safety_.set(kFaultServoReset, false);
    safety_.set(kFaultServoOutage, false);
    modes_.setFaults(safety_.any(), safety_.requiresSafeTorqueOff());
    telemetry_.faults = safety_.faults();
    telemetry_.faultName = safety_.worstFaultName();
    telemetry_.awaitingWearer = false;
    telemetry_.waitReason = WearerWait::None;
    apertureCommandActive_ = false;
    commandedAperture_ = 0.0f;
    aperture_ = 0.0f;
    drive_.reset();
    return true;
}

bool HandController::acknowledgeWearerWait() {
    return releaseHold(kDisplayConsentSeconds);
}

void HandController::startEmgCalibration() {
    if (modes_.mode() == ControlMode::Calibrating) return;
    modes_.dispatch(ButtonEvent::LongPress);
}

void HandController::abortCalibration() {
    if (modes_.mode() != ControlMode::Calibrating) return;
    emgRunner_.abort(flexor_, extensor_);
    modes_.dispatch(SystemEvent::CalibrationAborted);
    lastMode_ = modes_.mode();
}

void HandController::commandAperture(float aperture) {
    commandedAperture_ = clamp01(aperture);
    apertureCommandActive_ = true;
}

void HandController::setWristTarget(float closure) {
    if (modes_.awaitingWearer()) return;
    wristTarget_ = clamp01(closure);
}

bool HandController::startPatternTraining(GripId grip) {
    if (!config_.pattern.enabled || !modes_.acceptsUserInput()) return false;
    return pattern_.beginTraining(grip);
}

void HandController::tareForceSensors() {
    for (uint8_t i = 0; i < kGraspDigitCount; ++i) {
        if (!force_[i].present()) continue;
        force_[i].tare();
        config_.force[i].zeroCounts = force_[i].calibration().zeroCounts;
    }
    gripForce_.reset();
    configDirty_ = true;
}

bool HandController::consumeConfigDirty() {
    const bool dirty = configDirty_;
    configDirty_ = false;
    return dirty;
}


uint8_t HandController::hapticPriority(HapticCue cue) {
    switch (cue) {
        case HapticCue::None:       return 0;
        case HapticCue::Tick:       return 1;
        case HapticCue::DoubleTick: return 2;
        case HapticCue::Contact:    return 3;
        case HapticCue::Confirm:    return 4;
        case HapticCue::Slip:       return 5;
        case HapticCue::Warning:    return 6;
        default:                    return 0;
    }
}

void HandController::requestHaptic(HapticCue cue) {
    if (hapticPriority(cue) > hapticPriority(pendingHaptic_)) pendingHaptic_ = cue;
}

}
