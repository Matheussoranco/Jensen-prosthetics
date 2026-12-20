#pragma once

#include <cstdint>

#include "jensen/emg.h"
#include "jensen/hand_state.h"

namespace jensen {

struct CalibrationTiming {
    float settleSeconds = 1.0f;
    float restSeconds = 3.0f;
    float effortSeconds = 3.0f;
    float inactivityTimeoutSeconds = 30.0f;
};

class EmgCalibrationRunner {
public:
    enum class Step : uint8_t {
        Idle = 0,
        SettleRest,
        CaptureRest,
        SettleFlexor,
        CaptureFlexor,
        SettleExtensor,
        CaptureExtensor,
        Finished,
        Failed,
    };

    void configure(const CalibrationTiming& timing);

    void begin(EmgChannel& flexor, EmgChannel& extensor, bool dualChannel);
    void abort(EmgChannel& flexor, EmgChannel& extensor);

    HapticCue update(EmgChannel& flexor, EmgChannel& extensor, float flexorCounts,
                     float extensorCounts, float dt);

    bool running() const;
    bool finished() const { return step_ == Step::Finished || step_ == Step::Failed; }
    bool succeeded() const { return step_ == Step::Finished; }

    Step step() const { return step_; }
    const char* stepName() const;
    float progress() const;

    const EmgCalibration& flexorResult() const { return flexorResult_; }
    const EmgCalibration& extensorResult() const { return extensorResult_; }

private:
    void enter(Step step);
    float stepDuration(Step step) const;

    CalibrationTiming timing_{};
    Step step_ = Step::Idle;
    float stepTimer_ = 0.0f;
    float elapsed_ = 0.0f;
    float total_ = 1.0f;
    float inactivityTimer_ = 0.0f;
    float lastFlexorCounts_ = 0.0f;
    float lastExtensorCounts_ = 0.0f;
    bool dualChannel_ = true;

    EmgCalibration flexorResult_{};
    EmgCalibration extensorResult_{};
};

class DigitCalibrationRunner {
public:
    void begin(Digit digit, const DigitCalibration& current);
    void abort() { active_ = false; }

    bool active() const { return active_; }
    Digit digit() const { return digit_; }

    uint16_t jog(int16_t deltaUs);
    uint16_t pulseUs() const { return pulseUs_; }
    void setPulseUs(uint16_t us);

    void markOpen() { open_ = pulseUs_; haveOpen_ = true; }
    void markClosed() { closed_ = pulseUs_; haveClosed_ = true; }
    bool haveOpen() const { return haveOpen_; }
    bool haveClosed() const { return haveClosed_; }

    bool result(DigitCalibration& out) const;

private:
    bool active_ = false;
    Digit digit_ = Digit::Index;
    DigitCalibration base_{};
    uint16_t pulseUs_ = 1500;
    uint16_t open_ = 1500;
    uint16_t closed_ = 1500;
    bool haveOpen_ = false;
    bool haveClosed_ = false;
};

}
