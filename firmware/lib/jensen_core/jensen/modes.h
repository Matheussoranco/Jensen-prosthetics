#pragma once

#include <cstdint>

namespace jensen {

enum class ControlMode : uint8_t {
    Boot,
    SelfTest,
    Idle,
    Active,
    Hold,
    Calibrating,
    Fault,
    SafeTorqueOff,
};

const char* controlModeName(ControlMode mode);

enum class ButtonEvent : uint8_t {
    None = 0,
    Click,
    DoubleClick,
    LongPress,
    VeryLongPress,
};

enum class SystemEvent : uint8_t {
    None = 0,
    SelfTestPassed,
    SelfTestFailed,
    CalibrationComplete,
    CalibrationAborted,
    CoContraction,
    AwaitWearer,
};

class ModeMachine {
public:
    void reset();

    ControlMode mode() const { return mode_; }
    ControlMode previous() const { return previous_; }
    bool changed() const { return changed_; }

    void setIdleTimeout(float seconds) { idleTimeout_ = seconds; }

    void setFaults(bool anyFault, bool severeFault);

    void dispatch(ButtonEvent event);
    void dispatch(SystemEvent event);

    bool awaitingWearer() const { return awaitingWearer_; }

    bool releaseByWearer();

    bool selfTestSettled() const { return selfTestPassed_ || selfTestFailed_; }

    void update(float dt, bool active);

    bool drivesServos() const;
    bool acceptsUserInput() const;

private:
    void transition(ControlMode next);

    ControlMode mode_ = ControlMode::Boot;
    ControlMode previous_ = ControlMode::Boot;
    ControlMode beforeCalibration_ = ControlMode::Active;
    bool changed_ = false;

    bool anyFault_ = false;
    bool severeFault_ = false;
    bool userParked_ = false;
    bool selfTestFailed_ = false;
    bool selfTestPassed_ = false;
    bool awaitingWearer_ = false;

    float idleTimeout_ = 20.0f;
    float idleTimer_ = 0.0f;
};

}
