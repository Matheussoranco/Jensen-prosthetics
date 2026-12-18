#pragma once

#include <cstdint>

#include "jensen/util.h"

namespace jensen {

enum class Digit : uint8_t {
    ThumbFlex = 0,
    ThumbRot,
    Index,
    Middle,
    Ring,
    Pinky,
    Wrist,
    Count
};

constexpr uint8_t kDigitCount = static_cast<uint8_t>(Digit::Count);
constexpr uint8_t kGraspDigitCount = 6;

constexpr uint8_t index(Digit d) { return static_cast<uint8_t>(d); }

const char* digitName(Digit d);

struct DigitCalibration {
    uint16_t openUs = 1500;
    uint16_t closedUs = 1500;
    uint16_t minUs = 700;
    uint16_t maxUs = 2300;
    bool enabled = false;

    bool isValid() const;

    uint16_t pulseFor(float closure) const;

    uint16_t guardLowUs() const { return minUs < maxUs ? minUs : maxUs; }
    uint16_t guardHighUs() const { return minUs < maxUs ? maxUs : minUs; }
};

class DigitController {
public:
    void setCalibration(const DigitCalibration& calibration);
    const DigitCalibration& calibration() const { return calibration_; }

    void setSpeed(float closurePerSecond);
    float speed() const { return speed_; }

    void setTarget(float closure);
    float target() const { return target_; }

    void setClosureLimit(float limit);
    float closureLimit() const { return closureLimit_; }

    void setLocked(bool locked) { locked_ = locked; }
    bool locked() const { return locked_; }

    void snapTo(float closure);

    void update(float dt);

    float closure() const { return closure_; }
    bool settled() const;

    uint16_t pulseUs() const;

    void setIdleRelease(bool enabled, float belowClosure = 0.03f, float afterSeconds = 1.5f);
    bool released() const { return released_; }

private:
    float effectiveTarget() const;

    DigitCalibration calibration_{};
    float speed_ = 2.0f;
    float target_ = 0.0f;
    float closure_ = 0.0f;
    float closureLimit_ = 1.0f;
    bool locked_ = false;

    bool idleReleaseEnabled_ = false;
    float idleReleaseBelow_ = 0.03f;
    float idleReleaseAfter_ = 1.5f;
    float idleTimer_ = 0.0f;
    bool released_ = false;
};

}
