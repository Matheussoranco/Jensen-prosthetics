#pragma once

#include <cstdint>

#include "jensen/digit.h"

namespace jensen {

enum class GripId : uint8_t {
    Rest = 0,
    Power,
    Pinch,
    Tripod,
    LateralKey,
    Point,
    Hook,
    Count
};

constexpr uint8_t kGripCount = static_cast<uint8_t>(GripId::Count);

struct GraspPose {
    float closure[kGraspDigitCount] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

    float operator[](Digit d) const { return closure[index(d)]; }
    float& operator[](Digit d) { return closure[index(d)]; }
};

struct GripPattern {
    const char* name;
    const char* description;
    GraspPose open;
    GraspPose closed;
};

class GripLibrary {
public:
    static const GripPattern& pattern(GripId grip);
    static const char* name(GripId grip);

    static GraspPose pose(GripId grip, float aperture);

    static GraspPose blend(GripId from, GripId to, float t, float aperture);
};

class GripSelector {
public:
    GripSelector();

    void setEnabled(GripId grip, bool enabled);
    bool enabled(GripId grip) const;

    void setEnabledMask(uint16_t mask);
    uint16_t enabledMask() const { return mask_; }

    void select(GripId grip);
    void keep(GripId grip) { current_ = grip; }
    GripId current() const { return current_; }

    GripId next();
    GripId previous();

    uint8_t enabledCount() const;

private:
    GripId step(int direction);

    uint16_t mask_ = 0;
    GripId current_ = GripId::Power;
};

}
