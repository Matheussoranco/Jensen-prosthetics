#include "jensen/grip.h"

namespace jensen {

namespace {


constexpr GripPattern kPatterns[kGripCount] = {
    {"rest", "Relaxed neutral posture",
     {{0.08f, 0.35f, 0.12f, 0.14f, 0.16f, 0.18f}},
     {{0.08f, 0.35f, 0.12f, 0.14f, 0.16f, 0.18f}}},

    {"power", "Cylindrical whole-hand wrap",
     {{0.10f, 0.55f, 0.00f, 0.00f, 0.00f, 0.00f}},
     {{0.90f, 0.58f, 1.00f, 1.00f, 1.00f, 1.00f}}},

    {"pinch", "Thumb-to-index tip pinch",
     {{0.15f, 0.85f, 0.00f, 0.18f, 0.18f, 0.18f}},
     {{0.70f, 0.85f, 0.78f, 0.22f, 0.22f, 0.22f}}},

    {"tripod", "Thumb, index and middle",
     {{0.15f, 0.80f, 0.00f, 0.00f, 0.22f, 0.22f}},
     {{0.72f, 0.80f, 0.75f, 0.75f, 0.26f, 0.26f}}},

    {"key", "Thumb against the side of a closed index",
     {{0.10f, 0.05f, 0.85f, 0.90f, 0.90f, 0.90f}},
     {{0.80f, 0.05f, 0.85f, 0.90f, 0.90f, 0.90f}}},

    {"point", "Index extended for buttons and touchscreens",
     {{0.20f, 0.30f, 0.00f, 0.60f, 0.60f, 0.60f}},
     {{0.85f, 0.30f, 0.00f, 1.00f, 1.00f, 1.00f}}},

    {"hook", "Four-finger carrying hook",
     {{0.00f, 0.00f, 0.15f, 0.15f, 0.15f, 0.15f}},
     {{0.00f, 0.00f, 1.00f, 1.00f, 1.00f, 1.00f}}},
};

constexpr uint8_t gripIndex(GripId grip) {
    return static_cast<uint8_t>(grip) < kGripCount ? static_cast<uint8_t>(grip) : 0;
}

}

const GripPattern& GripLibrary::pattern(GripId grip) {
    return kPatterns[gripIndex(grip)];
}

const char* GripLibrary::name(GripId grip) {
    return kPatterns[gripIndex(grip)].name;
}

GraspPose GripLibrary::pose(GripId grip, float aperture) {
    const GripPattern& p = pattern(grip);
    const float t = clamp01(aperture);
    GraspPose out{};
    for (uint8_t i = 0; i < kGraspDigitCount; ++i) {
        out.closure[i] = lerp(p.open.closure[i], p.closed.closure[i], t);
    }
    return out;
}

GraspPose GripLibrary::blend(GripId from, GripId to, float t, float aperture) {
    const GraspPose a = pose(from, aperture);
    const GraspPose b = pose(to, aperture);
    const float mix = clamp01(t);
    GraspPose out{};
    for (uint8_t i = 0; i < kGraspDigitCount; ++i) {
        out.closure[i] = lerp(a.closure[i], b.closure[i], mix);
    }
    return out;
}


namespace {
constexpr uint16_t bitFor(GripId grip) {
    return static_cast<uint16_t>(1u << static_cast<uint8_t>(grip));
}
constexpr uint16_t kRestBit = bitFor(GripId::Rest);
}

GripSelector::GripSelector() {
    setEnabledMask(bitFor(GripId::Rest) | bitFor(GripId::Power) | bitFor(GripId::Pinch) |
                   bitFor(GripId::Tripod) | bitFor(GripId::LateralKey));
    current_ = GripId::Power;
}

void GripSelector::setEnabled(GripId grip, bool enabled) {
    if (static_cast<uint8_t>(grip) >= kGripCount) return;
    if (enabled) {
        mask_ = static_cast<uint16_t>(mask_ | bitFor(grip));
    } else {
        mask_ = static_cast<uint16_t>(mask_ & ~bitFor(grip));
    }
    setEnabledMask(mask_);
}

bool GripSelector::enabled(GripId grip) const {
    if (static_cast<uint8_t>(grip) >= kGripCount) return false;
    return (mask_ & bitFor(grip)) != 0;
}

void GripSelector::setEnabledMask(uint16_t mask) {
    mask_ = static_cast<uint16_t>((mask & ((1u << kGripCount) - 1u)) | kRestBit);
    if (!enabled(current_)) current_ = GripId::Rest;
}

void GripSelector::select(GripId grip) {
    if (enabled(grip)) current_ = grip;
}

GripId GripSelector::step(int direction) {
    const int count = static_cast<int>(kGripCount);
    int i = static_cast<int>(current_);
    for (int attempt = 0; attempt < count; ++attempt) {
        i = (i + direction + count) % count;
        const GripId candidate = static_cast<GripId>(i);
        if (enabled(candidate)) {
            current_ = candidate;
            break;
        }
    }
    return current_;
}

GripId GripSelector::next() { return step(1); }
GripId GripSelector::previous() { return step(-1); }

uint8_t GripSelector::enabledCount() const {
    uint8_t n = 0;
    for (uint8_t i = 0; i < kGripCount; ++i) {
        if (mask_ & (1u << i)) ++n;
    }
    return n;
}

}
