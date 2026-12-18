#pragma once

#include <cstddef>
#include <cstdint>

#include "jensen/current.h"
#include "jensen/digit.h"
#include "jensen/emg.h"
#include "jensen/force.h"
#include "jensen/grip.h"
#include "jensen/pattern.h"
#include "jensen/safety.h"

namespace jensen {

enum class HandSide : uint8_t { Right = 0, Left = 1 };

const char* handSideName(HandSide side);

uint32_t crc32(const void* data, size_t length);

struct HandConfig {
    static constexpr uint32_t kMagic = 0x4A454E53u;
    static constexpr uint16_t kVersion = 3;

    uint32_t magic = kMagic;
    uint16_t version = kVersion;
    HandSide side = HandSide::Right;
    uint8_t reserved0 = 0;

    DigitCalibration digits[kDigitCount]{};
    float digitSpeed[kDigitCount]{};

    EmgConfig emg{};
    DriveConfig drive{};
    EmgCalibration emgFlexor{};
    EmgCalibration emgExtensor{};
    EmgCalibration emgAux[kPatternSiteCount - 2]{};
    PatternConfig pattern{};

    ForceSensorConfig forceSensor{};
    GripForceConfig gripForce{};
    ForceCalibration force[kGraspDigitCount]{};

    BatteryConfig battery{};
    HoldGuardConfig holdGuard{};
    MotorCurrentConfig motorCurrent{};

    uint16_t enabledGrips = 0;
    GripId defaultGrip = GripId::Power;
    bool hapticsEnabled = true;
    bool idleReleaseEnabled = true;
    float idleTimeoutSeconds = 20.0f;
    float gripForceScale[kGripCount]{};

    static HandConfig defaults(HandSide side);

    bool isValid() const;

    bool digitsCalibrated() const;
    bool emgCalibrated() const;

    uint32_t checksum() const;
};

static_assert(sizeof(HandConfig) < 1024, "HandConfig must stay small enough for a single NVS blob");

}
