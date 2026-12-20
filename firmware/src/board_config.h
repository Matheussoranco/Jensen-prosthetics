#pragma once

#include <cstdint>

#include "jensen/digit.h"
#include "jensen/pattern.h"

namespace jensen {
namespace board {

constexpr int kPinI2cSda = 21;
constexpr int kPinI2cScl = 22;
constexpr uint32_t kI2cFrequencyHz = 400000;
constexpr uint8_t kPca9685Address = 0x40;

constexpr int kPinServoOutputEnable = 27;
constexpr int kPinServoRailEnable = 26;

constexpr float kServoFrequencyHz = 50.0f;

constexpr uint32_t kPca9685OscillatorHz = 27000000;

constexpr uint8_t kServoChannel[kDigitCount] = {
    0,
    1,
    2,
    3,
    4,
    5,
    6,
};

constexpr int kPinButton = 4;
constexpr int kPinStatusLed = 13;
constexpr int kPinHeartbeatLed = 2;
constexpr int kPinHaptic = 14;

constexpr uint8_t kLedcChannelHaptic = 4;
constexpr uint8_t kLedcChannelStatusLed = 5;
constexpr uint32_t kLedcFrequencyHz = 5000;
constexpr uint8_t kLedcResolutionBits = 10;

constexpr int kPinNextionRx = 16;
constexpr int kPinNextionTx = 17;
constexpr uint32_t kNextionBaud = 9600;

constexpr int kPinVoiceRx = 18;
constexpr int kPinVoiceTx = 5;
constexpr uint32_t kVoiceBaud = 9600;

constexpr uint32_t kConsoleBaud = 115200;

constexpr int kPinEmgFlexor = 36;
constexpr int kPinEmgExtensor = 39;
constexpr int kPinEmgAux[kPatternSiteCount - 2] = {-1, -1};
constexpr int kPinBatterySense = 34;

constexpr int kPinMotorCurrent[kDigitCount] = {-1, -1, -1, -1, -1, -1, -1};
constexpr float kMotorCurrentZeroVolts[kDigitCount] = {0, 0, 0, 0, 0, 0, 0};
constexpr float kMotorCurrentVoltsPerAmp[kDigitCount] = {0.185f, 0.185f, 0.185f, 0.185f,
                                                        0.185f, 0.185f, 0.185f};

/**
 * NOTE: The reference hardware (Jensen forearm board v1) does NOT populate the
 * current-sense amplifiers. All seven kPinMotorCurrent entries are -1, meaning
 * no analog current feedback is available for any servo. MotorCurrentGuard will
 * fall back to its duty-cycle watchdog (see current.h for details), which is a
 * heuristic and cannot provide true thermal protection. To enable accurate
 * current-based stall detection, populate the ACS712 (or equivalent) amplifiers
 * on the board and update kPinMotorCurrent with the correct ADC pins, then set
 * the corresponding bits in HandConfig.motorCurrent.presentMask.
 */

constexpr int kPinFsr[kGraspDigitCount] = {
    35,
    -1,
    32,
    33,
    -1,
    -1,
};

constexpr int kPinContact[kGraspDigitCount] = {25, -1, 19, 23, -1, -1};

constexpr float kBatteryDividerRatio = (100.0f + 22.0f) / 22.0f;

constexpr uint8_t kAdcOversample = 8;
constexpr float kAdcFullScaleCounts = 4095.0f;

constexpr uint32_t kControlPeriodMicros = 10000;
constexpr uint32_t kTelemetryPeriodMillis = 100;
constexpr uint32_t kDisplayPeriodMillis = 200;

constexpr uint32_t kWatchdogSeconds = 2;

constexpr uint32_t kButtonDebounceMillis = 25;
constexpr uint32_t kButtonDoubleClickMillis = 350;
constexpr uint32_t kButtonLongPressMillis = 1200;
constexpr uint32_t kButtonVeryLongPressMillis = 4000;

static_assert(sizeof(kPinEmgAux) / sizeof(kPinEmgAux[0]) == kPatternSiteCount - 2,
              "kPinEmgAux must cover the aux pattern sites");
static_assert(sizeof(kPinMotorCurrent) / sizeof(kPinMotorCurrent[0]) == kDigitCount,
              "kPinMotorCurrent must have one entry per digit");
static_assert(sizeof(kMotorCurrentZeroVolts) / sizeof(kMotorCurrentZeroVolts[0]) == kDigitCount,
              "kMotorCurrentZeroVolts must have one entry per digit");
static_assert(sizeof(kMotorCurrentVoltsPerAmp) / sizeof(kMotorCurrentVoltsPerAmp[0]) == kDigitCount,
              "kMotorCurrentVoltsPerAmp must have one entry per digit");
static_assert(sizeof(kServoChannel) / sizeof(kServoChannel[0]) == kDigitCount,
              "kServoChannel must have one entry per digit");
static_assert(sizeof(kPinFsr) / sizeof(kPinFsr[0]) == kGraspDigitCount,
              "kPinFsr must have one entry per grasping digit");
static_assert(sizeof(kPinContact) / sizeof(kPinContact[0]) == kGraspDigitCount,
              "kPinContact must have one entry per grasping digit");

}
}
