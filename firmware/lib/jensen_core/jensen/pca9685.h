#pragma once

#include <cstdint>

namespace jensen {

constexpr uint8_t kPca9685RegMode1 = 0x00;
constexpr uint8_t kPca9685RegPrescale = 0xFE;

constexpr uint8_t kPca9685Mode1Sleep = 0x10;
constexpr uint8_t kPca9685Mode1AutoIncrement = 0x20;

constexpr uint8_t pca9685Prescale(uint32_t oscillatorHz, float frameHz) {
    return static_cast<uint8_t>(
        static_cast<float>(oscillatorHz) / (frameHz * 4096.0f) + 0.5f - 1.0f);
}

constexpr uint16_t pca9685PulseCounts(uint16_t microseconds, uint32_t oscillatorHz,
                                      uint8_t prescale) {
    return static_cast<uint16_t>(static_cast<double>(microseconds) /
                                 (1000000.0 * (prescale + 1) / oscillatorHz));
}

constexpr bool pca9685Configured(uint8_t mode1, uint8_t prescale, uint8_t expectedPrescale) {
    return (mode1 & kPca9685Mode1Sleep) == 0 && (mode1 & kPca9685Mode1AutoIncrement) != 0 &&
           prescale == expectedPrescale;
}

}
