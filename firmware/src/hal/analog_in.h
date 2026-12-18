#pragma once

#include <cstdint>

namespace jensen {
namespace analog {

void begin();

uint16_t readCounts(int pin, uint8_t samples);

uint32_t readMillivolts(int pin, uint8_t samples);

float readBatteryVolts(int pin, float dividerRatio, uint8_t samples);

float readCurrentAmps(int pin, float zeroVolts, float voltsPerAmp, uint8_t samples);

}
}
