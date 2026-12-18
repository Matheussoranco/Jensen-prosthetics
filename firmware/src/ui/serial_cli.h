#pragma once

#include <Arduino.h>

#include <cstdint>

#include "hal/config_store.h"
#include "hal/servo_bus.h"
#include "jensen/calibration.h"
#include "jensen/hand_config.h"
#include "jensen/hand_controller.h"

namespace jensen {

class SerialCli {
public:
    void begin(Stream& stream, HandController& hand, ConfigStore& store, ServoBus& servos);

    void update(uint32_t nowMillis);

    bool benchMode() const { return digitRunner_.active(); }

    void abortDigitCalibration();

    void refreshWorkingConfig();

private:
    void handleLine(char* line);
    void printPrompt();
    void printHelp();
    void printStatus();
    void printConfig();
    void printGrips();
    void printTelemetry();

    bool applySetting(const char* key, const char* value);
    bool applyFloatSetting(const char* key, float value);
    void commitConfig(const char* what);

    void beginDigitCalibration(const char* digitName);
    void handleDigitCalibration(int argc, char** argv);
    void endDigitCalibration(bool save);

    Stream* out_ = nullptr;
    HandController* hand_ = nullptr;
    ConfigStore* store_ = nullptr;
    ServoBus* servos_ = nullptr;

    HandConfig working_{};

    static constexpr uint8_t kLineMax = 96;
    char line_[kLineMax] = {};
    uint8_t lineLength_ = 0;
    bool lineOverflow_ = false;
    bool wasParkedBeforeCalibration_ = true;

    bool telemetryEnabled_ = false;
    uint32_t telemetryPeriodMillis_ = 100;
    uint32_t lastTelemetryMillis_ = 0;

    DigitCalibrationRunner digitRunner_{};
};

}
