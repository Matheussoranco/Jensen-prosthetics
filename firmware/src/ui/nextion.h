#pragma once

#include <Arduino.h>

#include <cstdint>

#include "jensen/grip.h"
#include "jensen/hand_state.h"

namespace jensen {

class NextionDisplay {
public:
    enum class Command : uint8_t {
        None = 0,
        NextGrip,
        PreviousGrip,
        SelectGrip,
        ToggleHold,
        TogglePark,
        Calibrate,
        Open,
        Close,
        RequestRefresh,
    };

    void begin(HardwareSerial& serial);

    void update(const HandTelemetry& telemetry, uint32_t nowMillis);

    Command poll(uint8_t& argument);

    bool connected() const { return connected_; }

private:
    void send(const char* command);
    void sendText(const char* component, const char* value);
    void sendValue(const char* component, int32_t value);
    void terminate();

    Command decodeTouch(uint8_t page, uint8_t component, uint8_t event, uint8_t& argument);

    HardwareSerial* serial_ = nullptr;
    bool connected_ = false;

    uint8_t buffer_[16] = {};
    uint8_t length_ = 0;

    Command pending_ = Command::None;
    uint8_t pendingArgument_ = 0;

    uint32_t lastRefreshMillis_ = 0;
    ControlMode lastMode_ = ControlMode::Boot;
    GripId lastGrip_ = GripId::Count;
    int16_t lastAperture_ = -1;
    int16_t lastCharge_ = -1;
    int16_t lastForce_ = -1;
    uint16_t lastFaults_ = 0xFFFF;
    const char* lastCalibrationStep_ = nullptr;
};

}
