
#include <Arduino.h>
#include <esp_task_wdt.h>

#include "board_config.h"
#include "hal/analog_in.h"
#include "hal/button.h"
#include "hal/config_store.h"
#include "hal/feedback.h"
#include "hal/servo_bus.h"
#include "jensen/control_clock.h"
#include "jensen/hand_config.h"
#include "jensen/hand_controller.h"
#include "ui/nextion.h"
#include "ui/serial_cli.h"

namespace {

using namespace jensen;

HandController g_hand;
ServoBus g_servos;
ConfigStore g_store;
Button g_button;
Haptics g_haptics;
StatusLed g_statusLed;
NextionDisplay g_display;
SerialCli g_cli;

HandInputs g_inputs;

jensen::ControlClock g_controlClock{jensen::board::kControlPeriodMicros};
uint32_t g_lastServoPollMillis = 0;
uint32_t g_lastHeartbeatMillis = 0;
bool g_heartbeatState = false;

bool g_configDirty = false;
jensen::HandConfig g_dirtyConfig;

#if defined(JENSEN_DEFAULT_SIDE_RIGHT) && JENSEN_DEFAULT_SIDE_RIGHT
constexpr HandSide kDefaultSide = HandSide::Right;
#else
constexpr HandSide kDefaultSide = HandSide::Left;
#endif

void sampleInputs() {
    g_inputs.emgFlexorCounts =
        static_cast<float>(analog::readCounts(board::kPinEmgFlexor, board::kAdcOversample));
    g_inputs.emgExtensorCounts =
        static_cast<float>(analog::readCounts(board::kPinEmgExtensor, board::kAdcOversample));
    for (uint8_t i = 0; i < kPatternSiteCount - 2; ++i) {
        g_inputs.emgAuxCounts[i] =
            static_cast<float>(analog::readCounts(board::kPinEmgAux[i], board::kAdcOversample));
    }

    for (uint8_t i = 0; i < kGraspDigitCount; ++i) {
        g_inputs.fsrCounts[i] =
            static_cast<float>(analog::readCounts(board::kPinFsr[i], board::kAdcOversample));
        g_inputs.contactDigital[i] =
            board::kPinContact[i] >= 0 && digitalRead(board::kPinContact[i]) == LOW;
    }

    g_inputs.batteryVolts = analog::readBatteryVolts(
        board::kPinBatterySense, board::kBatteryDividerRatio, board::kAdcOversample);

    for (uint8_t i = 0; i < kDigitCount; ++i) {
        g_inputs.motorCurrentAmps[i] = analog::readCurrentAmps(
            board::kPinMotorCurrent[i], board::kMotorCurrentZeroVolts[i],
            board::kMotorCurrentVoltsPerAmp[i], board::kAdcOversample);
    }

    const bool outage = g_servos.takeOutage();
    g_inputs.servoBusOk = !outage && g_servos.healthy();
    g_inputs.servoDriverReset = g_servos.takeReset();
}

void applyOutputs(const HandOutputs& outputs) {
    if (outputs.servoRailEnabled) {
        g_servos.setRailEnabled(true);
        g_servos.setOutputEnabled(outputs.servoOutputEnabled);
    } else {
        g_servos.setOutputEnabled(false);
        g_servos.setRailEnabled(false);
    }

    for (uint8_t i = 0; i < kDigitCount; ++i) {
        g_servos.write(board::kServoChannel[i], outputs.pulseUs[i]);
    }

    g_statusLed.set(outputs.led);
    if (outputs.haptic != HapticCue::None) g_haptics.play(outputs.haptic);
}

void handleDisplayCommand(NextionDisplay::Command command, uint8_t argument) {
    switch (command) {
        case NextionDisplay::Command::NextGrip:
            g_hand.nextGrip();
            break;
        case NextionDisplay::Command::PreviousGrip:
            g_hand.previousGrip();
            break;
        case NextionDisplay::Command::SelectGrip:
            if (argument < kGripCount) g_hand.selectGrip(static_cast<GripId>(argument));
            break;
        case NextionDisplay::Command::ToggleHold:
            g_hand.setHold(g_hand.telemetry().mode != ControlMode::Hold);
            break;
        case NextionDisplay::Command::TogglePark:
            if (g_hand.telemetry().awaitingWearer) {
                g_hand.acknowledgeWearerWait();
            } else {
                g_hand.park(g_hand.telemetry().mode != ControlMode::SafeTorqueOff);
            }
            break;
        case NextionDisplay::Command::Calibrate:
            g_hand.startEmgCalibration();
            break;
        case NextionDisplay::Command::Open:
            g_hand.commandAperture(0.0f);
            break;
        case NextionDisplay::Command::Close:
            g_hand.commandAperture(1.0f);
            break;
        case NextionDisplay::Command::RequestRefresh:
        case NextionDisplay::Command::None:
        default:
            break;
    }
}

}

void setup() {
    Serial.begin(jensen::board::kConsoleBaud);

    pinMode(jensen::board::kPinHeartbeatLed, OUTPUT);
    digitalWrite(jensen::board::kPinHeartbeatLed, LOW);

    for (int pin : jensen::board::kPinContact) {
        if (pin >= 0) pinMode(pin, INPUT_PULLUP);
    }

    jensen::analog::begin();
    g_button.begin(jensen::board::kPinButton);
    g_haptics.begin(jensen::board::kPinHaptic, jensen::board::kLedcChannelHaptic);
    g_statusLed.begin(jensen::board::kPinStatusLed, jensen::board::kLedcChannelStatusLed);

    const bool servosOk = g_servos.begin();

    jensen::HandConfig config = jensen::HandConfig::defaults(kDefaultSide);
    const bool storeOk = g_store.begin();
    if (storeOk) {
        jensen::HandConfig stored{};
        if (g_store.load(stored)) {
            config = stored;
        }
    }

    g_hand.begin(config);
    g_haptics.setEnabled(config.hapticsEnabled);

    g_display.begin(Serial2);
    g_cli.begin(Serial, g_hand, g_store, g_servos);

    Serial.printf("servo bus %s, config %s, side %s\r\n", servosOk ? "ok" : "NOT FOUND",
                  storeOk ? "storage ready" : "STORAGE UNAVAILABLE",
                  jensen::handSideName(config.side));
    if (!config.digitsCalibrated()) {
        Serial.println(F("digits are on placeholder endpoints — run 'cal digit <name>' for each"));
    }
    if (!config.emgCalibrated()) {
        Serial.println(F("no electrode calibration stored — run 'cal emg'"));
    }

    esp_task_wdt_init(jensen::board::kWatchdogSeconds, true);
    esp_task_wdt_add(nullptr);

    g_controlClock.start(micros());
}

void loop() {
    const uint32_t nowMicros = micros();
    const uint32_t nowMillis = millis();

    float dt = 0.0f;
    if (g_controlClock.tick(nowMicros, dt)) {
        sampleInputs();
        g_inputs.button = g_button.poll(nowMillis);
        g_inputs.buttonReleased = g_button.confirmedUp();

        const jensen::HandOutputs& outputs = g_hand.update(g_inputs, dt);

        if (g_hand.telemetry().awaitingWearer && g_cli.benchMode()) {
            g_cli.abortDigitCalibration();
        }

        if (!g_cli.benchMode()) {
            applyOutputs(outputs);
        } else {
            g_statusLed.set(jensen::LedPattern::FastBlink);
        }

        if (g_hand.consumeConfigDirty()) {
            g_configDirty = true;
            g_dirtyConfig = g_hand.config();
        }

        esp_task_wdt_reset();
    }

    g_haptics.update(nowMillis);
    g_statusLed.update(nowMillis);
    g_cli.update(nowMillis);

    if (g_configDirty) {
        if (g_store.save(g_dirtyConfig)) {
            Serial.println(F("\r\ncalibration saved"));
        } else {
            Serial.println(F("\r\ncalibration could NOT be saved"));
        }
        g_cli.refreshWorkingConfig();
        g_configDirty = false;
    }

    uint8_t argument = 0;
    const NextionDisplay::Command command = g_display.poll(argument);
    if (command != NextionDisplay::Command::None) handleDisplayCommand(command, argument);
    g_display.update(g_hand.telemetry(), nowMillis);

    if ((nowMillis - g_lastServoPollMillis) >= 250) {
        g_lastServoPollMillis = nowMillis;
        g_servos.poll();
    }

    if ((nowMillis - g_lastHeartbeatMillis) >= 500) {
        g_lastHeartbeatMillis = nowMillis;
        g_heartbeatState = !g_heartbeatState;
        digitalWrite(jensen::board::kPinHeartbeatLed, g_heartbeatState ? HIGH : LOW);
    }
}
