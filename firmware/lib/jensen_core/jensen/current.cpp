#include "jensen/current.h"
#include "jensen/util.h"

namespace jensen {

void MotorCurrentGuard::configure(const MotorCurrentConfig& config, bool present) {
    config_ = config;
    config_.tripAmps = clamp(config_.tripAmps, 0.05f, 20.0f);
    config_.clearAmps = clamp(config_.clearAmps, 0.0f, config_.tripAmps);
    config_.tripSeconds = clamp(config_.tripSeconds, 0.01f, 10.0f);
    config_.clearSeconds = clamp(config_.clearSeconds, 0.0f, 60.0f);
    config_.stallDutyThreshold = clamp(config_.stallDutyThreshold, 0.0f, 1.0f);
    config_.stallTimeThreshold = clamp(config_.stallTimeThreshold, 0.01f, 30.0f);
    present_ = present;
    if (!present_) reset();
}

void MotorCurrentGuard::reset() {
    stalled_ = false;
    amps_ = 0.0f;
    highTimer_ = 0.0f;
    clearTimer_ = 0.0f;
    dutyTimer_ = 0.0f;
    stallCount_ = 0;
}

void MotorCurrentGuard::update(float amps, bool energised, float dt) {
    amps_ = amps > 0.0f ? amps : 0.0f;
    if (!present_ || !energised || dt <= 0.0f) {
        highTimer_ = 0.0f;
        clearTimer_ = 0.0f;
        return;
    }

    if (stalled_) {
        if (amps_ <= config_.clearAmps) {
            clearTimer_ += dt;
            if (clearTimer_ >= config_.clearSeconds) {
                stalled_ = false;
                highTimer_ = 0.0f;
                clearTimer_ = 0.0f;
            }
        } else {
            clearTimer_ = 0.0f;
        }
        return;
    }

    if (amps_ >= config_.tripAmps) {
        highTimer_ += dt;
        if (highTimer_ >= config_.tripSeconds) {
            stalled_ = true;
            clearTimer_ = 0.0f;
            ++stallCount_;
        }
    } else {
        highTimer_ = 0.0f;
    }
}

void MotorCurrentGuard::updateDuty(float dutyCycle, bool energised, float dt) {
    // Duty-cycle watchdog: the fallback detection path for boards without
    // current sensing. When a current sensor IS present, update() owns stall
    // detection — measured amps beat a duty heuristic.
    if (present_ || !energised || dt <= 0.0f) {
        dutyTimer_ = 0.0f;
        return;
    }

    // Latched until reset(): once the stalled servo's pulse is zeroed the duty
    // signal no longer reflects the load, so an auto-clear (as the current path
    // does on amps drop) would always fire right after power cut and the servo
    // would re-stall in a cycle. A suspected stall needs an explicit recovery.
    if (stalled_) {
        return;
    }

    if (dutyCycle >= config_.stallDutyThreshold) {
        dutyTimer_ += dt;
        if (dutyTimer_ >= config_.stallTimeThreshold) {
            stalled_ = true;
            ++stallCount_;
        }
    } else {
        dutyTimer_ = 0.0f;
    }
}

}
