#pragma once

#include <cstdint>

#include "jensen/filter.h"
#include "jensen/util.h"

namespace jensen {

struct EmgCalibration {
    float baselineCounts = 0.0f;
    float noiseCounts = 0.0f;
    float mvcCounts = 0.0f;
    bool valid = false;

    bool isUsable() const;
};

struct EmgConfig {
    float attackSeconds = 0.030f;
    float releaseSeconds = 0.150f;
    float noiseMargin = 1.6f;
    float deadband = 0.08f;
    float gamma = 1.35f;
};

class EmgChannel {
public:
    void configure(const EmgConfig& config);
    const EmgConfig& config() const { return config_; }

    void setCalibration(const EmgCalibration& calibration);
    const EmgCalibration& calibration() const { return calibration_; }

    void reset();


    void beginCalibration();
    void observeRest(float rawCounts, float dt);
    void observeEffort(float rawCounts, float dt);
    EmgCalibration finishCalibration();
    bool calibrating() const { return calibrating_; }


    float update(float rawCounts, float dt);

    float activation() const { return activation_; }
    float envelope() const { return envelope_.value(); }
    float raw() const { return raw_; }

    float normalized() const { return normalized_; }

private:
    float floorCounts() const;

    EmgConfig config_{};
    EmgCalibration calibration_{};
    Median3 despike_{};
    Envelope envelope_{};

    float raw_ = 0.0f;
    float normalized_ = 0.0f;
    float activation_ = 0.0f;

    bool calibrating_ = false;
    double restSum_ = 0.0;
    uint32_t restCount_ = 0;
    float restPeakEnvelope_ = 0.0f;
    float effortPeakEnvelope_ = 0.0f;
};

enum class DriveMode : uint8_t {
    DualChannel,
    SingleChannel,
};

struct DriveConfig {
    DriveMode mode = DriveMode::DualChannel;

    float closeSpeed = 2.2f;
    float openSpeed = 2.8f;

    float singleOpenBelow = 0.12f;
    float singleHoldBelow = 0.32f;

    float coContractionLevel = 0.55f;
    float coContractionSeconds = 0.20f;
    float coContractionReleaseLevel = 0.30f;
    bool coContractionEnabled = true;
};

class ProportionalDrive {
public:
    void configure(const DriveConfig& config);
    const DriveConfig& config() const { return config_; }

    void reset();

    float update(float flex, float ext, float dt);

    float velocity() const { return velocity_; }

    bool coContracting() const { return coActive_; }

    bool consumeCoContraction();

private:
    float dualChannelVelocity(float flex, float ext) const;
    float singleChannelVelocity(float flex) const;
    void updateCoContraction(float flex, float ext, float dt);

    DriveConfig config_{};
    float velocity_ = 0.0f;
    float coTimer_ = 0.0f;
    bool coActive_ = false;
    bool coArmed_ = true;
    bool coEvent_ = false;
};

}
