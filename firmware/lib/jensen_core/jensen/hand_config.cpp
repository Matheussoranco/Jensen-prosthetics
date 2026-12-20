#include "jensen/hand_config.h"
#include <cstring>

namespace jensen {

const char* handSideName(HandSide side) {
    return side == HandSide::Left ? "left" : "right";
}

uint32_t crc32(const void* data, size_t length) {
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < length; ++i) {
        crc ^= bytes[i];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            const uint32_t mask = static_cast<uint32_t>(-static_cast<int32_t>(crc & 1u));
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

namespace {

constexpr uint16_t kDefaultOpenUs = 1200;
constexpr uint16_t kDefaultClosedUs = 1800;
constexpr uint16_t kDefaultGuardLoUs = 1100;
constexpr uint16_t kDefaultGuardHiUs = 1900;

DigitCalibration defaultDigit(bool reversed, bool enabled) {
    DigitCalibration cal{};
    cal.openUs = reversed ? kDefaultClosedUs : kDefaultOpenUs;
    cal.closedUs = reversed ? kDefaultOpenUs : kDefaultClosedUs;
    cal.minUs = kDefaultGuardLoUs;
    cal.maxUs = kDefaultGuardHiUs;
    cal.enabled = enabled;
    return cal;
}

ForceCalibration defaultForce(bool present) {
    ForceCalibration cal{};
    cal.present = present;
    cal.zeroCounts = 60;
    cal.spanCounts = 2600;
    cal.referenceNewtons = 20.0f;
    cal.exponent = 0.85f;
    return cal;
}

constexpr uint16_t gripBit(GripId grip) {
    return static_cast<uint16_t>(1u << static_cast<uint8_t>(grip));
}

}

HandConfig HandConfig::defaults(HandSide side) {
    HandConfig cfg{};
    cfg.magic = kMagic;
    cfg.version = kVersion;
    cfg.side = side;

    const bool mirrored = (side == HandSide::Left);

    cfg.digits[index(Digit::ThumbFlex)] = defaultDigit(mirrored, true);
    cfg.digits[index(Digit::ThumbRot)] = defaultDigit(!mirrored, true);
    cfg.digits[index(Digit::Index)] = defaultDigit(mirrored, true);
    cfg.digits[index(Digit::Middle)] = defaultDigit(mirrored, true);
    cfg.digits[index(Digit::Ring)] = defaultDigit(mirrored, true);
    cfg.digits[index(Digit::Pinky)] = defaultDigit(mirrored, true);
    cfg.digits[index(Digit::Wrist)] = defaultDigit(false, false);

    cfg.digitSpeed[index(Digit::ThumbFlex)] = 2.0f;
    cfg.digitSpeed[index(Digit::ThumbRot)] = 1.2f;
    cfg.digitSpeed[index(Digit::Index)] = 2.2f;
    cfg.digitSpeed[index(Digit::Middle)] = 2.2f;
    cfg.digitSpeed[index(Digit::Ring)] = 2.2f;
    cfg.digitSpeed[index(Digit::Pinky)] = 2.2f;
    cfg.digitSpeed[index(Digit::Wrist)] = 0.8f;

    cfg.emg = EmgConfig{};
    cfg.drive = DriveConfig{};
    cfg.emgFlexor = EmgCalibration{};
    cfg.emgExtensor = EmgCalibration{};
    for (EmgCalibration& calibration : cfg.emgAux) calibration = EmgCalibration{};
    cfg.pattern = PatternConfig{};

    cfg.forceSensor = ForceSensorConfig{};
    cfg.gripForce = GripForceConfig{};
    cfg.force[index(Digit::ThumbFlex)] = defaultForce(true);
    cfg.force[index(Digit::ThumbRot)] = defaultForce(false);
    cfg.force[index(Digit::Index)] = defaultForce(true);
    cfg.force[index(Digit::Middle)] = defaultForce(true);
    cfg.force[index(Digit::Ring)] = defaultForce(false);
    cfg.force[index(Digit::Pinky)] = defaultForce(false);

    cfg.battery = BatteryConfig{};
    cfg.holdGuard = HoldGuardConfig{};
    cfg.motorCurrent = MotorCurrentConfig{};

    cfg.enabledGrips = gripBit(GripId::Rest) | gripBit(GripId::Power) | gripBit(GripId::Pinch) |
                       gripBit(GripId::Tripod) | gripBit(GripId::LateralKey);
    cfg.defaultGrip = GripId::Power;
    cfg.hapticsEnabled = true;
    cfg.idleReleaseEnabled = true;
    cfg.idleTimeoutSeconds = 20.0f;

    cfg.gripForceScale[static_cast<uint8_t>(GripId::Rest)] = 0.50f;
    cfg.gripForceScale[static_cast<uint8_t>(GripId::Power)] = 1.00f;
    cfg.gripForceScale[static_cast<uint8_t>(GripId::Pinch)] = 0.45f;
    cfg.gripForceScale[static_cast<uint8_t>(GripId::Tripod)] = 0.60f;
    cfg.gripForceScale[static_cast<uint8_t>(GripId::LateralKey)] = 0.55f;
    cfg.gripForceScale[static_cast<uint8_t>(GripId::Point)] = 0.50f;
    cfg.gripForceScale[static_cast<uint8_t>(GripId::Hook)] = 1.00f;

    return cfg;
}

bool HandConfig::isValid() const {
    if (magic != kMagic) return false;
    if (version != kVersion) return false;
    if (static_cast<uint8_t>(defaultGrip) >= kGripCount) return false;
    for (uint8_t i = 0; i < kDigitCount; ++i) {
        if (digitSpeed[i] <= 0.0f || digitSpeed[i] > 20.0f) return false;
        if (digits[i].enabled && !digits[i].isValid()) return false;
    }
    if (idleTimeoutSeconds < 0.0f || idleTimeoutSeconds > 3600.0f) return false;
    if (motorCurrent.tripAmps <= 0.0f || motorCurrent.tripAmps > 20.0f) return false;
    if (motorCurrent.clearAmps < 0.0f || motorCurrent.clearAmps > motorCurrent.tripAmps) return false;
    if (motorCurrent.tripSeconds <= 0.0f || motorCurrent.tripSeconds > 10.0f) return false;
    if (motorCurrent.clearSeconds < 0.0f || motorCurrent.clearSeconds > 60.0f) return false;
    if ((motorCurrent.presentMask & static_cast<uint8_t>(~((1u << kDigitCount) - 1u))) != 0) return false;
    if (pattern.siteCount < 3 || pattern.siteCount > kPatternSiteCount) return false;
    if (pattern.signalThreshold <= 0.0f || pattern.signalThreshold > 1.0f) return false;
    if (pattern.releaseThreshold < 0.0f || pattern.releaseThreshold > pattern.signalThreshold) return false;
    if (pattern.maximumDistance <= 0.0f || pattern.maximumDistance > 2.0f) return false;
    if (pattern.ambiguityMargin < 0.0f || pattern.ambiguityMargin > 2.0f) return false;
    if (pattern.holdSeconds < 0.0f || pattern.holdSeconds > 5.0f) return false;
    if (pattern.enabled) {
        for (uint8_t i = 0; i < pattern.siteCount - 2; ++i) {
            if (!emgAux[i].isUsable()) return false;
        }
    }
    return true;
}

bool HandConfig::digitsCalibrated() const {
    const Digit required[] = {Digit::ThumbFlex, Digit::Index, Digit::Middle, Digit::Ring,
                              Digit::Pinky};
    for (Digit d : required) {
        const DigitCalibration& cal = digits[index(d)];
        if (!cal.enabled || !cal.isValid()) return false;
    }
    return true;
}

bool HandConfig::emgCalibrated() const {
    if (!emgFlexor.isUsable()) return false;
    if (drive.mode == DriveMode::DualChannel && !emgExtensor.isUsable()) return false;
    return true;
}

uint32_t HandConfig::checksum() const {
    uint8_t buffer[1024];
    size_t written = 0;
    serialize(buffer, sizeof(buffer), written);
    return crc32(buffer, written);
}

void HandConfig::serialize(uint8_t* out, size_t maxLen, size_t& written) const {
    written = 0;
    writeUint32(out, maxLen, written, magic);
    writeUint16(out, maxLen, written, version);
    writeUint8(out, maxLen, written, static_cast<uint8_t>(side));
    writeUint8(out, maxLen, written, reserved0);

    for (uint8_t i = 0; i < kDigitCount; ++i) {
        const DigitCalibration& d = digits[i];
        writeUint16(out, maxLen, written, d.openUs);
        writeUint16(out, maxLen, written, d.closedUs);
        writeUint16(out, maxLen, written, d.minUs);
        writeUint16(out, maxLen, written, d.maxUs);
        writeUint8(out, maxLen, written, d.enabled ? 1 : 0);
    }

    for (uint8_t i = 0; i < kDigitCount; ++i) {
        writeFloat(out, maxLen, written, digitSpeed[i]);
    }

    writeFloat(out, maxLen, written, emg.attackSeconds);
    writeFloat(out, maxLen, written, emg.releaseSeconds);
    writeFloat(out, maxLen, written, emg.noiseMargin);
    writeFloat(out, maxLen, written, emg.deadband);
    writeFloat(out, maxLen, written, emg.gamma);

    writeUint8(out, maxLen, written, static_cast<uint8_t>(drive.mode));
    writeFloat(out, maxLen, written, drive.closeSpeed);
    writeFloat(out, maxLen, written, drive.openSpeed);
    writeFloat(out, maxLen, written, drive.singleOpenBelow);
    writeFloat(out, maxLen, written, drive.singleHoldBelow);
    writeFloat(out, maxLen, written, drive.coContractionLevel);
    writeFloat(out, maxLen, written, drive.coContractionSeconds);
    writeFloat(out, maxLen, written, drive.coContractionReleaseLevel);
    writeUint8(out, maxLen, written, drive.coContractionEnabled ? 1 : 0);

    writeFloat(out, maxLen, written, emgFlexor.baselineCounts);
    writeFloat(out, maxLen, written, emgFlexor.noiseCounts);
    writeFloat(out, maxLen, written, emgFlexor.mvcCounts);
    writeUint8(out, maxLen, written, emgFlexor.valid ? 1 : 0);

    writeFloat(out, maxLen, written, emgExtensor.baselineCounts);
    writeFloat(out, maxLen, written, emgExtensor.noiseCounts);
    writeFloat(out, maxLen, written, emgExtensor.mvcCounts);
    writeUint8(out, maxLen, written, emgExtensor.valid ? 1 : 0);

    for (uint8_t i = 0; i < kPatternSiteCount - 2; ++i) {
        writeFloat(out, maxLen, written, emgAux[i].baselineCounts);
        writeFloat(out, maxLen, written, emgAux[i].noiseCounts);
        writeFloat(out, maxLen, written, emgAux[i].mvcCounts);
        writeUint8(out, maxLen, written, emgAux[i].valid ? 1 : 0);
    }

    writeUint8(out, maxLen, written, pattern.enabled ? 1 : 0);
    writeFloat(out, maxLen, written, pattern.signalThreshold);
    writeFloat(out, maxLen, written, pattern.releaseThreshold);
    writeFloat(out, maxLen, written, pattern.maximumDistance);
    writeFloat(out, maxLen, written, pattern.ambiguityMargin);
    writeFloat(out, maxLen, written, pattern.holdSeconds);
    writeUint8(out, maxLen, written, pattern.siteCount);
    for (uint8_t i = 0; i < kGripCount; ++i) {
        const PatternTemplate& t = pattern.templates[i];
        for (uint8_t j = 0; j < kPatternSiteCount; ++j) {
            writeFloat(out, maxLen, written, t.centroid[j]);
        }
        writeUint8(out, maxLen, written, t.valid ? 1 : 0);
    }

    writeFloat(out, maxLen, written, forceSensor.smoothingSeconds);
    writeFloat(out, maxLen, written, forceSensor.derivativeSeconds);
    writeFloat(out, maxLen, written, forceSensor.contactOnNewtons);
    writeFloat(out, maxLen, written, forceSensor.contactOffNewtons);
    writeFloat(out, maxLen, written, forceSensor.slipRateNewtonsPerSec);

    writeFloat(out, maxLen, written, gripForce.targetNewtons);
    writeFloat(out, maxLen, written, gripForce.maxNewtons);
    writeFloat(out, maxLen, written, gripForce.proportionalGain);
    writeFloat(out, maxLen, written, gripForce.integralGain);
    writeFloat(out, maxLen, written, gripForce.releasePerSecond);
    writeFloat(out, maxLen, written, gripForce.slipTightenStep);
    writeFloat(out, maxLen, written, gripForce.minLimit);
    writeFloat(out, maxLen, written, gripForce.windupMargin);

    for (uint8_t i = 0; i < kGraspDigitCount; ++i) {
        const ForceCalibration& f = force[i];
        writeUint8(out, maxLen, written, f.present ? 1 : 0);
        writeUint16(out, maxLen, written, f.zeroCounts);
        writeUint16(out, maxLen, written, f.spanCounts);
        writeFloat(out, maxLen, written, f.referenceNewtons);
        writeFloat(out, maxLen, written, f.exponent);
    }

    writeUint8(out, maxLen, written, battery.cellCount);
    writeFloat(out, maxLen, written, battery.warnCellVolts);
    writeFloat(out, maxLen, written, battery.criticalCellVolts);
    writeFloat(out, maxLen, written, battery.hysteresisVolts);
    writeFloat(out, maxLen, written, battery.smoothingSeconds);

    writeFloat(out, maxLen, written, holdGuard.engageNewtons);
    writeFloat(out, maxLen, written, holdGuard.holdSeconds);
    writeFloat(out, maxLen, written, holdGuard.coolSeconds);
    writeFloat(out, maxLen, written, holdGuard.backoffScale);

    writeUint8(out, maxLen, written, motorCurrent.presentMask);
    writeFloat(out, maxLen, written, motorCurrent.tripAmps);
    writeFloat(out, maxLen, written, motorCurrent.clearAmps);
    writeFloat(out, maxLen, written, motorCurrent.tripSeconds);
    writeFloat(out, maxLen, written, motorCurrent.clearSeconds);
    writeFloat(out, maxLen, written, motorCurrent.stallDutyThreshold);
    writeFloat(out, maxLen, written, motorCurrent.stallTimeThreshold);

    writeUint16(out, maxLen, written, enabledGrips);
    writeUint8(out, maxLen, written, static_cast<uint8_t>(defaultGrip));
    writeUint8(out, maxLen, written, hapticsEnabled ? 1 : 0);
    writeUint8(out, maxLen, written, idleReleaseEnabled ? 1 : 0);
    writeFloat(out, maxLen, written, idleTimeoutSeconds);

    for (uint8_t i = 0; i < kGripCount; ++i) {
        writeFloat(out, maxLen, written, gripForceScale[i]);
    }
}

bool HandConfig::deserialize(const uint8_t* in, size_t len) {
    size_t offset = 0;
    uint32_t m;
    if (!readUint32(in, len, offset, m)) return false;
    magic = m;
    if (!readUint16(in, len, offset, version)) return false;
    uint8_t s;
    if (!readUint8(in, len, offset, s)) return false;
    side = static_cast<HandSide>(s);
    if (!readUint8(in, len, offset, reserved0)) return false;

    for (uint8_t i = 0; i < kDigitCount; ++i) {
        uint16_t openUs, closedUs, minUs, maxUs;
        uint8_t en;
        if (!readUint16(in, len, offset, openUs)) return false;
        if (!readUint16(in, len, offset, closedUs)) return false;
        if (!readUint16(in, len, offset, minUs)) return false;
        if (!readUint16(in, len, offset, maxUs)) return false;
        if (!readUint8(in, len, offset, en)) return false;
        digits[i].openUs = openUs;
        digits[i].closedUs = closedUs;
        digits[i].minUs = minUs;
        digits[i].maxUs = maxUs;
        digits[i].enabled = (en != 0);
    }

    for (uint8_t i = 0; i < kDigitCount; ++i) {
        if (!readFloat(in, len, offset, digitSpeed[i])) return false;
    }

    if (!readFloat(in, len, offset, emg.attackSeconds)) return false;
    if (!readFloat(in, len, offset, emg.releaseSeconds)) return false;
    if (!readFloat(in, len, offset, emg.noiseMargin)) return false;
    if (!readFloat(in, len, offset, emg.deadband)) return false;
    if (!readFloat(in, len, offset, emg.gamma)) return false;

    uint8_t dm;
    if (!readUint8(in, len, offset, dm)) return false;
    drive.mode = static_cast<DriveMode>(dm);
    if (!readFloat(in, len, offset, drive.closeSpeed)) return false;
    if (!readFloat(in, len, offset, drive.openSpeed)) return false;
    if (!readFloat(in, len, offset, drive.singleOpenBelow)) return false;
    if (!readFloat(in, len, offset, drive.singleHoldBelow)) return false;
    if (!readFloat(in, len, offset, drive.coContractionLevel)) return false;
    if (!readFloat(in, len, offset, drive.coContractionSeconds)) return false;
    if (!readFloat(in, len, offset, drive.coContractionReleaseLevel)) return false;
    if (!readUint8(in, len, offset, dm)) return false;
    drive.coContractionEnabled = (dm != 0);

    if (!readFloat(in, len, offset, emgFlexor.baselineCounts)) return false;
    if (!readFloat(in, len, offset, emgFlexor.noiseCounts)) return false;
    if (!readFloat(in, len, offset, emgFlexor.mvcCounts)) return false;
    if (!readUint8(in, len, offset, s)) return false;
    emgFlexor.valid = (s != 0);

    if (!readFloat(in, len, offset, emgExtensor.baselineCounts)) return false;
    if (!readFloat(in, len, offset, emgExtensor.noiseCounts)) return false;
    if (!readFloat(in, len, offset, emgExtensor.mvcCounts)) return false;
    if (!readUint8(in, len, offset, s)) return false;
    emgExtensor.valid = (s != 0);

    for (uint8_t i = 0; i < kPatternSiteCount - 2; ++i) {
        if (!readFloat(in, len, offset, emgAux[i].baselineCounts)) return false;
        if (!readFloat(in, len, offset, emgAux[i].noiseCounts)) return false;
        if (!readFloat(in, len, offset, emgAux[i].mvcCounts)) return false;
        if (!readUint8(in, len, offset, s)) return false;
        emgAux[i].valid = (s != 0);
    }

    if (!readUint8(in, len, offset, s)) return false;
    pattern.enabled = (s != 0);
    if (!readFloat(in, len, offset, pattern.signalThreshold)) return false;
    if (!readFloat(in, len, offset, pattern.releaseThreshold)) return false;
    if (!readFloat(in, len, offset, pattern.maximumDistance)) return false;
    if (!readFloat(in, len, offset, pattern.ambiguityMargin)) return false;
    if (!readFloat(in, len, offset, pattern.holdSeconds)) return false;
    if (!readUint8(in, len, offset, pattern.siteCount)) return false;
    for (uint8_t i = 0; i < kGripCount; ++i) {
        for (uint8_t j = 0; j < kPatternSiteCount; ++j) {
            if (!readFloat(in, len, offset, pattern.templates[i].centroid[j])) return false;
        }
        if (!readUint8(in, len, offset, s)) return false;
        pattern.templates[i].valid = (s != 0);
    }

    if (!readFloat(in, len, offset, forceSensor.smoothingSeconds)) return false;
    if (!readFloat(in, len, offset, forceSensor.derivativeSeconds)) return false;
    if (!readFloat(in, len, offset, forceSensor.contactOnNewtons)) return false;
    if (!readFloat(in, len, offset, forceSensor.contactOffNewtons)) return false;
    if (!readFloat(in, len, offset, forceSensor.slipRateNewtonsPerSec)) return false;

    if (!readFloat(in, len, offset, gripForce.targetNewtons)) return false;
    if (!readFloat(in, len, offset, gripForce.maxNewtons)) return false;
    if (!readFloat(in, len, offset, gripForce.proportionalGain)) return false;
    if (!readFloat(in, len, offset, gripForce.integralGain)) return false;
    if (!readFloat(in, len, offset, gripForce.releasePerSecond)) return false;
    if (!readFloat(in, len, offset, gripForce.slipTightenStep)) return false;
    if (!readFloat(in, len, offset, gripForce.minLimit)) return false;
    if (!readFloat(in, len, offset, gripForce.windupMargin)) return false;

    for (uint8_t i = 0; i < kGraspDigitCount; ++i) {
        uint8_t p;
        if (!readUint8(in, len, offset, p)) return false;
        force[i].present = (p != 0);
        if (!readUint16(in, len, offset, force[i].zeroCounts)) return false;
        if (!readUint16(in, len, offset, force[i].spanCounts)) return false;
        if (!readFloat(in, len, offset, force[i].referenceNewtons)) return false;
        if (!readFloat(in, len, offset, force[i].exponent)) return false;
    }

    if (!readUint8(in, len, offset, battery.cellCount)) return false;
    if (!readFloat(in, len, offset, battery.warnCellVolts)) return false;
    if (!readFloat(in, len, offset, battery.criticalCellVolts)) return false;
    if (!readFloat(in, len, offset, battery.hysteresisVolts)) return false;
    if (!readFloat(in, len, offset, battery.smoothingSeconds)) return false;

    if (!readFloat(in, len, offset, holdGuard.engageNewtons)) return false;
    if (!readFloat(in, len, offset, holdGuard.holdSeconds)) return false;
    if (!readFloat(in, len, offset, holdGuard.coolSeconds)) return false;
    if (!readFloat(in, len, offset, holdGuard.backoffScale)) return false;

    if (!readUint8(in, len, offset, motorCurrent.presentMask)) return false;
    if (!readFloat(in, len, offset, motorCurrent.tripAmps)) return false;
    if (!readFloat(in, len, offset, motorCurrent.clearAmps)) return false;
    if (!readFloat(in, len, offset, motorCurrent.tripSeconds)) return false;
    if (!readFloat(in, len, offset, motorCurrent.clearSeconds)) return false;
    if (!readFloat(in, len, offset, motorCurrent.stallDutyThreshold)) return false;
    if (!readFloat(in, len, offset, motorCurrent.stallTimeThreshold)) return false;

    if (!readUint16(in, len, offset, enabledGrips)) return false;
    if (!readUint8(in, len, offset, s)) return false;
    defaultGrip = static_cast<GripId>(s);
    if (!readUint8(in, len, offset, s)) return false;
    hapticsEnabled = (s != 0);
    if (!readUint8(in, len, offset, s)) return false;
    idleReleaseEnabled = (s != 0);
    if (!readFloat(in, len, offset, idleTimeoutSeconds)) return false;

    for (uint8_t i = 0; i < kGripCount; ++i) {
        if (!readFloat(in, len, offset, gripForceScale[i])) return false;
    }

    return true;
}

void HandConfig::writeFloat(uint8_t* out, size_t maxLen, size_t& written, float value) {
    if (written + 4 > maxLen) return;
    uint32_t bits;
    std::memcpy(&bits, &value, 4);
    writeUint32(out, maxLen, written, bits);
}

void HandConfig::writeUint32(uint8_t* out, size_t maxLen, size_t& written, uint32_t value) {
    if (written + 4 > maxLen) return;
    out[written++] = static_cast<uint8_t>(value & 0xFF);
    out[written++] = static_cast<uint8_t>((value >> 8) & 0xFF);
    out[written++] = static_cast<uint8_t>((value >> 16) & 0xFF);
    out[written++] = static_cast<uint8_t>((value >> 24) & 0xFF);
}

void HandConfig::writeUint16(uint8_t* out, size_t maxLen, size_t& written, uint16_t value) {
    if (written + 2 > maxLen) return;
    out[written++] = static_cast<uint8_t>(value & 0xFF);
    out[written++] = static_cast<uint8_t>((value >> 8) & 0xFF);
}

void HandConfig::writeUint8(uint8_t* out, size_t maxLen, size_t& written, uint8_t value) {
    if (written + 1 > maxLen) return;
    out[written++] = value;
}

bool HandConfig::readFloat(const uint8_t* in, size_t len, size_t& offset, float& value) {
    uint32_t bits;
    if (!readUint32(in, len, offset, bits)) return false;
    std::memcpy(&value, &bits, 4);
    return true;
}

bool HandConfig::readUint32(const uint8_t* in, size_t len, size_t& offset, uint32_t& value) {
    if (offset + 4 > len) return false;
    value = static_cast<uint32_t>(in[offset]) |
            (static_cast<uint32_t>(in[offset + 1]) << 8) |
            (static_cast<uint32_t>(in[offset + 2]) << 16) |
            (static_cast<uint32_t>(in[offset + 3]) << 24);
    offset += 4;
    return true;
}

bool HandConfig::readUint16(const uint8_t* in, size_t len, size_t& offset, uint16_t& value) {
    if (offset + 2 > len) return false;
    value = static_cast<uint16_t>(in[offset]) |
            (static_cast<uint16_t>(in[offset + 1]) << 8);
    offset += 2;
    return true;
}

bool HandConfig::readUint8(const uint8_t* in, size_t len, size_t& offset, uint8_t& value) {
    if (offset + 1 > len) return false;
    value = in[offset];
    offset += 1;
    return true;
}

}
