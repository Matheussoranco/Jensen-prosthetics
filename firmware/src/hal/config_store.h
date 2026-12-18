#pragma once

#include <cstdint>

#include "jensen/hand_config.h"

namespace jensen {

class ConfigStore {
public:
    bool begin();

    bool load(HandConfig& out);

    bool save(const HandConfig& config);

    bool erase();

    uint8_t activeSlot() const { return activeSlot_; }
    uint32_t saveCount() const { return saveCount_; }

private:
    struct Record {
        uint32_t crc;
        uint32_t sequence;
        HandConfig config;
    };

    bool readSlot(uint8_t slot, Record& out) const;
    bool writeSlot(uint8_t slot, const Record& record);

    bool ready_ = false;
    uint8_t activeSlot_ = 0;
    uint32_t sequence_ = 0;
    uint32_t saveCount_ = 0;
};

}
