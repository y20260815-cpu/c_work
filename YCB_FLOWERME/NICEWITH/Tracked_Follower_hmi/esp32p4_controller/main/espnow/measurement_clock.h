#pragma once
#include "tag_remote_protocol.h"

namespace TagRemoteProtocol {
struct MeasurementClock {
    bool initialized = false;
    uint32_t session = 0;
    uint8_t tag = 0;
    uint16_t sequence = 0;
    int64_t sampled_us = 0;
    bool session_changed = false;

    bool observe(const Sample &sample, int64_t received_us)
    {
        session_changed = false;
        if (sample.version != EZRT_V3_VERSION && sample.version != EZRT_V4_VERSION &&
            sample.version != EZRT_V5_VERSION && sample.version != EZRT_V6_VERSION) {
            sampled_us = received_us;
            return true;
        }
        const int64_t timestamp = received_us - sample.measurement_age_ms * 1000LL;
        session_changed = !initialized || session != sample.session_id || tag != sample.tag_id;
        const uint16_t delta = (uint16_t)(sample.measurement_sequence - sequence);
        if (session_changed || (delta != 0 && delta < 0x8000)) {
            initialized = true;
            session = sample.session_id;
            tag = sample.tag_id;
            sequence = sample.measurement_sequence;
            sampled_us = timestamp;
            return true;
        }
        // A repeated packet can shorten, but never extend, sample lifetime.
        if (delta == 0 && timestamp < sampled_us) sampled_us = timestamp;
        return false;
    }

    bool fresh(int64_t now_us) const
    {
        return sampled_us > 0 && now_us >= sampled_us &&
               now_us - sampled_us <= 300000;
    }
};
}
