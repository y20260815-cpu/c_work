#pragma once
#include "../../../shared/cir_protocol.h"
#include <algorithm>
#include <cmath>

namespace CirDiagnostics {
constexpr int64_t kTimeoutUs = 2000000;

struct Analysis {
    float noise = 0, peak = 0, first_path = 0;
    uint16_t peak_index = 0;
    int early_index = -1;
    bool usable = false;
};

inline int32_t signed18(const uint8_t *bytes)
{
    const uint32_t value = (uint32_t(bytes[0]) | (uint32_t(bytes[1]) << 8) |
                           (uint32_t(bytes[2]) << 16)) & 0x3ffff;
    return value & 0x20000 ? int32_t(value)-0x40000 : int32_t(value);
}

class Receiver {
public:
    enum class Event { Pending, Complete, Duplicate, Invalid, Conflict, Stale };

    bool expire(int64_t now_us)
    {
        if (active_ && (now_us < started_us_ || now_us-started_us_ > kTimeoutUs)) {
            active_ = false;
            return true;
        }
        return false;
    }

    Event accept(const cir_relay_t &frame, int64_t received_us)
    {
        const auto &p = frame.packet;
        if (!cir_valid(&p) || received_us <= 0) return Event::Invalid;
        const bool same_source = have_identity_ &&
            !memcmp(source_, frame.source_mac, sizeof(source_)) &&
            metadata_.session_id == p.session_id;
        const bool same = same_source && metadata_.capture_id == p.capture_id;
        if (same) {
            if (!active_) return Event::Stale;
            if (expire(received_us)) return Event::Stale;
            cir_packet_t compare = p;
            compare.chunk_index = metadata_.chunk_index;
            compare.crc16 = metadata_.crc16;
            if (memcmp(&metadata_, &compare, offsetof(cir_packet_t, samples))) {
                active_ = false;
                return Event::Conflict;
            }
        } else {
            if (active_) return Event::Conflict;
            if (same_source) {
                const uint32_t delta = p.capture_id-metadata_.capture_id;
                if (!delta || delta >= 0x80000000UL) return Event::Stale;
            }
            metadata_ = p;
            memcpy(source_, frame.source_mac, sizeof(source_));
            have_identity_ = active_ = true;
            started_us_ = received_us;
            mask_ = 0;
        }
        const size_t offset = p.chunk_index*sizeof(p.samples);
        const uint8_t bit = uint8_t(1U << p.chunk_index);
        if (mask_ & bit) {
            if (!memcmp(samples_+offset, p.samples, sizeof(p.samples))) return Event::Duplicate;
            active_ = false;
            return Event::Conflict;
        }
        memcpy(samples_+offset, p.samples, sizeof(p.samples));
        mask_ |= bit;
        if (mask_ != (1U << CIR_CHUNKS)-1) return Event::Pending;
        active_ = false;
        return Event::Complete;
    }

    const cir_packet_t &metadata() const { return metadata_; }
    const uint8_t *source() const { return source_; }

    Analysis analyze() const
    {
        Analysis result;
        float magnitudes[CIR_SAMPLES];
        for (int i = 0; i < CIR_SAMPLES; ++i) {
            magnitudes[i] = std::hypot(float(signed18(samples_+i*6)),
                                       float(signed18(samples_+i*6+3)));
            if (magnitudes[i] > result.peak) {
                result.peak = magnitudes[i];
                result.peak_index = metadata_.start+i;
            }
        }
        result.first_path = metadata_.first_path_raw/64.0f;
        // An early window is only a noise proxy; a truncated capture cannot prove LOS.
        const int before = int(result.first_path)-metadata_.start;
        if (before < 32) return result;
        float baseline[24];
        std::copy(magnitudes, magnitudes+24, baseline);
        std::sort(baseline, baseline+24);
        result.noise = (baseline[11]+baseline[12])*.5f;
        result.usable = result.noise > 0 && result.peak > result.noise*6;
        const float threshold = std::max(1.0f, result.noise*6);
        for (int i = 24; i+2 < before-2; ++i) {
            if (magnitudes[i] > threshold && magnitudes[i+1] > threshold &&
                magnitudes[i+2] > threshold) {
                result.early_index = metadata_.start+i;
                break;
            }
        }
        return result;
    }

private:
    cir_packet_t metadata_ = {};
    uint8_t source_[6] = {}, samples_[CIR_SAMPLES*6] = {};
    uint8_t mask_ = 0;
    bool have_identity_ = false, active_ = false;
    int64_t started_us_ = 0;
};

class QualityCache {
public:
    void observe(const cir_packet_t &metadata, const Analysis &analysis, int64_t now_us)
    {
        if (metadata.anchor >= 3 || !analysis.usable) return;
        entries_[metadata.anchor] = {metadata.session_id,now_us,analysis.early_index >= 0};
    }

    bool reflectionEvidence(uint8_t anchor, uint32_t session, int64_t now_us) const
    {
        if (anchor >= 3) return false;
        const auto &e = entries_[anchor];
        return e.early && e.session == session && e.received_us > 0 &&
            now_us >= e.received_us && now_us-e.received_us <= 3000000;
    }
private:
    struct Entry {
        uint32_t session = 0;
        int64_t received_us = 0;
        bool early = false;
    };
    Entry entries_[3] = {};
};
}
