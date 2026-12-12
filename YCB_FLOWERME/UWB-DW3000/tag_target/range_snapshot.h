#pragma once
#include <stdint.h>
#include <string.h>

struct RangeSnapshot {
    int16_t distance_cm[3] = {};
    uint32_t received_ms[3] = {};
    uint8_t mask = 0;
    uint16_t sequence = 0;

    void invalidate()
    {
        memset(distance_cm, 0, sizeof(distance_cm));
        memset(received_ms, 0, sizeof(received_ms));
        mask = 0;
    }

    void publish(const int16_t distances[3], const uint32_t timestamps[3],
                 uint8_t completed_mask)
    {
        memcpy(distance_cm, distances, sizeof(distance_cm));
        memcpy(received_ms, timestamps, sizeof(received_ms));
        mask = completed_mask & 7;
        ++sequence;
    }

    uint16_t age_ms(uint32_t now) const
    {
        uint32_t age = 0;
        if (!mask) return UINT16_MAX;
        for (int i = 0; i < 3; ++i) {
            if ((mask & (1U << i)) && now - received_ms[i] > age)
                age = now - received_ms[i];
        }
        return age > UINT16_MAX ? UINT16_MAX : (uint16_t)age;
    }

    uint8_t valid_mask(uint32_t now, uint32_t max_age_ms) const
    {
        uint8_t valid = mask;
        for (int i = 0; i < 3; ++i) {
            if (distance_cm[i] <= 0 || now - received_ms[i] > max_age_ms)
                valid &= (uint8_t)~(1U << i);
        }
        return valid;
    }
};
