#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>

namespace TagCir {
constexpr uint16_t kAccumulatorSamples = 1016;
constexpr uint16_t kSamples = 128;
constexpr uint16_t kBeforeFirstPath = 48;
constexpr size_t kBytes = kSamples*6+1;

inline int32_t signed18(const uint8_t *bytes)
{
    const uint32_t value = (uint32_t(bytes[0]) | (uint32_t(bytes[1]) << 8) |
                            (uint32_t(bytes[2]) << 16)) & 0x3ffff;
    return value & 0x20000 ? int32_t(value)-0x40000 : int32_t(value);
}

inline bool window(uint16_t first_path_raw, uint16_t &start)
{
    const uint16_t index = first_path_raw >> 6;
    if (index >= kAccumulatorSamples) return false;
    start = index > kBeforeFirstPath ? index-kBeforeFirstPath : 0;
    if (start+kSamples > kAccumulatorSamples) start = kAccumulatorSamples-kSamples;
    return true;
}

inline int formatData(char *line, size_t capacity, uint32_t id, uint16_t offset,
                      const uint8_t *bytes, uint16_t count)
{
    if (!count || count > 4 || offset+count > kSamples) return -1;
    int used = snprintf(line, capacity, "[CIR_DATA] id=%lu off=%u hex=",
                        (unsigned long)id, offset);
    if (used < 0 || size_t(used) >= capacity) return -1;
    for (uint16_t i = 0; i < count*6; ++i) {
        const int written = snprintf(line+used, capacity-size_t(used), "%02X", bytes[i]);
        if (written != 2 || size_t(used+written) >= capacity) return -1;
        used += written;
    }
    if (size_t(used)+2 > capacity) return -1;
    line[used++] = '\n';
    line[used] = '\0';
    return used;
}
}
