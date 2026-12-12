#pragma once

#include <stdint.h>

class LiftControl {
public:
    static constexpr uint8_t encode(unsigned keys, bool inhibited = false)
    {
        return inhibited ? 0 : keys == 1 ? 0x28 : keys == 2 ? 0x30 : 0;
    }

    constexpr unsigned update(unsigned keys, bool inhibited)
    {
        if (inhibited) m_release_required = true;
        if (keys == 0) m_release_required = false;
        return inhibited || m_release_required ? 0 : keys;
    }

private:
    bool m_release_required = false;
};
