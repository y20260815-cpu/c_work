#pragma once
#include <cmath>
#include <cstdio>
#include "../shared/ds_ranging_diagnostics.h"

struct TagRxPower {
    double first_path_dbm = 0, received_dbm = 0, difference_db = 0;
    bool valid = false;
    const char *reason = "NOT_CAPTURED";
};

inline TagRxPower tag_rx_power(const DsRxDiagnostic &rx, unsigned dgc)
{
    TagRxPower result;
    if (!rx.captured) return result;
    if (rx.ip_status != 0) { result.reason = "IP_STATUS"; return result; }
    if (dgc > 7) { result.reason = "DGC_INVALID"; return result; }
    if (!rx.accumulated) { result.reason = "ACCUM_ZERO"; return result; }
    if (!rx.power) { result.reason = "POWER_ZERO"; return result; }
    const double f1 = rx.f1 / 4.0, f2 = rx.f2 / 4.0, f3 = rx.f3 / 4.0;
    const double first = f1*f1 + f2*f2 + f3*f3;
    if (first == 0) { result.reason = "FIRST_PATH_ZERO"; return result; }
    const double count_squared = (double)rx.accumulated * rx.accumulated;
    // Current non-SCP Ipatov configuration uses the 121.7 dB constant.
    const double offset = 6.0*dgc - 121.7;
    result.first_path_dbm = 10.0*std::log10(first/count_squared) + offset;
    result.received_dbm = 10.0*std::log10(rx.power*2097152.0/count_squared) + offset;
    result.difference_db = 10.0*std::log10(rx.power*2097152.0/first);
    if (!std::isfinite(result.first_path_dbm) || !std::isfinite(result.received_dbm) ||
        !std::isfinite(result.difference_db)) {
        result.reason = "NONFINITE";
        return result;
    }
    result.valid = true;
    result.reason = "OK";
    return result;
}

inline int tag_format_rx_power(char *line, size_t size, uint16_t peer, uint8_t sequence,
                                uint16_t measurement, bool range_valid, int raw_cm,
                                const char *frame, const DsRxDiagnostic &rx, unsigned dgc)
{
    const auto power = tag_rx_power(rx,dgc);
    if (!power.valid)
        return snprintf(line,size,
            "[DS_POWER] peer=%04X seq=%u measurement=%u frame=%s range_valid=%u raw_cm=%d power_valid=0 reason=%s accum=%u dgc=%u\n",
            peer,sequence,measurement,frame,range_valid,raw_cm,power.reason,rx.accumulated,dgc);
    return snprintf(line,size,
        "[DS_POWER] peer=%04X seq=%u measurement=%u frame=%s range_valid=%u raw_cm=%d power_valid=1 reason=OK fp_dbm=%.2f rx_dbm=%.2f delta_db=%.2f accum=%u dgc=%u\n",
        peer,sequence,measurement,frame,range_valid,raw_cm,
        power.first_path_dbm,power.received_dbm,power.difference_db,rx.accumulated,dgc);
}
