#pragma once
#include <stdint.h>
#include <stdio.h>
#include "tag_ds_twr_protocol.h"

struct DsRxDiagnostic {
    uint32_t status = 0, peak = 0, power = 0, f1 = 0, f2 = 0, f3 = 0;
    uint16_t first_path = 0, accumulated = 0;
    uint8_t ip_status = 0;
    int16_t clock_offset = 0;
    int16_t sts_quality = 0;
    bool sts_good = false;
    bool captured = false;
};

struct DsExchangeDiagnostic {
    uint16_t peer = 0;
    uint8_t sequence = 0;
    uint32_t poll_tx = 0, response_rx = 0, final_tx = 0;
    uint32_t poll_rx = 0, response_tx = 0, final_rx = 0;
    uint32_t scheduled_tx = 0, actual_tx = 0;
    bool tx_captured = false, intervals_captured = false;
    DsRxDiagnostic first_rx, second_rx;
};

inline int64_t ds_tx_delta(uint32_t actual, uint32_t scheduled)
{
    const uint32_t delta = actual-scheduled;
    return delta <= INT32_MAX ? (int64_t)delta : (int64_t)delta-0x100000000LL;
}

inline int ds_format_exchange(char *buffer, size_t size, const char *node,
                              const DsExchangeDiagnostic &d)
{
    return snprintf(buffer, size,
        "[DS_DIAG] node=%s peer=%04X seq=%u tx_valid=%u tx_expected=%lu tx_actual=%lu tx_delta=%lld intervals_valid=%u pt=%lu sr=%lu ft=%lu pr=%lu st=%lu fr=%lu ra=%lu rb=%lu da=%lu db=%lu\n",
        node, d.peer, d.sequence, d.tx_captured,
        (unsigned long)d.scheduled_tx, (unsigned long)d.actual_tx,
        (long long)ds_tx_delta(d.actual_tx,d.scheduled_tx), d.intervals_captured,
        (unsigned long)d.poll_tx, (unsigned long)d.response_rx, (unsigned long)d.final_tx,
        (unsigned long)d.poll_rx, (unsigned long)d.response_tx, (unsigned long)d.final_rx,
        (unsigned long)(d.response_rx-d.poll_tx), (unsigned long)(d.final_rx-d.response_tx),
        (unsigned long)(d.final_tx-d.response_rx), (unsigned long)(d.response_tx-d.poll_rx));
}

inline int ds_format_rx(char *buffer, size_t size, const char *node,
                        uint16_t peer, uint8_t sequence, const char *frame,
                        const DsRxDiagnostic &d)
{
    return snprintf(buffer,size,
        "[DS_RX] node=%s peer=%04X seq=%u frame=%s captured=%u status=%08lX ip_status=%02X fp=%u peak=%lu power=%lu f1=%lu f2=%lu f3=%lu accum=%u clock_raw=%d sts_good=%u sts_quality=%d\n",
        node,peer,sequence,frame,d.captured,(unsigned long)d.status,d.ip_status,
        d.first_path,(unsigned long)d.peak,(unsigned long)d.power,
        (unsigned long)d.f1,(unsigned long)d.f2,(unsigned long)d.f3,
        d.accumulated,d.clock_offset,d.sts_good,d.sts_quality);
}

inline DsRxDiagnostic ds_capture_rx(uint32_t status)
{
    dwt_rxdiag_t radio = {};
    dwt_readdiagnostics(&radio);
    DsRxDiagnostic result;
    result.status = status;
    result.ip_status = radio.ipatovRxStatus;
    result.first_path = radio.ipatovFpIndex;
    result.peak = radio.ipatovPeak;
    result.power = radio.ipatovPower;
    result.f1 = radio.ipatovF1;
    result.f2 = radio.ipatovF2;
    result.f3 = radio.ipatovF3;
    result.accumulated = radio.ipatovAccumCount;
    result.clock_offset = dwt_readclockoffset();
    result.captured = true;
    return result;
}
