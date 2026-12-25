#pragma once
#include "anchor_calibration_protocol.h"

/* Common MAC header: sequence[2], PAN[3..4], destination[5..6],
 * source[7..8], function[9]. All timestamps are low 32 DW ticks.
 * RESPONSE: poll RX[10], response TX[14].
 * FINAL: poll TX[10], response RX[14], final TX[18].
 * RESULT: poll RX[10], response TX[14], final RX[18].
 * All four frames carry version[22]; bytes[23..24] are hardware FCS.
 * Responder schedules RESPONSE and initiator FINAL at RX + 3500 UUS.
 * RESULT is immediate after FINAL; source/destination/sequence must match.
 */
#define DS_POLL 0xD5
#define DS_RESPONSE 0xD6
#define DS_FINAL 0xD7
#define DS_RESULT 0xD8
#define DS_VERSION 1
// 1 = tag polls anchors back-to-back without master beacons (no TDMA sync).
// The tag and every anchor must be built with the same value.
#ifndef UWB_BEACONLESS
#define UWB_BEACONLESS 1
#endif
#define DS_DATA_LEN 23
#define DS_FRAME_LEN 25
#define DS_REPLY_UUS 3500
#define DS_RX_TIMEOUT_UUS 5500
#define DS_RESULT_TURNAROUND_US 400

/* Appended to DS_RESULT so the initiator can distinguish a missed POLL from
 * a lost RESPONSE/FINAL/RESULT.  TX-result counters describe completed prior
 * exchanges because the current RESULT outcome is not known until after TX. */
typedef struct __attribute__((packed)) {
    uint32_t poll_rx;
    uint32_t response_tx_ok;
    uint32_t response_tx_fail;
    uint32_t final_rx;
    uint32_t result_tx_ok;
    uint32_t result_tx_fail;
    uint32_t rx_good_frame;
    uint32_t poll_seen;
    uint32_t reject_sts;
    uint32_t reject_length;
    uint32_t reject_version;
    uint32_t reject_destination;
    uint32_t reject_peer;
    uint32_t rx_error;
} ds_responder_counters_t;
#define DS_RESULT_DATA_LEN (DS_DATA_LEN + sizeof(ds_responder_counters_t))
#define DS_RESULT_FRAME_LEN (DS_RESULT_DATA_LEN + 2)

/* A0 -> A1 pair command (AC_UWB_POLL), A1 -> A0 pair result
 * (AC_UWB_RESULT): request_id[10..13], pair[14]=2, trial[15],
 * peer[16..17]=0xA2, distance_cm[18..19] (zero=failed).
 * Total MAC data=20 bytes, transmitted length=22 including FCS.
 * A1 initiates a normal DS exchange with A2 before returning the result.
 */
#define AC_PAIR_DATA_LEN 20
#define AC_PAIR_FRAME_LEN 22

/* Calibration control uses function AC_UWB_CONTROL, MAC header + full
 * ac_packet_t + hardware FCS (42 bytes). Tag sends REQUEST to A0; A0 sends
 * RESULT/FAILED back to Tag. Request ID deduplicates 500 ms retransmissions.
 * A0 must suppress beacons/normal ranging while calibrating and arrange the
 * three anchor pairs; it must not restart a completed duplicate request.
 */

static inline double ds_distance_cm(uint32_t poll_tx, uint32_t response_rx,
    uint32_t final_tx, uint32_t poll_rx, uint32_t response_tx, uint32_t final_rx)
{
    const uint32_t ra = response_rx-poll_tx, rb = final_rx-response_tx;
    const uint32_t da = final_tx-response_rx, db = response_tx-poll_rx;
    const uint32_t max_interval = 1500000000UL; /* about 23 ms */
    if (!ra || !rb || !da || !db || ra > max_interval || rb > max_interval ||
        da > max_interval || db > max_interval) return -1;
    const double ticks = ac_tof(ra, rb, da, db);
    return ticks * (1.0 / (499.2e6 * 128.0)) * 299702547.0 * 100.0;
}
