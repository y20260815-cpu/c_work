#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define AC_MAGIC 0x455A4143UL
#define AC_VERSION 1
#define AC_HOST_TX 0x455A4354UL
#define AC_HOST_RX 0x455A4352UL
#define AC_REQUEST 1
#define AC_RESULT 2
#define AC_RUNNING 3
#define AC_FAILED 4
#define AC_PAIR_01_MASK 1U
#define AC_ALL_PAIRS_MASK 7U
#define AC_SAMPLES 12
#define AC_MIN_SAMPLES 8
#define AC_MAX_SPREAD_CM 20
#define AC_TIMEOUT_MS 20000
#define AC_UWB_CONTROL 0xD0
#define AC_UWB_POLL 0xD1
#define AC_UWB_RESPONSE 0xD2
#define AC_UWB_FINAL 0xD3
#define AC_UWB_RESULT 0xD4
#define AC_UWB_LEN 28
#define AC_REPLY_UUS 3500

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t request_id;
    uint8_t version;
    uint8_t type;
    uint8_t tag_id;
    uint8_t valid_mask;
    uint16_t distance_cm[3]; /* 01, 02, 12 */
    uint16_t spread_cm[3];   /* max-min of accepted samples */
    uint8_t samples[3];
    uint8_t error;           /* 1=too few samples, 2=unstable, 3=busy, 4=timeout */
    uint16_t crc16;
} ac_packet_t;

static inline uint16_t ac_crc(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFF;
    while (length--) {
        crc ^= (uint16_t)*data++ << 8;
        for (int i = 0; i < 8; ++i)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}
static inline void ac_seal(ac_packet_t *p)
{
    p->magic = AC_MAGIC; p->version = AC_VERSION; p->crc16 = 0;
    p->crc16 = ac_crc((const uint8_t *)p, sizeof(*p));
}
static inline int ac_decode(const uint8_t *data, size_t len, ac_packet_t *p)
{
    if (!data || len != sizeof(*p)) return 0;
    memcpy(p, data, len);
    uint16_t crc = p->crc16; p->crc16 = 0;
    int valid = p->magic == AC_MAGIC && p->version == AC_VERSION &&
        p->request_id != 0 && p->tag_id == 0 &&
        p->type >= AC_REQUEST && p->type <= AC_FAILED &&
        (p->valid_mask & ~7U) == 0 && crc == ac_crc((const uint8_t *)p, sizeof(*p));
    p->crc16 = crc;
    return valid;
}
/* A zero request mask keeps the original three-pair calibration. */
static inline uint8_t ac_requested_pair_mask(const ac_packet_t *p)
{
    return p->valid_mask == AC_PAIR_01_MASK ? AC_PAIR_01_MASK : AC_ALL_PAIRS_MASK;
}
static inline int ac_pair_values_valid(const ac_packet_t *p, uint8_t pair_mask)
{
    for (int i = 0; i < 3; ++i) {
        if (!(pair_mask & (1U << i))) continue;
        if (p->samples[i] < AC_MIN_SAMPLES || p->samples[i] > AC_SAMPLES ||
            p->spread_cm[i] > AC_MAX_SPREAD_CM ||
            p->distance_cm[i] < (i == 0 ? 30 : 10) ||
            p->distance_cm[i] > (i == 0 ? 200 : 300)) return 0;
    }
    return 1;
}
static inline int ac_result_values_valid(const ac_packet_t *p)
{
    return ac_pair_values_valid(p, AC_ALL_PAIRS_MASK);
}
static inline int ac_result_valid_for(const ac_packet_t *p, uint8_t pair_mask)
{
    return p->type == AC_RESULT && p->valid_mask == pair_mask && !p->error &&
           ac_pair_values_valid(p, pair_mask);
}
static inline int ac_result_valid(const ac_packet_t *p)
{
    return ac_result_valid_for(p, AC_ALL_PAIRS_MASK);
}
static inline int ac_pair01_result_applicable(const ac_packet_t *p)
{
    /* A legacy three-pair summary may fail while A0-A1 is valid. */
    const int measured = (p->type == AC_RESULT && !p->error) ||
        (p->type == AC_FAILED && (p->error == 1 || p->error == 2));
    return measured && (p->valid_mask & AC_PAIR_01_MASK) &&
           ac_pair_values_valid(p, AC_PAIR_01_MASK);
}
static inline int ac_result_applicable(const ac_packet_t *p)
{
    /* HMI checks the measurements even if an anchor rejected the summary. */
    return ((p->type == AC_RESULT && !p->error) ||
            (p->type == AC_FAILED && p->error == 2)) &&
           ac_result_values_valid(p);
}
static inline void ac_put32(uint8_t *p, uint32_t v) { memcpy(p, &v, 4); }
static inline uint32_t ac_get32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }
/* DS-TWR intervals are unsigned 32-bit DW ticks, each shorter than one wrap. */
static inline double ac_tof(uint32_t ra, uint32_t rb, uint32_t da, uint32_t db)
{
    double sum = (double)ra + rb + da + db;
    return sum > 0 ? ((double)ra * rb - (double)da * db) / sum : -1;
}

static inline void ac_summarize(ac_packet_t *p, int pair, const uint16_t *values, uint8_t count)
{
    uint16_t sorted[AC_SAMPLES];
    if (pair < 0 || pair > 2 || count > AC_SAMPLES) return;
    p->valid_mask &= (uint8_t)~(1U << pair);
    p->distance_cm[pair] = p->spread_cm[pair] = 0;
    p->samples[pair] = count;
    if (!count) return;
    memcpy(sorted, values, count * sizeof(uint16_t));
    for (int i = 1; i < count; ++i) {
        uint16_t value = sorted[i];
        int j = i;
        while (j > 0 && sorted[j-1] > value) { sorted[j] = sorted[j-1]; --j; }
        sorted[j] = value;
    }
    p->distance_cm[pair] = count & 1 ? sorted[count/2] :
        (uint16_t)(((uint32_t)sorted[count/2-1] + sorted[count/2] + 1) / 2);
    // Trim one sample at each end only when all 12 attempts succeeded.
    const int trim = count == AC_SAMPLES ? 1 : 0;
    p->spread_cm[pair] = sorted[count-1-trim] - sorted[trim];
    if (count >= AC_MIN_SAMPLES && p->spread_cm[pair] <= AC_MAX_SPREAD_CM)
        p->valid_mask |= (uint8_t)(1U << pair);
}
