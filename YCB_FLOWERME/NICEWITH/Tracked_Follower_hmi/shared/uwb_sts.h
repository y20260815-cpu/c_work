#pragma once
#include <stdint.h>

// Set to 0 to build without STS (tag and every anchor must be built with the same value).
#ifndef UWB_USE_STS
#define UWB_USE_STS 1
#endif

#if UWB_USE_STS
#define UWB_STS_MODE DWT_STS_MODE_1
#else
#define UWB_STS_MODE DWT_STS_MODE_OFF
#endif

// IEEE 802.15.4z annex defaults; every node must use identical values.
static dwt_sts_cp_key_t uwb_sts_key = {0x14EB220F, 0xF86050A8, 0xD1D336AA, 0x14148674};
static dwt_sts_cp_iv_t uwb_sts_iv = {0x1F9A3DE4, 0xD37EC3CA, 0xC44FA8FB, 0x362EEB34};

inline void uwb_sts_init()
{
#if UWB_USE_STS
    dwt_configurestskey(&uwb_sts_key);
    dwt_configurestsiv(&uwb_sts_iv);
    dwt_configurestsloadiv();
#endif
}

// The chip advances the STS IV after every TX/RX, so reload it before each frame.
inline void uwb_sts_reload()
{
#if UWB_USE_STS
    dwt_writetodevice(STS_IV0_ID, 0, 4, (uint8_t *)&uwb_sts_iv);
    dwt_configurestsloadiv();
#endif
}

inline int uwb_starttx(int mode)
{
    uwb_sts_reload();
    return dwt_starttx(mode);
}

inline void uwb_rxenable(int mode)
{
    uwb_sts_reload();
    dwt_rxenable(mode);
}

// Call right after a frame was received, before the receiver is re-armed.
inline bool uwb_sts_good(int16_t *quality_out = nullptr)
{
#if UWB_USE_STS
    int16_t quality = 0;
    const bool good = dwt_readstsquality(&quality) >= 0;
    if (quality_out) *quality_out = quality;
    return good;
#else
    if (quality_out) *quality_out = 0;
    return true;
#endif
}
