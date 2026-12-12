#include <cassert>
#include <cstring>
#include <cstdio>
#include <cstdint>

struct dwt_rxdiag_t {
    uint8_t ipatovRxStatus;
    uint16_t ipatovFpIndex, ipatovAccumCount;
    uint32_t ipatovPeak, ipatovPower, ipatovF1, ipatovF2, ipatovF3;
};

static void dwt_readdiagnostics(dwt_rxdiag_t *d)
{
    *d = {3,6400,1024,123456,1234,111,222,333};
}

static int16_t dwt_readclockoffset() { return -320; }

#include "../../shared/ds_ranging_diagnostics.h"

int main()
{
    assert(ds_tx_delta(1234,1234) == 0);
    assert(ds_tx_delta(0x10,0xfffffff0) == 32);
    assert(ds_tx_delta(0xfffffff0,0x10) == -32);
    assert(ds_tx_delta(0x80000000,0) == -2147483648LL);
    const auto rx = ds_capture_rx(0x12345678);
    assert(rx.captured && rx.status == 0x12345678 && rx.ip_status == 3);
    assert(rx.first_path == 6400 && rx.peak == 123456 && rx.power == 1234);
    assert(rx.f1 == 111 && rx.f2 == 222 && rx.f3 == 333);
    assert(rx.accumulated == 1024 && rx.clock_offset == -320);
    DsExchangeDiagnostic d;
    d.peer = 0xa0;
    d.sequence = 255;
    d.scheduled_tx = 0xfffffff0;
    d.actual_tx = 0x10;
    d.tx_captured = d.intervals_captured = true;
    d.poll_tx = d.response_tx = 0xfffffff0;
    d.response_rx = d.final_rx = 0x10;
    d.final_tx = 0x20;
    d.poll_rx = 0xffffffe0;
    char line[384];
    int length = ds_format_exchange(line,sizeof(line),"TAG",d);
    assert(length > 0 && length < (int)sizeof(line));
    assert(strstr(line,"peer=00A0 seq=255") && strstr(line,"tx_delta=32"));
    assert(strstr(line,"ra=32 rb=32 da=16 db=16"));
    length = ds_format_rx(line,sizeof(line),"A0",0,255,"POLL",rx);
    assert(length > 0 && length < (int)sizeof(line));
    assert(strstr(line,"captured=1 status=12345678 ip_status=03"));
    assert(strstr(line,"fp=6400") && strstr(line,"clock_raw=-320"));
    DsRxDiagnostic missing;
    ds_format_rx(line,sizeof(line),"TAG",0xa0,1,"RESULT",missing);
    assert(strstr(line,"captured=0"));
    d = {};
    d.poll_tx = d.response_rx = d.final_tx = UINT32_MAX;
    d.poll_rx = d.response_tx = d.final_rx = UINT32_MAX;
    d.scheduled_tx = d.actual_tx = UINT32_MAX;
    length = ds_format_exchange(line,sizeof(line),"TAG",d);
    assert(length > 0 && length < (int)sizeof(line));
    puts("ds_ranging_diagnostics: capture, signed wrap and log format passed");
}
