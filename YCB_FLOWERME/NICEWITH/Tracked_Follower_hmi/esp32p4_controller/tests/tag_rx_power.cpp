#include <cassert>
#include <cstring>
#include <cstdint>
#include <initializer_list>

struct dwt_rxdiag_t {
    uint8_t ipatovRxStatus;
    uint16_t ipatovFpIndex, ipatovAccumCount;
    uint32_t ipatovPeak, ipatovPower, ipatovF1, ipatovF2, ipatovF3;
};
static void dwt_readdiagnostics(dwt_rxdiag_t *d) { *d = {}; }
static int16_t dwt_readclockoffset() { return 0; }
#include "../../tag_target/rx_power.h"

int main()
{
    DsRxDiagnostic rx;
    assert(!tag_rx_power(rx,0).valid);
    rx.captured = true;
    rx.accumulated = 1024;
    rx.power = 8;
    rx.f1 = 16384;
    const auto base = tag_rx_power(rx,0);
    assert(base.valid);
    assert(std::fabs(base.difference_db) < 1e-10);
    assert(std::fabs(base.first_path_dbm-(10*std::log10(16.0)-121.7)) < 1e-10);
    assert(std::fabs(base.received_dbm-base.first_path_dbm) < 1e-10);
    rx.power *= 10;
    assert(std::fabs(tag_rx_power(rx,0).difference_db-10) < 1e-10);
    for (unsigned dgc = 0; dgc <= 7; ++dgc) {
        const auto p = tag_rx_power(rx,dgc);
        assert(p.valid && std::fabs(p.difference_db-10) < 1e-10);
        assert(std::fabs(p.first_path_dbm-base.first_path_dbm-6*dgc) < 1e-10);
    }
    assert(!tag_rx_power(rx,8).valid);
    rx.ip_status = 1;
    assert(!tag_rx_power(rx,0).valid);
    rx.ip_status = 0;
    rx.accumulated = 0;
    assert(!tag_rx_power(rx,0).valid);
    rx.accumulated = 1024;
    rx.power = 0;
    assert(!tag_rx_power(rx,0).valid);
    rx.power = 1;
    rx.f1 = 0;
    assert(!tag_rx_power(rx,0).valid);
    rx.f1 = 1; rx.f2 = 2; rx.f3 = 3;
    const auto fractional = tag_rx_power(rx,0);
    assert(fractional.valid);
    assert(std::fabs(fractional.difference_db-10*std::log10(2097152.0/(14.0/16))) < 1e-10);
    rx.f1 = rx.f2 = rx.f3 = 0x3fffff;
    rx.power = 0x1ffff;
    rx.accumulated = 0xfff;
    assert(tag_rx_power(rx,7).valid);
    assert(tag_rx_power(rx,7).difference_db < 0);
    char line[384];
    int count = tag_format_rx_power(line,sizeof(line),0xa0,255,65535,true,644,"RESPONSE",rx,7);
    assert(count > 0 && count < (int)sizeof(line));
    assert(strstr(line,"measurement=65535") && strstr(line,"raw_cm=644 power_valid=1"));
    assert(strstr(line,"delta_db="));
    rx.captured = false;
    count = tag_format_rx_power(line,sizeof(line),0xa0,0,1,false,0,"RESULT",rx,0);
    assert(count > 0 && count < (int)sizeof(line));
    assert(strstr(line,"power_valid=0 reason=NOT_CAPTURED"));
    assert(!strstr(line,"fp_dbm="));
    puts("tag_rx_power: scaling, DGC cancellation, invalid inputs and log format passed");
}
