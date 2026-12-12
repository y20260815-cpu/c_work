#include "../../shared/cir_protocol.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
    cir_packet_t p = {0}, decoded;
    p.magic = CIR_MAGIC; p.version = CIR_VERSION; p.frame = CIR_FRAME_RESULT;
    p.capture_id = 1; p.read_us = 1700; p.raw_cm = 600;
    p.first_path_raw = 700*64; p.start = 652;
    p.crc16 = cir_crc(p);
    assert(cir_decode((const uint8_t *)&p,sizeof(p),&decoded));
    p.samples[0] ^= 1;
    assert(!cir_valid(&p));
    puts("cir_protocol C: all tests passed");
    return 0;
}
