#include "../../tag_target/cir_snapshot.h"
#include <cassert>
#include <cstring>
#include <cstdio>

int main()
{
    const uint8_t zero[] = {0,0,0}, positive[] = {0xff,0xff,1};
    const uint8_t negative[] = {0,0,2}, minus_one[] = {0xff,0xff,0xff};
    assert(TagCir::signed18(zero) == 0);
    assert(TagCir::signed18(positive) == 131071);
    assert(TagCir::signed18(negative) == -131072);
    assert(TagCir::signed18(minus_one) == -1);
    uint16_t start = 0;
    assert(TagCir::window(735*64+32,start) && start == 687);
    assert(TagCir::window(0,start) && start == 0);
    assert(TagCir::window(1015*64,start) && start == 1016-128);
    assert(!TagCir::window(1016*64,start));
    uint8_t bytes[24] = {};
    bytes[0] = 0xab; bytes[23] = 0xcd;
    char line[128];
    const int size = TagCir::formatData(line,sizeof(line),1,124,bytes,4);
    assert(size > 0 && size < 128);
    assert(std::strstr(line,"[CIR_DATA] id=1 off=124 hex=AB") == line);
    assert(line[size-1] == '\n');
    assert(std::strcmp(line+size-3,"CD\n") == 0);
    assert(TagCir::formatData(line,10,1,0,bytes,4) == -1);
    assert(TagCir::formatData(line,sizeof(line),1,125,bytes,4) == -1);
    assert(TagCir::formatData(line,sizeof(line),1,0,bytes,5) == -1);
    puts("tag_cir_snapshot: all tests passed");
}
