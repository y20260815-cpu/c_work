#include "../main/remote_drive.h"
using namespace RemoteDrive;
static_assert(mix(1|4,1000).left == 500 && mix(1|4,1000).right == 1000);
static_assert(mix(1|8,1000).left == 1000 && mix(1|8,1000).right == 500);
static_assert(mix(2|4,1000).left == -1000 && mix(2|4,1000).right == -500);
static_assert(mix(2|8,1000).left == -500 && mix(2|8,1000).right == -1000);
static_assert(mix(4,1000).left == -1000 && mix(8,1000).right == -1000);
static_assert(!mix(3,1000).valid && !mix(12,1000).valid && !mix(0,1000).valid);
static_assert(mix(1,1000).left == mix(1,1000).right);
static_assert(assisted(120,120,200,750) == 450);
static_assert(assisted(-200,-200,-120,750) == -750);
static_assert(!rangeGrace(100000,0));
static_assert(rangeGrace(400000,100000));
static_assert(!rangeGrace(400001,100000));

static_assert(assisted(0,0,200,750) == 0);
static_assert(mix(1|4,1).left == 1);
static_assert(assisted(250,250,500,1000) == 500);
static_assert(mix(1|4,1000,100).left == 1000 && mix(1|4,1000,100).right == 1000);
static_assert(mix(1|4,1000,0).left == 0 && mix(1|4,1000,0).right == 1000);
static_assert(mix(1|4,1000,-100).left == -1000 && mix(1|4,1000,-100).right == 1000);
static_assert(mix(1|8,1000,-100).left == 1000 && mix(1|8,1000,-100).right == -1000);
static_assert(mix(2|4,1000,-100).left == -1000 && mix(2|4,1000,-100).right == 1000);
static_assert(mix(2|8,1000,-100).left == 1000 && mix(2|8,1000,-100).right == -1000);

static_assert(limit({2500,1000,true},1250).left == 1250 &&
              limit({2500,1000,true},1250).right == 500,
              "Live cap reduction preserves travelling-turn ratio");
static_assert(limit({-2500,2500,true},1250).left == -1250 &&
              limit({-2500,2500,true},1250).right == 1250,
              "Pivot speed obeys the same cap in both directions");
static_assert(limit({-500,250,true},0).left == 0 &&
              limit({-500,250,true},0).right == 0 &&
              limit({100,200,true},1250).right == 200,
              "Zero disables driving; requests below the cap are unchanged");
constexpr bool allManualSpeedLimitsTest() {
    for (int percent = 0; percent <= 100; percent += 5) {
        const int maximum = 2500 * percent / 100;
        for (unsigned keys = 1; keys < 16; ++keys) {
            for (int ratio = -100; ratio <= 100; ratio += 50) {
                for (int rpm = 250; rpm <= 2500; rpm += 2250) {
                    const auto requested = mix(keys,rpm,ratio);
                    const Command command = {
                        assisted(requested.left,requested.left,requested.right,750),
                        assisted(requested.right,requested.left,requested.right,750),
                        requested.valid
                    };
                    const auto bounded = limit(command,maximum);
                    if (bounded.left < -maximum || bounded.left > maximum ||
                        bounded.right < -maximum || bounded.right > maximum ||
                        bounded.valid != command.valid) return false;
                }
            }
        }
    }
    return true;
}
static_assert(allManualSpeedLimitsTest(), "All manual keys, steering ratios and speed caps");
