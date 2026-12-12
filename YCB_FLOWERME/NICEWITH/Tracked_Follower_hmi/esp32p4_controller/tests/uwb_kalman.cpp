#include "../main/uwb_kalman.h"
#include <assert.h>
#include <stdio.h>

static void crossSeam(float start_degrees, float step_degrees)
{
    UwbKalman::Angle filter;
    constexpr float radians = UwbKalman::kPi / 180;
    for (int i = 0; i <= 30; ++i) {
        const float measurement = UwbKalman::wrapRadians(
            (start_degrees + step_degrees*i)*radians);
        const float output = filter.update(
            measurement, i*100000LL, radians, 90*radians);
        assert(output >= -UwbKalman::kPi && output <= UwbKalman::kPi);
        assert(std::fabs(UwbKalman::wrapRadians(output-measurement)) < 3*radians);
        assert(std::fabs(filter.velocity()) < 50*radians);
    }
}

int main()
{
    crossSeam(165, 1);
    crossSeam(-165, -1);
    crossSeam(-15, 1);
    crossSeam(15, -1);
    puts("uwb_kalman: all tests passed");
}
