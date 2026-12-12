#include "../main/uwb_geometry.h"
#include <cassert>
#include <cstdio>
#include <limits>

using namespace UwbGeometry;

static void synthesize(const Installation &s, float f, float r, float ranges[3])
{
    const auto layout = anchorLayout(s);
    assert(layout.valid);
    for (int i = 0; i < 3; ++i) {
        const auto &a = layout.anchors[i];
        ranges[i] = std::sqrt((f-a.forward_cm)*(f-a.forward_cm)+
            (r-a.right_cm)*(r-a.right_cm)+s.tag_height_cm*s.tag_height_cm);
    }
}

int main()
{
    Installation s{80,100,100,50,30,true};
    const float noise[2] = {10,10};
    float ranges[3];
    for (float height : {-100.0f,0.0f,100.0f}) {
        s.tag_height_cm = height;
        for (int degrees = -180; degrees <= 180; degrees += 5) {
            const double angle = degrees*3.14159265358979323846/180;
            const float f = 300*std::cos(angle), r = 300*std::sin(angle);
            synthesize(s, f, r, ranges);
            const auto fit = fitRearRanges(s, ranges, 7, noise);
            assert(fit.pose.valid);
            assert(std::hypot(fit.pose.forward_cm-f, fit.pose.right_cm-r) < .02f);
            assert(std::fabs(std::remainder(fit.pose.angle_deg-degrees,360.0f)) < .01f);
            assert(fit.pose.distance_cm == ranges[2] && fit.ranges_cm[2] == ranges[2]);
            assert(std::fabs(fit.correction_cm[0]) < .01f);
            assert(std::fabs(fit.correction_cm[1]) < .01f);
            const float modest_bias[2] = {10,10};
            const auto asymmetric = fitRearRanges(s,ranges,7,noise,modest_bias);
            assert(asymmetric.pose.valid);
            assert(std::hypot(asymmetric.pose.forward_cm-f,
                              asymmetric.pose.right_cm-r) < .02f);
        }
    }
    s = {80,110,95,80,40,true};
    synthesize(s,300,100,ranges);
    ranges[0] += 25;
    ranges[1] -= 10;
    const float original[3] = {ranges[0],ranges[1],ranges[2]};
    auto fit = fitRearRanges(s, ranges, 7, noise);
    assert(fit.pose.valid && fit.rms_cm > 0);
    assert(fit.pose.distance_cm == ranges[2]);
    assert(fit.ranges_cm[0] != ranges[0] && fit.ranges_cm[1] != ranges[1]);
    assert(std::fabs(fit.correction_cm[0]) < 200 && std::fabs(fit.correction_cm[1]) < 200);
    float expected[3];
    synthesize(s,fit.pose.forward_cm,fit.pose.right_cm,expected);
    for (int i = 0; i < 3; ++i) {
        assert(ranges[i] == original[i]);
        assert(std::fabs(fit.ranges_cm[i]-expected[i]) < .001f);
    }
    const float unequal_noise[2] = {30,10};
    const auto weighted = fitRearRanges(s,ranges,7,unequal_noise);
    assert(weighted.pose.valid);
    assert(std::fabs(weighted.correction_cm[1]) < std::fabs(fit.correction_cm[1]));
    for (unsigned mask = 0; mask < 7; ++mask)
        assert(fitRearRanges(s,ranges,mask,noise).pose.status == ProjectionStatus::MissingRanges);
    s.configured = false;
    assert(fitRearRanges(s,ranges,7,noise).pose.status == ProjectionStatus::SetupRequired);
    s.configured = true;
    s.baseline_cm = 0;
    assert(fitRearRanges(s,ranges,7,noise).pose.status == ProjectionStatus::InvalidInstallation);
    s = {80,100,100,50,0,true};
    synthesize(s,300,0,ranges);
    ranges[0] += 200;
    ranges[1] += 200;
    fit = fitRearRanges(s,ranges,7,noise);
    assert(!fit.pose.valid && fit.pose.status == ProjectionStatus::Uncertain);
    assert(std::fabs(fit.correction_cm[0]) <= kRearCorrectionLimitCm);
    ranges[0] += .1f;
    ranges[1] += .1f;
    assert(fitRearRanges(s,ranges,7,noise).pose.status == ProjectionStatus::RangeMismatch);
    // Both rear anchors nearly coincide in bearing at long range: two distinct minima.
    ranges[0] = ranges[1] = 5000;
    ranges[2] = 5000;
    fit = fitRearRanges(s,ranges,7,noise);
    assert(!fit.pose.valid && fit.pose.status == ProjectionStatus::Ambiguous);
    // The reported impossible pair must not manufacture a trustworthy angle.
    s = {59,138,133,20,0,true};
    const float observed[3] = {594,475,359};
    fit = fitRearRanges(s,observed,7,noise);
    assert(!fit.pose.valid);
    s = {80,120,120,20,0,true};
    const float deployed[3] = {637,518,356};
    const float reflection_noise[2] = {30,30};
    fit = fitRearRanges(s,deployed,7,reflection_noise);
    assert(!fit.pose.valid && fit.pose.status == ProjectionStatus::Uncertain);
    assert(fit.pose.angle_error_deg > 45);
    assert(std::fabs(fit.correction_cm[0]) < 200);
    assert(std::fabs(fit.correction_cm[1]) < 200);
    // Positive path excess is possible, but an underestimated range is not a reflection bias.
    s = {80,100,100,50,0,true};
    synthesize(s,300,100,ranges);
    const float biased_noise[2] = {60,0};
    ranges[0] += 60;
    const auto symmetric = fitRearRanges(s,ranges,7,noise);
    const auto positive = fitRearRanges(s,ranges,7,noise,biased_noise);
    assert(positive.reflection_bias_cm[0] > 0);
    assert(positive.reflection_bias_cm[1] == 0);
    assert(std::fabs(positive.correction_cm[1]) < std::fabs(symmetric.correction_cm[1]));
    assert(positive.ranges_cm[2] == ranges[2]);
    assert(positive.reflection_bias_cm[0] <= -positive.correction_cm[0]);
    ranges[0] = 1;
    const auto short_range = fitRearRanges(s,ranges,7,noise,biased_noise);
    assert(short_range.reflection_bias_cm[0] == 0);
    const float disabled_bias[2] = {0,0};
    const auto original_fit = fitRearRanges(s,ranges,7,noise);
    const auto disabled_fit = fitRearRanges(s,ranges,7,noise,disabled_bias);
    assert(original_fit.pose.status == disabled_fit.pose.status);
    assert(original_fit.correction_cm[0] == disabled_fit.correction_cm[0]);
    assert(original_fit.correction_cm[1] == disabled_fit.correction_cm[1]);
    const float invalid_bias[2] = {-1,60};
    assert(fitRearRanges(s,ranges,7,noise,invalid_bias).pose.status == ProjectionStatus::InvalidRange);
    s = {80,120,120,20,0,true};
    const float reported[3] = {632,477,360};
    const float both_reflected[2] = {60,60};
    const auto reflected_fit = fitRearRanges(s,reported,7,reflection_noise,both_reflected);
    assert(reflected_fit.reflection_bias_cm[0] > 0);
    assert(reflected_fit.reflection_bias_cm[0] <= 200);
    assert(reflected_fit.ranges_cm[2] == 360);
    assert(!reflected_fit.pose.valid); // Installation alone cannot establish this bearing.
    s.tag_height_cm = 100;
    ranges[0] = ranges[1] = 200;
    ranges[2] = 99;
    assert(fitRearRanges(s,ranges,7,noise).pose.status == ProjectionStatus::HeightMismatch);
    ranges[2] = 100;
    assert(fitRearRanges(s,ranges,7,noise).pose.status == ProjectionStatus::TooClose);
    for (float bad : {0.0f,-1.0f,32768.0f,std::numeric_limits<float>::infinity(),
                      std::numeric_limits<float>::quiet_NaN()}) {
        synthesize(s,300,100,ranges);
        for (int i = 0; i < 3; ++i) {
            const float saved = ranges[i];
            ranges[i] = bad;
            assert(fitRearRanges(s,ranges,7,noise).pose.status == ProjectionStatus::InvalidRange);
            ranges[i] = saved;
        }
    }
    puts("uwb_constrained_fit: all tests passed");
}
