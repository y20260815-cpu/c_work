#include "../main/uwb_pair_tracking.h"
#include "../main/espnow/measurement_clock.h"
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
        const float h = s.tag_height_cm;
        ranges[i] = std::sqrt((f-a.forward_cm)*(f-a.forward_cm) +
                              (r-a.right_cm)*(r-a.right_cm) + h*h);
    }
}

static void near(float a, float b, float tolerance = .1f)
{
    assert(std::fabs(a-b) < tolerance);
}

int main()
{
    const Installation s{80,100,100,50,70,true};
    float ranges[3];
    for (unsigned mask : {3u,5u,6u}) {
        for (float f : {-300.f,300.f}) {
            for (float r : {-300.f,300.f}) {
                PairTracking tracker;
                synthesize(s,f,r,ranges);
                assert(!tracker.update(s,ranges,mask,1000000,1000000).valid);
                const auto full = tracker.update(s,ranges,7,1000000,1000000);
                assert(full.valid);
                for (float anchor_height : {10.f,50.f,200.f}) {
                    auto common_plane = s;
                    common_plane.a2_height_cm = anchor_height;
                    const auto unchanged = project(common_plane, ranges, 7);
                    assert(unchanged.valid);
                    near(unchanged.forward_cm, full.forward_cm);
                    near(unchanged.right_cm, full.right_cm);
                    float moved[3];
                    synthesize(common_plane,f+5,r+2,moved);
                    for (unsigned mask : {3u,5u,6u}) {
                        const auto estimated = projectPair(common_plane,moved,mask,full,40000);
                        assert(estimated.valid);
                        near(estimated.forward_cm,f+5);
                        near(estimated.right_cm,r+2);
                    }
                }
                synthesize(s,f+5,r+2,ranges);
                const int missing = mask == 3 ? 2 : mask == 5 ? 1 : 0;
                ranges[missing] = std::numeric_limits<float>::quiet_NaN();
                const auto estimated = tracker.update(s,ranges,mask,1040000,1040000);
                assert(estimated.valid && estimated.status == ProjectionStatus::Estimated);
                near(estimated.forward_cm, f+5);
                near(estimated.right_cm, r+2);
                assert(estimated.distance_error_cm >= 30 && estimated.angle_error_deg >= 10);
                assert(tracker.completeTimeUs() == 1000000);
                assert(tracker.fresh(estimated,1040000,1299999));
                assert(!tracker.fresh(estimated,1040000,1300000));
                assert(!tracker.fresh(estimated,1040000,1039999));
                assert(!tracker.update(s,ranges,mask,1300000,1300000).valid);
                // New two-anchor frames cannot renew the complete-fix deadline.
                assert(tracker.completeTimeUs() == 1000000);
                synthesize(s,f+5,r+2,ranges);
                assert(tracker.update(s,ranges,7,1400000,1400000).valid);
                assert(tracker.update(s,ranges,mask,1440000,1440000).valid);
                tracker.reset();
                assert(!tracker.update(s,ranges,mask,1480000,1480000).valid);
            }
        }
    }
    PairTracking tracker;
    synthesize(s,300,120,ranges);
    const auto full = tracker.update(s,ranges,7,1000000,1000000);
    assert(full.valid);
    assert(tracker.fresh(full,1000000,1300000));
    assert(!tracker.fresh(full,1000000,1300001));
    for (unsigned mask : {0u,1u,2u,4u}) {
        assert(!tracker.update(s,ranges,mask,1040000,1040000).valid);
    }
    auto invalid = s;
    invalid.configured = false;
    assert(!tracker.update(invalid,ranges,3,1040000,1040000).valid);
    invalid = s;
    invalid.a2_height_cm = 201;
    assert(!tracker.update(invalid,ranges,3,1040000,1040000).valid);
    auto pose = full;
    pose.forward_cm = -frontAnchor(s).forward_cm;
    assert(projectPair(s,ranges,3,pose,40000).status == ProjectionStatus::Ambiguous);
    synthesize(s,700,120,ranges);
    assert(projectPair(s,ranges,3,full,40000).status == ProjectionStatus::RangeMismatch);
    ranges[0] = 1;
    assert(projectPair(s,ranges,3,full,40000).status == ProjectionStatus::HeightMismatch);
    synthesize(s,300,120,ranges);
    ranges[0] = 90; ranges[1] = 900;
    assert(projectPair(s,ranges,3,full,40000).status == ProjectionStatus::RangeMismatch);
    synthesize(s,300,120,ranges);
    ranges[0] = std::numeric_limits<float>::infinity();
    assert(projectPair(s,ranges,3,full,40000).status == ProjectionStatus::InvalidRange);
    synthesize(s,300,120,ranges);
    assert(projectPair(s,ranges,3,full,300000).status == ProjectionStatus::EstimateExpired);
    assert(!tracker.update(s,ranges,3,900000,1040000).valid);
    assert(!tracker.update(s,ranges,3,1040000,1039999).valid);
    assert(!tracker.update(s,ranges,3,1040000,1340001).valid);
    // Reported measurement age and repeated packets never extend fallback.
    TagRemoteProtocol::Sample sample;
    sample.version = EZRT_V3_VERSION;
    sample.session_id = 1;
    sample.measurement_sequence = 1;
    sample.measurement_age_ms = 100;
    TagRemoteProtocol::MeasurementClock clock;
    assert(clock.observe(sample,1100000));
    assert(clock.sampled_us == 1000000);
    tracker.reset();
    assert(tracker.update(s,ranges,7,clock.sampled_us,1100000).valid);
    ++sample.measurement_sequence;
    sample.measurement_age_ms = 0;
    assert(clock.observe(sample,1240000));
    const auto estimate = tracker.update(s,ranges,3,clock.sampled_us,1240000);
    assert(estimate.valid);
    assert(!clock.observe(sample,1290000));
    assert(tracker.completeTimeUs() == 1000000);
    assert(!tracker.fresh(estimate,clock.sampled_us,1300000));

    int pair_successes[3] = {};
    for (float height : {-100.f,0.f,200.f}) {
        for (float offset : {-25.f,25.f}) {
            const Installation off_center{80,
                std::sqrt(60*60+(offset+40)*(offset+40)),
                std::sqrt(60*60+(offset-40)*(offset-40)),50,height,true};
            for (float f : {-300.f,300.f}) {
                for (float r : {-300.f,300.f}) {
                    synthesize(off_center,f,r,ranges);
                    tracker.reset();
                    assert(tracker.update(off_center,ranges,7,1000000,1000000).valid);
                    int pair_index = 0;
                    for (unsigned mask : {3u,5u,6u}) {
                        const auto projected = tracker.update(
                            off_center,ranges,mask,1040000,1040000);
                        if (projected.valid) {
                            near(projected.forward_cm,f);
                            near(projected.right_cm,r);
                            ++pair_successes[pair_index];
                        } else {
                            assert(projected.status == ProjectionStatus::Ambiguous ||
                                   projected.status == ProjectionStatus::Uncertain);
                        }
                        ++pair_index;
                    }
                }
            }
        }
    }
    for (int count : pair_successes) assert(count > 0);

    assert(pairCommandCeiling(0,0,2500) == 0);
    assert(pairCommandCeiling(-200,200,2500) == 0);
    assert(pairCommandCeiling(200,100,2500) == 200);
    assert(pairCommandCeiling(2500,2000,2500) == 1250);
    for (int64_t age : {0LL,40000LL,150000LL,299999LL,300000LL,400000LL}) {
        const auto command = limitPairCommand(2000,1000,1000,age);
        const int expected = age < kPairTrackingUs ?
            (int)(1000*(kPairTrackingUs-age)/kPairTrackingUs) : 0;
        assert(command.left == expected);
        assert(command.right == expected/2);
    }
    assert(limitPairCommand(-200,200,1000,40000).left == 0);
    assert(limitPairCommand(200,-200,1000,40000).right == 0);
    assert(limitPairCommand(200,200,0,40000).left == 0);
    assert(limitPairCommand(200,200,1000,-1).left == 0);
    assert(limitPairCommand(100,50,1000,40000).left == 100);
    puts("uwb_pair_tracking: all tests passed");
}
