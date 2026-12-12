#include "../main/uwb_geometry.h"
#include <assert.h>
#include <stdio.h>
#include <limits>

using namespace UwbGeometry;

static void synthesize(const Installation &s, float forward, float right, float ranges[3])
{
    const auto a2 = frontAnchor(s);
    assert(a2.valid);
    const float half = s.baseline_cm * .5f;
    ranges[0] = std::sqrt(forward*forward + (right+half)*(right+half) +
                          s.tag_height_cm*s.tag_height_cm);
    ranges[1] = std::sqrt(forward*forward + (right-half)*(right-half) +
                          s.tag_height_cm*s.tag_height_cm);
    const float f = forward-a2.forward_cm, r = right-a2.right_cm;
    const float h = s.tag_height_cm;
    ranges[2] = std::sqrt(f*f+r*r+h*h);
}

static void checkPose(const Installation &s, float f, float r)
{
    float ranges[3];
    synthesize(s, f, r, ranges);
    const auto pose = project(s, ranges, 7);
    const auto a2 = frontAnchor(s);
    const float expected_f = f - a2.forward_cm, expected_r = r - a2.right_cm;
    if (!pose.valid || std::fabs(pose.forward_cm-expected_f) > .1f ||
        std::fabs(pose.right_cm-expected_r) > .1f) {
        fprintf(stderr, "Failed pose f=%f r=%f valid=%d calculated=%f,%f status=%s\n",
               f, r, pose.valid, pose.forward_cm, pose.right_cm, projectionStatusText(pose.status));
        assert(false);
    }
    assert(std::fabs(pose.distance_cm-std::hypot(expected_f,expected_r)) < .1f);
    assert(std::fabs(std::remainder(
        pose.angle_deg-std::atan2(expected_r,expected_f)*57.2957795f, 360.0f)) < .1f);
    assert(pose.status == ProjectionStatus::Ok);
    assert(pose.pair_scale == 1);
}

int main()
{
    Installation s{80,100,100,50,70,true};
    const auto a2 = frontAnchor(s);
    assert(a2.valid && a2.forward_cm > 0 && std::fabs(a2.right_cm) < .001f);
    assert(std::fabs(a2.forward_cm-std::sqrt(8400.0f)) < .001f);
    float common_plane_ranges[3];
    synthesize(s, 300, 120, common_plane_ranges);
    const auto reference_pose = project(s, common_plane_ranges, 7);
    assert(reference_pose.valid);
    for (float anchor_height : {10.0f,50.0f,200.0f}) {
        s.a2_height_cm = anchor_height;
        const auto common_plane = anchorLayout(s);
        assert(common_plane.valid);
        for (const auto &anchor : common_plane.anchors)
            assert(anchor.height_cm == anchor_height);
        assert(frontAnchor(s).forward_cm == a2.forward_cm);
        const auto unchanged = project(s, common_plane_ranges, 7);
        assert(unchanged.valid);
        assert(unchanged.forward_cm == reference_pose.forward_cm);
        assert(unchanged.right_cm == reference_pose.right_cm);
        assert(unchanged.angle_deg == reference_pose.angle_deg);
        assert(unchanged.distance_cm == reference_pose.distance_cm);
    }
    s.a2_height_cm = 50;
    for (float height : {-100.0f,0.0f,70.0f,200.0f}) {
        s.tag_height_cm = height;
        for (float f : {-600.0f,-300.0f,150.0f,300.0f,1000.0f})
            for (float r : {-150.0f,0.0f,150.0f})
                checkPose(s,f,r);
    }
    s = {80,std::sqrt(60*60+65*65.0f),
            std::sqrt(60*60+15*15.0f),50,70,true};
    assert(std::fabs(frontAnchor(s).right_cm-25) < .001f);
    assert(std::fabs(frontAnchor(s).forward_cm-60) < .001f);
    const auto layout = anchorLayout(s);
    assert(layout.valid);
    assert(layout.anchors[2].forward_cm == 0 && layout.anchors[2].right_cm == 0);
    for (const auto &anchor : layout.anchors) assert(anchor.height_cm == 50);
    assert(std::fabs(layout.anchors[0].forward_cm+60) < .001f);
    assert(std::fabs(layout.anchors[1].forward_cm+60) < .001f);
    assert(std::fabs(layout.anchors[0].right_cm + 65) < .001f);
    assert(std::fabs(layout.anchors[1].right_cm - 15) < .001f);
    for (int i = 0; i < 2; ++i) {
        const auto p = layout.anchors[i];
        const float length = std::hypot(p.forward_cm, p.right_cm);
        assert(std::fabs(length-(i == 0 ? s.a0_a2_cm : s.a1_a2_cm)) < .001f);
    }
    checkPose(s,300,120);
    checkPose(s,-300,-120);
    float ranges[3];
    synthesize(s,400,80,ranges);
    ranges[0] += 2; ranges[1] -= 2; ranges[2] += 1;
    const auto noisy = project(s,ranges,7);
    assert(noisy.valid && std::fabs(noisy.distance_cm-std::hypot(340.0f,55.0f)) < 10);
    for (unsigned mask = 0; mask < 7; ++mask) {
        const auto missing = project(s,ranges,mask);
        assert(!missing.valid && missing.status == ProjectionStatus::MissingRanges);
    }
    assert(project(s,ranges,15).valid);
    s.configured = false;
    assert(project(s,ranges,7).status == ProjectionStatus::SetupRequired);
    s.configured = true;
    ranges[2] = 0;
    assert(!project(s,ranges,7).valid);
    ranges[2] = std::numeric_limits<float>::quiet_NaN();
    assert(!project(s,ranges,7).valid);
    ranges[2] = std::numeric_limits<float>::infinity();
    assert(!project(s,ranges,7).valid);
    synthesize(s,400,80,ranges);
    ranges[2] += 200;
    assert(!project(s,ranges,7).valid);

    s = {80,100,100,50,0,true};
    // Identical A0/A1 ranges must be separated by A2, not motion history.
    float front_ranges[3], rear_ranges[3];
    synthesize(s, 300, 120, front_ranges);
    synthesize(s, -300, 120, rear_ranges);
    assert(front_ranges[0] == rear_ranges[0] && front_ranges[1] == rear_ranges[1]);
    assert(std::fabs(front_ranges[2]-rear_ranges[2]) > 100);
    assert(project(s, front_ranges, 7).forward_cm > 0);
    assert(project(s, rear_ranges, 7).forward_cm < 0);
    // A0/A1 alone cannot provide reliable bearing close to their baseline.
    for (float right : {-200.0f, 200.0f})
        for (float forward : {-10.0f,0.0f,10.0f}) {
            synthesize(s, forward, right, ranges);
            const auto pose = project(s, ranges, 7);
            assert(!pose.valid);
            assert(pose.status == ProjectionStatus::Ambiguous ||
                   pose.status == ProjectionStatus::Uncertain);
        }
    for (int degrees = -180; degrees <= 180; degrees += 5) {
        const float radians = degrees * 0.01745329252f;
        const float f = 300*std::cos(radians), r = 300*std::sin(radians);
        if (std::fabs(f) > 60) checkPose(s, f, r);
        else {
            synthesize(s, f, r, ranges);
            const auto pose = project(s, ranges, 7);
            if (pose.valid) {
                assert(std::fabs(pose.forward_cm-f+frontAnchor(s).forward_cm) < .1f);
                assert(std::fabs(pose.right_cm-r) < .1f);
            } else assert(pose.status == ProjectionStatus::Ambiguous ||
                          pose.status == ProjectionStatus::Uncertain);
        }
        // A2-centered full-circle distance/bearing must also preserve the seam.
        const float a2f = frontAnchor(s).forward_cm + f;
        synthesize(s, a2f, frontAnchor(s).right_cm + r, ranges);
        const auto centered = project(s, ranges, 7);
        if (centered.valid)
            checkPose(s, a2f, frontAnchor(s).right_cm + r);
        else
            assert(centered.status == ProjectionStatus::Ambiguous ||
                   centered.status == ProjectionStatus::Uncertain);
    }
    s.tag_height_cm = 50;
    synthesize(s, frontAnchor(s).forward_cm, frontAnchor(s).right_cm, ranges);
    assert(project(s, ranges, 7).status == ProjectionStatus::TooClose);
    s.tag_height_cm = 0;
    // Old least-squares fitting accepted these by moving the A0/A1 intersection.
    // The pair-only solver must not move coordinates to accommodate A2.
    const float measured[3] = {235,279,144};
    const auto measured_pose = project(s,measured,7);
    assert(!measured_pose.valid && measured_pose.status == ProjectionStatus::RangeMismatch);
    assert(measured_pose.max_residual_cm > 30);
    const float impossible[3] = {235,279,100};
    assert(project(s,impossible,7).status == ProjectionStatus::RangeMismatch);
    const float impossible01[3] = {100,279,180};
    assert(project(s,impossible01,7).status == ProjectionStatus::RangeMismatch);
    const float impossible02[3] = {279,235,100};
    assert(project(s,impossible02,7).status == ProjectionStatus::RangeMismatch);
    auto elevated = s;
    elevated.tag_height_cm = 200;
    const float below_height[3] = {100,100,100};
    assert(project(elevated,below_height,7).status == ProjectionStatus::HeightMismatch);
    for (int missing_height = 0; missing_height < 3; ++missing_height) {
        float height_ranges[3];
        synthesize(elevated, 400, 80, height_ranges);
        height_ranges[missing_height] = 199;
        assert(project(elevated, height_ranges, 7).status == ProjectionStatus::HeightMismatch);
    }
    auto invalid = s; invalid.a2_height_cm = 201;
    assert(!frontAnchor(invalid).valid);
    assert(!anchorLayout(invalid).valid);
    assert(project(invalid,measured,7).status == ProjectionStatus::InvalidInstallation);
    invalid = s; invalid.a0_a2_cm = 10;
    assert(!frontAnchor(invalid).valid);
    invalid = s; invalid.baseline_cm = 29;
    assert(!frontAnchor(invalid).valid);
    invalid = s; invalid.baseline_cm = 201;
    assert(!frontAnchor(invalid).valid);
    invalid = s; invalid.a2_height_cm = 9;
    assert(!frontAnchor(invalid).valid);
    invalid = s; invalid.a2_height_cm = 201;
    assert(!frontAnchor(invalid).valid);
    invalid = s; invalid.tag_height_cm = 201;
    assert(!frontAnchor(invalid).valid);
    invalid = s; invalid.a0_a2_cm = 301;
    assert(!frontAnchor(invalid).valid);
    auto collinear = s;
    collinear.a0_a2_cm = collinear.a1_a2_cm = collinear.baseline_cm / 2;
    assert(frontAnchor(collinear).valid);
    assert(project(collinear,measured,7).status == ProjectionStatus::Ambiguous);
    for (float baseline : {30.0f,200.0f}) {
        for (float height : {10.0f,200.0f}) {
            const float length = std::sqrt(baseline*baseline*.25f+40*40);
            s = {baseline,length,length,height,30,true};
            assert(frontAnchor(s).valid);
            checkPose(s,300,40);
        }
    }
    s = {80,100,100,50,0,true};
    synthesize(s,300,120,ranges);
    const auto fixed_pose = project(s,ranges,7);
    assert(fixed_pose.valid);
    const float original_a2 = ranges[2];
    for (float offset : {-20.0f,20.0f}) {
        ranges[2] = original_a2 + offset;
        const auto pose = project(s,ranges,7);
        assert(pose.valid);
        assert(pose.forward_cm == fixed_pose.forward_cm);
        assert(pose.right_cm == fixed_pose.right_cm);
        assert(pose.distance_cm == fixed_pose.distance_cm);
        assert(pose.angle_deg == fixed_pose.angle_deg);
        assert(pose.angle_error_deg == fixed_pose.angle_error_deg);
    }
    ranges[2] = original_a2 + 29.99f;
    assert(project(s,ranges,7).valid);
    ranges[2] = original_a2 + 30.01f;
    assert(project(s,ranges,7).status == ProjectionStatus::RangeMismatch);
    synthesize(s,300,120,front_ranges);
    synthesize(s,-300,120,rear_ranges);
    ranges[0] = front_ranges[0]; ranges[1] = front_ranges[1];
    ranges[2] = (front_ranges[2]+rear_ranges[2])*.5f;
    assert(!project(s,ranges,7).valid);
    // Bring mirror candidates close enough that both can match within 30 cm.
    synthesize(s,30,200,front_ranges);
    synthesize(s,-30,200,rear_ranges);
    ranges[0] = front_ranges[0]; ranges[1] = front_ranges[1];
    ranges[2] = (front_ranges[2]+rear_ranges[2])*.5f;
    assert(project(s,ranges,7).status == ProjectionStatus::Ambiguous);
    s.baseline_cm = 100;
    const float screenshot[3] = {667,523,521};
    assert(project(s,screenshot,7).status == ProjectionStatus::RangeMismatch);
    assert(project(s,screenshot,7).pair_scale == 1);

    for (float baseline : {30.0f,80.0f,104.0f,200.0f}) {
        const float length = std::sqrt(baseline*baseline*.25f+60*60);
        s = {baseline,length,length,50,0,true};
        for (float sign : {-1.0f,1.0f}) {
            const float input[3] = {(sign > 0 ? 7.5f : 6.0f)*baseline,
                                    (sign > 0 ? 6.0f : 7.5f)*baseline,4*baseline};
            const auto raw_pose = project(s,input,7);
            assert(!raw_pose.valid && raw_pose.status == ProjectionStatus::RangeMismatch);
            assert(raw_pose.pair_scale == 1);
            assert(input[2] == 4*baseline);
        }
        for (float difference : {.99f*baseline,baseline,1.01f*baseline}) {
            const float boundary[3] = {5*baseline,5*baseline-difference,4*baseline};
            const auto result = project(s,boundary,7);
            assert(result.pair_scale == 1);
            if (difference > baseline)
                assert(!result.valid && result.status == ProjectionStatus::RangeMismatch);
        }
    }
    s = {104,143,131,50,0,true};
    const float latest_screenshot[3] = {659,523,441};
    const auto latest = project(s,latest_screenshot,7);
    assert(latest.pair_scale == 1);
    assert(!latest.valid && latest.status == ProjectionStatus::RangeMismatch);
    assert(latest_screenshot[0] == 659 && latest_screenshot[1] == 523 && latest_screenshot[2] == 441);
    s.tag_height_cm = 200;
    const float below_height_raw[3] = {250,140,200};
    assert(project(s,below_height_raw,7).status == ProjectionStatus::HeightMismatch);
    assert(project(s,below_height_raw,7).pair_scale == 1);
    puts("uwb_projection: all tests passed");
}
