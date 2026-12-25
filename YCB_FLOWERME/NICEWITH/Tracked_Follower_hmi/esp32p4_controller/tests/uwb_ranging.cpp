#include "../main/uwb_ranging.h"
#include <cassert>
#include <cstdio>

using namespace UwbRanging;
using namespace UwbGeometry;

static TagRemoteProtocol::Sample sampleAt(const Installation &s, float f, float r,
                                         uint16_t sequence)
{
    TagRemoteProtocol::Sample sample;
    sample.version = EZRT_V4_VERSION;
    sample.session_id = 1;
    sample.measurement_sequence = sequence;
    sample.valid_mask = sample.diagnostic_mask = 7;
    const auto layout = anchorLayout(s);
    for (int i = 0; i < 3; ++i) {
        const auto &a = layout.anchors[i];
        sample.distance_cm[i] = (int16_t)std::lround(std::sqrt(
            (f-a.forward_cm)*(f-a.forward_cm)+(r-a.right_cm)*(r-a.right_cm)+
            s.tag_height_cm*s.tag_height_cm));
        sample.first_path_cdbm[i] = -8000;
        sample.received_cdbm[i] = -7500;
    }
    return sample;
}

int main()
{
    const Installation installation{80,100,100,50,30,true};
    Estimator estimator;
    auto sample = sampleAt(installation,300,100,1);
    auto result = estimator.update(sample,1000000,1000000,installation,10,150);
    assert(result.reset && result.new_measurement && result.pose_updated);
    assert(result.pose.valid && !result.held && !result.corrected);
    assert(result.raw_mask == 7 && result.effective_mask == 7);
    assert(result.extracted.distance_cm == sample.distance_cm[2]);
    assert(result.pose.distance_cm == result.extracted.distance_cm);
    assert(result.quality[0] == PathQuality::DirectLike);
    assert(estimator.fresh(1300000) && !estimator.fresh(1300001));

    sample = sampleAt(installation,280,100,2);
    result = estimator.update(sample,1040000,1040000,installation,10,150);
    assert(result.pose.valid && !result.predicted);
    assert(result.pose.distance_cm != result.extracted.distance_cm);
    const auto accepted = result.pose;
    const auto repeats_before = estimator.repeats();
    sample.measurement_age_ms = 40;
    result = estimator.update(sample,1080000,1080000,installation,10,150);
    assert(!result.new_measurement && result.predicted && result.held);
    assert(estimator.repeats() == repeats_before+1);
    assert(result.sampled_us == 1040000 && result.pose.valid);
    assert(result.pose.distance_cm < accepted.distance_cm);
    sample.measurement_age_ms = 301;
    result = estimator.update(sample,1341000,1341000,installation,10,150);
    assert(!result.pose.valid && !estimator.fresh(1341000));

    // Every missing-channel combination uses only original raw history.
    for (unsigned mask = 0; mask < 7; ++mask) {
        estimator.reset();
        sample = sampleAt(installation,300,100,1);
        estimator.update(sample,2000000,2000000,installation,10,150);
        sample.measurement_sequence++;
        sample.valid_mask = sample.diagnostic_mask = (uint8_t)mask;
        for (int i = 0; i < 3; ++i)
            if (!(mask & (1U << i))) sample.distance_cm[i] = 0;
        result = estimator.update(sample,2100000,2100000,installation,10,150);
        assert(result.pose.valid && result.held && result.predicted);
        assert(result.effective_mask == 7 && result.raw_mask == mask);
        assert(result.sampled_us == 2000000);
        assert(estimator.fresh(2300000) && !estimator.fresh(2300001));
        sample.measurement_age_ms = 201;
        result = estimator.update(sample,2300001,2300001,installation,10,150);
        assert(!result.pose.valid);
    }

    estimator.reset();
    sample = sampleAt(installation,300,100,1);
    sample.valid_mask = sample.diagnostic_mask = 3;
    assert(!estimator.update(sample,3000000,3000000,installation,10,150).pose.valid);
    sample.measurement_sequence++;
    sample.valid_mask = sample.diagnostic_mask = 4;
    result = estimator.update(sample,3100000,3100000,installation,10,150);
    assert(result.pose.valid && result.held); // Cold-start assembled fix.
    sample.session_id++;
    sample.measurement_sequence = 1;
    result = estimator.update(sample,3200000,3200000,installation,10,150);
    assert(result.reset && !result.pose.valid && result.effective_mask == 4);

    const Installation quality_installation{200,150,150,50,30,true};
    for (int delta : {600,601,1000,1001}) {
        estimator.reset();
        sample = sampleAt(quality_installation,300,0,1);
        sample.received_cdbm[0] = (int16_t)(sample.first_path_cdbm[0]+delta);
        result = estimator.update(sample,4000000,4000000,quality_installation,10,150);
        assert(result.quality[0] == (delta <= 600 ? PathQuality::DirectLike :
            delta <= 1000 ? PathQuality::MultipathPossible : PathQuality::ReflectionSuspected));
        if (result.pose.valid) {
            const float expected_noise = result.corrected ? 30 :
                delta <= 600 ? 10 : delta <= 1000 ? 20 : 30;
            assert(result.pose.distance_error_cm == expected_noise);
        } else {
            assert(result.pose.status == ProjectionStatus::Ambiguous ||
                   result.pose.status == ProjectionStatus::Uncertain);
            assert(!result.pose_updated);
        }
    }
    sample.version = 3;
    sample.diagnostic_mask = 0;
    sample.measurement_sequence++;
    result = estimator.update(sample,4040000,4040000,quality_installation,10,150);
    assert(result.diagnostic_mask == 0);
    assert(result.quality[0] == PathQuality::Unknown);
    assert(result.pose.valid || result.pose.status == ProjectionStatus::Ambiguous ||
           result.pose.status == ProjectionStatus::Uncertain);

    const Installation uncertain_installation{80,120,120,20,0,true};
    estimator.reset();
    sample = sampleAt(uncertain_installation,300,100,1);
    result = estimator.update(sample,8000000,8000000,uncertain_installation,10,150);
    assert(result.pose.valid && !result.angle_held);
    const float last_good_angle = result.pose.angle_deg;
    sample.measurement_sequence++;
    sample.distance_cm[0] = 637;
    sample.distance_cm[1] = 518;
    sample.distance_cm[2] = 356;
    sample.diagnostic_mask = sample.valid_mask = 7;
    for (int i = 0; i < 3; ++i) {
        sample.first_path_cdbm[i] = -8000;
        sample.received_cdbm[i] = -6500;
    }
    result = estimator.update(sample,8250000,8250000,uncertain_installation,10,150);
    assert(result.rejected_mask == 7 && result.pose.valid && result.held);
    sample.measurement_sequence++;
    result = estimator.update(sample,8290000,8290000,uncertain_installation,10,150);
    assert(result.rejected_mask == 7 && result.pose.valid && result.held);
    sample.measurement_sequence++;
    result = estimator.update(sample,8330000,8330000,uncertain_installation,10,150);
    assert(result.reacquired_mask == 7);
    assert(result.extracted.status == ProjectionStatus::Uncertain);
    assert(result.extracted.angle_error_deg > 45);
    assert(result.pose.valid && result.angle_held && result.predicted);
    assert(std::fabs(result.pose.angle_deg-last_good_angle) < .001f);
    sample.measurement_sequence++;
    result = estimator.update(sample,9330000,9330000,uncertain_installation,10,150);
    assert(result.pose.valid && result.angle_held); // Exactly one second is allowed.
    sample.measurement_sequence++;
    result = estimator.update(sample,9330001,9330001,uncertain_installation,10,150);
    assert(!result.pose.valid && !result.angle_held);

    const Installation near_installation{40,120,120,20,0,true};
    estimator.reset();
    sample = sampleAt(near_installation,250,0,1);
    result = estimator.update(sample,10000000,10000000,near_installation,10,150);
    assert(result.pose.valid && !result.angle_held);
    sample = sampleAt(near_installation,410,0,2);
    for (int i = 0; i < 3; ++i) {
        sample.first_path_cdbm[i] = -8000;
        sample.received_cdbm[i] = -6500;
    }
    result = estimator.update(sample,10250000,10250000,near_installation,10,150);
    assert(result.rejected_mask == 7 && result.pose.valid && result.held);
    sample.measurement_sequence++;
    result = estimator.update(sample,10290000,10290000,near_installation,10,150);
    assert(result.rejected_mask == 7 && result.pose.valid && result.held);
    sample.measurement_sequence++;
    result = estimator.update(sample,10330000,10330000,near_installation,10,150);
    assert(result.reacquired_mask == 7);
    assert(result.extracted.status == ProjectionStatus::Uncertain);
    assert(result.extracted.angle_error_deg > 45);
    assert(result.ranges_cm[2] < 300);
    assert(!result.pose.valid && !result.angle_held);

    estimator.reset();
    sample = sampleAt(installation,300,100,1);
    estimator.update(sample,4500000,4500000,installation,10,150);
    sample = sampleAt(installation,320,100,2);
    sample.measurement_age_ms = 80;
    sample.received_cdbm[0] = -6500;
    result = estimator.update(sample,4540000,4540000,installation,10,150);
    assert(result.new_measurement && result.predicted && result.pose.valid);
    assert(result.sampled_us == 4500000);
    assert(result.quality[0] == PathQuality::DirectLike);
    assert(result.ranges_cm[2] != sample.distance_cm[2]);

    estimator.reset();
    auto flat = installation;
    flat.tag_height_cm = 0;
    sample = sampleAt(flat,300,0,1);
    sample.distance_cm[0] = sample.distance_cm[1] = 400;
    sample.distance_cm[2] = 310;
    result = estimator.update(sample,5000000,5000000,flat,10,150);
    assert(result.corrected && result.pose.valid);
    assert(result.raw_cm[0] == 400 && std::fabs(result.correction_cm[0]) > .5f);
    assert(result.ranges_cm[2] == 310 && result.pose.distance_cm == 310);
    const float corrected_a0 = result.ranges_cm[0];
    sample.valid_mask = sample.diagnostic_mask = 0;
    sample.measurement_sequence++;
    result = estimator.update(sample,5100000,5100000,flat,10,150);
    assert(result.corrected && result.ranges_cm[0] == corrected_a0 && result.pose.valid);
    sample = sampleAt(flat,300,0,3);
    sample.distance_cm[0] = 1;
    result = estimator.update(sample,5140000,5140000,flat,10,150);
    assert(result.pose.valid && result.held && result.rejected_mask == 1);
    sample.measurement_sequence++;
    result = estimator.update(sample,5180000,5180000,flat,10,150);
    assert(result.pose.valid && result.held && result.rejected_mask == 1);
    sample.measurement_sequence++;
    result = estimator.update(sample,5220000,5220000,flat,10,150);
    assert(result.reacquired_mask == 1);
    assert(!result.pose.valid); // Invalid geometry cannot become a prediction.

    // A one-sample obstruction spike is held out of RangeHistory. A stable new
    // island is admitted only after three mutually consistent measurements.
    estimator.reset();
    sample = sampleAt(installation,300,0,1);
    const auto baseline = estimator.update(sample,11000000,11000000,installation,10,150);
    const float baseline_distance = baseline.pose.distance_cm;
    sample = sampleAt(installation,500,0,2);
    result = estimator.update(sample,11040000,11040000,installation,10,150);
    assert(result.rejected_mask == 7 && result.raw_mask == 0);
    assert(result.pose.valid && result.held && result.predicted);
    assert(std::fabs(result.pose.distance_cm-baseline_distance) < 50);
    sample.measurement_sequence++;
    result = estimator.update(sample,11080000,11080000,installation,10,150);
    assert(result.rejected_mask == 7 && result.raw_mask == 0);
    sample.measurement_sequence++;
    result = estimator.update(sample,11120000,11120000,installation,10,150);
    assert(result.reacquired_mask == 7 && result.raw_mask == 7);

    estimator.reset();
    sample = sampleAt(flat,-300,2,1);
    result = estimator.update(sample,6000000,6000000,flat,10,150);
    assert(result.pose.valid && std::fabs(result.pose.angle_deg) > 170);
    sample = sampleAt(flat,-300,-2,2);
    result = estimator.update(sample,6040000,6040000,flat,10,150);
    assert(result.pose.valid && std::fabs(result.pose.angle_deg) > 170);
    flat.a2_height_cm = 100;
    result = estimator.update(sample,6080000,6080000,flat,10,150);
    assert(result.reset && !result.pose.valid); // Repeats cannot seed reset history.
    sample.measurement_sequence++;
    result = estimator.update(sample,6120000,6120000,flat,10,150);
    assert(result.pose.valid);
    estimator.reset();
    sample = sampleAt(installation,300,100,1);
    estimator.update(sample,7000000,7000000,installation,10,150);
    cir_packet_t cir = {};
    cir.session_id = sample.session_id;
    cir.anchor = 0;
    CirDiagnostics::Analysis evidence;
    evidence.usable = true;
    evidence.early_index = 680;
    estimator.observeCir(cir,evidence,7000000);
    sample.measurement_sequence++;
    result = estimator.update(sample,7040000,7040000,installation,10,150);
    assert(result.cir_mask == 1 && result.quality[0] == PathQuality::ReflectionSuspected);
    assert(result.raw_cm[2] == sample.distance_cm[2]);
    sample.measurement_sequence++;
    result = estimator.update(sample,10000001,10000001,installation,10,150);
    assert(result.cir_mask == 0 && result.quality[0] == PathQuality::DirectLike);
    estimator.observeCir(cir,evidence,10000001);
    sample.session_id++;
    sample.measurement_sequence++;
    result = estimator.update(sample,10040000,10040000,installation,10,150);
    assert(result.cir_mask == 0);
    puts("uwb_ranging: all tests passed");
}
