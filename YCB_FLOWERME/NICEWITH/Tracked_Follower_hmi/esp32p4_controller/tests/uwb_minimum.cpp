#include "../main/uwb_ranging.h"
#include <cassert>
#include <cstdio>
#include <limits>

int main()
{
    using namespace UwbRanging;
    MinimumWindow window;
    MinimumWindow::Entry selected;
    uint8_t count = 0;
    assert(!window.read(1000000,selected,count) && count == 0);
    window.push({100,1000000,PathQuality::DirectLike,true});
    window.push({90,1040000,PathQuality::ReflectionSuspected,false});
    window.push({120,1080000,PathQuality::Unknown,false});
    window.push({110,1120000,PathQuality::Unknown,false});
    window.push({130,1160000,PathQuality::Unknown,false});
    assert(window.read(1200000,selected,count) && count == 5 && selected.range_cm == 90);
    assert(selected.sampled_us == 1040000 && !selected.diagnostic);
    window.push({1,1040000,PathQuality::DirectLike,true});
    window.push({1,1000000,PathQuality::DirectLike,true});
    assert(window.read(1200000,selected,count) && count == 5 && selected.range_cm == 90);
    window.push({140,1200000,PathQuality::DirectLike,true});
    assert(window.read(1200000,selected,count) && count == 5 && selected.range_cm == 90);
    window.push({150,1240000,PathQuality::DirectLike,true});
    assert(window.read(1240000,selected,count) && count == 5 && selected.range_cm == 110);
    assert(window.read(1400000,selected,count) && count == 2 && selected.range_cm == 140);
    assert(window.read(1400001,selected,count) && count == 1 && selected.range_cm == 150);
    assert(!window.read(1440001,selected,count));
    window = {};
    window.push({100,1000000,PathQuality::DirectLike,true});
    assert(window.read(1200000,selected,count) && count == 1);
    assert(!window.read(1200001,selected,count));
    assert(!window.read(999999,selected,count));
    for (float bad : {0.0f,-1.0f,32768.0f,std::numeric_limits<float>::quiet_NaN()})
        window.push({bad,1040000,PathQuality::DirectLike,true});
    assert(window.read(1040000,selected,count) && count == 1);
    window.push({100,1040000,PathQuality::Unknown,false});
    assert(window.read(1040000,selected,count) && selected.sampled_us == 1040000);

    UwbGeometry::Installation installation{80,100,100,50,0,true};
    Estimator estimator;
    TagRemoteProtocol::Sample sample;
    sample.version = EZRT_V4_VERSION;
    sample.session_id = 1;
    sample.valid_mask = sample.diagnostic_mask = 7;
    for (int i = 0; i < 3; ++i) {
        sample.distance_cm[i] = i == 2 ? 310 : 400;
        sample.first_path_cdbm[i] = -8000;
        sample.received_cdbm[i] = -7500;
    }
    sample.measurement_sequence = 1;
    auto r = estimator.update(sample,1000000,1000000,installation,10,150);
    assert(r.minimum_count[0] == 1 && r.minimum_cm[0] == 400);
    sample.measurement_sequence++;
    sample.distance_cm[0] = 450;
    sample.received_cdbm[0] = -6500;
    r = estimator.update(sample,1040000,1040000,installation,10,150);
    assert(r.raw_cm[0] == 450 && r.minimum_cm[0] == 400 && r.minimum_count[0] == 2);
    assert(r.quality[0] == PathQuality::DirectLike);
    assert(r.minimum_sampled_us[0] == 1000000 && r.sampled_us == 1000000);
    sample.measurement_age_ms = 40;
    r = estimator.update(sample,1080000,1080000,installation,10,150);
    assert(r.minimum_count[0] == 2 && !r.new_measurement && r.predicted);
    sample.measurement_age_ms = 201;
    r = estimator.update(sample,1241000,1241000,installation,10,150);
    assert(r.minimum_count[0] == 0 && r.minimum_cm[0] == 450);
    assert(r.minimum_sampled_us[0] == 1040000);
    sample.measurement_age_ms = 301;
    r = estimator.update(sample,1341000,1341000,installation,10,150);
    assert(!r.pose.valid && r.effective_mask == 0);
    sample.session_id++;
    sample.measurement_sequence++;
    sample.measurement_age_ms = 0;
    r = estimator.update(sample,1400000,1400000,installation,10,150);
    assert(r.reset && r.minimum_count[0] == 1 && r.minimum_cm[0] == 450);
    installation.a2_height_cm = 80;
    r = estimator.update(sample,1440000,1440000,installation,10,150);
    assert(r.reset && r.minimum_count[0] == 0 && !r.pose.valid);
    puts("uwb_minimum: all tests passed");
}
