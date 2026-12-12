#pragma once
#include "espnow/measurement_clock.h"
#include "uwb_geometry.h"
#include "uwb_kalman.h"
#include "espnow/cir_receiver.h"

namespace UwbRanging {

enum class PathQuality : uint8_t { Unknown, DirectLike, MultipathPossible, ReflectionSuspected };

inline const char *pathQualityText(PathQuality quality)
{
    switch (quality) {
    case PathQuality::DirectLike: return "DIRECT_LIKE";
    case PathQuality::MultipathPossible: return "MULTIPATH_POSSIBLE";
    case PathQuality::ReflectionSuspected: return "REFLECTION_SUSPECTED";
    default: return "UNKNOWN";
    }
}

struct Result {
    float raw_cm[3] = {}, ranges_cm[3] = {};
    float minimum_cm[3] = {};
    uint8_t minimum_count[3] = {};
    int64_t minimum_sampled_us[3] = {};
    float correction_cm[2] = {}, reflection_bias_cm[2] = {}, fit_rms_cm = 0;
    PathQuality quality[3] = {};
    uint8_t raw_mask = 0, effective_mask = 0, diagnostic_mask = 0;
    uint8_t cir_mask = 0;
    bool new_measurement = false, held = false, corrected = false, reset = false;
    bool pose_updated = false, predicted = false;
    int64_t sampled_us = 0;
    UwbGeometry::PlanarPose extracted, pose;
};

struct MinimumWindow {
    static constexpr int kCapacity = 5;
    static constexpr int64_t kAgeUs = 200000;
    struct Entry {
        float range_cm = 0;
        int64_t sampled_us = 0;
        PathQuality quality = PathQuality::Unknown;
        bool diagnostic = false;
    };
    Entry entries[kCapacity] = {};
    int next = 0;
    int64_t last_sampled_us = 0;

    void push(const Entry &entry)
    {
        if (entry.sampled_us <= last_sampled_us || !std::isfinite(entry.range_cm) ||
            entry.range_cm <= 0 || entry.range_cm > 32767) return;
        entries[next] = entry;
        next = (next+1)%kCapacity;
        last_sampled_us = entry.sampled_us;
    }

    bool read(int64_t now_us, Entry &selected, uint8_t &count) const
    {
        count = 0;
        for (const auto &entry : entries) {
            if (entry.sampled_us <= 0 || now_us < entry.sampled_us ||
                now_us-entry.sampled_us > kAgeUs) continue;
            ++count;
            if (count == 1 || entry.range_cm < selected.range_cm ||
                (entry.range_cm == selected.range_cm && entry.sampled_us > selected.sampled_us))
                selected = entry;
        }
        return count != 0;
    }
};

class Estimator {
public:
    void reset() { *this = {}; }
    const Result &result() const { return result_; }
    const TagRemoteProtocol::MeasurementClock &clock() const { return clock_; }
    uint32_t measurements() const { return measurements_; }
    uint32_t repeats() const { return repeats_; }
    void observeCir(const cir_packet_t &metadata, const CirDiagnostics::Analysis &analysis,
                    int64_t now_us)
    {
        cir_quality_.observe(metadata,analysis,now_us);
    }

    bool fresh(int64_t now_us) const
    {
        return result_.pose.valid && result_.sampled_us > 0 &&
            now_us >= result_.sampled_us &&
            now_us-result_.sampled_us <= UwbGeometry::kRangeReuseUs;
    }

    const Result &update(const TagRemoteProtocol::Sample &sample, int64_t received_us,
                         int64_t now_us, const UwbGeometry::Installation &installation,
                         float measurement_std_cm, float acceleration_std_cm_s2)
    {
        const bool changed = !configured_ || !sameInstallation(installation_, installation);
        const bool new_measurement = clock_.observe(sample, received_us);
        if (changed || clock_.session_changed) {
            history_.reset();
            for (auto &window : minimum_windows_) window = MinimumWindow{};
            resetFilters();
            for (auto &quality : quality_) quality = PathQuality::Unknown;
            diagnostic_mask_ = 0;
            installation_ = installation;
            configured_ = true;
        }
        result_ = {};
        result_.reset = changed || clock_.session_changed;
        result_.new_measurement = new_measurement;
        if (new_measurement) ++measurements_;
        else ++repeats_;
        receive(sample, now_us);
        substitute(now_us);
        applyPolicy(sample,now_us);
        selectMinimum(now_us);
        extract();
        filter(now_us, std::clamp(measurement_std_cm, 5.0f, 100.0f),
               std::clamp(acceleration_std_cm_s2, 5.0f, 300.0f));
        return result_;
    }

    static bool sameInstallation(const UwbGeometry::Installation &a,
                                 const UwbGeometry::Installation &b)
    {
        return a.baseline_cm == b.baseline_cm && a.a0_a2_cm == b.a0_a2_cm &&
            a.a1_a2_cm == b.a1_a2_cm && a.a2_height_cm == b.a2_height_cm &&
            a.tag_height_cm == b.tag_height_cm && a.configured == b.configured;
    }

private:
    void receive(const TagRemoteProtocol::Sample &sample, int64_t now_us)
    {
        result_.raw_mask = clock_.fresh(now_us) ? sample.valid_mask & 7 : 0;
        for (int i = 0; i < 3; ++i) {
            result_.raw_cm[i] = sample.distance_cm[i];
            if (sample.distance_cm[i] <= 0) result_.raw_mask &= (uint8_t)~(1U << i);
        }
    }

    void substitute(int64_t now_us)
    {
        if (result_.new_measurement)
            history_.update(result_.raw_cm, result_.raw_mask, clock_.sampled_us);
        int64_t times[3] = {};
        result_.effective_mask = (uint8_t)history_.read(now_us, result_.ranges_cm, times);
        result_.held = !result_.new_measurement || result_.raw_mask != 7;
        if (result_.effective_mask == 7)
            result_.sampled_us = std::min(times[0], std::min(times[1], times[2]));
    }

    void applyPolicy(const TagRemoteProtocol::Sample &sample, int64_t now_us)
    {
        for (int i = 0; i < 3; ++i) {
            const uint8_t bit = (uint8_t)(1U << i);
            if (result_.new_measurement && (result_.raw_mask & bit) &&
                history_.sampled_us[i] == clock_.sampled_us) {
                diagnostic_mask_ &= (uint8_t)~bit;
                quality_[i] = PathQuality::Unknown;
                if (sample.diagnostic_mask & bit) {
                    diagnostic_mask_ |= bit;
                    const int delta = (int)sample.received_cdbm[i]-sample.first_path_cdbm[i];
                    // Power separation is evidence, not proof of an indirect path.
                    quality_[i] = delta > 1000 ? PathQuality::ReflectionSuspected :
                        delta > 600 ? PathQuality::MultipathPossible : PathQuality::DirectLike;
                }
            }
            result_.quality[i] = result_.effective_mask & bit ? quality_[i] : PathQuality::Unknown;
            if ((result_.effective_mask & bit) &&
                cir_quality_.reflectionEvidence(i,sample.session_id,now_us)) {
                result_.cir_mask |= bit;
                result_.quality[i] = PathQuality::ReflectionSuspected;
            }
        }
        result_.diagnostic_mask = diagnostic_mask_ & result_.effective_mask;
    }

    void extract()
    {
        const float noise[2] = {10*qualityScale(result_.quality[0]),
                                10*qualityScale(result_.quality[1])};
        const float bias_noise[2] = {biasScale(result_.quality[0]),
                                     biasScale(result_.quality[1])};
        const auto fit = UwbGeometry::fitRearRanges(
            installation_, result_.ranges_cm, result_.effective_mask, noise, bias_noise);
        result_.extracted = fit.pose;
        result_.fit_rms_cm = fit.rms_cm;
        for (int i = 0; i < 2; ++i) {
            result_.correction_cm[i] = fit.correction_cm[i];
            result_.reflection_bias_cm[i] = fit.reflection_bias_cm[i];
            if (fit.pose.valid) {
                result_.ranges_cm[i] = fit.ranges_cm[i];
                result_.corrected |= std::fabs(fit.correction_cm[i]) > .5f;
            }
        }
        result_.pose = result_.extracted;
    }

    void selectMinimum(int64_t now_us)
    {
        int64_t oldest = 0;
        for (int i = 0; i < 3; ++i) {
            const uint8_t bit = uint8_t(1U << i);
            if (result_.new_measurement && (result_.raw_mask & bit) &&
                history_.sampled_us[i] == clock_.sampled_us) {
                minimum_windows_[i].push({result_.raw_cm[i],clock_.sampled_us,
                    quality_[i],bool(diagnostic_mask_ & bit)});
            }
            if (!(result_.effective_mask & bit)) continue;
            MinimumWindow::Entry selected;
            int64_t time = history_.sampled_us[i];
            if (minimum_windows_[i].read(now_us,selected,result_.minimum_count[i])) {
                result_.ranges_cm[i] = selected.range_cm;
                result_.quality[i] = selected.quality;
                result_.diagnostic_mask &= uint8_t(~bit);
                if (selected.diagnostic) result_.diagnostic_mask |= bit;
                time = selected.sampled_us;
            }
            if (result_.cir_mask & bit) result_.quality[i] = PathQuality::ReflectionSuspected;
            result_.minimum_cm[i] = result_.ranges_cm[i];
            result_.minimum_sampled_us[i] = time;
            oldest = oldest ? std::min(oldest,time) : time;
        }
        if (result_.effective_mask == 7) result_.sampled_us = oldest;
    }

    static float qualityScale(PathQuality quality)
    {
        return quality == PathQuality::ReflectionSuspected ? 3.0f :
               quality == PathQuality::DirectLike ? 1.0f : 2.0f;
    }

    static float biasScale(PathQuality quality)
    {
        return quality == PathQuality::DirectLike ? 0.0f :
               quality == PathQuality::ReflectionSuspected ? 60.0f : 30.0f;
    }

    void resetFilters()
    {
        distance_filter_.reset();
        angle_filter_.reset();
        last_filter_sample_us_ = 0;
    }

    void filter(int64_t now_us, float measurement_std, float acceleration_std)
    {
        if (!result_.extracted.valid || !fresh(now_us)) {
            resetFilters();
            return;
        }
        if (last_filter_sample_us_ > 0 &&
            now_us-last_filter_sample_us_ > UwbGeometry::kRangeReuseUs)
            resetFilters();
        float noise_scale = result_.corrected ? 3.0f : 1.0f;
        for (auto quality : result_.quality)
            noise_scale = std::max(noise_scale, qualityScale(quality));
        const bool seed = !distance_filter_.ready();
        if (seed || (result_.new_measurement && !result_.held &&
                     result_.sampled_us > last_filter_sample_us_)) {
            const int64_t time_us = result_.sampled_us;
            distance_filter_.update(result_.extracted.distance_cm, time_us,
                                   measurement_std*noise_scale, acceleration_std);
            angle_filter_.update(result_.extracted.angle_deg*UwbKalman::kPi/180,
                time_us, std::max(2.0f, result_.extracted.angle_error_deg)*
                UwbKalman::kPi/180, UwbKalman::kPi);
            last_filter_sample_us_ = time_us;
        } else {
            result_.predicted = true;
        }
        // Peek does not move filter time past the next delayed measurement.
        result_.pose.distance_cm = std::max(0.0f, distance_filter_.peek(now_us));
        result_.pose.angle_deg = angle_filter_.peek(now_us)*180/UwbKalman::kPi;
        const float horizontal = std::sqrt(std::max(0.0f,
            result_.pose.distance_cm*result_.pose.distance_cm-
            installation_.tag_height_cm*installation_.tag_height_cm));
        result_.pose.forward_cm = horizontal*std::cos(angle_filter_.peek(now_us));
        result_.pose.right_cm = horizontal*std::sin(angle_filter_.peek(now_us));
        result_.pose.distance_error_cm = measurement_std*noise_scale;
        result_.pose.angle_error_deg = result_.extracted.angle_error_deg;
        result_.pose_updated = true;
    }

    TagRemoteProtocol::MeasurementClock clock_;
    CirDiagnostics::QualityCache cir_quality_;
    UwbGeometry::RangeHistory history_;
    MinimumWindow minimum_windows_[3];
    UwbGeometry::Installation installation_;
    UwbKalman::ConstantVelocity distance_filter_;
    UwbKalman::Angle angle_filter_;
    PathQuality quality_[3] = {};
    uint8_t diagnostic_mask_ = 0;
    bool configured_ = false;
    int64_t last_filter_sample_us_ = 0;
    uint32_t measurements_ = 0, repeats_ = 0;
    Result result_;
};

} // namespace UwbRanging
