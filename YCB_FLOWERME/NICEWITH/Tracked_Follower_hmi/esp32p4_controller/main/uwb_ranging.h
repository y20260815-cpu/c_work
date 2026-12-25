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
    uint8_t rejected_mask = 0, reacquired_mask = 0;
    uint8_t cir_mask = 0;
    bool new_measurement = false, held = false, angle_held = false;
    bool corrected = false, reset = false;
    bool pose_updated = false, predicted = false;
    int64_t sampled_us = 0;
    UwbGeometry::PlanarPose extracted, pose;
    // Independent angle/distance resolves: each reads the shared,
    // continuously-updated ranges_cm[]/effective_mask above on its own, so
    // a bearing-only or distance-only failure does not force the other
    // quantity to go invalid too. "extracted" above remains a merged view
    // for diagnostics/logging call sites that expect one combined pose.
    UwbGeometry::PlanarPose extracted_angle, extracted_distance;
    // Shared, front/rear-debounced planar fix (see Estimator::resolveFix());
    // extracted_angle/extracted_distance are both computed from this same
    // point, so they always agree on which side of the A0/A1 baseline the
    // tag is on.
    float fix_forward_cm = 0, fix_right_cm = 0;
    bool fix_valid = false;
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

/* Reject an implausible one-sample range jump before it enters RangeHistory.
 * A real target moving at <=1 m/s changes continuously and passes immediately.
 * A new range island after an obstruction must remain mutually consistent for
 * three measurements before it replaces the last accepted range. */
struct RangeJumpGate {
    static constexpr float kBaseAllowanceCm = 20.0f;
    static constexpr float kMaximumSpeedCmS = 100.0f;
    static constexpr float kMaximumAllowanceCm = 70.0f;
    static constexpr int kReacquireSamples = 3;

    float accepted_cm = 0;
    int64_t accepted_us = 0;
    float candidate_cm[kReacquireSamples] = {};
    int64_t candidate_us = 0;
    int candidate_count = 0;

    static float allowance(int64_t elapsed_us)
    {
        const float elapsed_s = std::clamp((float)elapsed_us / 1000000.0f, 0.0f, 1.0f);
        return std::min(kMaximumAllowanceCm,
                        kBaseAllowanceCm + kMaximumSpeedCmS * elapsed_s);
    }

    bool filter(float input_cm, int64_t sampled_us, float &output_cm, bool &reacquired)
    {
        reacquired = false;
        if (!std::isfinite(input_cm) || input_cm <= 0 || sampled_us <= 0) return false;
        if (accepted_us <= 0) {
            accepted_cm = output_cm = input_cm;
            accepted_us = sampled_us;
            return true;
        }
        if (sampled_us <= accepted_us) {
            output_cm = accepted_cm;
            return false;
        }
        if (std::fabs(input_cm-accepted_cm) <= allowance(sampled_us-accepted_us)) {
            accepted_cm = output_cm = input_cm;
            accepted_us = sampled_us;
            candidate_count = 0;
            candidate_us = 0;
            return true;
        }

        const bool candidate_continues = candidate_count > 0 && sampled_us > candidate_us &&
            std::fabs(input_cm-candidate_cm[candidate_count-1]) <=
                allowance(sampled_us-candidate_us);
        if (!candidate_continues) candidate_count = 0;
        candidate_cm[candidate_count++] = input_cm;
        candidate_us = sampled_us;
        if (candidate_count < kReacquireSamples) return false;

        float sorted[kReacquireSamples] = {candidate_cm[0],candidate_cm[1],candidate_cm[2]};
        std::sort(sorted,sorted+kReacquireSamples);
        accepted_cm = output_cm = sorted[1];
        accepted_us = sampled_us;
        candidate_count = 0;
        candidate_us = 0;
        reacquired = true;
        return true;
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
        // Age of the raw sample only. Does not require result_.pose.valid:
        // with the filter now coasting indefinitely through a dropout
        // (never force-reset on elapsed time alone), pose.valid stays true
        // long after the underlying data has actually gone stale, so it can
        // no longer be used as a proxy for "data is fresh". Callers (e.g.
        // main.cpp's stale-pose watchdog) rely on this to detect that case.
        return result_.sampled_us > 0 &&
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
            for (auto &gate : jump_gates_) gate = RangeJumpGate{};
            resetFilters();
            side_locked_ = false;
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
        gateJumps();
        substitute(now_us);
        applyPolicy(sample,now_us);
        selectMinimum(now_us);
        extract(now_us);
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

    void gateJumps()
    {
        for (int i = 0; i < 3; ++i) {
            const uint8_t bit = uint8_t(1U << i);
            gated_input_cm_[i] = result_.raw_cm[i];
            if (!result_.new_measurement || !(result_.raw_mask & bit)) continue;
            bool reacquired = false;
            if (!jump_gates_[i].filter(result_.raw_cm[i],clock_.sampled_us,
                                       gated_input_cm_[i],reacquired)) {
                result_.raw_mask &= uint8_t(~bit);
                result_.rejected_mask |= bit;
                continue;
            }
            if (reacquired) result_.reacquired_mask |= bit;
        }
    }

    void substitute(int64_t now_us)
    {
        if (result_.new_measurement)
            history_.update(gated_input_cm_, result_.raw_mask, clock_.sampled_us);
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

    static constexpr int64_t kSideDebounceUs = 1000000; // 1 second

    // Decides which of the two A0/A1 mirror candidates is correct, with
    // hysteresis: a 3rd-anchor vote that disagrees with the currently
    // locked side must stay the consistent (confident) vote for
    // kSideDebounceUs before the locked side actually changes. Otherwise a
    // single noisy A2 read near the front/rear boundary could flip the
    // reported bearing/distance between (-90/0/+90) and (+90/180/-90) from
    // one sample to the next. An unconfident vote (2-anchor "assume front"
    // fallback, or an A2 vote too close to call) never advances the flip
    // timer either way - it is only used for the very first fix, before
    // any side has ever been locked in.
    void resolveFix(int64_t now_us)
    {
        const auto raw = UwbGeometry::resolvePlanarFix(
            installation_, result_.ranges_cm, result_.effective_mask);
        result_.fix_valid = false;
        if (!raw.candidates_valid) return; // nothing usable this cycle; side state untouched
        if (!side_locked_) {
            side_locked_ = true;
            locked_side_ = raw.preferred_side;
            pending_side_ = raw.preferred_side;
            pending_since_us_ = now_us;
        } else if (!raw.confident || raw.preferred_side == locked_side_) {
            pending_side_ = locked_side_;
            pending_since_us_ = now_us;
        } else {
            if (raw.preferred_side != pending_side_) {
                pending_side_ = raw.preferred_side;
                pending_since_us_ = now_us;
            }
            if (now_us - pending_since_us_ >= kSideDebounceUs)
                locked_side_ = pending_side_;
        }
        result_.fix_forward_cm = raw.forward_candidates_cm[locked_side_];
        result_.fix_right_cm = raw.right_candidates_cm[locked_side_];
        result_.fix_valid = true;
    }

    void extract(int64_t now_us)
    {
        // Resolve the shared, debounced front/rear fix once; both
        // resolvers below independently read it (not a one-shot raw
        // sample) and are guaranteed to agree on which side of the A0/A1
        // baseline the tag is on, so a bearing-only or distance-only
        // failure in one of the two functions never leaves the other
        // describing a different physical point.
        resolveFix(now_us);
        result_.extracted_angle = UwbGeometry::resolveAngle(
            result_.fix_forward_cm, result_.fix_right_cm, result_.fix_valid);
        result_.extracted_distance = UwbGeometry::resolveDistance(
            result_.fix_forward_cm, result_.fix_right_cm, result_.fix_valid);
        // Merged view kept only for diagnostics/logging call sites that
        // expect a single combined "extracted" pose.
        result_.extracted.valid = result_.extracted_angle.valid && result_.extracted_distance.valid;
        result_.extracted.angle_deg = result_.extracted_angle.angle_deg;
        result_.extracted.angle_error_deg = result_.extracted_angle.angle_error_deg;
        result_.extracted.distance_cm = result_.extracted_distance.distance_cm;
        result_.extracted.distance_error_cm = result_.extracted_distance.distance_error_cm;
        result_.extracted.status = !result_.extracted_distance.valid ?
            result_.extracted_distance.status : result_.extracted_angle.status;
    }

    void selectMinimum(int64_t now_us)
    {
        int64_t oldest = 0;
        for (int i = 0; i < 3; ++i) {
            const uint8_t bit = uint8_t(1U << i);
            if (result_.new_measurement && (result_.raw_mask & bit) &&
                history_.sampled_us[i] == clock_.sampled_us) {
                minimum_windows_[i].push({gated_input_cm_[i],clock_.sampled_us,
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
        // Any non-zero mask (not only the full 3-anchor case) needs a
        // timestamp: resolveAngle()/resolveDistance() can each resolve from
        // a 2-anchor fallback pair too.
        if (result_.effective_mask) result_.sampled_us = oldest;
    }

    static float qualityScale(PathQuality quality)
    {
        return quality == PathQuality::ReflectionSuspected ? 3.0f :
               quality == PathQuality::DirectLike ? 1.0f : 2.0f;
    }

    // Angle process noise, in rad/s^2 (not the cm/s^2 distance process
    // noise passed into filter()). kPi (~180 deg/s^2), kPi/6 (~30 deg/s^2),
    // kPi/30 (~6 deg/s^2), and kPi/150/kPi/1500 all still let bearing
    // jitter of 15-30 deg over ~100-130ms through on a near-stationary tag
    // when the filter kept getting hard-reset by a dropout (now fixed: see
    // filterAngle()'s indefinite coast). Relaxed to ~0.6 deg/s^2 now that
    // angle/distance are resolved independently (A0/A1 primary, A2 only a
    // front/rear vote) and the filter never resets on a mere dropout -
    // tune further if this is still too twitchy or too sluggish.
    static constexpr float kAngleAccelerationStdRadS2 = UwbKalman::kPi / 300.0f;

    void resetFilters()
    {
        distance_filter_.reset();
        angle_filter_.reset();
        last_distance_sample_us_ = 0;
        last_angle_sample_us_ = 0;
    }

    void filter(int64_t now_us, float measurement_std, float acceleration_std)
    {
        filterDistance(now_us, measurement_std, acceleration_std);
        filterAngle(now_us);
        // The combined pose (what the rest of the system/control consumes)
        // is valid once both independent filters have ever been seeded;
        // from then on each one's own coast-or-update logic keeps both
        // fields continuous even while the other is momentarily unusable.
        result_.pose.valid = distance_filter_.ready() && angle_filter_.ready();
        if (!result_.pose.valid) return;
        result_.pose.status = UwbGeometry::ProjectionStatus::Ok;
        const float horizontal = std::sqrt(std::max(0.0f,
            result_.pose.distance_cm*result_.pose.distance_cm-
            installation_.tag_height_cm*installation_.tag_height_cm));
        const float angle_rad = result_.pose.angle_deg*UwbKalman::kPi/180;
        result_.pose.forward_cm = horizontal*std::cos(angle_rad);
        result_.pose.right_cm = horizontal*std::sin(angle_rad);
    }

    // Independent distance filter update: reads only extracted_distance (not
    // extracted_angle), so an angle-only failure (e.g. the front/rear vote
    // being ambiguous) never blocks a perfectly good distance reading, and
    // vice versa in filterAngle() below.
    void filterDistance(int64_t now_us, float measurement_std, float acceleration_std)
    {
        const bool usable = result_.extracted_distance.valid && fresh(now_us);
        if (!usable) {
            // Coast (predict only, no update) indefinitely rather than
            // reset on elapsed time - see filterAngle() for the full
            // rationale, which applies identically here.
            if (!distance_filter_.ready()) return;
            result_.pose.distance_cm = std::max(0.0f,
                distance_filter_.predict(now_us, acceleration_std));
            result_.pose.distance_error_cm = last_distance_error_cm_;
            result_.pose_updated = true;
            result_.predicted = true;
            return;
        }
        float noise_scale = 1.0f;
        for (auto quality : result_.quality)
            noise_scale = std::max(noise_scale, qualityScale(quality));
        const bool seed = !distance_filter_.ready();
        if (seed || (result_.new_measurement && !result_.held &&
                     result_.sampled_us > last_distance_sample_us_)) {
            distance_filter_.update(result_.extracted_distance.distance_cm, result_.sampled_us,
                                   measurement_std*noise_scale, acceleration_std);
            last_distance_sample_us_ = result_.sampled_us;
        } else {
            result_.predicted = true;
        }
        result_.pose.distance_cm = std::max(0.0f, distance_filter_.peek(now_us));
        result_.pose.distance_error_cm = measurement_std*noise_scale;
        last_distance_error_cm_ = result_.pose.distance_error_cm;
        result_.pose_updated = true;
    }

    // Independent angle filter update: reads only extracted_angle.
    void filterAngle(int64_t now_us)
    {
        const bool usable = result_.extracted_angle.valid && fresh(now_us);
        if (!usable) {
            // A single bad fit (ambiguous near-field geometry, a rejected
            // range, a momentary dropout...) must not discard the filter's
            // position/velocity state: unconditionally resetting here made
            // the next good sample "seed" from scratch and snap straight to
            // the raw bearing with zero filtering, which is exactly the
            // multi-ten-degree jump this filter exists to prevent. There is
            // no time-based cutoff back to a hard reset any more (per
            // explicit request, the angle must never reset on a dropout):
            // as long as the filter has ever been seeded, coast (predict
            // only, no update) indefinitely until a good fit returns. The
            // only paths that still reset angle_filter_ are resetFilters()'s
            // other callers - an installation/session change (a genuinely
            // different tracking context) - not mere elapsed time.
            if (!angle_filter_.ready()) return;
            result_.pose.angle_deg =
                angle_filter_.predict(now_us, kAngleAccelerationStdRadS2)*180/UwbKalman::kPi;
            result_.pose.angle_error_deg = last_angle_error_deg_;
            result_.angle_held = true;
            result_.pose_updated = true;
            result_.predicted = true;
            return;
        }
        const bool seed = !angle_filter_.ready();
        if (seed || (result_.new_measurement && !result_.held &&
                     result_.sampled_us > last_angle_sample_us_)) {
            angle_filter_.update(result_.extracted_angle.angle_deg*UwbKalman::kPi/180,
                result_.sampled_us, std::max(2.0f, result_.extracted_angle.angle_error_deg)*
                UwbKalman::kPi/180, kAngleAccelerationStdRadS2);
            last_angle_sample_us_ = result_.sampled_us;
        } else {
            result_.predicted = true;
        }
        result_.pose.angle_deg = angle_filter_.peek(now_us)*180/UwbKalman::kPi;
        result_.pose.angle_error_deg = result_.extracted_angle.angle_error_deg;
        last_angle_error_deg_ = result_.pose.angle_error_deg;
        result_.pose_updated = true;
    }

    TagRemoteProtocol::MeasurementClock clock_;
    CirDiagnostics::QualityCache cir_quality_;
    UwbGeometry::RangeHistory history_;
    MinimumWindow minimum_windows_[3];
    RangeJumpGate jump_gates_[3];
    float gated_input_cm_[3] = {};
    UwbGeometry::Installation installation_;
    UwbKalman::ConstantVelocity distance_filter_;
    UwbKalman::Angle angle_filter_;
    PathQuality quality_[3] = {};
    uint8_t diagnostic_mask_ = 0;
    bool configured_ = false;
    int64_t last_distance_sample_us_ = 0;
    int64_t last_angle_sample_us_ = 0;
    float last_distance_error_cm_ = 0;
    float last_angle_error_deg_ = 0;
    // Front/rear debounce state for resolveFix() (see kSideDebounceUs above).
    bool side_locked_ = false;
    int locked_side_ = 0, pending_side_ = 0;
    int64_t pending_since_us_ = 0;
    uint32_t measurements_ = 0, repeats_ = 0;
    Result result_;
};

} // namespace UwbRanging
