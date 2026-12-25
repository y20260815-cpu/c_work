#pragma once
#include <cmath>
#include <algorithm>
#include <cstdint>

namespace UwbGeometry {
struct Installation {
    float baseline_cm = 80;
    float a0_a2_cm = 100;
    float a1_a2_cm = 100;
    float a2_height_cm = 50; // Common height of the A0/A1/A2 plane.
    float tag_height_cm = 0; // TAG offset above the anchor plane.
    bool configured = false;
};

struct FrontAnchor {
    float forward_cm = 0;
    float right_cm = 0;
    bool valid = false;
};

inline FrontAnchor frontAnchor(const Installation &s)
{
    if (!std::isfinite(s.baseline_cm) || !std::isfinite(s.a0_a2_cm) ||
        !std::isfinite(s.a1_a2_cm) || !std::isfinite(s.a2_height_cm) ||
        !std::isfinite(s.tag_height_cm) ||
        s.baseline_cm < 30 || s.baseline_cm > 200 ||
        s.a0_a2_cm < 10 || s.a0_a2_cm > 300 ||
        s.a1_a2_cm < 10 || s.a1_a2_cm > 300 ||
        s.a2_height_cm < 10 || s.a2_height_cm > 200 ||
        s.tag_height_cm < -200 || s.tag_height_cm > 200) return {};
    const float right = (s.a0_a2_cm * s.a0_a2_cm -
                         s.a1_a2_cm * s.a1_a2_cm) / (2 * s.baseline_cm);
    const float half = s.baseline_cm * 0.5f;
    const float forward_squared = s.a0_a2_cm * s.a0_a2_cm -
        (right + half) * (right + half);
    if (!std::isfinite(forward_squared) || forward_squared < -0.01f) return {};
    return {std::sqrt(std::max(0.0f, forward_squared)), right, true};
}

struct LidarTagOffset {
    float left_cm;
    float forward_cm;
};

inline LidarTagOffset lidarTagOffset(const Installation &s, const FrontAnchor &a2,
                                     float distance_cm, float angle_deg, bool slant_range)
{
    const float height = slant_range ? s.tag_height_cm : 0.0f;
    const float horizontal = std::sqrt(std::max(0.0f,
        distance_cm * distance_cm - height * height));
    const float angle = angle_deg * 0.01745329252f;
    return {a2.right_cm + horizontal * std::sin(angle),
            -a2.forward_cm - horizontal * std::cos(angle)};
}

struct AnchorPosition {
    float forward_cm, right_cm, height_cm;
};

struct AnchorLayout {
    AnchorPosition anchors[3] = {};
    bool valid = false;
};

inline AnchorLayout anchorLayout(const Installation &s)
{
    const auto a2 = frontAnchor(s);
    if (!a2.valid) return {};
    return {{{-a2.forward_cm, -s.baseline_cm * .5f - a2.right_cm, s.a2_height_cm},
             {-a2.forward_cm, s.baseline_cm * .5f - a2.right_cm, s.a2_height_cm},
             {0, 0, s.a2_height_cm}}, true};
}

enum class ProjectionStatus : unsigned char {
    MissingRanges, SetupRequired, InvalidInstallation, InvalidRange,
    HeightMismatch, RangeMismatch, NoConvergence, Ambiguous, Uncertain, TooClose, Ok,
    Estimated, HistoryRequired, EstimateExpired
};

inline const char *projectionStatusText(ProjectionStatus status)
{
    switch (status) {
    case ProjectionStatus::MissingRanges: return "A0/A1/A2 INCOMPLETE";
    case ProjectionStatus::SetupRequired: return "ANCHOR SETUP REQUIRED";
    case ProjectionStatus::InvalidInstallation: return "ANCHOR DIMENSIONS INVALID";
    case ProjectionStatus::InvalidRange: return "INVALID ANCHOR RANGE";
    case ProjectionStatus::HeightMismatch: return "TAG HEIGHT MISMATCH";
    case ProjectionStatus::RangeMismatch: return "3-ANCHOR RANGE MISMATCH";
    case ProjectionStatus::NoConvergence: return "3-ANCHOR FIT FAILED";
    case ProjectionStatus::Ambiguous: return "TAG POSITION AMBIGUOUS";
    case ProjectionStatus::Uncertain: return "TAG POSITION UNCERTAIN";
    case ProjectionStatus::TooClose: return "TAG AT ORIGIN";
    case ProjectionStatus::Ok: return "TAG OK";
    case ProjectionStatus::Estimated: return "2-ANCHOR ESTIMATE";
    case ProjectionStatus::HistoryRequired: return "3-ANCHOR FIX REQUIRED";
    case ProjectionStatus::EstimateExpired: return "2-ANCHOR ESTIMATE EXPIRED";
    }
    return "UNKNOWN PROJECTION STATUS";
}

struct PlanarPose {
    float forward_cm = 0, right_cm = 0;
    float distance_cm = 0, angle_deg = 0;
    float distance_error_cm = 0, angle_error_deg = 0;
    bool valid = false;
    ProjectionStatus status = ProjectionStatus::MissingRanges;
    float max_residual_cm = 0;
    float pair_scale = 1;
};

// Two-circle intersection between any two installed anchor positions, given
// their measured (slant) ranges and the tag's height offset. Returns both
// mirror-image candidates in the shared forward/right frame from
// anchorLayout(); candidates are invalid if the measured ranges are not
// geometrically consistent with the installed baseline (circles do not
// meet).
struct PairCandidates {
    float forward_cm[2] = {}, right_cm[2] = {};
    bool valid = false;
};

inline PairCandidates intersectPair(const AnchorPosition &a, const AnchorPosition &b,
                                    float range_a_cm, float range_b_cm, float tag_height_cm)
{
    PairCandidates out;
    const double df = b.forward_cm-a.forward_cm, dr = b.right_cm-a.right_cm;
    const double baseline = std::hypot(df, dr);
    if (baseline < 1.0 || !std::isfinite(range_a_cm) || !std::isfinite(range_b_cm) ||
        range_a_cm <= 0 || range_b_cm <= 0 || range_a_cm > 32767 || range_b_cm > 32767)
        return out;
    const double height = tag_height_cm;
    if (range_a_cm < std::fabs(height) || range_b_cm < std::fabs(height)) return out;
    const double ra2 = range_a_cm*(double)range_a_cm-height*height;
    const double rb2 = range_b_cm*(double)range_b_cm-height*height;
    const double along = (ra2-rb2+baseline*baseline)/(2*baseline);
    const double normal_squared = ra2-along*along;
    if (normal_squared < -0.01) return out;
    const double normal = std::sqrt(std::max(0.0, normal_squared));
    const double uf = df/baseline, ur = dr/baseline;
    const double base_f = a.forward_cm+along*uf, base_r = a.right_cm+along*ur;
    out.forward_cm[0] = (float)(base_f-normal*ur); out.right_cm[0] = (float)(base_r+normal*uf);
    out.forward_cm[1] = (float)(base_f+normal*ur); out.right_cm[1] = (float)(base_r-normal*uf);
    out.valid = true;
    return out;
}

// A0/A1 is always the preferred trilateration pair. If one of A0/A1 is
// individually missing, falls back to A2 plus whichever of A0/A1 remains.
struct PairSelection { int a = 0, b = 0, c = 0; bool have_c = false; bool valid = false; };
inline PairSelection selectPair(unsigned mask)
{
    mask &= 7;
    if ((mask & 3) == 3) return {0, 1, 2, bool(mask & 4), true}; // A0,A1 (+A2 to disambiguate)
    if (mask & 4) {
        if (mask & 1) return {0, 2, 1, false, true}; // A1 missing: A0+A2, no 3rd anchor left
        if (mask & 2) return {1, 2, 0, false, true}; // A0 missing: A1+A2, no 3rd anchor left
    }
    return {};
}

struct PlanarFix {
    float forward_candidates_cm[2] = {}, right_candidates_cm[2] = {};
    bool candidates_valid = false;
    // Best instantaneous front/rear guess (0 or 1, index into the
    // candidates above). Always set when candidates_valid, even when not
    // confident, so a caller never has to special-case "no guess".
    int preferred_side = 0;
    // True only when a third anchor's range decisively voted for
    // preferred_side (margin beyond the 10 cm range-noise assumption).
    // False for the 2-anchor "assume front" fallback, or when a third
    // anchor is present but its vote could not discriminate - in both
    // cases preferred_side is a guess that should not by itself be allowed
    // to flip an already-established front/rear side (see
    // Estimator::resolveFix() in uwb_ranging.h, which requires a confident
    // vote to persist for >= 1 s before accepting a flip).
    bool confident = false;
};

// Shared core: solve the preferred anchor pair (A0/A1, or A2 plus whichever
// of A0/A1 remains), and report both mirror candidates plus which one this
// single cycle's data would pick. Never commits to a side on its own -
// that decision (with debounce) is the caller's job, since a flip here
// swings both the reported bearing and distance by up to 180 degrees/ the
// full baseline offset and must not be taken on a single noisy sample.
inline PlanarFix resolvePlanarFix(const Installation &s, const float ranges[3], unsigned mask)
{
    PlanarFix fix;
    const auto layout = anchorLayout(s);
    if (!layout.valid) return fix;
    const auto sel = selectPair(mask);
    if (!sel.valid) return fix;
    const auto cand = intersectPair(layout.anchors[sel.a], layout.anchors[sel.b],
                                    ranges[sel.a], ranges[sel.b], s.tag_height_cm);
    if (!cand.valid) return fix;
    fix.candidates_valid = true;
    fix.forward_candidates_cm[0] = cand.forward_cm[0]; fix.right_candidates_cm[0] = cand.right_cm[0];
    fix.forward_candidates_cm[1] = cand.forward_cm[1]; fix.right_candidates_cm[1] = cand.right_cm[1];
    if (sel.have_c && std::isfinite(ranges[sel.c]) && ranges[sel.c] > 0 && ranges[sel.c] <= 32767) {
        const auto &pc = layout.anchors[sel.c];
        const double height = s.tag_height_cm;
        const auto predicted = [&](int i) {
            const double df = cand.forward_cm[i]-pc.forward_cm, dr = cand.right_cm[i]-pc.right_cm;
            return std::sqrt(df*df+dr*dr+height*height);
        };
        const double e0 = std::fabs(ranges[sel.c]-predicted(0));
        const double e1 = std::fabs(ranges[sel.c]-predicted(1));
        fix.preferred_side = e0 < e1 ? 0 : 1;
        // Require separation beyond the existing 10 cm range-noise assumption.
        fix.confident = std::fabs(e0-e1) > 10.0;
    } else {
        // No third anchor to vote with: assume the tag stays on the
        // installation's known "front" side (larger forward_cm). Not
        // confident - see the comment on PlanarFix::confident.
        fix.preferred_side = cand.forward_cm[0] >= cand.forward_cm[1] ? 0 : 1;
    }
    return fix;
}

// Independent bearing resolver: reads forward_cm/right_cm from the shared,
// continuously-updated (and front/rear-debounced - see
// Estimator::resolveFix()) planar fix, not a one-shot raw packet, and
// reports only the angle component.
inline PlanarPose resolveAngle(float forward_cm, float right_cm, bool fix_valid)
{
    PlanarPose pose;
    if (!fix_valid) { pose.status = ProjectionStatus::MissingRanges; return pose; }
    const float distance = std::hypot(forward_cm, right_cm);
    if (distance < 1.0f) { pose.status = ProjectionStatus::TooClose; return pose; }
    pose.forward_cm = forward_cm;
    pose.right_cm = right_cm;
    pose.angle_deg = (float)(std::atan2(right_cm, forward_cm)*57.2957795);
    pose.angle_error_deg = 10;
    pose.valid = true;
    pose.status = ProjectionStatus::Ok;
    return pose;
}

// Independent distance resolver: same shared planar fix as resolveAngle()
// above, computed by its own call (not derived from resolveAngle()'s
// result), reporting only the distance component.
inline PlanarPose resolveDistance(float forward_cm, float right_cm, bool fix_valid)
{
    PlanarPose pose;
    if (!fix_valid) { pose.status = ProjectionStatus::MissingRanges; return pose; }
    const float distance = std::hypot(forward_cm, right_cm);
    if (distance < 1.0f) { pose.status = ProjectionStatus::TooClose; return pose; }
    pose.forward_cm = forward_cm;
    pose.right_cm = right_cm;
    pose.distance_cm = distance;
    pose.distance_error_cm = 10;
    pose.valid = true;
    pose.status = ProjectionStatus::Ok;
    return pose;
}


constexpr int64_t kRangeReuseUs = 300000;

struct RangeHistory {
    float ranges_cm[3] = {};
    int64_t sampled_us[3] = {};

    void reset()
    {
        *this = {};
    }

    void update(const float ranges[3], unsigned mask, int64_t sample_us)
    {
        if (sample_us <= 0) return;
        for (int i = 0; i < 3; ++i) {
            if (!(mask & (1U << i)) || !std::isfinite(ranges[i]) ||
                ranges[i] <= 0 || ranges[i] > 32767 ||
                sample_us < sampled_us[i]) continue;
            ranges_cm[i] = ranges[i];
            sampled_us[i] = sample_us;
        }
    }

    unsigned read(int64_t now_us, float ranges[3], int64_t times_us[3]) const
    {
        unsigned mask = 0;
        for (int i = 0; i < 3; ++i) {
            const bool fresh = sampled_us[i] > 0 && now_us >= sampled_us[i] &&
                now_us - sampled_us[i] <= kRangeReuseUs;
            ranges[i] = fresh ? ranges_cm[i] : 0;
            times_us[i] = fresh ? sampled_us[i] : 0;
            if (fresh) mask |= 1U << i;
        }
        return mask;
    }
};

inline PlanarPose project(const Installation &s, const float ranges[3], unsigned mask)
{
    const auto rejected = [](ProjectionStatus status, float residual = 0.0f) {
        PlanarPose result;
        result.status = status;
        result.max_residual_cm = residual;
        return result;
    };
    const auto a2 = frontAnchor(s);
    if (!s.configured) return rejected(ProjectionStatus::SetupRequired);
    if (!a2.valid) return rejected(ProjectionStatus::InvalidInstallation);
    if (a2.forward_cm < 1.0f) return rejected(ProjectionStatus::Ambiguous);
    if ((mask & 7) != 7) return rejected(ProjectionStatus::MissingRanges);
    for (int i = 0; i < 3; ++i)
        if (!std::isfinite(ranges[i]) || ranges[i] <= 0 || ranges[i] > 32767)
            return rejected(ProjectionStatus::InvalidRange);

    const double d0 = ranges[0], d1 = ranges[1];
    const double d2 = ranges[2];
    const double height = s.tag_height_cm, half = s.baseline_cm * .5;
    const double dz2 = height;
    if (d0 < std::fabs(height) || d1 < std::fabs(height) ||
        d2 < std::fabs(dz2)) return rejected(ProjectionStatus::HeightMismatch);
    const double lateral = (d0*d0-d1*d1) / (2*s.baseline_cm);
    const double forward_squared = d0*d0-height*height-(lateral+half)*(lateral+half);
    // Only numeric roundoff is tolerated at tangency, not sensor-error correction.
    if (forward_squared < -.01) return rejected(ProjectionStatus::RangeMismatch);
    const double magnitude = std::sqrt(std::max(0.0, forward_squared));
    const auto predicted_a2 = [&](double f) {
        return std::sqrt((f-a2.forward_cm)*(f-a2.forward_cm) +
                        (lateral-a2.right_cm)*(lateral-a2.right_cm) + dz2*dz2);
    };
    const double front_error = std::fabs(d2-predicted_a2(magnitude));
    const double rear_error = std::fabs(d2-predicted_a2(-magnitude));
    const double residual = std::min(front_error, rear_error);
    if (residual > 30) return rejected(ProjectionStatus::RangeMismatch, residual);
    // Require separation beyond the existing 10 cm range-noise assumption.
    if (std::fabs(front_error-rear_error) <= 10)
        return rejected(ProjectionStatus::Ambiguous, residual);
    const double selected_forward = front_error < rear_error ? magnitude : -magnitude;
    const float forward = selected_forward-a2.forward_cm;
    const float right = lateral-a2.right_cm;
    const float distance = std::hypot(forward, right);
    if (distance < 1.0f) return rejected(ProjectionStatus::TooClose);
    // A2 selects a candidate but does not affect coordinate covariance.
    const double jf0 = selected_forward/d0, jr0 = (lateral+half)/d0;
    const double jf1 = selected_forward/d1, jr1 = (lateral-half)/d1;
    const double ff = jf0*jf0+jf1*jf1, fr = jf0*jr0+jf1*jr1, rr = jr0*jr0+jr1*jr1;
    const double det = ff*rr-fr*fr;
    if (det < 1e-6) return rejected(ProjectionStatus::Uncertain, residual);
    const double vf = 100*rr/det, vr = 100*ff/det, covariance = -100*fr/det;
    const float uf = forward/distance, ur = right/distance;
    const float distance_error = std::sqrt(std::max(0.0,
        uf*uf*vf + 2*uf*ur*covariance + ur*ur*vr));
    const float angle_error = std::sqrt(std::max(0.0,
        ur*ur*vf - 2*uf*ur*covariance + uf*uf*vr)) / distance * 57.2957795f;
    if (!std::isfinite(angle_error) || angle_error > 45.0f)
        return rejected(ProjectionStatus::Uncertain, residual);
    return {forward, right, distance,
            (float)(std::atan2(right, forward)*57.2957795),
            distance_error, angle_error, true, ProjectionStatus::Ok, (float)residual};
}

constexpr float kRearCorrectionLimitCm = 200.0f;

struct ConstrainedFit {
    PlanarPose pose;
    float ranges_cm[3] = {};
    float correction_cm[2] = {};
    float reflection_bias_cm[2] = {};
    float rms_cm = 0;
};

inline ConstrainedFit fitRearRanges(const Installation &s, const float ranges[3],
                                   unsigned mask, const float std_cm[2],
                                   const float *bias_std_cm = nullptr)
{
    ConstrainedFit result;
    const auto reject = [&](ProjectionStatus status) {
        result.pose.status = status;
        result.pose.max_residual_cm = std::max(std::fabs(result.correction_cm[0]),
                                             std::fabs(result.correction_cm[1]));
        return result;
    };
    if (!s.configured) return reject(ProjectionStatus::SetupRequired);
    const auto layout = anchorLayout(s);
    if (!layout.valid) return reject(ProjectionStatus::InvalidInstallation);
    if (layout.anchors[0].forward_cm > -1.0f)
        return reject(ProjectionStatus::Ambiguous);
    if ((mask & 7) != 7) return reject(ProjectionStatus::MissingRanges);
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(ranges[i]) || ranges[i] <= 0 || ranges[i] > 32767)
            return reject(ProjectionStatus::InvalidRange);
        result.ranges_cm[i] = ranges[i];
    }
    for (int i = 0; i < 2; ++i)
        if (!std::isfinite(std_cm[i]) || std_cm[i] <= 0 ||
            (bias_std_cm && (!std::isfinite(bias_std_cm[i]) || bias_std_cm[i] < 0)))
            return reject(ProjectionStatus::InvalidRange);
    const double height = s.tag_height_cm;
    if (ranges[2] < std::fabs(height)) return reject(ProjectionStatus::HeightMismatch);
    const double radius = std::sqrt(ranges[2]*double(ranges[2])-height*height);
    if (radius < 1) return reject(ProjectionStatus::TooClose);
    constexpr double pi = 3.14159265358979323846;
    const auto distance = [&](int anchor, double angle) {
        const auto &a = layout.anchors[anchor];
        const double f = radius*std::cos(angle)-a.forward_cm;
        const double r = radius*std::sin(angle)-a.right_cm;
        return std::sqrt(f*f+r*r+height*height);
    };
    const auto bias = [&](int i, double predicted) {
        const double scale = bias_std_cm ? bias_std_cm[i] : 0;
        const double variance = scale*scale;
        // Profile a nonnegative path excess with a zero-centred half-normal prior.
        return std::clamp((ranges[i]-predicted)*variance/
            (std_cm[i]*double(std_cm[i])+variance), 0.0, double(kRearCorrectionLimitCm));
    };
    const auto cost = [&](double angle) {
        double total = 0;
        for (int i = 0; i < 2; ++i) {
            const double predicted = distance(i, angle), excess = bias(i, predicted);
            const double residual = (predicted+excess-ranges[i])/std_cm[i];
            total += residual*residual;
            if (excess > 0) total += excess*excess/(bias_std_cm[i]*double(bias_std_cm[i]));
        }
        return total;
    };
    // Search the entire A2 circle, including the rear seam; never force a front fix.
    constexpr int steps = 360;
    constexpr double step = 2*pi/steps;
    struct Candidate { double angle, cost; };
    Candidate minima[8] = {};
    int count = 0;
    double previous = cost(-step), current = cost(0);
    for (int i = 0; i < steps; ++i) {
        const double next = cost((i+1)*step);
        if (current <= previous && current <= next &&
            (current < previous || current < next)) {
            if (count == 8) return reject(ProjectionStatus::NoConvergence);
            double lo = (i-1)*step, hi = (i+1)*step;
            constexpr double ratio = 0.6180339887498948482;
            double a = hi-ratio*(hi-lo), b = lo+ratio*(hi-lo);
            double ca = cost(a), cb = cost(b);
            for (int iteration = 0; iteration < 28; ++iteration) {
                if (ca < cb) {
                    hi = b; b = a; cb = ca;
                    a = hi-ratio*(hi-lo); ca = cost(a);
                } else {
                    lo = a; a = b; ca = cb;
                    b = lo+ratio*(hi-lo); cb = cost(b);
                }
            }
            const double angle = (lo+hi)*.5;
            minima[count++] = {angle, cost(angle)};
        }
        previous = current;
        current = next;
    }
    if (!count) return reject(ProjectionStatus::Uncertain);
    int best = 0;
    for (int i = 1; i < count; ++i)
        if (minima[i].cost < minima[best].cost) best = i;
    const auto selected = minima[best];
    for (int i = 0; i < 2; ++i) {
        result.ranges_cm[i] = distance(i, selected.angle);
        result.correction_cm[i] = result.ranges_cm[i]-ranges[i];
        result.reflection_bias_cm[i] = bias(i, result.ranges_cm[i]);
    }
    result.rms_cm = std::hypot(result.correction_cm[0], result.correction_cm[1])/
                    std::sqrt(2.0f);
    for (float correction : result.correction_cm)
        if (std::fabs(correction) > kRearCorrectionLimitCm)
            return reject(ProjectionStatus::RangeMismatch);
    for (int i = 0; i < count; ++i) {
        if (i != best && minima[i].cost <= selected.cost+9 &&
            std::fabs(std::remainder(minima[i].angle-selected.angle, 2*pi)) > 20*pi/180)
            return reject(ProjectionStatus::Ambiguous);
    }
    double information = 0, noise_cost = 0;
    for (int i = 0; i < 2; ++i) {
        const auto &a = layout.anchors[i];
        const double d = result.ranges_cm[i];
        if (d < 1) return reject(ProjectionStatus::Uncertain);
        const double derivative = radius*(a.forward_cm*std::sin(selected.angle)-
                                          a.right_cm*std::cos(selected.angle))/d;
        const double scale = bias_std_cm && result.reflection_bias_cm[i] > 0 ?
            bias_std_cm[i] : 0;
        information += derivative*derivative/(std_cm[i]*double(std_cm[i])+scale*scale);
        const double residual = (result.correction_cm[i]+result.reflection_bias_cm[i])/std_cm[i];
        noise_cost += residual*residual;
    }
    // Large residuals increase uncertainty instead of manufacturing a precise bearing.
    const double variance = information > 1e-9 ?
        std::max(1.0, noise_cost)/information : INFINITY;
    const float angle_error = std::sqrt(variance)*180/pi;
    result.pose.angle_error_deg = angle_error;
    // Kept at 45 deg to match holdUncertainAngle()'s re-engagement threshold
    // in uwb_ranging.h (changing one without the other opens a gap where a
    // pose is rejected but the hold-last-angle fallback never re-engages).
    // Smoothing noisy-but-accepted bearings is instead handled by scaling the
    // angle Kalman filter's measurement noise with angle_error_deg.
    if (!std::isfinite(angle_error) || angle_error > 45)
        return reject(ProjectionStatus::Uncertain);
    result.pose = {(float)(radius*std::cos(selected.angle)),
                   (float)(radius*std::sin(selected.angle)), ranges[2],
                   (float)(std::remainder(selected.angle, 2*pi)*180/pi),
                   10, angle_error, true, ProjectionStatus::Ok,
                   std::max(std::fabs(result.correction_cm[0]),
                            std::fabs(result.correction_cm[1]))};
    return result;
}

// Triangle-inequality tolerance, not calibrated sensor accuracy.
// Equal-confidence projection: 30 cm near, 45 cm at 4 m, capped at 100 cm.
constexpr float kMaxExcessCm = 30.0f;
constexpr float excessLimitCm(float mean_range_cm) {
    if (mean_range_cm <= 150) return kMaxExcessCm;
    if (mean_range_cm <= 400) return 30 + (mean_range_cm - 150) * (15.0f / 250);
    if (mean_range_cm < 1000) return 45 + (mean_range_cm - 400) * (55.0f / 600);
    return 100;
}
constexpr float kLateralGapCm = 80.0f;
constexpr float kLongitudinalGapCm = 0.0f;
// Baseline-frame origin for the legacy two-anchor simulator only.
constexpr float kAnchorForwardCm = 0.0f;
constexpr float kAnchorBaselineCm = 80.0f;
constexpr float kBaselineCm = kLateralGapCm;
constexpr float kDw3000RangeErrorCm = 10.0f;
constexpr float kAmbiguityErrorMultiplier = 3.0f;
// True where the two circle-intersection solutions have indistinguishable
// left/right offsets within the configured DW3000 range error.
inline bool ambiguityZone(float forward_cm, float right_cm,
                          float error_cm = kDw3000RangeErrorCm,
                          float multiplier = kAmbiguityErrorMultiplier) {
    (void)right_cm;
    return std::fabs(forward_cm-kAnchorForwardCm)<=multiplier*error_cm;
}
struct Ranges {
    float left, right;
    bool valid, corrected;
};
constexpr Ranges reconcile(float left, float right, float baseline,
                           unsigned mask) {
    if ((mask & 3) != 3 || !(left > 0 && left <= 32767) ||
        !(right > 0 && right <= 32767) || !(baseline > 0 && baseline <= 32767))
        return {left, right, false, false};
    const float difference = left > right ? left - right : right - left;
    const float deficit = baseline - (left + right);
    const float excess = difference - baseline;
    const float limit = excessLimitCm((left + right) * 0.5f);
    if (deficit > limit || excess > limit)
        return {left, right, false, false};
    if (deficit > 0) {
        left += deficit * 0.5f;
        right += deficit * 0.5f;
        return {left, right, true, true};
    }
    if (excess > 0) {
        const float half = excess * 0.5f;
        if (left > right) { left -= half; right += half; }
        else { left += half; right -= half; }
        return {left, right, true, true};
    }
    return {left, right, true, false};
}
struct PoseUncertainty { float distance_cm, angle_deg; bool complete; };
// Signed separation of the two mirrored candidates' absolute lateral
// offsets. A zero crossing means the path crossed the ambiguity strip even
// when no 100 ms sample landed inside it.
inline float branchBalance(float left_cm,float right_cm,
                           float lateral_gap_cm=kLateralGapCm){
    const auto p=reconcile(left_cm,right_cm,lateral_gap_cm,3);
    if(!p.valid)return NAN;
    const float along=(p.left*p.left+lateral_gap_cm*lateral_gap_cm-p.right*p.right)/(2*lateral_gap_cm);
    const float normal=std::sqrt(std::max(0.0f,p.left*p.left-along*along));
    return normal;
}
// Propagate the +/-10 cm error of both DW3000 ranges through the same
// two-circle geometry used for control. Each error corner is matched to the
// currently selected intersection, so the tolerance follows the geometry.
inline PoseUncertainty poseUncertainty(float left_cm, float right_cm,
                                       float selected_forward_cm,
                                       float selected_right_cm,
                                       float error_cm = kDw3000RangeErrorCm,
                                       float lateral_gap_cm = kLateralGapCm) {
    const float selected_distance=std::hypot(selected_forward_cm,selected_right_cm);
    const float selected_angle=std::atan2(selected_right_cm,selected_forward_cm);
    float max_distance_error=0,max_angle_error=0; int valid_corners=0;
    for(int il=-1;il<=1;il+=2)for(int ir=-1;ir<=1;ir+=2){
        const auto p=reconcile(left_cm+il*error_cm,right_cm+ir*error_cm,lateral_gap_cm,3);
        if(!p.valid)continue;
        const float along=(p.left*p.left+lateral_gap_cm*lateral_gap_cm-p.right*p.right)/(2*lateral_gap_cm);
        const float normal=std::sqrt(std::max(0.0f,p.left*p.left-along*along));
        float bf=0,br=0,bd=1e30f;
        for(int side=-1;side<=1;side+=2){
            const float f=kAnchorForwardCm+side*normal;
            const float r=-lateral_gap_cm*.5f+along,df=f-selected_forward_cm,dr=r-selected_right_cm;
            const float d=df*df+dr*dr;if(d<bd){bd=d;bf=f;br=r;}
        }
        max_distance_error=std::max(max_distance_error,std::fabs(std::hypot(bf,br)-selected_distance));
        float da=std::atan2(br,bf)-selected_angle;
        while(da>3.14159265f) da-=6.28318531f;
        while(da< -3.14159265f) da+=6.28318531f;
        max_angle_error=std::max(max_angle_error,std::fabs(da)*57.2957795f);++valid_corners;
    }
    return {std::clamp(max_distance_error,error_cm,2.0f*error_cm),
            std::clamp(max_angle_error,2.0f,45.0f),valid_corners==4};
}
}
