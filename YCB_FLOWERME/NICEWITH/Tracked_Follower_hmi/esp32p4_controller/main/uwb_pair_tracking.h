#pragma once
#include "uwb_geometry.h"
#include <cstdint>

namespace UwbGeometry {

constexpr int64_t kPairTrackingUs = kRangeReuseUs;

inline PlanarPose projectPair(const Installation &s, const float ranges[3],
                             unsigned mask, const PlanarPose &reference,
                             int64_t age_us)
{
    const auto rejected = [](ProjectionStatus status) {
        PlanarPose pose;
        pose.status = status;
        return pose;
    };
    if (!s.configured) return rejected(ProjectionStatus::SetupRequired);
    const auto layout = anchorLayout(s);
    if (!layout.valid) return rejected(ProjectionStatus::InvalidInstallation);
    mask &= 7;
    if (mask != 3 && mask != 5 && mask != 6)
        return rejected(ProjectionStatus::MissingRanges);
    if (!reference.valid || age_us < 0)
        return rejected(ProjectionStatus::HistoryRequired);
    if (age_us >= kPairTrackingUs)
        return rejected(ProjectionStatus::EstimateExpired);

    const int first = mask & 1 ? 0 : 1;
    const int second = mask & 4 ? 2 : 1;
    const auto &a = layout.anchors[first], &b = layout.anchors[second];
    const double d0 = ranges[first], d1 = ranges[second];
    if (!std::isfinite(d0) || !std::isfinite(d1) ||
        d0 <= 0 || d1 <= 0 || d0 > 32767 || d1 > 32767)
        return rejected(ProjectionStatus::InvalidRange);
    const double h0 = s.tag_height_cm;
    const double h1 = s.tag_height_cm;
    if (d0 < std::fabs(h0) || d1 < std::fabs(h1))
        return rejected(ProjectionStatus::HeightMismatch);
    const double df = b.forward_cm-a.forward_cm, dr = b.right_cm-a.right_cm;
    const double baseline = std::hypot(df, dr);
    const double radius0_squared = d0*d0-h0*h0, radius1_squared = d1*d1-h1*h1;
    const double along = (radius0_squared-radius1_squared+baseline*baseline)/(2*baseline);
    const double normal_squared = radius0_squared-along*along;
    if (normal_squared < -.01) return rejected(ProjectionStatus::RangeMismatch);
    const double normal = std::sqrt(std::max(0.0, normal_squared));
    const double uf = df/baseline, ur = dr/baseline;
    const double base_f = a.forward_cm+along*uf, base_r = a.right_cm+along*ur;
    const double f[2] = {base_f-normal*ur, base_f+normal*ur};
    const double r[2] = {base_r+normal*uf, base_r-normal*uf};
    const double displacement[2] = {
        std::hypot(f[0]-reference.forward_cm, r[0]-reference.right_cm),
        std::hypot(f[1]-reference.forward_cm, r[1]-reference.right_cm)
    };
    // Do not guess between mirror candidates, or follow a discontinuous RF jump.
    if (std::fabs(displacement[0]-displacement[1]) <= 20)
        return rejected(ProjectionStatus::Ambiguous);
    const int selected = displacement[0] < displacement[1] ? 0 : 1;
    if (displacement[selected] > 30+300*age_us*1e-6)
        return rejected(ProjectionStatus::RangeMismatch);
    const double forward = f[selected], right = r[selected];
    const double distance = std::hypot(forward, right);
    if (distance < 1) return rejected(ProjectionStatus::TooClose);
    const double jf0 = (forward-a.forward_cm)/d0, jr0 = (right-a.right_cm)/d0;
    const double jf1 = (forward-b.forward_cm)/d1, jr1 = (right-b.right_cm)/d1;
    const double ff = jf0*jf0+jf1*jf1, fr = jf0*jr0+jf1*jr1, rr = jr0*jr0+jr1*jr1;
    const double det = ff*rr-fr*fr;
    if (det < 1e-6) return rejected(ProjectionStatus::Uncertain);
    const double vf = 100*rr/det, vr = 100*ff/det, covariance = -100*fr/det;
    const double radial_f = forward/distance, radial_r = right/distance;
    const double distance_error = std::sqrt(std::max(0.0,
        radial_f*radial_f*vf+2*radial_f*radial_r*covariance+radial_r*radial_r*vr));
    const double angle_error = std::sqrt(std::max(0.0,
        radial_r*radial_r*vf-2*radial_f*radial_r*covariance+radial_f*radial_f*vr)) /
        distance*57.2957795;
    if (!std::isfinite(angle_error) || angle_error > 45)
        return rejected(ProjectionStatus::Uncertain);
    return {(float)forward, (float)right, (float)distance,
            (float)(std::atan2(right, forward)*57.2957795),
            (float)std::max(30.0, distance_error), (float)std::max(10.0, angle_error),
            true, ProjectionStatus::Estimated};
}

class PairTracking {
public:
    void reset() { *this = {}; }
    int64_t completeTimeUs() const { return complete_us_; }

    PlanarPose update(const Installation &s, const float ranges[3], unsigned mask,
                     int64_t sampled_us, int64_t now_us)
    {
        if (sampled_us <= 0 || now_us < sampled_us || now_us-sampled_us > kPairTrackingUs)
            return {};
        if ((mask & 7) == 7) {
            const auto pose = project(s, ranges, mask);
            if (pose.valid) {
                complete_pose_ = pose;
                complete_us_ = sampled_us;
            }
            return pose;
        }
        if (!complete_us_ || sampled_us < complete_us_) {
            PlanarPose pose;
            pose.status = ProjectionStatus::HistoryRequired;
            return pose;
        }
        return projectPair(s, ranges, mask, complete_pose_, now_us-complete_us_);
    }

    bool fresh(const PlanarPose &pose, int64_t sampled_us, int64_t now_us) const
    {
        return pose.valid && sampled_us > 0 && now_us >= sampled_us &&
            now_us-sampled_us <= kPairTrackingUs &&
            (pose.status != ProjectionStatus::Estimated ||
             (complete_us_ > 0 && now_us >= complete_us_ && now_us-complete_us_ < kPairTrackingUs));
    }

private:
    PlanarPose complete_pose_;
    int64_t complete_us_ = 0;
};

struct PairCommand {
    int left = 0, right = 0;
};

inline int pairCommandCeiling(int previous_left, int previous_right, int maximum)
{
    // Estimates may slow existing forward travel, never start or sustain a pivot.
    if (previous_left < 0 || previous_right < 0) return 0;
    return std::min(maximum/2, std::max(previous_left, previous_right));
}

inline PairCommand limitPairCommand(int left, int right, int ceiling, int64_t age_us)
{
    if (age_us < 0 || age_us >= kPairTrackingUs ||
        left < 0 || right < 0 || ceiling <= 0) return {};
    const int limit = (int)(ceiling*(kPairTrackingUs-age_us)/kPairTrackingUs);
    const int peak = std::max(left, right);
    if (peak <= limit) return {left, right};
    return {left*limit/peak, right*limit/peak};
}

} // namespace UwbGeometry
