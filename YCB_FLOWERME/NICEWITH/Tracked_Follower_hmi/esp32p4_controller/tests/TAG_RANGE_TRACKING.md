# Three-anchor TAG range tracking

- A0-A1, A0-A2 and A1-A2 are saved installation slant distances, not live ranges.
- A0/A1/A2 share the Sensor Settings A2 height. TAG relative height is the
  offset above that common plane (absolute TAG height = A2 height + offset).
  All three slant ranges use this same vertical separation; common anchor
  height alone does not change horizontal coordinates or bearing.
- TAG-A0/A1/A2 are unfiltered DS-TWR distances rounded to integer centimetres.
  Real-tag P4 fixes the A2 slant distance and fits A0/A1 against saved installation
  geometry over the full A2-centred horizontal circle. The reported TAG distance
  before filtering is the A2 slant range, not the projected horizontal
  distance. The final distance and bearing are pose-Kalman estimates used by
  UWB FOLLOW and the target display. A2/TAG height settings remain part of
  geometry checks.
- Each anchor independently retains its last valid sample. A missing or
  non-positive input is replaced by that anchor's prior sample only while its
  original measurement age is at most 300 ms. Repeated packets and other
  anchors' new measurements do not renew that age. Missing raw validity bits
  remain clear in ANCHORS/diagnostics even while the held values are used.
- Before an anchor has any valid sample, or after its cached sample exceeds
  300 ms, its working value is zero and the pose is invalid. No fabricated zero
  is treated as a measurement or passed to UWB FOLLOW. Session, installation
  and source resets clear the cache.

The three-anchor path rejects correction over 200 cm per rear anchor, competing
bearings and excessive uncertainty; substituting a recent sample cannot bypass
these checks.
`UWB_RANGE` reports `processing=POSE_KALMAN` and `pair_scale=1`; the historical
`kalman` fields carry the effective A0/A1/A2 inputs for parser compatibility.
The `held` flag and LCD `PREVIOUS RANGES USED` status identify any reused data.
The monitor preserves raw ANCHORS validity while plotting effective values
when the projected pose is valid.

## Per-anchor previous-value continuation

A0, A1 and A2 are independently reused through the 300 ms age boundary,
including the source measurement age and receiver queue delay. If all three
effective ranges are available and pass geometry checks, the position angle is
calculated from A0/A1 and the pre-filter distance comes from A2. A held or
repeated sample predicts the existing filter state without another measurement
update and cannot extend the oldest anchor's deadline. Missing one, two or all
three current packet values does not by itself
invalidate a pose when each has a recent cached sample. Cold-start channels
without history and expired channels invalidate the pose; FOLLOW requests a
normal zero-speed stop when no valid pose remains. These are data-age limits,
not guarantees of physical accuracy or stopping distance.

The USB two-range simulator retains its legacy planar model with the configured
baseline. Its behavior and manual command handling are unchanged.

## Ordered ranging class

`main/uwb_ranging.h` owns `UwbRanging::Estimator`, independent of ESP-IDF/LVGL:

1. Receive C6-decoded raw ranges, validity, measurement identity/age and v4 powers.
2. Substitute each missing anchor from its original, at-most-300ms history.
3. Select each anchor's recent minimum with matching RF evidence and weight
   the A0/A1 geometry fit.
4. Extract the bounded installation-constrained bearing and A2 slant distance.
5. Estimate distance and circular bearing using constant-velocity Kalman filters.

## Recent minimum sampling (application test)

P4 selects the minimum of each anchor's last five accepted positive RAW
measurements whose original measurement age is <=200 ms. This applies to
A0, A1 and A2 independently before installation-constrained fitting. The
A2 value held fixed by that fit is now the selected A2 minimum, not
necessarily the newest A2 input. RAW packets, ANCHORS and RAW captions
remain unchanged; `UWB_MIN policy=MIN5_200MS` records selected values,
eligible counts and ages before geometry correction.

Each entry carries its original RF quality, diagnostic-valid flag and
sample timestamp. Equal minima select the newest equal-valued sample.
Duplicate/reordered/equal-time samples do not append to the window, and
repeats do not renew ages. Five newer valid measurements evict an entry
even before 200 ms. Expired entries never participate in the minimum.
If no window entry remains, the existing per-anchor latest-RAW history
may still be reused through 300 ms, including its matching quality.
Beyond 300 ms the effective channel and pose become invalid as before.
Session/installation/source resets clear windows with raw history.

Pose freshness uses the oldest selected channel timestamp. Kalman
measurement updates require that timestamp to advance; a held minimum
or repeated packet cannot become a new filter measurement merely because
another longer RAW sample arrived. Existing geometry, CIR evidence and
200 cm correction/uncertainty gates remain active.

This is an operator-selected minimum-distance experiment, NOT direct CIR
time-of-arrival correction. A single low noise outlier can win the window,
and a receding person can be represented by an older shorter distance
for up to 200 ms (or the last missing-channel measurement through 300 ms).
All reflected samples can still have an excessive minimum. Different
anchors may select different instants; geometry can reject that mixture.
No claim of physical accuracy or safe moving-person tracking is made
without motor-disabled verification. `uwb_minimum.cpp` covers exact
200 ms boundaries, five-entry eviction, diagnostic matching, raw preservation,
duplicate/out-of-order rejection, fallback, expiry and resets.

COM5 application check after flashing observed 77 minimum diagnostics in
45 seconds, with no logged sample-count/age bound violation or runtime
crash. In 72 diagnostics at least one minimum was lower than the associated
current RAW input; 19 complete CIR records continued arriving. The pose
was still uncertain in 76 diagnostics (one initial incomplete input).
Example selected ranges were 635/632/352 cm with counts 4/5/5 and ages
24/24/102 ms. Minimum selection operated but did not resolve the persistent
physical ranging bias or establish a usable bearing.

Per-anchor `RX power - first-path power` <=6 dB is `DIRECT_LIKE`, >6..10 dB
is `MULTIPATH_POSSIBLE`, >10 dB is `REFLECTION_SUSPECTED`; absent/invalid
diagnostics are `UNKNOWN`. These are heuristic evidence labels, NOT confirmed
LOS/NLOS or calibrated error estimates. Earlier hardware observations did not
establish that delta predicts range error. Power evidence alone never rejects
a range or subtracts a fixed distance. It scales standard deviation by
1/2/3 respectively; UNKNOWN uses 2. A0/A1 fit weights use their individual
scales. The worst anchor scale applies to the distance filter, with at least
3 for corrected ranges. Fit angle uncertainty already includes RF weights
and residual inflation; it is not multiplied by the RF scale a second time.

## Installation-constrained correction

The former simultaneous 100 cm subtraction is removed. With A2 unchanged,
horizontal radius is `sqrt(A2^2 - TAG_relative_height^2)`. The solver searches
the whole circle in one-degree brackets, refines every local minimum, and
minimizes the RF-weighted positive-path objective described below.
The predicted slant distances at the selected accepted point become working A0/A1.
Signed correction may shorten or lengthen either channel independently.

The current objective models each rear measurement as
`raw = predicted_slant + bias + noise`, with `0 <= bias <= 200 cm`.
For each trial position, it analytically profiles bias as
`clamp((raw-predicted)*tau^2/(sigma^2+tau^2), 0, 200)`.
The objective sums `(predicted+bias-raw)^2/sigma^2 + bias^2/tau^2`.
When tau is zero, bias is disabled and only the ordinary squared noise
residual is used. This is a regularized positive-path model, not an
identifiable measurement of actual reflection delay.

RF labels choose heuristic bias prior scales tau of 0/30/60 cm for
DIRECT_LIKE/MULTIPATH_POSSIBLE/REFLECTION_SUSPECTED; UNKNOWN uses 30 cm.
The range noise sigma remains 10 cm times the RF scale. Positive measured
excess is therefore less costly than an equally short measured range.
Angle information uses variance `sigma^2+tau^2` where positive bias is
estimated; residual inflation uses remaining noise, not the bias penalty.
The prior scales are experimental and not calibrated from DW3000 power.
A2 remains fixed: A2 reflection error is not estimated by this solver.

Absolute correction must be <=200 cm on each rear channel. A competing minimum
more than 20 degrees away and within 9 normalized squared-error units rejects
the fix as ambiguous. Local angle uncertainty uses the range derivatives,
RF/bias variance and remaining-noise residual inflation; over
45 degrees or a singular derivative rejects the fix. Invalid A2 height,
missing/expired inputs and an origin closer than 1 cm are also rejected.
No prior heading or forced front hemisphere is used to make a fix pass.

The 200 cm bound is an operator-approved temporary limit, not a calibrated
accuracy claim. A2 bias cannot be inferred this way, and large rear errors can
still make bearing unknowable. Per-anchor bias calibration requires TAG
measurements at independently known positions. Keep motors off until front,
side and rear results are physically checked.

Sensor R (cfg16, cm) and Q (cfg17, cm/s^2) now tune the final distance filter.
Angle noise comes from geometry (minimum 2 degrees) with the same quality
scale; angular acceleration noise is pi rad/s^2. Filters update once per
new complete measurement; recent mixed data may seed an initial filter, but
subsequent held/repeated frames only predict. Invalid geometry or expired
data resets the filters. Session, installation and source changes reset all
history. Filtered prediction does not bypass the 300ms dead-man checks.

When a complete fit is rejected as `Uncertain` with angle sigma above 45° and
the current A2-to-TAG slant range is at least 300cm, the controller may use
the last valid angle for at most one second from the first qualifying sample.
The displayed state is `이전각 유지`; the fallback does not refresh the valid
measurement timer, and the pose becomes invalid when the hold expires.

The sensor settings include a UWB follow-angle width. It defaults to 120°
(±60°), uses the same 10°–360° range as the LiDAR detection-sector width, and
the controller uses half of the configured width as its follow-angle limit.

Raw ANCHORS and per-anchor captions remain measurements; POSE, UWB target
distance/angle, BRIDGE association and motor control use final filter outputs.
`UWB_FILTER` logs RF labels, diagnostic validity, correction/prediction,
extracted versus filtered distance/bearing, signed A0/A1 corrections,
fit RMS, angular standard deviation, positive-path bias estimates, model name
and the 200 cm limit. Rejected fits report proposed corrections but
do not apply them; working distances remain the original recent inputs.

`tests/uwb_ranging.cpp` tests all missing-channel combinations, cold start,
session/installation resets, exact expiry, correction without accumulation,
invalid geometry, quality thresholds, v3 UNKNOWN handling and angular seams.
`tests/uwb_constrained_fit.cpp` tests full-circle exact recovery, relative
height, off-centre installation, RF weights, correction-limit boundaries,
ambiguity, invalid inputs and the observed impossible pair.
It also tests nonnegative bias, zero-bias equivalence, asymmetric weighting,
exact full-circle recovery with the bias model, and rejection of the
632/477/360 cm observation when bearing remains indeterminate.

Following translates forward only. Startup alignment enters at 25 degrees,
and a target at or behind +/-90 degrees re-enters alignment at any distance.
Alignment exits within 10 degrees or on a forward zero crossing. Crossing
the +/-180-degree rear seam does not release the pivot. Near-target alignment
retains its 25/10-degree thresholds and one-second cooldown. Distance and
LiDAR safety stops remain active.

`uwb_projection.cpp` tests A2-relative layout, all quadrants, mirrored A0/A1
readings distinguished by A2, height correction and invalid inputs.
`follow_direction.cpp` tests alignment, rear re-entry and both rear seams.
`uwb_kalman.cpp` covers circular bearing filtering.
`range_history.cpp` covers per-anchor substitution, the exact 300 ms boundary,
expired/cold-start values and out-of-order samples. `uwb_pair_tracking.cpp`
continues to test the standalone two-anchor helper, which is not the real-tag
missing-range policy.

See [REMOTE_AND_RANGE.md](REMOTE_AND_RANGE.md) for configuration and limits.

## Wireless CIR and experimental geometry weighting

TAG sends its existing RESULT CIR snapshot through a separate CIR v1 packet
family; it does not enlarge or replace EZRT range/button packets.
The shared `cir_protocol.h` fixes 128 samples in eight 16-sample chunks,
each 134 bytes with CRC16, session/capture IDs, anchor, exchange sequence,
first-path/window/peak metadata and the associated RAW range.
C6 validates chunks and wraps source MAC/RSSI into a 141-byte hosted message
on ID `CIR_HOST_RX`, independent of the range and calibration IDs.
Embedded C6 revision 7 enables the route.

P4 queues up to 16 chunks without blocking the hosted callback and processes
at most four per robot loop. A bounded single-capture assembler accepts
reordering and identical duplicates, rejects conflicting metadata/data,
and discards incomplete captures after two seconds from the first chunk.
Completed/rejected capture IDs cannot be restarted within the same source
and session. Competing sources cannot merge samples. Queue overflow,
invalid frames, conflicts and expiry are logged. No zero filling is used.

Complete signed-18-bit complex samples are analyzed on P4. The first 24
window magnitudes give a median noise proxy. Three adjacent magnitudes
above six times that proxy, beginning at sample 24 and ending before
the reported first-path region, produce an experimental early-path
candidate. A usable snapshot needs positive noise and peak/noise >6,
with at least 32 samples before the reported first path.
`CIR` logs capture identity, RAW distance, noise/peak/first-path positions,
candidate, usability and SPI duration. This is not a calibrated LOS test.

For the operator-approved application test, usable early-path evidence
conservatively raises that channel's RF quality label to
REFLECTION_SUSPECTED, enabling the existing positive-path geometric bias
prior (tau=60cm, sigma=30cm) rather than subtracting a CIR peak delay.
Only the active range source MAC and matching TAG boot session may influence
the estimator. Evidence expires three seconds after complete receipt;
expiry/session mismatch restores ordinary per-frame power-based policy.
`UWB_FILTER cir=0xNN` identifies channels influenced by CIR evidence.
Neither absent candidates nor absent CIR packets establish a direct path.
No cumulative bias or replacement of RAW history occurs.

This is CIR-informed installation-geometry automatic correction, NOT
CIR time-of-arrival correction. RESULT did not supply the RESPONSE timestamp
in the DS-TWR equation, and cannot justify converting peak offsets to
distance. A2 stays fixed, all existing correction/ambiguity/uncertainty
and 300ms measurement freshness gates remain active. Uncertain fits
remain invalid even with CIR evidence. Motor commands are not enabled
by successful CIR reception.

Native tests `cir_transport.cpp` and `cir_protocol.c` cover wire CRC and
validation in C/C++, chunk order/duplicates/conflicts, metadata/source/session
isolation, exact timeout, replay handling, signed samples, analysis and
quality evidence expiry. `uwb_ranging.cpp` tests active CIR quality weighting,
expiry and session isolation in the real ranging pipeline.

Deployment verification: P4 COM5 and onboard C6 revision 7 OTA completed,
then TAG COM14 was updated. In a 75-second dual-port capture, P4 assembled
36 complete CIR snapshots (12 per anchor), with no CIR rejection, queue
overflow, TAG CIR error or crash observed. There were 143 periodic ranging
diagnostics; 141 showed uncertain geometry and two incomplete inputs.
No early-path candidates were detected in those 36 captures, so CIR did
not alter the geometry weights (`cir=0`) and no correction was accepted.
This verifies transport/analysis, not resolution of the physical range bias.
Synthetic regression tests verify the conditional weighting and expiry.

Physical acceptance requires saved measured dimensions and front/side/rear
LCD checks with motors disabled before actual following tests. Interrupt each
anchor independently and confirm its raw validity bit clears while
`PREVIOUS RANGES USED` remains active only through the 300 ms sample-age limit;
then verify the pose becomes invalid and UWB FOLLOW stops if that anchor does
not recover.
