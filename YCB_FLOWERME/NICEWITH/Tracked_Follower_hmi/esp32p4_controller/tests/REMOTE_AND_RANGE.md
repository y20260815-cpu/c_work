# Remote steering and intermittent ranging

- Direction bits: forward 1, reverse 2, left 4, right 8. Forward/reverse plus left/right keeps both wheels in the travel direction; the inner wheel uses 0% of the outer wheel command. Left/right means nose yaw, including reverse.
- Steering changes during the same travel direction do not rearm startup. Startup scales both wheel targets together to preserve steering. STM32 configured manual acceleration/deceleration shapes the output.
- Opposing buttons stop. Direction release stops; releasing only steering returns to straight travel. Repeated packets do not retrigger toggles or startup.
- Remote packet loss beyond 300 ms stops manual remote motion and requires direction release to rearm. Anchor loss alone does not stop manual operation while remote packets continue.
- Invalid or zero distances are excluded. Real-tag processing reuses each missing anchor's last raw value for at most 300 ms, rejects invalid geometry, and filters the extracted A2 distance and A0/A1 bearing; see [TAG_RANGE_TRACKING.md](TAG_RANGE_TRACKING.md). The USB two-range simulator retains its existing previous-pair continuation.
- Tag ranges are no longer cleared to zero at every ranging cycle; response mask and 300 ms per-anchor freshness gate validity.

## EZRT v3 measurement freshness (prior rollout)

The v3 rollout added a 32-byte packet with the v2 prefix plus measurement
sequence, oldest successful sample age and per-boot Tag session ID. P4 still
decodes v1/v2. The C6 relay validates v3 CRC/version/mask/keys and forwards all
32 bytes; embedded relay image version 5 triggers one-time startup OTA.
Range and bearing filters update only for a new v3 measurement, not periodic
or button retransmissions. Acquisition time includes reported age and P4
queue delay; repeats cannot renew pose/range/FOLLOW freshness. Session changes
reset filter state. Button packet sequence, key handling, link-loss stopping,
100 ms TDMA, 30 cm fit rejection and STM32 motor ramps are unchanged.
That stage added no motion extrapolation or faster control loop. The current
v4 ranging pipeline below supersedes its filter policy, preserves v3 decoding,
and uses embedded relay image version 6.
Focused tests: tag_remote_protocol, tag_range_snapshot, measurement_clock.

## Anchor installation measurement (staged rollout)

Sensor row 10 opens the three-baseline measurement dialog. MEASURE ALL stops
following/manual commands and waits 500 ms after commanding stop before
sending a request. Motor-controller power, CAN reception and RPM feedback
are not prerequisites; this permits bench measurement without a motor controller.
The operator must keep the vehicle still; a stop command does not prove rest.
No completed result within 20 seconds produces an explicit error. Motor
commands are clamped to zero while measurement is pending; normal FOLLOW
does not automatically resume.

The measurement dialog is created only on first opening, using unthemed plain
clickable objects rather than default-theme buttons. Eager dialog creation
caused the first LVGL render to stall before the display flush on this board.
One-shot LCD_DIAG boot logs distinguish render start, flush and UI update.
After this fix, flush/UI completion and physical main/dialog display were
verified; this does not validate full-system automatic measurement.

P4 sends a CRC-protected 30-byte EZAC v1 request via hosted ID 0x455A4354;
C6 broadcasts it on ESP-NOW channel 1. Updated Tag firmware bridges it to the
anchor measurement protocol and returns the same request ID. C6 forwards
results via hosted ID 0x455A4352. Old Tag/Anchor firmware cannot complete
measurement; this P4/C6 rollout alone does not enable physical auto-ranging.
Tag DS-TWR firmware and all three Anchors have been deployed (A1 COM12,
A0 COM13, A2 COM20). P4 COM5 receives all three ranges. After removing the
CAN prerequisite, the user confirmed that MEASURE ALL displays distances
and sample counts with the motor controller disconnected, including
A0-A1 = 92 cm, n=12. Full distance/spread accuracy against tape measurements
and explicit APPLY/SAVE persistence remain to be verified.

Each result contains A0-A1/A0-A2/A1-A2 distances in cm, sample counts and
max-minus-min spreads. APPLY requires all three valid bits, 8..12 samples
per pair, spread <=10 cm, and distances within existing setting limits.
APPLY / REVIEW remains clickable for rejected or missing results so it can
explain why applying is blocked, rather than silently ignoring a touch.
Result text preserves all three distances/counts/spreads and identifies the
first failing sample-count, spread or distance gate. Twelve samples alone do
not make a result valid. Geometry rejection displays the staged A2 height.
LCD pair labels use A0-A1, A0-A2 and A1-A2 rather than 01, 02 and 12.
Setting-name canvases reserve the full rendered width of both menu pages.
Names wider than the 320-pixel name column are proportionally scaled and
vertically centered so the complete text stays clear of the value box;
short names retain their original size. No setting names are abbreviated.
Measurement status, rejection reasons and geometry errors are Korean in dark text,
rendered with the existing Hangul canvas renderer rather than Montserrat
(which lacks Korean glyphs). The status canvas is allocated lazily in PSRAM
with the dialog; ASCII button captions and validation limits are unchanged.
After a successful NVS commit, Sensor/Control SAVE shows a lightweight
dark-text Korean confirmation for two seconds, then returns to the main screen.
NVS failures still leave settings open with an error. Removing the popup
alone did not solve SAVE freezes: the full measure/apply/save reproduction
showed successful NVS commit followed by render start without completion:
LVGL's fixed 64 KiB pool had only 3276 bytes free, largest block 2844 bytes.
LVGL 9 now uses C-library malloc/realloc/free, backed by the ESP-IDF heap and
configured PSRAM allocation, instead of that exhausted fixed pool. The old
LVGL 8 custom-memory options in sdkconfig.defaults did not select this
LVGL 9 allocator. SweeperUI logs save stages, available heap and first
post-save render/flush stages.
Physical measure/apply/save retest with the new allocator confirmed popup
closure, main-screen updates and menu touch/re-entry. New Korean measurement
strings require regenerating the existing Malgun glyph table with
`python tools\generate_malgun_kssm32.py`; absent syllables render as blanks.
Serial ANCHORCAL includes mask, error, counts and spreads; AnchorUI logs
apply rejection or successful staging. Validation limits are unchanged.
The existing A2/TAG height inputs remain manual. APPLY validates the front-A2
installation against the staged height, stages the three measured distances,
then requires the normal Sensor SAVE to persist NVS. Cancel/failure never
replaces active installation dimensions. Compare first measurements to a
physical tape measurement; RF multipath is not removed by this workflow.

Shared wire definitions are in `..\..\shared\anchor_calibration_protocol.h`.
Run `tests\anchor_calibration.cpp` with assertions enabled to validate packing,
CRC, result gates and the DS-TWR interval formula. C6 embedded relay image
revision 4 adds calibration request/result forwarding while preserving EZRT
telemetry and FOLLOW status.

## LCD daylight skin

The firmware dashboard, Sensor/Control settings, anchor measurement dialog,
save confirmation and cleaner settings use white or pale backgrounds with
dark text. Forward/reverse cards use pale blue, left/right cards pale
lavender, and their captions/icons are black. Pressed borders remain visible.
Follow/cleaner toggles use light gray while off and pastel green while on.
E-stop uses pale red with dark text and a red outline; warning/status accents
use darker red, amber, green and blue for contrast on the light radar.
Static Hangul canvases and dynamically refreshed text use the same palette.
This changes presentation only: touch actions, motor interlocks, geometry
validation and saved installation values are unchanged.

## Read-only live monitor

Open [tools/uwb_monitor.html](../tools/uwb_monitor.html) in desktop Chrome/Edge.
Close other COM5 monitors before connecting at 115200 baud. The monitor never
opens a writer or sends configuration/motion commands. Serial opening can reset
some boards; disable motor power before connecting. Web Serial requires a
supported browser and secure context (localhost if local-file access is blocked).

The monitor plots ANCHORS input and UWB_RANGE processing inputs for A0/A1/A2,
records missing anchors, stale data, projection failures and held/invalid poses,
and shows received ANCHORCFG dimensions. POSE distance is converted from mm to
cm. Current RAW input is the unfiltered DS-TWR distance; older firmware
ANCHORS/UWB_RANGE input includes Tag median/EMA filtering, not DW3000 raw
ranging. Full range diagnostics are on the P4 console; a UART stream without
UWB_RANGE cannot supply A2 Kalman/residual data and is labelled accordingly.

CSV export preserves separate timestamped telemetry events without filling
missing columns from stale snapshots. Raw log export and existing log import
are supported. Imported time is approximate: boot-log timestamps and 10 Hz
POSE ordering are used, with reboot segments kept monotonic. Live time is host
receive elapsed time, not DW3000 sampling time. Error counts are received event
counts, not distinct physical faults. Recording is memory-only, bounded to
100,000 lines/events and 20 MiB; reaching the limit stops collection explicitly.
Save before clearing/reconnecting or closing the page.

Run `node tests/uwb_monitor.cjs` for parser, streaming chunk, units and CSV tests.

## ESP-NOW four-anchor protocol

The tag sends EZRT v2 (24 bytes, packed little-endian). C6 accepts both v1
(20 bytes) and v2, prepends source MAC[6] and signed RSSI[1], and forwards
exactly 27 or 31 bytes under hosted message ID `0x455A5258`. P4 validates
length, magic, version, CRC and masks before normalizing either version.
The layouts and decoder are in `main/espnow/tag_remote_protocol.h`.

| v2 offset | Field | Bytes |
|---|---|---|
| 0 | magic = 0x455A5254 | 4 |
| 4 | sequence | 2 |
| 6 | signed distance_cm[4], A0/A1/A2/A3, cm | 8 |
| 14 | adc0_raw | 2 |
| 16 | adc1_raw | 2 |
| 18 | crc16 | 2 |
| 20 | version = 2 | 1 |
| 21 | tag_id | 1 |
| 22 | valid_mask, bits 0..3 = A0..A3 | 1 |
| 23 | key_state, bits 0..5 unchanged | 1 |

CRC is CRC16-CCITT (polynomial 0x1021, initial 0xFFFF), over the entire
packet with both CRC bytes zero. A3 is currently reserved: value 0, bit3
clear. A0/A1/A2 success is mask 0x07. Missing anchors may retain their
previous distances; only set validity bits authorize use. V1 decodes with
A2/A3 zero and invalid. P4 clears all raw-anchor validity after 300 ms
without a new tag packet, and clears raw state on simulation source changes.

P4 publishes `ANCHORS,version,A0,A1,A2,A3,mask,age_ms` twice per second on
UART and the USB log. Example: `ANCHORS,2,620,396,623,0,7,30`.
These are raw received tag values, not the P4-filtered control distances.
The LiDAR panel shows `A2: <distance> cm` above the vehicle, near the upper
3 m ring (panel centre x=256, ring top y=90). It uses the raw A2 range,
independent of A0/A1 geometry. Missing, non-positive or over-300 ms-old
A2 data displays `A2: -- cm` in amber instead of a stale distance.
The existing STATUS/POSE formats stay unchanged. Real tag control now uses
the calibrated A0/A1/A2 horizontal projection described below; A3 remains reserved.
The A0 UWB report/UART format and 9-byte FOLLOW status packet also stay
unchanged.

Deployment: build C6 with `tools/build_c6_relay.ps1`, which updates
`main/espnow/c6_espnow_relay.bin`, then build/flash P4. Its relay image
revision 6 triggers the existing one-time onboard C6 OTA. The relay and P4
accept v1/v2/v3 and v4; old C6 firmware cannot relay v4. Confirm OTA completion and
fresh ANCHORS output before relying on tag data.

### EZRT v4 diagnostics transport

V4 keeps the v3 32-byte prefix, changes version to 4, and appends
`diagnostic_mask` (byte 32), three signed int16 first-path powers (bytes 33..38),
then three signed int16 total RX powers (bytes 39..44), all in 0.01 dBm units.
The packet is 45 bytes, and the C6 MAC/RSSI relay envelope is 52 bytes.
CRC covers the whole packet with bytes 18/19 zeroed. Diagnostic bits must be
a subset of current valid anchor bits; A3 stays zero/reserved.
Each diagnostic belongs to the same completed exchange as its distance.
TAG requires valid RESPONSE and RESULT diagnostics and sends the frame with
the larger total-minus-first-path power; otherwise the diagnostic bit is clear.
Missing anchors do not inherit diagnostic validity from an older cycle.
P4 retains diagnostics together with each reused range, never independently
refreshing their age. Legacy packets produce explicit UNKNOWN RF quality.

Build/deploy P4 and C6 before flashing the v4 TAG. The normal P4 C6 update
marker is revision 6; do not erase NVS. A standalone C6 flash does not update
that P4 marker. No anchor firmware change is required.

`tests/tag_remote_protocol.cpp` covers v1/v2 decoding, A3 reservation and
future validity, CRC corruption, unsupported versions, wrong lengths and
mask bounds.

## Current installation-constrained correction

P4 now selects each anchor's minimum from its last five accepted RAW
measurements aged at most 200 ms before the geometry correction.
`UWB_MIN` logs selected values/counts/ages. RAW telemetry is preserved,
with the existing latest-RAW fallback through 300 ms when the shorter
window expires. This minimum experiment is not CIR timestamp correction
and can lag a receding target or select a short noise outlier.

CIR v1 snapshot transport now routes TAG -> C6 -> P4 on a separate diagnostic
message ID. P4 analyzes complete snapshots and uses recent same-source,
same-session early-path evidence to conservatively weight the existing
geometric correction. See [TAG_RANGE_TRACKING.md](TAG_RANGE_TRACKING.md)
for packet bounds, expiry, logs and the distinction from CIR timing correction.

Real-tag processing now holds A2 slant range fixed and finds the
RF-weighted closest A0/A1 distances allowed by the saved installation.
The objective now profiles a nonnegative reflection-path bias for each
rear anchor, regularized by its RF quality, instead of treating long and
short deviations symmetrically. A2 is held fixed and its bias is not estimated.
Each rear correction is limited to 200 cm; ambiguous or uncertain bearings
are rejected, not forced into the front hemisphere. Original RAW history
and telemetry are preserved. This replaces the fixed 100 cm subtraction
and pair-intersection policy described in the historical section below.
See [TAG_RANGE_TRACKING.md](TAG_RANGE_TRACKING.md) for the objective,
uncertainty gates, tests and physical acceptance procedure.
TAG v4 already carries the necessary raw ranges and RF diagnostics; this
change requires only P4 firmware, not a new TAG/Anchor wire protocol.

## Calibrated three-anchor projection (prior rollout)

Long-press the LiDAR panel to open Sensor Settings. The following entries
use centimetres, adjust in 1 cm steps and persist in NVS on Save:

| Sensor row | NVS key | Range | Initial editable value |
|---|---|---|---|
| 11 A0-A1 distance | cfg27 | 30..200 | 80 |
| 12 A0-A2 straight-line distance | cfg28 | 10..300 | 100 |
| 13 A1-A2 straight-line distance | cfg29 | 10..300 | 100 |
| 14 A2 height | cfg30 | 10..200 | 50 |
| 15 TAG relative height | cfg31 | -200..200 | 0 |
| 16 A0/A1 height (read-only, same as A2) | none | follows cfg30 | 50 |

These are not measured factory calibration values. Enter the actual installation
dimensions and save the Sensor page before UWB following can run. NVS marker
`uwb_geom_v=1` records explicit confirmation; Control-page Save does not enable
an unconfigured installation. Missing/invalid geometry keys disable UWB control.
Cancel leaves the active geometry and NVS unchanged. Factory Reset stages the
displayed defaults, and requires Save to activate them. Impossible geometry and
NVS write failures keep the menu open with an error. Opening Sensor Settings
issues STOP; no automatic follow-start is issued by changing or saving settings.

Real three-anchor output/control coordinates use A2 as the horizontal origin,
forward positive and right positive. The intersection equations retain the A0-A1
baseline frame internally. With installation distances D02/D12 and A2 height H,
first compute the A2 offset in that internal baseline frame:

```
A2.right   = (D02^2 - D12^2) / (2*B)
A2.forward = +sqrt(D02^2 - (A2.right+B/2)^2)
A2.height  = H
TAG.height = H + TAG_H
```

The public/display layout is A0=(-A2.forward,-B/2-A2.right,H),
A1=(-A2.forward,+B/2-A2.right,H), A2=(0,0,H). All three anchors share
the configured A2 height. TAG_H is the signed offset from this anchor plane:
positive means above it and zero means in the same plane. Solved TAG coordinates are
translated by subtracting the internal A2 horizontal offset before computing
distance, bearing and their covariance-derived uncertainties. Thus POSE,
UWB following/alignment and radar TAG markers all use A2 as the horizontal
origin, not the old baseline midpoint. Position/bearing use the horizontal
projection; reported/following distance remains the A2 slant range.
Vertical separation is TAG_H for every anchor, so changing only the common
anchor height does not change horizontal geometry, range prediction or bearing.
The schematic front/nose center is fixed at A2. Anchor markers use the saved
installation, the shared anchorLayout helper and the radar's 225px/500cm
scale, not arbitrary chassis-width offsets. The separate legacy two-range
USB simulator and LiDAR sensor-relative measurements retain their old frame.
All three UWB sensor markers use yellow filled circles with dark borders
and labels; the existing 9-by-9-pixel marker bounds are unchanged.

The positive root fixes the physically front-mounted A2 ahead of A0/A1.
Changing rear/front mounting cannot be inferred from the three distances:
this firmware uses front mounting explicitly. A2 remains the horizontal
control origin; saved distance/height values are not changed by the update.
The square-root argument must be
at least 1 cm^2; A2 on the baseline is degenerate for front/rear
selection and cannot be saved. All entered distances are sensor-centre to
sensor-centre distances; since all anchors share a plane, the inter-anchor
distances are also horizontal distances. A2 height sets the common anchor
plane height, and TAG relative height is measured from that plane, not ground.
TAG height is a fixed operating assumption: change it when the carried tag
height relative to the anchors changes. Existing cfg30/cfg31 values are retained
and interpreted with this common-plane model; review and save actual dimensions.

TAG forwards integer-centimetre DS-TWR results without median/EMA.
P4 applies missing-range and RF/geometry policy before extracting pose, then
filters distance/bearing with `UwbRanging::Estimator`; no 90% pair scaling is used.
Stored R/Q values now tune the final distance Kalman stage.
`UWB_RANGE` appends `processing=POSE_KALMAN` and `pair_scale=1`. Its historical
`kalman` fields carry effective per-anchor inputs for compatibility with older parsers.
See [TAG_RANGE_TRACKING.md](TAG_RANGE_TRACKING.md) for the ordered pipeline,
RF evidence thresholds and filter reset/prediction policy.
The USB two-range simulator retains its existing processing.
A0/A1 alone determine two exact horizontal intersections at the
configured TAG height, using double-precision arithmetic:
`right=(d0^2-d1^2)/(2*B)` and
`forward=+/-sqrt(d0^2-TAG_H^2-(right+B/2)^2)`.
A2 only chooses the candidate with smaller absolute predicted A2 range error;
it never pulls the A0/A1 intersection toward itself. The chosen intersection
is translated to A2 for bearing/position. The pre-filter distance is
the raw A2 slant range; the vertical coordinate is therefore part of that
distance. If current A2 is missing, its last valid sample is reused within the
same per-anchor 300 ms limit as A0/A1.
The A0/A1-only Jacobian uncertainty still gates validity; the final filtered
pose is used by UWB following, BRIDGE association and the LCD target marker.

Non-collinear A0/A1/A2 at a fixed known tag height resolve the two-anchor
front/rear symmetry. Real telemetry has no front-only assumption, +/-30 cm
baseline shadow strip, distance-growth hemisphere flip, or forward motion probe.
Sensor row 10 now displays read-only three-anchor direction identification.
The old cfg26/NVS value and GEOM field are retained only for USB two-range
simulator compatibility; they do not affect real three-anchor projection.
Noise, poor anchor spacing and wrong dimensions/heights can still cause genuine
uncertainty or inconsistent measurements; three anchors do not eliminate RF
occlusion, multipath or all geometric ill-conditioning.

Follow translation is still forward-only, not reverse following. Startup
alignment enters at 25 degrees and exits at 10 degrees. After startup, a target
at or behind +/-90 degrees re-enters pivot alignment at any distance, even
during the near-target cooldown; it stays in alignment until facing the target.
Near-target 25/10 degree alignment and its one-second cooldown are retained.
The pivot direction is latched during alignment: +/-180 degree seam crossings
do not count as a forward zero crossing or permit translation toward the rear.
Existing stop distance, maximum distance, LiDAR stop and BRIDGE pivot restriction
still apply.

Complete-fix candidates are rejected for missing effective ranges, invalid configuration,
singular A0/A1 Jacobian, impossible A0/A1 intersection, chosen A2 residual above 30 cm,
front/rear absolute residual difference at most 10 cm, or bearing uncertainty over 45 degrees
(10 cm independent range-noise assumption). Each missing anchor uses only its own
last valid sample, and only while that sample's original age is at most 300 ms.
Other anchors' updates and duplicate v3 packets do not extend the held sample.
Without history, or after expiry, the working value is zero but invalid and UWB
FOLLOW cannot use the pose. Existing link-loss and FOLLOW stop handling remain
active. Saved geometry/session changes clear the range history.
Remote manual buttons and pure LiDAR follow remain independent of UWB geometry.
When any anchor is substituted, the LCD reports `PREVIOUS RANGES USED`; raw
ANCHORS validity bits remain clear for missing inputs. The pose remains usable
only while all effective samples pass the age and geometry checks.

Real-tag projection does not use the legacy two-circle rejection or its
`target_range_pair_error` flag. Installation uses B/D02/D12 and heights; live
angle uses A0/A1 and TAG height. Any slant range below its required
vertical separation is rejected. A negative A0/A1 forward-square is rejected
(only 0.01 cm^2 numeric roundoff is allowed at tangency, not sensor tolerance).
The A2 candidate test retains the 30 cm residual gate. The new 10 cm candidate
separation margin uses the existing range-noise assumption, not calibration spread.
Receiving mask 0x07 alone never guarantees a geometrically consistent position;
an effective mask of 0x07 may include per-anchor held samples.
LCD projection states distinguish setup required, invalid installation, invalid
range, height mismatch, three-anchor range mismatch, fit failure, ambiguity
and uncertainty; missing anchors and timeout have separate messages. UWB_RANGE
logs include all three RAW inputs and projection reason. The residual
now means chosen A2 absolute distance error; A0/A1 impossibility has residual 0.

Regression readings B=80,D02=100,D12=100,H=50,TAG_H=0 and ranges 235/279/144 cm
were previously accepted by moving the position in a least-squares fit.
The pair-only solver rejects them because the exact intersection misses A2
by over 30 cm. Tests verify A2 perturbations within the gate leave coordinates,
distance, angle and coordinate uncertainty unchanged, mirror selection,
ambiguity, 30 cm threshold and rejection without correction of excessive A0/A1
differences, including screenshot inputs.

`ANCHORCFG,B,D02,D12,H,TAG_H,configured` is published when saved geometry changes
and in the CFG? reply. ANCHORS remains the raw received slant-distance report;
POSE contains the filtered A2 slant distance and A0/A1-derived bearing. USB two-range
simulator input retains its legacy planar model with the configured baseline;
it cannot exercise the new A2/height path. Validate real following with
three-anchor measurements, not just the simulator.

`tests/uwb_projection.cpp` verifies forward/rear and left/right targets,
multiple relative heights, off-centre A2, 30/200 cm baseline and 10/200 cm A2
height limits, noisy ranges, missing anchors, bad inputs and invalid geometry.
`tests/range_history.cpp` verifies per-anchor reuse, cold start, expiry and
out-of-order samples.

The prior real-tag correction compared each rear range with its A2-based triangle
upper bound: A0 <= A2 + D02 and A1 <= A2 + D12. If either range exceeds
its bound, subtract exactly 100 cm from both A0 and A1 once for that calculation.
A2 is unchanged and remains the control distance. Apply this after the 300 ms
per-anchor history substitution, without modifying raw telemetry or stored
history, so missing/repeated readings cannot accumulate subtractions.
Do not correct short ranges, clamp negative results, or repeat the subtraction
until geometry fits. Existing invalid-range and projection checks still reject
impossible corrected values. `UWB_RANGE` logs each corrected new measurement;
`tests/range_history.cpp` covers the threshold, either-anchor trigger, one-shot
subtraction, held-history reuse and rejection after correction.

Physical acceptance: enter and Save measured dimensions, reboot and verify
ANCHORCFG persists; check front/rear and left/right on the LCD with motors
disabled, then interrupt each anchor independently. Confirm raw validity stays
clear while `PREVIOUS RANGES USED` is shown, then verify the pose becomes
invalid and UWB FOLLOW stops when the reused sample reaches 300 ms. Verify
cold-start channels and ambiguous geometry do not permit UWB following before
physical driving.

Validation: tests/remote_drive.cpp covers all four travel/steer combinations, pivots, conflicting keys, release, startup ratios and grace timeout boundaries. tests/follow_direction.cpp covers startup, rear re-entry at cruising distance, both rear seams, forward crossing and near-target cooldown. tests/uwb_projection.cpp also covers identical A0/A1 mirror readings separated by A2, a 360-degree sweep and crossing the old shadow strip. Physical driving remains to be tested with actual saved installation dimensions.

## Touch steering

The BSP forwards all GT911 contacts (up to configured five) each LVGL read, including release/error frames. Menu input retains the normal single pointer path. Manual button contacts are aggregated into the same direction mask used by the remote; primary contact ordering does not select the command. Both held buttons are highlighted. Stop/emergency contacts override movement and require all fingers to release. Settings overlay disables underlying drive buttons.

Physical acceptance: hold forward, add left, remove left (forward continues), add right, remove forward (right pivot), release all (stop). Repeat reverse plus left/right, and reverse finger press order. Verify stop with two drive fingers held. No autonomous movement tests are sent by the coding tools.

Real-tag following uses installation-constrained A0/A1 fitting with fixed A2 distance, followed by pose distance/bearing Kalman filtering. The USB simulator retains its separate Kalman processing. The old median/low-pass, 20-degree mirror switching and 80/100-degree hemisphere hysteresis are not used by real telemetry. LCD LiDAR horizontal projection, rays and signed angle are mirrored consistently. The blue detection-sector boundary lines through A2 are not drawn; detection-angle clipping remains unchanged.

A0/A1 distance captions sit 10 pixels outside their mounted anchor markers,
vertically centered on each marker, using the same saved installation geometry,
radar scale and mounting rotation as the vehicle drawing.

Test profile: translating follow turns set the slower same-direction wheel target to zero, preserving the outer target and existing approach envelope. Opposite-direction in-place pivot commands remain unchanged. Zero is a command; STM32 deceleration still determines physical stopping. Radar vehicle, TAG, LiDAR points/rays/sector are rotated 180 degrees for mounting; touch coordinates and motor direction are unchanged.

Bearing is normalized to [-180,180]; real-tag extracted bearing passes through the circular pose Kalman filter. Pivot entry selects the shortest turn, then latches its direction until facing the target. Exact 180 degrees is an equal-angle tie. TAG marker horizontal projection matches mirrored LiDAR projection while retaining the 180 degree mounting rotation.

The USB simulator's bearing Kalman innovation is unwrapped against its internal predicted
angle, not the normalized display angle. This prevents a false full-turn
innovation when nonzero angular velocity predicts across +/-180 degrees.
tests/uwb_kalman.cpp checks both rear seams and both forward zero crossings.

STM32 inner-zero enforcement: for valid tagged CAN with exactly one requested wheel zero, clear that wheel's ramp state every 10 ms and clamp its final drive output to zero after PID. Both-zero stop retains normal deceleration. Confirmed direction is retained for reversal settling. Short-brake pulses and electrical protection remain active; zero drive is not a mechanical wheel lock. Existing STM32 $VCU UART fields target_pwm1/2 and drive_pwm1/2 distinguish commanded zero from final drive output. Physical measurement pending.
