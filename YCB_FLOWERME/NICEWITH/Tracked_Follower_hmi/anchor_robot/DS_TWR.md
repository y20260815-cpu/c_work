# Unified A0/A1/A2 DS-TWR firmware

The same binary selects its role at boot: GPIO25 LOW selects A1, GPIO26 LOW
selects A2, neither LOW selects A0, both LOW is invalid. The current COM12
device was observed as A1 before flashing. Port selection does not change role.
All three physical anchors must be updated for complete Tag positioning.

Normal ranging follows [the shared Tag protocol](../shared/tag_ds_twr_protocol.h):
directed POLL/RESPONSE/FINAL/RESULT, 3500 UUS delayed response/final, low-32
timestamps and matching source, destination, sequence and version. Anchor
returns poll RX, scheduled response TX and final RX timestamps. Tag computes
DS-TWR and retains the existing four-slot ESP-NOW format. Old SS-TWR polls
are not supported. PHY remains channel 5, 850 kbps, 1024-symbol preamble.
A0 retains 100 ms beacons. Heartbeat includes completed/failed DS exchanges.
RESULT has a short turnaround guard to let the initiator re-arm RX.

P4 installation-constrained distance correction does not change this responder
protocol or anchor timestamps. TAG continues to calculate and forward RAW
DS-TWR ranges; P4 applies the saved installation dimensions after reception.
No anchor firmware update is required for that P4 policy. Anchor Wi-Fi OTA
uses the role-specific hostnames `uwb-anchor-a0.local`, `uwb-anchor-a1.local`
and `uwb-anchor-a2.local`. The first OTA-capable image still requires USB.

## Ranging diagnostics (built, not flashed)

The unified binary for A0/A1/A2 enables full CIA diagnostics and samples
normal responder exchanges every 500 ms. `[DS_DIAG]` reports scheduled
RESPONSE TX versus actual TX timestamp readback (signed modular tick
difference), the six timestamps and DS-TWR intervals. `[DS_RX]` records
local POLL/FINAL status, Ipatov status, first-path index, packed peak,
power, F1/F2/F3, accumulated symbols and raw signed clock offset.
The shared format is in [ds_ranging_diagnostics.h](../shared/ds_ranging_diagnostics.h).
Validity flags distinguish missing data from measured zero values.
These values are diagnostics, not a calibrated signal-power estimate or
an automatic NLOS classification. Range calculation and transmitted
timestamp fields remain unchanged; the revision does not repair a jump.

One pending record is drained using only available serial buffer space,
outside A0's protected TAG slot, including while normal RX is active.
Heartbeat output waits until the record is complete. If output falls
behind, the new diagnostic is discarded with an explicit cumulative
`[DS_DIAG_QUEUE] dropped` counter, never blocking the exchange.
No diagnostic printing occurs between RESPONSE and FINAL/RESULT.
The 500 ms samples are not an exhaustive record of every exchange.
Records stay on each anchor's serial port; they are not forwarded to TAG/P4.
Pair-measurement initiators retain their existing calibration behavior.
Extra SPI reads require post-flash hardware timing checks. This stage
builds only; deployed firmware, P4 and motor commands are not changed.

## Automatic installation measurement

Only a CRC-valid request from Tag0 to A0 starts measurement. A0 suspends
beacons while it sequentially collects up to 12 samples per pair (up to 24
attempts): A0 initiates to A1 and A2; for A1-A2 it instructs A1 to initiate to
A2 and return a request/trial-tagged result. A0 reports median distance,
sample count and spread. With 12 valid samples, spread is the range of the
middle 10 after dropping one minimum and one maximum. With fewer than 12,
spread uses all valid samples. Fewer than 8 samples, spread over 20 cm
or values outside the P4 setting limits reject the result. No RF outliers
are silently replaced to make a calibration pass.

The request/result envelope is MAC header + full 30-byte EZAC packet + FCS.
Completed request IDs are cached until reboot, so retransmissions return the
same result rather than starting a new calibration. Tag retries after loss.
Each radio wait is bounded and the measurement attempt budget is bounded.
P4 commands stop and blocks motion during measurement without requiring CAN
feedback; the operator must keep the vehicle still. P4 owns explicit user apply/save; anchors never write
installation NVS settings. A2 height and Tag relative height remain manual.
Use tape measurements for initial validation; DS-TWR cannot remove multipath
or antenna-delay calibration bias.

For rollout keep motors disabled, update Tag and all anchors, verify Tag
`mask=0x07`, then compare stationary ranges before testing auto measurement.
With only one updated slave, only its range can become valid while old A0
continues transmitting compatible beacons.
