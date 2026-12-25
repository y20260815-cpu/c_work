# Mode-specific drive timing

Manual motion selects UI index 6 (menu 14 acceleration) and 7 (menu 15 deceleration).
Follow selects index 5 (menu 06 acceleration) and 4 (menu 05 deceleration).
STOP keeps the preceding mode selection so deceleration does not switch profiles.
Legacy taps remain separate. Follow approach geometry also continues to use its
deceleration setting. Startup assistance is disabled for all manual and follow
motion, including straight driving, travelling turns and pivots. There are no
startup command floors, timed boost windows or current/RPM startup estimation
in the active control task.

0x701 remains DLC 8 and matches the current `2026ydriver` receiver:
- byte2: electromagnetic-brake delay in 5 ms units, 20..200 (100..1000 ms).
- byte3: 0, retaining the STM32 model's selected voltage.
- motor, toggle and emergency fields are unchanged.
Control menu 10 (UI/NVS index 9) is now the brake delay, default 300 ms,
adjustable in 100 ms steps. Existing stored millisecond values are retained.
For example, 300 ms is transmitted as byte2=60 (0x3C); STM32 multiplies by 5.
No tagged acceleration/deceleration values are sent in bytes 2/3.

Times retain the existing full-scale PWM convention: 0..100% duration.
Smaller PWM changes take proportionally less time. These are commanded ramps,
not measured vehicle speed guarantees. The current STM32 receiver uses the P4
command targets and retains its own brake, voltage, current and temperature
protections. No CAN frame length change.

Requires the matching STM32 receiver before deploying the ESP32 sender.

The P4 also applies the selected profile to its signed motor-command targets
with a Jerk-Limited S-curve at the CAN command cadence. Manual drive selects
settings 6/7; follow selects settings 5/4. A normal stop retains the preceding
profile. Releasing a touch/remote direction requests zero through the selected
deceleration ramp; it does not reset the ramp. A new direction during release
continues from the current ramp state. Explicit STOP, E-stop, lost-touch events,
remote timeout, projected-position safety stop, and OTA stop still bypass the
ramp and clear its state. Legacy bounded tap commands remain separate.

Control menu 17 (new UI/NVS index 34) limits manual wheel output to 0..100%,
default 100%, in 5% steps. It applies to touch and remote forward/reverse,
travelling turns, pivots and jogs. The final limit
preserves the left/right ratio and is enforced after all manual output paths;
lowering it also resets the command ramps to prevent hidden windup. A value of
0 produces zero wheel commands. Follow retains its existing speed and pivot
settings. Validate command response at low speed before operating the vehicle.

In follow standby, the PCA9555 FNR switch selects travel direction. The manual
speed target is the menu 17 limit multiplied by VR (AN2) and by demand.
Nonzero thumb throttle (AN1) has priority; at zero throttle, holding the FNR
tile supplies 100% demand, not 100% motor output. For example, a 60% menu limit
and 50% VR produce a 30% cruise target. VR updates the target while held.
PCA9555 bit2/bit3 are lift-up/lift-down inputs. Active-high P4 GPIO3/GPIO4 are
the left/right turn buttons. With FNR in neutral, a turn button pivots in place
at AN1 x menu 17 limit x VR; cruise does not apply to pivots.

PCA9555 IN4 is a normally-closed E-stop: high is normal, low is E-stop. It is
evaluated from the first valid chip read, so powering up with the key pressed
starts in E-stop. While IN4 is low, the HMI is
in `S_ESTOP` and sends 0x701 byte7 bit7 = 1 (follow cancelled, wheels and lift
inhibited); the FNR tile shows a red "비상정지" ahead of FNR and brake. The
STM32 latches `HOLD_Emergency` and reports it in its status frame 0x5B8 (byte7
bit2). After the key is released the P4 keeps `S_ESTOP` (`estop_hold`) until a
fresh 0x5B8 received at least 300 ms after the release reports no E-stop (i.e.
the STM32 was restarted). A missing 0x5B8 never clears it: the STM32 does not
send 0x5B8 when it latched E-stop before its CAN link became ready (power-up
with the key held). While a key, the STM32 report or the hold is active, only
stop-type commands are accepted and STOP cannot clear `S_ESTOP`.
