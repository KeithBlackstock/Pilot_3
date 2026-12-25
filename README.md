# Pilot_3

Bare-metal C++ firmware (no HAL) for a "blue pill"-style flight-controller board built around a GD32F303CCT6.

**Status: flight-verified.** Valid RX, IMU, baro, and GPS readouts have been confirmed on hardware.

## Hardware

- IMU: ICM-42688-P on SPI2
- Baro: BMP280 on I2C1
- RC input: FlySky iBus on USART3
- GPS: u-blox M10, UBX-NAV-PVT on USART1
- WiFi: ESP-01S on USART2, 115200 8N1 -- wireless dashboard (below)
- Outputs: TIM2/TIM3 PWM, 50 Hz, 1000-2000 us
  - PWM_S1 (PA6, TIM3_CH1) and PWM_S4 (PA1, TIM2_CH2): ruddervator servos
  - PWM_S2 (PA7, TIM3_CH2): brushless ESC

## Control architecture

A 3-channel airplane with a V-tail (ruddervators) and a single motor.
| iBus channel | Input | Output |
|---|---|---|
| CH1 | Roll/yaw | Common ruddervator term (S1, S4) |
| CH2 | Pitch | Differential ruddervator term (S1, S4) |
| CH3 | Throttle | ESC (S2) |
| CH5 | Cruise arm | ESC (S2) speed hold (below) |

Ruddervator mix (offsets in us around 1500, clamped to 1000-2000):

- S1 = 1500 - roll + pitch
- S4 = 1500 - roll - pitch

The servos are mounted mirrored, so the signs are not interchangeable between S1 and S4. They were set empirically on the bench.

Failsafe behavior:

- Servo inputs that are invalid (0 or outside 900-2100 us) count as centered (1500 us).
- ESC input that is invalid (0 or outside 1000-2000 us) fails to 1000 us, motor off, including at boot before the first iBus frame.
- If no valid iBus frame arrives for ~200 ms, the motor is cut to 1000 us; it resumes when frames return. Direct mode drives both ruddervators to exact 1500 us neutral, bypassing pitch subtrim. Stability Assist Mode (SAM) zeroes the stick inputs: roll requests 0 degrees and pitch requests `trim_pitch_deg` (default +6 degrees), with pitch subtrim still applied.

### Attitude loop (CH6 SAM)

CH6 is a 3-way switch: low (<= 1300) direct, mid (> 1300) SAM, high (> 1700) PATH (see below; falls back to plain SAM unless waypoints are loaded and GPS fix, the selected heading source, RX and barometric altitude are live). SAM enables a stateless rate-attenuated P angle loop (`firmware/src/attitude_level.hpp`). The CH1 roll and CH2 pitch sticks become roll and pitch angle requests, up to `max_roll_deg` / `max_pitch_deg` at full stick, and the output replaces the stick offset ahead of the ruddervator mix. In direct mode the shaped sticks pass straight to the mixer; stale-RX SAM uses the zeroed-stick requests described above.

- **Stick shaping:** pitch and roll use the same deadband plus soft-center stick expo in direct and SAM. After the deadband, normalized magnitude `n` becomes `(1 + a) * n^2 / (n + a)`, with `a = 5/30` for both axes. This preserves exact center and full-stick authority while softening small inputs. Fixed default angle references keep live angle-limit tuning from changing stick feel. PATH's raw-stick abort threshold is unaffected.
- **Control law:** for angle error `e = angle - request`, linear P is attenuated by rotation speed: `P_out = Kp * e / (1 + Ka * |angle_rate|)`. Feedforward is `FF_out = FF * normalized_stick * 500 us * taper`, and output is `-sign * P_out + FF_out`, with the combined attenuated-P + FF output limited to +-`max_output_us`. `Ka = 0` disables attenuation; the default 0.01 halves P at 100 °/s and reduces it to one-third at 200 °/s. For pitch and same-direction roll commands, `taper = clamp(1 - |angle| / max_angle, 0, 1)`; when the roll stick opposes the measured bank, roll FF is untapered to preserve rollout authority. P uses the complementary-filter angle, and the attenuation uses the matching Euler angle rate magnitude rather than raw body `p`/`q`: roll uses `p + (q*sin(roll) + r*cos(roll))*tan(pitch)`, while pitch uses `q*cos(roll) - r*sin(roll)`, so rotation about other axes does not reduce P when it does not change the regulated Euler angle. A fixed one-pole low-pass (`kRateLpfHz` in `attitude_level.hpp`, 40 Hz, not dashboard-tunable) smooths the rate used for attenuation only; the angle estimate keeps the raw gyro. FF is shaped stick pass-through after deadband and expo. PATH uses the same FF gains and tapers, with `normalized_stick` replaced by the stick position that would have made the same request: `bank_request / max_roll_deg` for roll and `(pitch_request - trim_pitch_deg) / max_pitch_deg` for pitch (each times its axis sign). Tuning `roll_ff`/`pitch_ff` therefore changes both modes.
- **Tuning:** gains (including pitch/roll FF), directions, angle limits, deadband and authority are live-editable in the dashboard (below). FF defaults to 0.3 on pitch and 0.2 on roll, adding 150/100 us respectively at full stick and level attitude before the taper; 0 disables it and 1 passes through the full normalized stick at level. Other defaults in `kDefaults`: pitch/roll Kp 3/1.5 us/deg, Ka 0.01/0.01 in inverse-rate units, maximum pitch/roll 20/35 degrees, +-30 us deadband, +-250 us authority, and pitch trims of 6 degrees and 50 us.
- **Gyro bias:** measured on every activation of SAM mode (rising edge of CH6); there is no calibration at power-up, so the bias is zero until the first activation. The cal is non-blocking -- SAM engages immediately on the old bias, and a window that isn't quiet (motion/vibration, or an implausible offset) is rejected so the previous bias keeps running.
- **Attitude estimate:** a six-axis direction-cosine matrix (DCM) integrates all three gyro axes through coupled 3D kinematics. Normalized accelerometer gravity-vector feedback corrects tilt with the existing 1 g magnitude trust band and about 0.5 s fully trusted correction time constant; the matrix is reorthonormalized every update. Coordinated-turn compensation cancels the turn's centripetal acceleration from the gravity reference at a fixed 10 m/s notional speed: it adds `v*r/g` on body Y and subtracts `v*q_turn/g` on body Z. `q_turn` is only the part of the pitch rate that comes from rotation about the vertical, so ordinary pitching is not mistaken for a turn. This changes only the attitude correction, never the GPS speed, Cruise speed estimate, or speed telemetry. Yaw is relative and gyro-only, with no magnetometer feedback.
- **Limits, by design:** turn compensation is a fixed-speed approximation. Other linear acceleration and vibration can still corrupt the accelerometer tilt reference.

### PATH (Programed Autonomous Target Heading)

A full-axis overlay on SAM (`firmware/src/path_mode.hpp`), modelled on the PATH mode in the author's INAV fork (`path_mode.c`). CH6 high engages it, but only while waypoints are loaded and a GPS 3D fix, the selected heading source, RX and filtered barometric altitude are all live -- otherwise the high position is silently plain SAM. PATH flies the route in order by banking toward each waypoint and holds its engagement altitude through pitch; throttle stays with the pilot or Cruise.

- **Steering:** `bank_deg = k_path_p * heading_error_deg - k_path_d * heading_rate_dps` (defaults `k_path_p` 0.5, `k_path_d` 0.25). The rate term uses the filtered Euler heading rate, positive clockwise. The result is a roll angle request that replaces the CH1 roll stick offset ahead of `attitude_level::roll_angle`, so the existing angle loop does the flying and no separate inner loop exists; the clamp to `max_roll_deg` happens there.
- **Bank compensation:** while PATH is engaged, SAM pitch trim becomes `trim_pitch_deg / clamp(cos(roll), 0.5, 1.0)`, approximating the lift increase needed to offset vertical lift loss in a bank. The configured 6-degree trim therefore applies at wings level, increases equally for left/right bank, and is capped at twice its level value. PATH abort and TIP fallback use the ordinary uncompensated SAM trim.
- **Altitude:** a fresh engagement captures `h_target` from the 1 Hz low-passed barometric altitude; TIP retains it and a fresh engagement recaptures it. `climb_cmd = clamp(K_h * (h_target - h_baro_filtered), -descent_max, +climb_max)`, `gamma_cmd = asin(climb_cmd / max(V_ground, 8 m/s))`, and `pitch_target = theta_level + gamma_cmd` in degrees, where `theta_level` is the bank-compensated trim. Defaults: K_h 0.5 s^-1, climb_max 1 m/s, descent_max 1 m/s. There is deliberately no final pitch-target angle clamp; the existing servo-output authority limit still applies. A missing or stale barometer disables PATH.
- **Route:** switching PATH on always restarts at waypoint 1. A waypoint counts as reached inside `capture_radius_m` (default 10 m). At the end of the route, PATH holds wings level and the captured altitude.
- **Pilot abort:** either the roll stick (CH1) or pitch stick (CH2) past `abort_deadband_us` (default +-100 us) instantly reverts to plain SAM -- the natural "pull it back" reflex, no switch needed. The abort latches while CH6 stays high (so an availability glitch cannot re-arm it); moving CH6 off high re-arms, and the next rise restarts the route at waypoint 1.
- **TIP (temporary interrupt of path):** if the bank angle itself exceeds `tip_bank_deg` (default 45 deg) while engaged -- a gust, wake, or a botched turn -- PATH suspends and plain SAM (plus the airframe's natural stability) levels the wings. Not sticky: once roll is back under the threshold, PATH re-engages on the same leg and target altitude and carries on the route -- unlike a fresh engage, it does not restart at waypoint 1.
- **Heading:** the FC's shared `heading_deg` uses the QMC5883L magnetic heading plus `declination_deg` below 5 m/s GPS ground speed, and GPS course over ground (COG), already referenced to true north, at and above 5 m/s. PATH, the dashboard, map cursor and blackbox all use this selected heading; raw magnetic heading and COG remain separately visible. The compass is in the HGLRC M100 Pro GPS module, on I2C1 via the GPS connector (SCL/SDA, pins 5 and 6), shared with the BMP280. Address 0x0D. The driver, six-pose hard-iron/scale calibration (dashboard "Compass Calibration" button, with mirrored-module detection) and the heading offset to true north (live-writable and saveable from the dashboard) are implemented. Heading sign and module mounting orientation are bench-verified. Still missing: tilt compensation from the existing roll/pitch.
- **Waypoints:** up to 16 as `lat_e7`, `lon_e7`. Two ways to load a route: Compile & Flash bakes the map's route into a generated `firmware/src/waypoints.hpp`, so the flashed firmware boots with it loaded and it survives power cycles; or the planner's "Push route to FC" writes it straight into `g_path_config` (RAM) over the live link -- PATH flies it immediately with no reflash, but it is lost on reboot.

### Yaw induces roll

In this 3CH scheme there are no ailerons, so rudder (yaw) input is what induces roll. For control-input purposes, treat the CH1 roll/yaw stick as the roll control: yaw and roll are coupled, and any future stabilization or mixing should regard it that way.

### Cruise mode (CH5 speed hold)

A proportional speed controller on the motor (`firmware/src/cruise_mode.hpp`). CH5 high hands the throttle to it, replacing the CH3 stick at the ESC output; CH5 low (or an invalid/absent CH5) passes the stick straight through, and the RX-stale motor cut applies either way. Everything else -- sticks, mix, SAM, PATH -- is untouched; cruise only owns the motor.

- **Engagement is immediate:** there is no arm/launch sequencing. The moment CH5 goes high the control law is in charge, so on the ground at standstill (speed 0, far below target) the output rails to `max_throttle_us`. That is deliberate -- the mode is meant to be switched on at the throw -- but it means CH5-high on the ground is FULL POWER. Flip it only at launch.
- **Feedback:** GPS horizontal ground speed (`ground_speed_mps` in telemetry). Barometric altitude and climb are still tracked but do not contribute to the speed estimate. Ground-relative, not airspeed: in wind the loop holds constant ground speed, so true airspeed falls downwind and rises upwind.
- **Control law:** `throttle_us = min_throttle_us + kp * (target_mps - ground_speed_mps)`, clamped to [`min_throttle_us`, `max_throttle_us`]. P-only with a hard clamp: no integrator, so no anti-windup. The price is droop -- at zero error the output sits at min throttle, so the settled speed is always somewhat below target; raise kp to close the gap.
- **GPS degradation:** with no fix or a stale NAV-PVT stream the speed feedback is frozen and the P output is meaningless, so cruise drops to `min_throttle_us` (1300 us by default: low power, not motor-off) until it returns or the pilot takes over.
- **Tuning:** target speed, kp and min/max throttle are live-editable on the dashboard's cruise card (range-checked there and again in the firmware's `snapshot()`). The card also edits PATH's K_h, climb_max and descent_max. "Save as firmware defaults" rewrites `CRUISE-DEFAULTS-LINE` in `cruise_mode.hpp` and the altitude gains in `main.cpp`'s `PATH-DEFAULTS-LINE`. Cruise defaults: target 14 m/s, kp 50 us per m/s, min 1300 us, max 1900 us.

## Dashboard and configurator

`pilot3A.bat` (prompts for the link: 1 = SWD, 2 = WiFi) starts the Pilot3A experimental browser dashboard (`tools/`) at `http://127.0.0.1:8090/`, with WebSocket port 8091. Its Compile & Flash action resolves `firmware/` relative to this branch, so it builds and flashes this branch's `firmware/build/pilot3_fw.elf`. Use the original `Pilot_3/pilot3.bat` dashboard to select the original firmware instead. The Pilot3A dashboard provides live telemetry plus:

- **SAM card:** shows whether the angle loop is on, and edits the gains (Kp, Ka), directions, max pitch/roll angles, deadband and authority limit. "Apply live" writes the values into the running FC's RAM over SWD (range-checked in the dashboard and again in the firmware; lost on reset). "Save as firmware defaults" rewrites `kDefaults` in `attitude_level.hpp` so the next build boots with them. "Apply Defaults" writes those saved values into the running FC immediately.
- **Surface deflection:** the Transmitter card shows calibrated S1/S4 physical angles alongside their final driven PWM. The twelve reference fields immediately below pitch subtrim store full-up, neutral and full-down PWM/angle pairs for each surface, measured in level-bench SAM. Angles are signed (up positive, down negative); neutral PWM must lie between the endpoint PWM references. The dashboard piecewise-interpolates between neutral and the appropriate endpoint, clamping to the measured range. Setting all six references for a surface to zero disables its angle readout. Calibration uses the same Apply live / Save as firmware defaults flow as the SAM gains.
- **Cruise mode card:** shows whether CH5 has engaged the speed hold, and edits the target speed, Kp, min/max throttle and PATH altitude gains, with the same apply-live / save-as-defaults flow (Cruise defaults in `cruise_mode.hpp`, altitude gains in `main.cpp`).
- **Blackbox:** records 60 seconds of fresh telemetry (about 600 samples at 10 Hz) and writes each capture to a new numbered file: `logs/pilot3_blackbox_1.csv`, `logs/pilot3_blackbox_2.csv`, and so on. CSVs contain elapsed time, sequence number, measured and target pitch/roll, the filtered Euler `pitch_rate_dps` and `roll_rate_dps` values used by SAM's rate attenuation, the selected `heading_deg`, GPS ground speed, barometric altitude, filtered barometric climb rate (`baro_climb_mps`, m/s), the S1/S4 servo and S2 throttle pulse widths actually driven (`pwm_s1_us`, `pwm_s4_us`, `pwm_s2_us`; throttle 1000 = off), the calibrated S1/S4 deflection angles (`s1_deflection_deg`, `s4_deflection_deg`; blank when uncalibrated), and GPS latitude/longitude in degrees (`gps_lat_deg`, `gps_lon_deg`; blank when the reported fix type is below 2). Targets are the final angle requests used by the attitude loop, including PATH's clamped roll override; their cells are blank in direct mode. Rates are logged in every mode. Existing captures are never overwritten. Link drops or sample gaps are reported as a partial capture. Heading is logged regardless of magnetometer presence.
- **Compile & Flash:** runs `firmware/build.bat`, flashes the ELF through the running OpenOCD (verify + reset), then re-applies live SAM and Cruise values and reads those configs back. Telemetry pauses while it runs. It resets the board, so remove the prop first.
- **Waypoint planner:** an OpenStreetMap map (Leaflet, needs internet) for placing, dragging and deleting up to 16 waypoints, with leg distances and the live aircraft position and course. "Push route to FC" loads the route into RAM over the live link for immediate use (volatile -- field route-planning); Compile & Flash bakes it into a generated `firmware/src/waypoints.hpp` so the flashed firmware boots with it (see PATH above).

The dashboard's WebSocket checks browser Origin against the dashboard's own local HTTP origin, since it can flash the board. Origin-less non-browser local clients are also allowed.

### ESP-01S WiFi dashboard

An ESP-01S on USART2 (module RX <- PA2, module TX -> PA3, 3.3 V logic) carries the dashboard as a transparent TCP client. The configured module advertises the open `ESP-704796` network (`192.168.4.1`); join it from the PC, verify the PC has `192.168.4.2`, then choose option 2 in `pilot3A.bat`. The PC listens on `192.168.4.2:8082`, and the ESP connects to it. Allow Python through the private-network firewall if Windows prompts. Live config, waypoints and blackbox work wirelessly; Compile & Flash still needs ST-Link. Joining this device-only WiFi network normally interrupts internet access.

The firmware (`firmware/src/bt.cpp`) pushes the same 160-byte `Telemetry` struct the SWD dashboard polls, as framed packets, and answers peek/poke requests for 32-bit SRAM words. Frames are `A5 5A | type | len | payload | crc16` (CRC16-CCITT); a CRC failure is dropped, never executed, and reads/writes are bounded to SRAM. The host-side `FrameParser` in `tools/pilot3_serial_link.py` is shared with `tools/pilot3_tcp_link.py`; both have offline self-tests. USART2 runs at 115200 8N1 with telemetry at 10 Hz; the ESP's saved UART setting must match (see `Misc Connections/README.md`).

The side-firmware and AT setup used to configure the ESP without a USB-TTL adapter are documented in `Misc Connections/README.md`.

## Verified on the bench

- iBus RX: valid frames, zero bad frames, all channels decoding
- IMU: roll/pitch from the complementary filter respond correctly to tilt
- Baro: pressure/temperature sane, tracks real altitude change
- GPS: 3D fix, 0 bad UBX frames
- Servos: ruddervator response confirmed correct for both axes
- ESC/motor: throttle on CH3 drives the motor correctly
- Cruise: CH5 engages the speed hold immediately (full power at standstill, so flip it at the throw)

## Layout

- `firmware/` - firmware source (`src/`), linker script, startup, `build.bat` (Windows) and `Makefile`
- `tools/` - OpenOCD-based telemetry monitor, web dashboard, and wireless link (`pilot3_tcp_link.py` for ESP-01S WiFi, using the frame codec in `pilot3_serial_link.py`)
- `pilot3.bat` - unified dashboard launcher (prompts: 1 = SWD, 2 = WiFi)
- `Misc Connections/` - temporary ESP-01S AT setup bridge and configuration notes
- `circuit_reference/` - board schematic (KiCanvas) and netlist
- `pilot3_swd_probe.py` - SWD register probe used for initial bring-up

## Board errata

PA15 is shorted to GND on this board. Never configure it as an output; see the PA15 CONSTRAINT in `firmware/src/regs.hpp`.
