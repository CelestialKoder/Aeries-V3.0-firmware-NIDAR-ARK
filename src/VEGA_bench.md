# VEGA 200 Hz bench and walk test

These are on-board tests, not host timing results. Remove propellers and disable motor outputs. Use the intended release optimization, interrupts, IMU rate, GNSS configuration and logging load. Record firmware revision, compiler flags, CPU clock, baud, message set, update rate and timing source with each log.

## 1. Time the actual loop

Include `vega_bench.hpp` and keep a `bench32::Profile profile;` outside the loop. `readUs` below is the board's free-running, monotonic 32-bit microsecond timer, on the same timebase as IMU timestamps and PPS captures. Verify its scale and resolution first (e.g., compare a long interval with PPS). `micros()` is suitable only if the selected BSP implements it correctly, including in the interrupt context where it is used. If not ISR-safe, capture a hardware counter and convert consistently. Measure two adjacent timer reads; report that overhead rather than subtracting it from the worst case.

```cpp
const uint32_t loopStart = readUs();
// Acquire the timestamped IMU sample; decode or dequeue a GNSS fix if ready.
const bench32::Tick tick = profile.run(readUs, imu, nav, sample, pendingFix);
// pendingFix is nullptr or a pointer to bench32::TimedFix. Keep FutureFix queued.
// Enqueue a compact log record here; drain asynchronously, counting dropped records.
profile.recordFullLoop(loopStart, readUs());
```

Bracket all periodic work, including sensor reads, parser, log enqueue and any controller work; exclude deliberate waiting until the next release. Leave interrupts enabled. Also record acquisition timestamps, FIFO/sequence misses, release-to-start jitter, queue high-water marks and UART overruns: core timing alone does not prove deadlines. Emit summaries outside the timed region. A low-rate summary should include calls and worstUs from `imu`, `predict`, `correct`, `combined`, `acceptedCombined`, `acceptedCombinedWithEuler` and `fullLoop`, plus the overrun counters. Do not sum three independent maxima. Require nonzero counts for successful combined ticks, including at least one with Euler conversion. Measure both vertical-only and 3D; cover good fixes, accel rejection, turns and GNSS reacquisition. At 200 Hz the deadline is 5,000 us. Proposed core headroom target: worst observed below 2,000 us; full loop below 5,000 us with scheduling margin and no sample loss. A 20,000 us Gap threshold is not a loop deadline. A measured maximum is not a formal worst-case bound.

## 2. Verify epochs before testing motion

- Preferred: configure a GPS-time, integer-second 1PPS output. Capture the active edge in hardware or with a minimal GPIO ISR. Queue the edge and sequence number, not just a single latest time. In the foreground pair that particular edge with a validated GPS week/time-of-week second from the receiver. Follow the receiver's protocol for whether a timepulse message describes the next or previous edge; packet arrival order does not identify the second. Do not mix UTC seconds, GPS seconds, and local time. Invalidate the mapping on unlock, missed association, reset, queue overflow or wrong polarity. Use an atomic ISR-to-foreground handoff.
- `PpsClock::bind(edgeUs, pulseGpsTowMs)` establishes the association. For each NAV-PVT record, `epoch(fix.iTOW, frameFirstByteUs, fixEpochUs)` maps the *solution* GPS time-of-week to the VEGA clock, including fixes between PPS edges. `fix.iTOW` here is the receiver packet field, not a field of `gnss32::Fix`. Rebind each second; verify consecutive PPS spacing and monotonic solution epochs. For NMEA, resolve that receiver's UTC measurement timestamp to the same timescale before mapping. Reject ambiguous records rather than guessing.
- UART fallback: capture the timestamp of the frame's **first sync byte** in the RX ISR and carry it with the frame through parsing/resynchronization. Use `estimatedEpochFromUart(firstByteUs, measuredLatencyUs)`. Calibrate the offset against PPS or an independent synchronized reference with this exact receiver, firmware, rate, baud and message order; log its spread and worst tail. Do not assume 40–80 ms. Without a reference, label epochs estimated, not verified. Avoid blocking the ISR on parsing or printing.
- Log epoch source, PPS sequence, GPS time-of-week, first-byte, parse-complete, mapped epoch, last IMU epoch and all filter statuses. Distinguish first-byte latency, parser delay and age at correction. Match on measurement time; defer future fixes, count rejected late fixes, and do not clip timestamps to fit the 250 ms gate. The present lag compensation assumes constant velocity over the delay.

## 3. Phase 1: altitude only

Set `enableHorizontalFusion=false`. With the unit motionless, average 200–500 fresh, unsaturated gyro and accel samples. Estimate gyro offset before constructing the pipeline. Pass stationary RAW means in SI units to `imu.align()` (it applies calibration); then pass the resulting `imu.output().calibratedAccelMS2` to `nav.setGravityFromStationaryMean()`. Check both results. Do not subtract gyro bias or apply accel scale twice. Continue running the IMU while waiting for GNSS. Once an adequate 3D fix arrives and the unit has remained still from its epoch to now, call `nav.startAtRest(fix, fixEpochUs, nowUs)` and check `Started`.

Record at least a stationary baseline, several measured 1–2 m lifts with holds, and returns to the same marked height. Log raw GNSS altitude, reported vertical accuracy, fused Up, vertical speed, sample ages, and statuses. Compare lift sign and repeated return-to-height error; quantify stationary slope and velocity noise. GNSS vertical noise can exceed the lift, so use measured reference heights and repeat trials; do not treat smoothness alone as accuracy. Ensure East/North remain disabled. Investigate every `Gap`, `LateFix` or `Outlier` against timestamps and quality rather than loosening gates to pass.

## 4. Phase 2: outdoor 3D walk

Use a new run with `enableHorizontalFusion=true`. Repeat stationary startup. For the forward-left-up body frame, with zero Mahony startup yaw, pointing the nose east means `setHeadingOffsetDeg(0)`; pointing true north means `setHeadingOffsetDeg(90)`. Confirm sign with a known straight east or north segment first. Single-antenna course-over-ground is not body yaw during sideways motion.

Mark the rectangle and start/finish point. Walk measured 10–20 m legs, recording raw GNSS and fused East/North/Up, heading reference, velocity, quality and timestamps. Compare signed displacements and start/end closure error to the marked geometry and reported GNSS accuracy. Do not expect exact closure. Hold briefly before and after for comparable measurements.

Test outage recovery first by suppressing accepted GNSS fixes in software for about 1–2 s (leave IMU and logging running). Record last good fix, drift during coast, first valid returning correction, and settling time. Actual antenna masking may degrade accuracy without stopping fixes, so treat it as a separate test. After a gap longer than the configured 3 s coast limit, expect `CoastExpired` on prediction and an invalid estimate, NOT automatic recovery. Stop moving, explicitly restart on a new valid fix, and mark the new origin in the log. Never measure rectangle closure across an origin reset.
