# HIL Scenario Specification

Deterministic scenarios live under `scenarios/*.cfg` using a simple `key=value` format so `flightlink-hil` needs zero external parser libraries. Blank lines and `#` comments are ignored; keys are parsed with locale-independent `std::from_chars` and duplicate scalar keys are rejected.

## Schema

```ini
name=gps_denied_rtl
seed=42
duration_s=30.0
tick_hz=100
geofence_radius_m=250.0

# Fault injection schedule
fault.gps_deny.start_s=10.0
fault.gps_deny.duration_s=8.0
fault.packet_loss_rate=0.12
fault.bitflip_rate=0.0005

# Optional extended faults
fault.link_blackout.start_s=4.0
fault.link_blackout.duration_s=3.0
fault.wind_gust.start_s=1.0
fault.wind_gust.duration_s=2.0
fault.wind_gust.mps=6.0

# Acceptance criteria (PASS/FAIL in CI)
assert.max_ekf_rmse_gps_on_m=2.5
assert.max_ekf_drift_gps_off_m=15.0
assert.must_enter_state=GPS_DEGRADED
assert.max_loop_p99_us=2500
```

### Fields

| Key | Default | Meaning |
|---|---:|---|
| `name` | `unnamed` | Scenario label printed in reports |
| `seed` | `42` | Master deterministic seed (sensor noise, fault injector) |
| `duration_s` | `30.0` | Scenario length in simulated seconds (`> 0`) |
| `tick_hz` | `100` | Fixed simulation rate (positive integer) |
| `geofence_radius_m` | `250.0` | Horizontal geofence radius around origin |
| `fault.gps_deny.start_s` / `.duration_s` | unset / `0` | GPS receiver dropout window |
| `fault.packet_loss_rate` | `0.0` | Telemetry downlink drop probability per frame (`[0, 1]`) |
| `fault.bitflip_rate` | `0.0` | Per-bit corruption probability applied to encoded telemetry frames (`[0, 1]`) |
| `fault.link_blackout.start_s` / `.duration_s` | unset / `0` | Suppress GCS heartbeats for a window; link timeout (`1.5 s`) triggers `LINK_LOSS_RTL` |
| `fault.wind_gust.start_s` / `.duration_s` / `.mps` | unset / `0` / `0` | Add a world +X wind disturbance to the UAV model |
| `assert.max_ekf_rmse_gps_on_m` | unset | Maximum RMSE (3D metres) over samples where GPS fix is available |
| `assert.max_ekf_drift_gps_off_m` | unset | Maximum 3D EKF error while GPS is denied |
| `assert.must_enter_state` | none | Required visited FSM state; may be repeated for multiple states |
| `assert.max_loop_p99_us` | unset | Maximum measured p99 tick duration in microseconds |

Valid state names: `IDLE`, `ARMED`, `MISSION`, `GPS_DEGRADED`, `LINK_LOSS_RTL`, `EMERGENCY_LAND`.

Parser limits: `duration_s` in `(0, 3600]`, `tick_hz` in `[1, 10000]`, total ticks `duration_s * tick_hz <= 10,000,000`, fault times/durations in `[0, 3600]` s, wind magnitude `<= 1000` m/s.

## Deterministic execution semantics

- The simulation uses logical timestamps `tick * dt` (no wall-clock sleeps), fixed-step sensor/EKF/FSM updates:
  - GCS heartbeat is refreshed every tick unless a link blackout window is active.
  - Startup commands are issued deterministically: `ARM` at `t >= 0.1 s`, `START_MISSION` at `t >= 0.2 s`.
  - GPS updates run at `5 Hz`, barometer updates at `20 Hz`, IMU propagation at `tick_hz`.
  - Telemetry frames are encoded each tick, passed through `FaultInjector`'s drop/bit-flip settings, and decoded by a streaming `FrameDecoder`; decoded frame counts, dropped frames, bit flips, bad-CRC and malformed counts are reported.
  - Wall-clock timing is measured only for the loop-latency assertion (`max_loop_p99_us`); all other metrics are deterministic for a given seed/config.
- `flightlink-hil <scenario.cfg> [--blackbox <output.flbb>]` prints a summary table and exits `0` on PASS, `1` on FAIL, `2` on usage/parse error.
- `--blackbox` writes the clean (pre-fault-injection) telemetry frames to a CRC-protected `.flbb` file (see `docs/blackbox.md`). If the output file cannot be opened, the `blackbox_output` assertion fails and the run exits `1`.
- `FaultInjector` also supports duplicate/reorder/latency-jitter knobs as a library API; scenarios currently expose only drop and bit-flip rates.

## Report contents

The report includes scenario identity/seed/duration, EKF RMSE (GPS on) with sample count, maximum EKF drift (GPS off) with sample count, link counters (`sent`, `dropped`, `bit_flips`, `decoded`, `bad_crc`, `malformed`), loop latency `p50/p95/p99/max`, visited FSM states and transition log, and per-assertion `[PASS]/[FAIL]` details.

## Included scenarios

- `scenarios/gps_denied_rtl.cfg` — 30 s mission with an 8 s GPS dropout + 12% packet loss + bit-flip noise; asserts RMSE, GPS-denied drift, entry into `GPS_DEGRADED`, and loop p99.
- `scenarios/link_loss_wind.cfg` — wind gust + 3 s GCS link blackout; asserts `LINK_LOSS_RTL` entry, RMSE and loop p99.
