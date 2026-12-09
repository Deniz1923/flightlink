# HIL Scenario Specification

Deterministic scenarios live under `scenarios/*.cfg` using a simple `key=value` format so `flightlink-hil` needs zero external parser libraries.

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

# Acceptance criteria (PASS/FAIL in CI)
assert.max_ekf_rmse_gps_on_m=2.5
assert.max_ekf_drift_gps_off_m=15.0
assert.must_enter_state=GPS_DEGRADED
assert.max_loop_p99_us=2500
```

Running `flightlink-hil scenarios/gps_denied_rtl.cfg` executes the scenario deterministically, prints a summary table (RMSE, packet drop/CRC stats, FSM transition log, p50/p95/p99 tick latency), and exits with code `0` on PASS or `1` on FAIL.
