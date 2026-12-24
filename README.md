# flightlink

Real-time **C++20 UAV Telemetry, 9-State EKF Sensor Fusion, and HIL Fault-Injection Simulator** built as a defense-grade systems engineering portfolio project.

```text
                         +--> [flightlink-gcs]   Native C++20 Dear ImGui + ImPlot tactical HUD (optional)
[flightlink-uav] --UDP-->+--> [flightlink-web]   Zero-dependency C++20 HTTP/WebSocket bridge + HTML5 Canvas HUD (optional)
  (Sim + 9-state EKF     +--> [flightlink-hil]   Headless deterministic HIL scenario runner / CI gate
   + failsafe FSM                ^
   + blackbox)                   |
        ^                        +-- scenario.cfg + assertions + optional .flbb blackbox
        +-- Commands, heartbeats & fault injection (POSIX UDP / Linux PTY)
```

## Architecture & Modules

| Module | Path | Responsibility |
|---|---|---|
| `core` | `include/flightlink/core/`, `src/core/` | Lock-free SPSC ring buffer, p50/p95/p99 latency stats, fixed-size telemetry types |
| `link` | `include/flightlink/link/`, `src/link/` | MAVLink-inspired binary framing (`CRC-16/CCITT-FALSE`), endian-safe `std::span` parser, typed message codecs, UDP / PTY / loopback transports, deterministic `FaultInjector` |
| `sim` | `include/flightlink/sim/`, `src/sim/` | 3D kinematic UAV model with wind disturbance, noisy IMU/GPS/baro generator, waypoint follower, integrated `FlightSimulator` |
| `nav` | `include/flightlink/nav/`, `src/nav/` | Full 9-state Extended Kalman Filter `[px,py,pz,vx,vy,vz,yaw,bax,bay]` with Jacobian `F`, process noise `Q`, Joseph-form covariance updates and GPS-denied drift metrics |
| `fcs` | `include/flightlink/fcs/`, `src/fcs/` | Deterministic fail-safe FSM (`IDLE -> ARMED -> MISSION -> GPS_DEGRADED -> LINK_LOSS_RTL -> EMERGENCY_LAND`) and geofence checks |
| `recorder` | `include/flightlink/recorder/`, `src/recorder/` | CRC-protected `.flbb` binary blackbox writer and deterministic replay reader tolerant of truncated tails |
| `hil` | `include/flightlink/hil/`, `src/hil/` | `key=value` scenario parser, deterministic runner, assertions, latency/packet/EKF/FSM summary report |
| `web` | `include/flightlink/web/`, `src/web/` | Hand-written RFC 6455 WebSocket + HTTP static server (SHA-1/Base64 handshake, masked frame parser, multi-client broadcast) |

Executables:

- `flightlink-uav`: 100 Hz fixed-step flight loop with a lock-free `RingBuffer<Frame, 256>` boundary to a dedicated UDP I/O thread; accepts heartbeat/commands/fault injection, emits heartbeat, nav telemetry and raw sensors.
- `flightlink-hil`: headless deterministic scenario runner; exits `0` on PASS, `1` on FAIL, `2` on usage/parse error.
- `flightlink-gcs` (optional, `FLIGHTLINK_BUILD_GCS=ON`): native Dear ImGui + ImPlot + GLFW + OpenGL HUD with tactical map, truth/EKF/geofence overlays, error/altitude/timing plots and command/fault controls.
- `flightlink-web` (optional, `FLIGHTLINK_BUILD_WEB=ON`): UDP telemetry <-> JSON/WebSocket bridge that also serves `web/index.html`; browser UI shows tactical map, live error, telemetry interval and controls.

## Build & Test

Requires **CMake >= 3.25**, **C++20 compiler** (GCC 13+ or Clang 16+), and **Ninja** (recommended).

```bash
# Headless build with AddressSanitizer + UndefinedBehaviorSanitizer
cmake --preset debug-asan
cmake --build --preset debug-asan
ctest --preset debug-asan --output-on-failure

# ThreadSanitizer build (lock-free ring buffer / transport concurrency)
cmake --preset debug-tsan
cmake --build --preset debug-tsan
ctest --preset debug-tsan --output-on-failure

# Release build
cmake --preset release
cmake --build --preset release
ctest --preset release --output-on-failure

# WebSocket bridge + web GCS build/tests (no external dependencies)
cmake --preset web
cmake --build --preset web
ctest --preset web --output-on-failure
```

### Optional native GCS dependencies

`FLIGHTLINK_BUILD_GCS=ON` requires OpenGL and GLFW development files. Dear ImGui and ImPlot are fetched via CMake `FetchContent` at pinned tags (`v1.91.8` / `v0.16`). To build offline, pass your own checkouts:

```bash
cmake -S . -B build/full -G Ninja -DCMAKE_BUILD_TYPE=Debug \
  -DFLIGHTLINK_BUILD_GCS=ON -DFLIGHTLINK_BUILD_WEB=ON \
  -DFLIGHTLINK_IMGUI_DIR=/path/to/imgui -DFLIGHTLINK_IMPLOT_DIR=/path/to/implot
cmake --build build/full
```

## Quick Start Demos

### Headless HIL scenario (no network, no UI)

```bash
./build/release/flightlink-hil scenarios/gps_denied_rtl.cfg
./build/release/flightlink-hil scenarios/link_loss_wind.cfg --blackbox /tmp/demo.flbb
```

The runner prints EKF RMSE (GPS on), max drift (GPS off), packet drop/flip/CRC stats, FSM transition log, loop p50/p95/p99 latency and PASS/FAIL assertions.

### Web GCS end-to-end (default ports)

Terminal 1 — bridge + static web server:

```bash
./build/web/flightlink-web
# HTTP/WS http://localhost:8081, telemetry UDP 9001, commands -> 127.0.0.1:9000
```

Terminal 2 — UAV:

```bash
./build/web/flightlink-uav
# listens UDP 9000 for commands/heartbeats, telemetry -> 127.0.0.1:9001
```

Add `--blackbox /tmp/uav.flbb` to record clean telemetry frames from the UAV loop through its dedicated SPSC recorder thread. Open `http://127.0.0.1:8081`, click **ARM** then **START MISSION**. The bridge sends a 5 Hz GCS heartbeat while at least one browser is connected; closing the page causes link-loss RTL after 1.5 s. Use the fault buttons to trigger GPS denial, wind gusts, downlink packet loss or bit flips.

Security defaults: the HTTP/WS server and UDP sockets bind `127.0.0.1`, WebSocket upgrades are accepted only on `/ws`, and non-local browser `Origin` headers are rejected. For LAN demos pass `--http-host 0.0.0.0 --udp-bind-host 0.0.0.0 --allow-any-origin` to `flightlink-web`, `--bind-host 0.0.0.0` to `flightlink-uav`/`flightlink-gcs`, and the appropriate `--uav-host`/`--remote-host` addresses.

### Native GCS + UAV

```bash
./build/full/flightlink-uav &      # UDP 9000 <- commands, telemetry -> 9001
./build/full/flightlink-gcs        # UDP 9001 <- telemetry, heartbeat/commands -> 9000
```

## Documentation

- [`docs/design.md`](docs/design.md) — System specification, goals/non-goals, architecture decisions and implementation status
- [`docs/protocol.md`](docs/protocol.md) — Binary wire framing, CRC-16 polynomial, exact message payload layouts and command/fault enums
- [`docs/scenarios.md`](docs/scenarios.md) — HIL scenario format, fault schedule semantics, assertions and report format
- [`docs/blackbox.md`](docs/blackbox.md) — `.flbb` binary blackbox format and replay guarantees
- [`docs/learning_roadmap.md`](docs/learning_roadmap.md) — Module-by-module C++20 & defense engineering study guide + interview prep
