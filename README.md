# flightlink

Real-time **C++20 UAV Telemetry, 9-State EKF Sensor Fusion, and HIL Fault-Injection Simulator** built for defense-grade systems engineering learning and verification.

```text
                         +--> [flightlink-gcs]   (Optional C++20 Dear ImGui + ImPlot HUD)
[flightlink-uav] --UDP-->+--> [flightlink-web]   (Optional C++20 WS bridge + vanilla HTML/Canvas)
  (Sim + 9-st EKF        +--> [flightlink-hil]   (Headless deterministic HIL scenario runner)
   + FSM + Blackbox)
        ^
        +-- Commands & Fault Injection (POSIX UDP / Virtual Serial PTY)
```

## Architecture & Modules

| Module | Path | Responsibility |
|---|---|---|
| `core` | `include/flightlink/core/` | Lock-free SPSC ring buffer, monotonic latency/jitter stats (p50/p95/p99), fixed-size telemetry types |
| `link` | `include/flightlink/link/` | MAVLink-inspired binary framing (`CRC-16/CCITT`), endian-safe `std::span` parser, `ITransport` (UDP/PTY), deterministic `FaultInjector` |
| `sim` | `include/flightlink/sim/` | 3D kinematic UAV model with wind disturbance, noisy IMU/GPS/Baro generator, GPS-dropout injection |
| `nav` | `include/flightlink/nav/` | 9-state Extended Kalman Filter (position, velocity, yaw, IMU biases) and GPS-denied drift metrics |
| `fcs` | `include/flightlink/fcs/` | Deterministic fail-safe FSM (`IDLE -> ARMED -> MISSION -> GPS_DEGRADED -> LINK_LOSS_RTL -> EMERGENCY_LAND`) and geofence checks |
| `recorder` | `include/flightlink/recorder/` | CRC-protected binary flight recorder and deterministic time-travel replay |

## Build & Test

Requires **CMake >= 3.25**, **C++20 compiler** (GCC 13+ or Clang 16+), and **Ninja** (recommended).

```bash
# Headless build with AddressSanitizer + UndefinedBehaviorSanitizer
cmake --preset debug-asan
cmake --build --preset debug-asan
ctest --preset debug-asan --output-on-failure

# ThreadSanitizer build (for lock-free ring buffer & transport concurrency)
cmake --preset debug-tsan
cmake --build --preset debug-tsan
ctest --preset debug-tsan --output-on-failure

# Release build (with optional Native ImGui GCS / Web bridge flags)
cmake --preset release
cmake --build --preset release
```

### Optional GCS Targets
- `-DFLIGHTLINK_BUILD_GCS=ON`: enables `flightlink-gcs` (Native C++20 Dear ImGui + ImPlot desktop HUD, Phase 4).
- `-DFLIGHTLINK_BUILD_WEB=ON`: enables `flightlink-web` (C++20 UDP-to-WebSocket bridge + `web/index.html`, Phase 5).

## Documentation

- [`docs/design.md`](docs/design.md) — Approved system specification, trade-offs, goals/non-goals, and 5-phase roadmap
- [`docs/protocol.md`](docs/protocol.md) — Binary wire framing format, CRC-16 polynomial, and message definitions
- [`docs/learning_roadmap.md`](docs/learning_roadmap.md) — Module-by-module C++20 & defense engineering study guide + interview prep
- [`docs/scenarios.md`](docs/scenarios.md) — Deterministic HIL test scenario format and acceptance criteria
