# flightlink — System Design Specification

Date: 2026-12-09 · Status: **Approved / Implemented (2026-12-24)**

## 1. Intent & Why

Build a clean, defense-grade **Modern C++20** flagship repository targeting Turkish aerospace and defense software internships/engineering roles (Baykar R&D/Autopilot/Simulation/Test, ASELSAN, TUSAŞ, HAVELSAN, ROKETSAN, STM, Fergani Space, TÜBİTAK SAGE).

The project must satisfy two simultaneous criteria:
1. **High engineering credibility:** Looks and behaves like real flight/telemetry/HIL software (deterministic testing, zero-allocation hot path, sanitizers, wire protocol, sensor fusion, blackbox replay).
2. **100% interview defensibility:** Even when accelerated with AI tooling, every module has clear boundaries, explicit invariants, and a companion learning roadmap so the author can derive, trace, and defend every line on a whiteboard.

## 2. Goals, Non-Goals, and Anti-Goals

### Goals
- Zero-dependency C++20 core library (`flightlink_core`) compiling cleanly under `-Wall -Wextra -Wpedantic -Wconversion -Werror`, ASan/UBSan, and TSan.
- MAVLink-inspired binary framing (`CRC-16/CCITT-FALSE`), endian-safe `std::span<const std::byte>` streaming parser, and dual transport abstraction (POSIX UDP + Linux PTY virtual serial).
- Deterministic fault injection (packet drop, bit-flip, latency jitter, reordering) via seeded PRNG.
- 3D kinematic UAV simulator with wind disturbance, noisy IMU/GPS/barometer sensors, and a **9-state Extended Kalman Filter** (position, velocity, yaw, IMU bias) capable of demonstrating GPS-denied drift and recovery.
- Deterministic fail-safe FSM (`IDLE -> ARMED -> MISSION -> GPS_DEGRADED -> LINK_LOSS_RTL -> EMERGENCY_LAND`) with geofence enforcement.
- CRC-protected binary blackbox flight recorder with time-travel replay and p50/p95/p99 loop jitter measurement.
- Headless deterministic HIL scenario runner (`flightlink-hil`) suitable for CI pass/fail verification.
- **Decoupled Dual GCS Frontends** consuming the identical binary UDP stream:
  - `flightlink-gcs`: Native C++20 Dear ImGui + ImPlot + GLFW desktop HUD (Phase 4, optional CMake flag).
  - `flightlink-web`: Lightweight C++20 UDP-to-WebSocket bridge + single-file vanilla HTML5 Canvas HUD (Phase 5, optional CMake flag).

### Non-Goals
- Real MCU/Pixhawk hardware drivers (STM32 HAL/FreeRTOS firmware).
- Full 6-DoF aerodynamic CFD or blade-element modeling.
- Heavy frontend build toolchains (React, Vite, npm) for the web GCS.
- Cryptographic authentication / PKI on wire packets (possible future extension).

### Anti-Goals (Failure Modes to Avoid)
- Hidden heap allocations (`std::vector` resizing, `std::string` formatting) inside the real-time simulation/protocol hot loop.
- UI/presentation code leaking into `flightlink_core` or `flightlink-uav`.
- Non-deterministic tests depending on wall-clock sleeps or unseeded randomness.
- Unexplained boilerplate or opaque math that cannot be explained in a 5-minute interview walkthrough.

## 3. Architectural Approaches Considered

| Approach | Summary | Trade-offs | Decision |
|---|---|---|---|
| **A. Native C++20 ImGui GCS only** | `flightlink-uav` + `flightlink-hil` + Dear ImGui/ImPlot desktop HUD | 100% C++20 showcase, 60 FPS plots; requires OpenGL/GLFW locally | Included as **Phase 4** (`FLIGHTLINK_BUILD_GCS`) |
| **B. Vanilla Web GCS only** | `flightlink-uav` + `flightlink-hil` + WebSocket bridge + single HTML/Canvas | Zero OpenGL dependency, easy demo sharing; splits pure C++ feel | Included as **Phase 5** (`FLIGHTLINK_BUILD_WEB`) |
| **C. Decoupled Core + Dual Optional GCS (Selected)** | Flight core emits pure binary UDP frames; both Native ImGui and Web Bridge attach as independent thin consumers | Best architectural lesson (strict protocol decoupling); core stays 100% zero-dependency and CI-friendly | **Selected** |

## 4. Threading & Real-Time Design

- **Simulation / FCS loop (`flightlink-uav`):** Fixed-step `100 Hz` (`dt = 10 ms`) deterministic tick using `std::chrono::steady_clock`. Measures tick overrun and records jitter samples into `JitterStats`.
- **I/O boundary:** Decoupled from the flight tick via cache-line-aligned lock-free SPSC ring buffers: decoded inbound `Frame`s (RX), pre-encoded outbound wire packets (TX, so encoded-byte fault injection can break CRC deterministically), and clean frames for the optional blackbox recorder thread. No mutexes on the hot path.
- **Recorder thread (optional in Phase 3):** Consumes frames from a dedicated SPSC ring buffer and flushes CRC-checked binary chunks to `.flbb` disk files so disk I/O never stalls the `100 Hz` control tick.

## 5. Phased Implementation Plan

1. **Phase 1 — Binary Link & Fault Injection (`core/`, `link/`):**
   - Complete endian-safe framing (`encode_frame`, streaming `FrameDecoder`), `CRC-16/CCITT-FALSE`, POSIX UDP + Linux PTY transports, deterministic `FaultInjector`, and fuzz/property-style corruption tests.
2. **Phase 2 — 3D UAV Simulator & 9-State EKF (`sim/`, `nav/`):**
   - Kinematic waypoint follower + wind gusts, Gaussian IMU/GPS/Baro sensor noise + GPS blackout windows, 9-state EKF predict/update steps, and position RMSE validation against ground truth.
3. **Phase 3 — Fail-Safe FSM, Blackbox Replay & HIL Runner (`fcs/`, `recorder/`, `flightlink-hil`):**
   - Full fail-safe state transitions (link loss, GPS timeout, geofence breach), CRC-validated `.flbb` binary log writer/reader, scenario parser, and automated CI HIL test reports.
4. **Phase 4 — Native Desktop GCS (`flightlink-gcs`):**
   - Dear ImGui + ImPlot + GLFW HUD: 2D tactical trajectory map (truth vs GPS vs EKF), real-time error/jitter plots, live fault-injection controls.
5. **Phase 5 — WebSocket Bridge & Vanilla Web GCS (`flightlink-web`, `web/index.html`):**
   - Minimal RFC 6455 C++20 WebSocket server bridging UDP binary telemetry to JSON/binary frames rendered by a single-file zero-dependency HTML5 Canvas HUD.

## 6. Implementation Status (2026-12-24)

All five phases are implemented and covered by automated tests.

- **Phase 1:** `core` ring buffer/jitter stats; `link` CRC-16, frame encoder/streaming decoder, typed message codecs (`messages.hpp`), deterministic fault injector (drop, bit flip, duplicate, reorder, latency/jitter), and UDP / Linux PTY / in-memory transports. Frame decoder exposes buffered-byte count for truncated-tail handling.
- **Phase 2:** 3D kinematic `UavModel` with acceleration limiting, wind disturbance and yaw tracking; deterministic `SensorSuite` with accel/gyro bias and GPS denial; `WaypointFollower`; full 9-state EKF with Jacobian `F`, process noise `Q`, 3-D GPS update, barometer update and Joseph-form covariance updates. `FlightSimulator` integrates them with EKF-driven 5 Hz GPS / 20 Hz baro updates and timed fault windows.
- **Phase 3:** Latching fail-safe FSM with disarm / trigger-RTL / emergency overrides; CRC-protected `.flbb` writer + replay tolerant of truncated tails (`docs/blackbox.md`); `key=value` HIL scenario parser (including link blackout and wind-gust faults), deterministic HIL runner with assertions/report, and `flightlink-hil` CLI. Included scenarios: `gps_denied_rtl.cfg`, `link_loss_wind.cfg`.
- **Phase 4:** Real-time 100 Hz `flightlink-uav` with locked-step ticking, SPSC frame ring buffers between the flight loop and UDP I/O thread, commands/fault injection/heartbeats, optional `--no-net` smoke mode. Optional native `flightlink-gcs` built with Dear ImGui + ImPlot + GLFW/OpenGL (FetchContent tags `v1.91.8` / `v0.16`, overridable via `FLIGHTLINK_IMGUI_DIR` / `FLIGHTLINK_IMPLOT_DIR`): tactical map with geofence, truth/EKF trajectories, error/altitude/telemetry-interval plots, commands and fault buttons.
- **Phase 5:** Single-threaded HTTP + RFC 6455 WebSocket server (`flightlink_web` library) with SHA-1/Base64 handshake, masked client frame parser (fragmentation/ping/pong/close, reserved-bit and minimal-length rejection), per-client output backpressure cap, 16-client limit and static `index.html` serving; `flightlink-web` bridges UDP telemetry to JSON and browser JSON commands to protocol frames while sending GCS heartbeats when clients are connected; `web/index.html` provides a canvas tactical HUD, live error chart, command and fault controls. Both HTTP and UDP sockets bind loopback (`127.0.0.1`) by default, WebSocket upgrades are restricted to `/ws`, and browser `Origin` headers must be local unless `--allow-any-origin` is passed.
- **Build/verification:** CMake presets `debug-asan`, `debug-tsan`, `release`, `web`, `full-gcs`; tests cover core, protocol, header guards, transports, simulator, EKF, FSM, blackbox, HIL scenarios, web server/protocol, UAV smoke and GCS `--help`. Release builds no longer compile out test checks (tests use `tests/check.hpp` instead of `assert`).
