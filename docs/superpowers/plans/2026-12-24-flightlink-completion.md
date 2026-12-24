# flightlink Completion Implementation Plan

**Goal:** Complete all five phases of the approved `docs/design.md` specification and expand the project into a fully working, tested C++20 telemetry/EKF/HIL simulator with UAV, HIL, native ImGui GCS, and web GCS frontends.

**Architecture:** Zero-dependency `flightlink_core` library (core/link/sim/nav/fcs/recorder/hil), POSIX transports and web support in separate targets, optional ImGui/ImPlot GCS enabled by `FLIGHTLINK_BUILD_GCS`, zero-dependency RFC6455 bridge enabled by `FLIGHTLINK_BUILD_WEB`.

**Tech Stack:** C++20, CMake >= 3.25, Ninja, POSIX sockets/PTY, Dear ImGui + ImPlot + GLFW (optional Phase 4), vanilla HTML5 Canvas + hand-written RFC6455 server (Phase 5).

**Spec:** `docs/design.md`

## Global Constraints

- Core hot path stays allocation-free and warning-clean under `-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Wnon-virtual-dtor -Werror`.
- Tests must be meaningful in Release builds (no `assert` that compiles out under `NDEBUG`).
- All simulation/scenario behavior deterministic from a seed; no wall-clock sleeps in tests.
- Keep existing public module paths and build presets working; update docs in sync with code.

## Review Focus

- Malformed/truncated wire input must never crash the decoder or produce out-of-bounds writes.
- EKF covariance must remain symmetric/positive and reset cleanly between runs.
- Blackbox replay tolerates corrupted/truncated tails without losing earlier valid frames.
- Network transports/bridge handle disconnect, partial writes, and multiple websocket clients without blocking.
- HIL assertions reflect true simulated metrics, not hard-coded passes.

---

### Task 1: Core & Link Completion (Phase 1)
Files: `include/flightlink/link/{byte_io,messages,udp_transport,pty_transport,loopback_transport}.hpp`, expanded `fault_injector`, implementations, `tests/test_protocol.cpp`, `tests/test_transport.cpp`, `tests/check.hpp`.
- [x] Write failing tests for CRC known vector, all frame sizes, message codecs, deterministic fault injection, loopback/UDP/PTY transports.
- [x] Implement `byte_io`, message codecs, expanded fault injector, transports, decoder buffered-byte reporting.
- [x] Run tests and verify green.

### Task 2: Sim, Sensors, Waypoint Follower & 9-State EKF (Phase 2)
Files: `sim/{uav_model,sensors,waypoint_follower,flight_simulator}`, `nav/ekf`, `tests/test_sim.cpp`, `tests/test_ekf.cpp`.
- [x] Write failing tests for kinematics/wind, deterministic sensor noise/GPS denial, waypoint follower, EKF GPS/baro updates and GPS-denied drift.
- [x] Implement models and full covariance EKF with Joseph update.
- [x] Tune and verify RMSE/drift tests.

### Task 3: Failsafe, Blackbox, HIL (Phase 3)
Files: `fcs/failsafe_fsm`, `recorder/blackbox`, `hil/{scenario,runner}`, `scenarios/*.cfg`, `tests/test_failsafe.cpp`, `tests/test_blackbox.cpp`, `tests/test_hil.cpp`.
- [x] Write failing tests for FSM commands/faults, blackbox round-trip/corruption/truncation, scenario parser/runner.
- [x] Implement formats, parser, deterministic runner, assertions and report.
- [x] Verify CLI HIL scenario passes and failing assertion returns failure.

### Task 4: FlightSimulator, UAV App & Native GCS (Phase 4)
Files: `sim/flight_simulator`, `src/apps/{uav_main,gcs_main}.cpp`, CMake GCS deps, docs.
- [x] Implement shared flight engine (FSM/EKF/fault timers/mission).
- [x] Implement 100 Hz locked-step UAV app with SPSC ring buffers, UDP IO thread, command/fault handling, `--no-net` smoke mode.
- [x] Implement Dear ImGui/ImPlot tactical HUD with telemetry plots and controls; configure FetchContent/find_package.
- [x] Build and verify as far as environment allows.

### Task 5: WebSocket Bridge & Web GCS (Phase 5)
Files: `include/flightlink/web/*`, `src/web/*`, `src/apps/web_bridge_main.cpp`, `web/index.html`, `tests/test_web.cpp`.
- [x] Write failing tests for SHA-1/base64 accept key, WebSocket parser/encoder.
- [x] Implement RFC6455 server + HTTP static index serving + UDP telemetry/JSON bridge + browser commands.
- [x] Implement full canvas HUD with map, state panels, and fault controls.
- [x] Verify build, unit tests, and end-to-end Node/WebSocket smoke test.

### Task 6: Docs, Presets, CI & Final Verification
Files: `README.md`, `docs/*`, `CMakeLists.txt`, `CMakePresets.json`, `.github/workflows/ci.yml`.
- [x] Update docs/protocol/scenarios/learning roadmap/blackbox notes.
- [x] Run debug-asan (with sandbox leak detection disabled), debug-tsan, release, web tests, optional GCS build, HIL+UAV smoke tests.
- [x] Review final diff and report per-milestone explanations.
