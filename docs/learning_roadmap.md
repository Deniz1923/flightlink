# flightlink — Learning Roadmap & Interview Prep

This guide pairs every implementation phase with the exact C++20 and defense-engineering concepts you should master so you can explain the entire repository cleanly in technical interviews (Baykar, ASELSAN, TUSAŞ, HAVELSAN, ROKETSAN, STM).

---

## Phase 1: Binary Framing, `std::span`, and Lock-Free Ring Buffers
**Files:** `include/flightlink/core/ring_buffer.hpp`, `include/flightlink/link/`, `src/link/`, `tests/test_protocol.cpp`, `tests/test_transport.cpp`

- **C++20 concepts to master:**
  - Why `reinterpret_cast<Header*>(buf)` causes **strict aliasing / alignment Undefined Behavior**, and why `std::memcpy` / `std::bit_cast` + explicit little-endian shifts (`byte_io.hpp`) optimize down to identical machine instructions.
  - `std::span<const std::byte>` as a non-owning, zero-copy view over raw wire memory; `FrameDecoder` streaming state machine (`SYNC_0 -> SYNC_1 -> HEADER -> PAYLOAD -> CRC -> EMIT`) and resynchronization counters.
  - Typed codecs: fixed schema validation (`msg_id` + exact payload length), little-endian `u16/u32/u64/f32/f64`, and why floats are bit-cast instead of type-punned.
  - Lock-free SPSC ring buffer memory ordering (`acquire`/`release` vs `relaxed`) and **false sharing** (`alignas(64)` between `head_`/`tail_`).
  - POSIX non-blocking UDP sockets (`fcntl(O_NONBLOCK)` / `getaddrinfo` / `recvfrom`) and Linux pseudo-terminals (`posix_openpt`, `grantpt`, `unlockpt`, `ptsname_r`, raw termios).
  - Deterministic fault injection: seeded `std::mt19937_64`, reproducible sequence for drop / bit-flip / duplicate / reorder-as-delay / latency jitter.
- **Mock interview questions:**
  1. *"Why is `CRC-16` computed over header + payload instead of payload alone?"*
  2. *"What happens in your streaming parser if a corrupted byte happens to equal `0x46` (`'F'`)?"*
  3. *"Why does your SPSC ring buffer only need acquire/release instead of `seq_cst`?"*
  4. *"How do you know a frame is truncated at EOF in a blackbox file without storing a length before it?"* (answer: `FrameDecoder::buffered_bytes()` + self-delimiting wire framing).

## Phase 2: Kinematics & 9-State Extended Kalman Filter
**Files:** `include/flightlink/sim/`, `include/flightlink/nav/ekf.hpp`, `src/nav/ekf.cpp`, `tests/test_sim.cpp`, `tests/test_ekf.cpp`

- **Concepts to master:**
  - Predict vs. update cycle: high-rate IMU propagation (`100 Hz`) vs. low-rate GPS (`5 Hz`) and barometer (`20 Hz`) corrections.
  - State vector `[px, py, pz, vx, vy, vz, yaw, bax, bay]`; why accelerometer bias is only estimated in x/y; world-frame accel assumption in the kinematic model.
  - Linearization via Jacobian `F` (position depends on velocity and bias; velocity depends on bias), process noise `Q` for white acceleration + gyro noise + bias random walk, measurement noise `R` for GPS/baro.
  - Joseph-form covariance update `P = (I-KH)P(I-KH)^T + K R K^T` for numerical symmetry/positive semidefiniteness; 3x3 and 1x1 measurement updates via Gauss-Jordan inversion.
  - Why GPS-denied navigation drifts quadratically with accelerometer bias (`0.5 * b_a * t^2`) and how the bias state reduces that drift; wind disturbance modeling and accel saturation.
- **Mock interview questions:**
  1. *"What happens if you make `Q` too small or `R` too large in your EKF?"*
  2. *"How does your filter detect and survive a 10-second GPS dropout?"*
  3. *"Why do you use the Joseph form instead of `P = (I - KH)P`?"*
  4. *"How is your sensor noise generator deterministic across HIL CI runs?"*

## Phase 3: Fail-Safe FSM, Blackbox Replay, and HIL Automation
**Files:** `include/flightlink/fcs/`, `include/flightlink/recorder/`, `include/flightlink/hil/`, `src/apps/hil_main.cpp`, `tests/test_failsafe.cpp`, `tests/test_blackbox.cpp`, `tests/test_hil.cpp`

- **Concepts to master:**
  - Deterministic finite state machines: latching RTL, illegal transition avoidance, GPS degraded/recovery hysteresis, emergency override, and bounded reaction latency (link/gps timeouts).
  - Crash-safe binary logging: `.flbb` magic/version/header CRC, concatenated CRC-protected frames, graceful handling of a truncated tail after power loss.
  - Hardware-in-the-Loop (HIL) / Software-in-the-Loop (SITL) verification with fixed PRNG seeds so CI failures are 100% reproducible; measured loop latency p50/p95/p99 vs deterministic simulation metrics.
  - Separating deterministic metrics (RMSE, drift, packet counters) from environment-dependent timing assertions.
- **Mock interview questions:**
  1. *"Why do you separate flight-loop tick execution from disk blackbox writes?"*
  2. *"How do you prove your `100 Hz` loop meets timing under worst-case load (p99 vs mean)?"*
  3. *"How does replay handle a corrupted frame in the middle of a blackbox log?"* (CRC reject + resync on next `'F','L'` magic).

## Phase 4 & 5: Decoupled GCS Frontends (Native ImGui + Vanilla Web)
**Files:** `src/apps/uav_main.cpp`, `src/apps/gcs_main.cpp`, `src/apps/web_bridge_main.cpp`, `include/flightlink/web/`, `src/web/`, `web/index.html`, `tests/test_web.cpp`

- **Concepts to master:**
  - Protocol-first decoupling: why native C++ HUD, browser HUD, headless logger/HIL can subscribe to the identical binary UDP stream without changing flight software.
  - Backpressure handling: bounded lock-free `RingBuffer<Frame, 256>` between the 100 Hz flight loop and I/O thread; dropping telemetry rather than blocking the control tick.
  - Fixed-step 100 Hz loop with `std::chrono::steady_clock` scheduling, overrun counting and jitter stats.
  - Hand-written RFC 6455: HTTP Upgrade, SHA-1 + Base64 `Sec-WebSocket-Accept`, masked client frames, 7/16/64-bit payload lengths, fragmentation, ping/pong/close, non-blocking `poll()` server, output backpressure cap per client.
  - Safety behavior of the bridge: GCS heartbeat only while a browser client is connected; closing the page simulates link loss and triggers RTL on the UAV.
- **Mock interview questions:**
  1. *"Why can two completely different frontends consume the same UAV stream?"*
  2. *"What happens if a browser tab stops reading WebSocket frames?"* (per-client output cap closes slow client instead of unbounded memory growth).
  3. *"Why does the native GCS not include ImGui headers in `flightlink_core`?"* (UI/presentation anti-goal).
  4. *"How does the web bridge avoid external JSON/WebSocket libraries?"* (minimal JSON field extraction for controlled UI messages + hand-written RFC 6455).
