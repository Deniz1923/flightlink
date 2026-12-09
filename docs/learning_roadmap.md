# flightlink — Learning Roadmap & Interview Prep

This guide pairs every implementation phase with the exact C++20 and defense-engineering concepts you should master so you can explain the entire repository cleanly in technical interviews (Baykar, ASELSAN, TUSAŞ, HAVELSAN, ROKETSAN, STM).

---

## Phase 1: Binary Framing, `std::span`, and Lock-Free Ring Buffers
**Files:** `include/flightlink/core/ring_buffer.hpp`, `include/flightlink/link/`

- **C++20 concepts to master:**
  - Why `reinterpret_cast<Header*>(buf)` causes **strict aliasing / alignment Undefined Behavior**, and why `std::memcpy` + explicit endianness helpers optimize down to identical machine instructions.
  - `std::span<const std::byte>` as a non-owning, zero-copy view over raw wire memory.
  - Lock-free SPSC ring buffer memory ordering (`std::memory_order_acquire` / `std::memory_order_release` vs `relaxed`) and **false sharing** (`alignas(64)`).
  - POSIX non-blocking UDP sockets (`fcntl(O_NONBLOCK)` / `poll`) and Linux pseudo-terminals (`posix_openpt`, `grantpt`, `unlockpt`).
- **Mock interview questions:**
  1. *"Why is `CRC-16` computed over header + payload instead of payload alone?"*
  2. *"What happens in your streaming parser if a corrupted byte happens to equal `0x46` (`'F'`)?"*
  3. *"Why does your SPSC ring buffer only need acquire/release instead of `seq_cst`?"*

## Phase 2: Kinematics & 9-State Extended Kalman Filter
**Files:** `include/flightlink/sim/`, `include/flightlink/nav/ekf.hpp`

- **Concepts to master:**
  - Predict vs. Update cycle: high-rate IMU propagation (`100 Hz`) vs. low-rate GPS (`5 Hz`) and barometer (`20 Hz`) corrections.
  - Linearization via the Jacobian matrices `F` (state transition) and `H` (measurement model), plus process noise `Q` vs. measurement noise `R`.
  - Why GPS-denied navigation drifts quadratically with accelerometer bias (`0.5 * b_a * t^2`).
- **Mock interview questions:**
  1. *"What happens if you make `Q` too small or `R` too large in your EKF?"*
  2. *"How does your filter detect and survive a 10-second GPS dropout?"*

## Phase 3: Fail-Safe FSM, Blackbox Replay, and HIL Automation
**Files:** `include/flightlink/fcs/`, `include/flightlink/recorder/`, `src/apps/hil_main.cpp`

- **Concepts to master:**
  - Deterministic finite state machines: avoiding illegal transitions and bounding reaction latency (e.g., entering `LINK_LOSS_RTL` within `<= 200 ms`).
  - Crash-safe binary logging: chunk headers, CRC verification, and graceful handling of truncated tail records after power loss.
  - Hardware-in-the-Loop (HIL) / Software-in-the-Loop (SITL) verification with fixed PRNG seeds so CI failures are 100% reproducible.
- **Mock interview questions:**
  1. *"Why do you separate flight-loop tick execution from disk blackbox writes?"*
  2. *"How do you prove your `100 Hz` loop meets timing under worst-case load (p99 vs mean)?"*

## Phase 4 & 5: Decoupled GCS Frontends (Native ImGui + Vanilla Web)
**Files:** `src/apps/gcs_main.cpp`, `src/apps/web_bridge_main.cpp`, `web/index.html`

- **Concepts to master:**
  - Protocol-first decoupling: why multiple ground stations (native C++ HUD, browser HUD, headless logger) can subscribe without changing a single line of flight software.
  - Backpressure handling when a UI renders at `60 Hz` while telemetry arrives at `100 Hz`.
