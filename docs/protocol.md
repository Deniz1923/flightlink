# flightlink Binary Telemetry Protocol (`v1`)

All multi-byte integer and IEEE-754 floating-point fields are transmitted in **little-endian** byte order and serialized via explicit byte shifts (with `std::bit_cast` used only to map floating-point bit patterns to integers — never unaligned `reinterpret_cast` on raw wire buffers).

## 1. Frame Layout

```text
Byte Offset | Size | Field    | Description
------------+------+----------+---------------------------------------------
0..1        | 2 B  | magic    | 0x46, 0x4C ('F', 'L')
2           | 1 B  | version  | Protocol version (0x01)
3           | 1 B  | msg_id   | Message type identifier (see table below)
4..5        | 2 B  | seq      | Monotonic uint16 sequence number (wraps mod 65536)
6..7        | 2 B  | length   | Payload length in bytes (0 .. 256)
8..(8+N-1)  | N B  | payload  | Fixed-schema message payload
(8+N)..+1   | 2 B  | crc16    | CRC-16/CCITT-FALSE over bytes [2 .. 8+N-1]
```

- **Header size:** `8` bytes
- **Trailer size:** `2` bytes (`CRC-16/CCITT-FALSE`, polynomial `0x1021`, init `0xFFFF`, no final XOR; check vector `"123456789"` -> `0x29B1`)
- **Maximum payload:** `256` bytes (`kMaxPayloadBytes = 256`)
- **Maximum frame size:** `266` bytes (`kMaxFrameBytes = 266`)
- Typed decoders reject a frame whose `msg_id` or exact `length` does not match the expected schema.

## 2. Message IDs & Payload Schemas

All `f64`/`f32` fields are IEEE-754 little-endian. `Vec3` is three consecutive `f64` values `(x, y, z)` (24 bytes). `NavTelemetry` and enum values match `include/flightlink/link/messages.hpp`.

| `msg_id` | Name | Direction | Payload size | Payload layout (offsets in bytes) |
|---:|---|---|---:|---|
| `0x01` | `HEARTBEAT` | Bidirectional | 10 | `u64 timestamp_ns @0`, `u8 state @8`, `u8 flags @9` (`flags & 1` = GPS valid when emitted by UAV) |
| `0x02` | `TELEMETRY_NAV` | UAV -> GCS | 90 | `u64 timestamp_ns @0`, `Vec3 truth_pos @8`, `Vec3 ekf_pos @32`, `Vec3 ekf_vel @56`, `f64 yaw_rad @80`, `u8 fsm_state @88`, `u8 gps_valid @89` |
| `0x03` | `SENSOR_RAW` | UAV -> GCS | 89 | `u64 timestamp_ns @0`, `Vec3 accel_mps2 @8`, `Vec3 gyro_rps @32`, `Vec3 gps_pos_m @56`, `f64 baro_alt_m @80`, `u8 has_gps_fix @88` |
| `0x04` | `COMMAND` | GCS -> UAV | 9 | `u8 cmd_id @0`, `f32 param0 @1`, `f32 param1 @5` |
| `0x05` | `FAULT_INJECT` | GCS/HIL -> UAV | 9 | `u8 fault_type @0`, `f32 magnitude @1`, `u32 duration_ms @5` |
| `0x06` | `ACK` | Bidirectional | 3 | `u16 ack_seq @0`, `u8 result_code @2` |

### Command IDs (`cmd_id`)

| Value | Name | Behavior |
|---:|---|---|
| `1` | `ARM` | IDLE -> ARMED |
| `2` | `DISARM` | ARMED -> IDLE |
| `3` | `START_MISSION` | ARMED -> MISSION |
| `4` | `TRIGGER_RTL` | Active states -> LINK_LOSS_RTL (latched) |
| `5` | `EMERGENCY_LAND` | Any state -> EMERGENCY_LAND |

### Fault types (`fault_type`)

| Value | Name | `magnitude` semantics | `duration_ms` |
|---:|---|---|---|
| `1` | `GPS_DENY` | unused (`1.0`) | GPS dropout window |
| `2` | `PACKET_LOSS` | downlink drop probability per frame (`[0, 1]`) | window |
| `3` | `BIT_FLIP` | downlink bit-flip probability per payload bit (`[0, 1]`) | window |
| `4` | `WIND_GUST` | world +X wind magnitude in m/s | window |

### ACK result codes

`0 = OK`, `1 = REJECTED`, `2 = UNKNOWN_COMMAND` (unknown `cmd_id` or `fault_type`).

`ACK.ack_seq` echoes the `seq` field of the `COMMAND` or `FAULT_INJECT` frame being acknowledged.

## 3. Streaming Decoder FSM

Because serial (`PTY`) and fragmented streams do not guarantee packet boundaries, `FrameDecoder` consumes arbitrary chunks (`std::span<const std::byte>`) using an explicit state machine:

```text
SYNC_0 ('F') -> SYNC_1 ('L') -> HEADER (6 bytes) -> PAYLOAD (length bytes) -> CRC (2 bytes) -> EMIT
```

- Any invalid `version`, `length > kMaxPayloadBytes`, or `CRC` mismatch increments error counters (`bad_crc_count`, `malformed_count`) and resets immediately to `SYNC_0` to resynchronize cleanly on the next valid frame.
- `decoded_count()`, `bad_crc_count()`, `malformed_count()` and `buffered_bytes()` are available for diagnostics and blackbox tail handling.
- Auto-generated typed codecs in `flightlink/link/messages.hpp` build and validate frames for every message type.

## 4. Fault injection notes

`FaultInjector` is deterministic for a given seed and supports drop, bit-flip, duplicate, reorder (modelled as additional delay), base latency and latency jitter. The HIL scenario schema currently wires `fault.packet_loss_rate` and `fault.bitflip_rate`; they are applied to encoded telemetry wire bytes before decoding, allowing real CRC rejection/resynchronization to be counted in reports. Duplicate/reorder/latency/jitter knobs are exposed through the library API and covered by unit tests rather than scenario keys.

`flightlink-uav`'s `FAULT_INJECT` handler also applies `PACKET_LOSS` / `BIT_FLIP` to encoded outbound wire frames (nav, sensor and heartbeat) before transmission, so bit-flipped packets fail CRC at the receiver just like in the HIL runner. ACK frames are not faulted.
