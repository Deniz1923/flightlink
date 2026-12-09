# flightlink Binary Telemetry Protocol (`v1`)

All multi-byte integer and IEEE-754 floating-point fields are transmitted in **little-endian** byte order and serialized via `std::memcpy` / explicit byte shifts (never unaligned `reinterpret_cast` on raw wire buffers).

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
- **Trailer size:** `2` bytes (`CRC-16/CCITT-FALSE`, polynomial `0x1021`, init `0xFFFF`, no final XOR)
- **Maximum payload:** `256` bytes (`kMaxPayloadBytes = 256`)
- **Maximum frame size:** `266` bytes (`kMaxFrameBytes = 266`)

## 2. Message IDs

| `msg_id` | Name | Direction | Payload Contents |
|---:|---|---|---|
| `0x01` | `HEARTBEAT` | Bidirectional | `uint64_t timestamp_ns`, `uint8_t state`, `uint8_t flags` |
| `0x02` | `TELEMETRY_NAV` | UAV -> GCS | `timestamp_ns`, truth pos `(x,y,z)`, EKF pos `(x,y,z)`, EKF vel `(vx,vy,vz)`, `yaw_rad`, `fsm_state`, `gps_valid` |
| `0x03` | `SENSOR_RAW` | UAV -> GCS | `timestamp_ns`, `ax,ay,az`, `gx,gy,gz`, `gps_x,gps_y,gps_z`, `baro_alt`, `gps_fix` |
| `0x04` | `COMMAND` | GCS -> UAV | `uint8_t cmd_id` (`ARM`, `DISARM`, `START_MISSION`, `TRIGGER_RTL`, `EMERGENCY_LAND`), `float param0`, `float param1` |
| `0x05` | `FAULT_INJECT` | GCS/HIL -> UAV | `uint8_t fault_type` (`GPS_DENY`, `PACKET_LOSS`, `BIT_FLIP`, `WIND_GUST`), `float magnitude`, `uint32_t duration_ms` |
| `0x06` | `ACK` | Bidirectional | `uint16_t ack_seq`, `uint8_t result_code` |

## 3. Streaming Decoder FSM

Because serial (`PTY`) and fragmented streams do not guarantee packet boundaries, `FrameDecoder` consumes arbitrary chunks (`std::span<const std::byte>`) using an explicit state machine:

```text
SYNC_0 ('F') -> SYNC_1 ('L') -> HEADER (6 bytes) -> PAYLOAD (length bytes) -> CRC (2 bytes) -> EMIT
```

- Any invalid `version`, `length > kMaxPayloadBytes`, or `CRC` mismatch increments error counters (`bad_crc_count`, `malformed_count`) and resets immediately to `SYNC_0` to resynchronize cleanly on the next valid frame.
