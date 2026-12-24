# `.flbb` Blackbox File Format

The blackbox recorder (`flightlink::recorder::BlackboxRecorder`) writes CRC-protected binary flight logs and supports deterministic replay after crashes or truncated writes.

## File Layout

```text
Offset | Size | Field
-------+------+------------------------------------------------------------
0..3   | 4 B  | magic = "FLBB" (0x46, 0x4C, 0x42, 0x42)
4..5   | 2 B  | version (u16 LE, currently 1)
6..7   | 2 B  | flags (u16 LE, 0)
8..15  | 8 B  | start_timestamp_ns (u64 LE)
16..17 | 2 B  | header CRC-16/CCITT-FALSE over header bytes [0..15]
18..   | N B  | concatenated flightlink wire frames ("FL" framing + CRC-16 each)
```

Each telemetry/command frame is stored verbatim using the standard `encode_frame` wire format (`docs/protocol.md`), so replay can stream the body through the same `FrameDecoder` used on live links. There is no additional per-chunk length field: each frame is self-delimiting via its magic/header/length/CRC.

## Replay Guarantees

`BlackboxRecorder::read(path)` returns a `ReplayResult`:

- `valid_header`: magic, version and header CRC all verified.
- `frames`: every valid frame decoded before EOF; invalid-CRC frames are rejected and the decoder resynchronizes on the next `"FL"` magic.
- `bad_crc_frames` / `malformed_frames`: decoder counters for the whole file.
- `truncated_tail_bytes`: bytes of an incomplete frame left buffered at EOF, including a consumed first CRC byte (power-loss tolerance); earlier frames remain available.

`BlackboxRecorder::replay(path)` returns `read(path).frames`.

## Writer API

```cpp
BlackboxRecorder recorder;
recorder.open_write("flight.flbb", start_timestamp_ns);
recorder.append(encoded_frame);   // returns false on invalid frame or write error
recorder.flush();
recorder.close();
```

`flightlink-hil` optionally writes clean telemetry frames to a blackbox file via `--blackbox <path>`. `flightlink-uav --blackbox <path>` records clean telemetry/sensor/heartbeat frames from the real-time flight loop via a dedicated SPSC ring buffer and recorder thread so disk I/O never blocks the 100 Hz tick.
