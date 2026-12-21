# Headset to bridge wire format (version 1)

This is the protocol between the visionOS app and the Mac bridge. It is our own
format and has nothing to do with Beni's protocol, which only the bridge speaks.

One UDP socket on the bridge, default port **47800**. The headset sends control
packets to it. The bridge sends status and video back to the source address of
the most recent valid control packet. One headset at a time: a second address is
ignored until the current one has been silent for 2 seconds. The CLI requires a
fixed headset IPv4 address for every non-mock stream. Only control packets from
that address may establish a session. Use an isolated trusted network because
this protocol has no encryption or cryptographic peer authentication.

All integers are little-endian. Every packet starts with the same 4-byte header.

| Offset | Type | Field | Value |
| --- | --- | --- | --- |
| 0 | u16 | magic | `0x4642` |
| 2 | u8 | version | `1` |
| 3 | u8 | type | 1 control, 2 status, 3 video fragment, 5 flash notice |

## Type 1: control (headset to bridge, 50 Hz, 28 bytes)

| Offset | Type | Field | Notes |
| --- | --- | --- | --- |
| 4 | u32 | seq | Increases by 1 per packet. Older or equal packets are dropped. |
| 8 | u64 | t_send_us | Headset clock, microseconds. Echoed back in status. |
| 16 | u8 | flags | bit0 deadman held, bit1 armed for actions, bit2 request keyframe, bit3 one-shot manual Camera request, bit4 accepts camera-mode status, bit5 inhibits aim and drive, bit6 supports the pose interlock |
| 17 | u8 | action_code | 0 none, 1 jump, 2 flip forward, 3 flip back, 4 flip left, 5 flip right |
| 18 | u16 | action_id | Counter. A change of value is one action request. |
| 20 | i16 | throttle | -1000 to 1000, forward positive |
| 22 | i16 | yaw | -1000 to 1000, right positive |
| 24 | i16 | head_pan | -1000 to 1000, right positive, full scale = robot pan limit |
| 26 | i16 | head_tilt | -1000 to 1000, up positive, full scale = robot tilt limit |

The bridge claims a new endpoint and establishes its session clocks only on a
released deadman with both drive axes centered. The first accepted control
from a new headset or after a control gap establishes the action counter.
Hand controls encode their hold-to-drive gesture
and confirmed stationary action using the same flags and axes.

An explicit manual Camera request uses one packet with bit3, bit4 and bit6 set and all axes, action code, deadman and armed flags clear. The peer must already have advertised bit4 on the same live connection. A held, repeated or replayed request cannot trigger another switch. A fresh ordinary release rearms the drive after the transition.

Real motion requires bit6 on every packet. Earlier clients can display video.
Bit5 (0x20) requests a stop without steering back to centre. A legacy packet
during a real control session disarms movement. Bit6 is a compatibility check.

## Type 2: status (bridge to headset, 10 Hz, 42 bytes)

| Offset | Type | Field | Notes |
| --- | --- | --- | --- |
| 4 | u32 | last_seq | Last control seq accepted |
| 8 | u64 | echo_t_send_us | `t_send_us` of that packet |
| 16 | u64 | bridge_time_us | Bridge wall clock when this status was sent |
| 24 | u8 | link_state | 0 disconnected, 1 connecting, 2 drive ready, 3 camera preview only, 4 camera aim only |
| 25 | u8 | safety_state | 0 idle (deadman released), 1 driving, 2 watchdog (control lost) |
| 26 | u16 | last_action_id | Last action id the bridge decided on |
| 28 | u8 | last_action_result | 0 none, 1 requested, 2 refused not armed, 3 refused moving or settling, 4 refused cooldown, 5 refused link or robot state, 6 refused deadman |
| 29 | u8 | speed_cap_pct | Throttle cap applied by the bridge, 0 to 100 |
| 30 | u16 | video_width | 0 if unknown |
| 32 | u16 | video_height | 0 if unknown |
| 34 | u64 | flash_us | Bridge clock of the last latency-test flash, 0 if none |
| 42 | optional u8 | camera_mode | Only sent to peers advertising control bit4. 0 unknown, 1 other mode with switch blocked, 2 switch available, 3 awaiting confirmation, 4 manual confirmed, 5 previous switch failed and retry available, 6 manual confirmed with pitch handoff unverified. |

Clock offset: when a status arrives at headset time `t_rx`, the round trip is
`t_rx - echo_t_send_us` (minus the up to 100 ms the bridge held it, so use the
minimum over many samples) and `offset = bridge_time_us - (echo + t_rx) / 2`
for the minimum-round-trip sample.

## Type 3: video fragment (bridge to headset, 22-byte header + payload)

| Offset | Type | Field | Notes |
| --- | --- | --- | --- |
| 4 | u32 | frame_no | Increases by 1 per access unit |
| 8 | u16 | frag_index | 0-based |
| 10 | u16 | frag_count | Fragments in this frame |
| 12 | u8 | flags | bit0 keyframe (IRAP, carries VPS/SPS/PPS), bit1 request a Beni Look timing receipt |
| 13 | u8 | reserved | 0 |
| 14 | u64 | bridge_rx_us | Bridge clock at local receipt, including capture or relay input |
| 22 | bytes | payload | Up to 1200 bytes of one H.265 Annex-B access unit |

Receiver rules: a frame is complete when all `frag_count` fragments of one
`frame_no` have arrived. When a fragment of a newer frame arrives, any older
incomplete frame is dropped. After any dropped or skipped frame the receiver
discards frames until the next keyframe and sets the request-keyframe flag in
its control packets.

The mock seeks to the next IRAP picture carrying VPS, SPS and PPS, wrapping
to the beginning if needed. It coalesces repeat requests for 200 ms. The SDK
adapter requests a keyframe on the live transport and preserves its original
bridge-receipt timestamp across the local helper and video queue. The capture and
gateway inputs wait for a naturally occurring keyframe. Their receipt time
excludes all upstream camera, Pilot, USB and encode delays. It cannot be used
as exposure time or as an estimate of complete motion-to-display latency.

## Type 5: flash notice (local tool to bridge, 12 bytes)

| Offset | Type | Field |
| --- | --- | --- |
| 4 | u64 | flash_us |

Sent by `tools/flash.py` on the same Mac. Accepted from 127.0.0.1 only.

## Bridge safety rules

These live in `bridge/benibridge/safety.py` and are covered by tests.

- The sequence and send timestamp must advance. A backwards send clock or a
  transit change of at least 150 ms relative to the fastest transit seen in
  this session disarms drive. The two machines can use different clock origins.
- A released deadman or 150 ms without fresh controls sets throttle and yaw to
  zero on the next 50 Hz stick tick. Transit delay counts against that budget.
  Healthy independent aim can continue on a deliberate deadman release. A fault
  cancels aim, neutralizes wheel and pan inputs and preserves the last absolute
  pitch channel. An active SDK helper also terminates on lost readiness or an
  expired 80 ms input lease.
- Loss of controls or robot readiness requires a new released, centered packet
  on a ready link before a held deadman can drive.
- The default throttle multiplier is 30% and the yaw multiplier is 60%.
- One new action ID can produce one request. Both deadman and armed must be
  set. Requested and applied drive axes must be zero for 500 ms, the adapter
  must permit actions, and at least 3 s must have elapsed since the previous
  request. Refused requests are consumed. Status value 1 reports a request to
  the adapter. Older v1 clients label this value “executed”.

## Optional viewer progress (type 6, 32 bytes)

Beni Look sends a numeric summary about once a second to the selected Mac during live viewing. After the four-byte header, seven little-endian unsigned 32-bit values give the last heartbeat sequence, status replies, assembled pictures, decoded pictures, GPU copies acknowledged, distinct uploads observed on an enabled panel during a render tick, and median milliseconds to GPU copy (0xffffffff if unknown). The last counter cannot establish physical scanout or wearer visibility.

Only the independent preview adapter consumes these reports, from its current peer near the latest accepted sequence. Progress cannot claim the endpoint, update control state or keep a session alive. It contains no poses, image data or identifiers.

## Optional panel receipt (type 7, 29 bytes)

Beni Look build 13 can acknowledge individual pictures during a stationary timing test. The Mac sets bit 1 on every fragment of each test picture. The decoder rejects a picture with inconsistent timestamps or flags across fragments. The ordinary launchers leave bit 1 clear.

| Offset | Type | Field |
| --- | --- | --- |
| 4 | u32 | Latest neutral heartbeat sequence |
| 8 | u32 | Video frame number |
| 12 | u64 | Original bridge receipt time in microseconds |
| 20 | u32 | Microseconds since bridge receipt using the clock offset at picture arrival |
| 24 | u32 | Round trip of the corresponding clock sample in microseconds |
| 28 | u8 | 0 for the first scene update with this upload on the enabled panel, 1 when stale video hides the panel |

The last visible upload identifies an expiry. An app close or background transition cannot satisfy the expiry check. The Mac matches frame number and timestamp to the same short trial, verifies sequence proximity and peer address, and rejects implausible timing. As with type 6 these packets never update the heartbeat or control state. Times are software estimates. UDP losses can leave events unconfirmed.
