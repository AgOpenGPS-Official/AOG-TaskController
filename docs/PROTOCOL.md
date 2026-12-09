# AOG-TaskController — Protocol Reference

This document describes the interfaces AOG-TaskController exposes to the rest of the system. The intended audience is anyone writing a client — AgOpenGPS (AgIO), AgValoniaGPS, or a generic ISOBUS controller — that needs to talk to the TC.

For Linux deployment of the TC itself (systemd, CAN setup, the daemon footprint), see [LINUX_DAEMON.md](LINUX_DAEMON.md). For the TC's threading model — which callbacks run on which thread, and what that means for any state you touch — see [CONCURRENCY.md](CONCURRENCY.md).

---

## 1. Overview

AOG-TaskController sits between two worlds:

```
   AgIO / AgValonia                 ISOBUS bus (CAN @ 250 kbps)
       (LAN/UDP)                    (sprayers, planters, TECU)
            │                                  │
            ▼                                  ▼
    ┌───────────────────────────────────────────────┐
    │           AOG-TaskController                  │
    │                                               │
    │  • UDP framing on subnet:8888 / .255:9999     │
    │  • ISO 11783 TaskController (Section Control) │
    │  • Optional ISO 11783-9 Tractor ECU (TECU)    │
    └───────────────────────────────────────────────┘
```

Three things to understand before reading the rest:

1. **All client traffic is UDP.** The TC speaks an AgIO-style framed UDP protocol on the LAN. There is no TCP, REST, or gRPC interface.
2. **The TC is the AgIO/AgValonia *peer*, not its client.** AgIO/AgValonia opens its sockets; the TC also opens its sockets; they exchange framed packets. Either can come up first.
3. **ISO 11783 is the source of truth for the CAN side.** The TC implements the ISOBUS Task Controller (Section Control, Generation 1, ISO 11783-10) using the [AgIsoStack++](https://github.com/Open-Agriculture/AgIsoStack-plus-plus) library. You do not need to know ISOBUS to *talk to the TC* — only to understand what it does on the bus.

---

## 2. UDP wire protocol

### 2.1 Packet framing

Every packet — both directions — uses the same frame:

```
 Offset  Size  Field        Notes
 0       2     Start         0x80 0x81 (big-endian sentinel)
 2       1     Source        Sender's logical address (see 2.2)
 3       1     PGN           Logical message id (see 2.5/2.6)
 4       1     Length        Number of payload bytes (N)
 5       N     Payload       N bytes, depends on PGN
 5+N     1     Checksum      Sum of bytes [Source .. last payload byte], mod 256
```

Total wire size is `N + 6` bytes. The maximum payload is currently 250 bytes (limited by the TC's 512-byte receive buffer). Most PGNs are ≤10 bytes; the outlier is `0xD6` (GPS/IMU data, see §2.5), which needs at least 39 bytes today.

**Checksum**: the TC validates inbound checksums. A packet whose checksum does not match is dropped together with the rest of its datagram. It is logged only if the sender is loopback or on the subnet; from any other sender it is dropped without a log line. The one exception is AgIO's fixed `0x47` on PGNs `0xC8`, `0xC9` and `0xCA`, which AgIO never recomputes.

### 2.2 Source addresses

Source byte identifies the logical sender of a frame. The conventions used today:

| Source | Logical sender |
|---|---|
| `0x7C` (124) | **GPS data from AgIO's NMEA parser** — sends PGN `0xD6` only (see §2.5). Not a separate device: AgIO builds this frame from the receiver's NMEA sentences. |
| `0x7F` (127) | **AgIO / AgValonia** (the GUI/host application) |
| `0x80` (128) | **AOG-TaskController** itself |

Other addresses appear on the ISOBUS side but are not used in UDP frames.

### 2.3 Ports and binding

The TC opens one UDP socket, bound to `0.0.0.0:8888`. It receives AgIO's subnet broadcasts (`<subnet>.255`), traffic sent to `127.0.0.1` (AgOpenWeb) and the subnet-detection PGN. `SO_REUSEADDR` is set.

Packets are accepted only from loopback or from senders inside the configured /24 subnet, except `0xC9` (subnet detection), which is accepted from anyone because AgIO sends it from outside the TC's current subnet. The first valid packet from a sender that is not trusted is logged, once per sender until the next subnet change.

The TC sends to **`<subnet>.255:9999`** as a broadcast. The "subnet" is configured via `settings.json` and can be overridden at runtime by the subnet-detection PGN.

### 2.4 NIC selection

On startup, and after each subnet-detection PGN, the TC enumerates network interfaces and picks the first IPv4 address whose first three octets match `settings.subnet`:

- **Linux/macOS**: via `getifaddrs(3)`.
- **Windows**: via the hostname-based Boost.Asio resolver.

The matched address is only what the TC shows as its IP; the socket itself listens on all interfaces. If no NIC matches, the TC shows loopback (`127.0.0.1`). Sends always go to `<subnet>.255:9999`, built from the configured subnet even when no NIC matches it; the OS picks the source address.

### 2.5 PGNs inbound (client → TC)

All PGNs sent **by AgIO/AgValonia to the TC** use source `0x7F`, except `0xD6` (GPS/IMU data), which AgIO's NMEA parser sends with source `0x7C`.

| PGN | Name | Length | Payload |
|---|---|---|---|
| `0xC9` (201) | Subnet detection | 5 | `[0xC9, 0xC9, IP0, IP1, IP2]` |
| `0xD6` (214) | GPS/IMU data | variable (≥39 used) | Only byte 38 (fix quality) is parsed today; rest of frame is currently unused. Source `0x7C`. |
| `0xE5` (229) | Section states (64 sections) | 8 | Bitfield: bit `8·j + i` of byte `j` is section `(8j + i)` ON/OFF |
| `0xEF` (239) | Machine data | variable | Only used as an AOG-liveness signal; payload not parsed. |
| `0xF1` (241) | Section control mode | 1 | `[mode]` where `1` = enabled, `0` = disabled |
| `0xF2` (242) | Process data | 6 | `[DDI_lo, DDI_hi, val0, val1, val2, val3]` — DDI is little-endian `uint16`; value is little-endian `int32` |
| `0xF3` (243) | Field name | variable | The open field's name as raw UTF-8; empty = field closed. |
| `0xF4` (244) | Guidance track context | 10 or 12 | Real-time AB-line/track guidance state, announced to implements as DDI 507-513 — see §5.4.1. |

#### `0xC9` — Subnet detection

Tells the TC which `/24` subnet AgIO/AgValonia lives on. The first two payload bytes are `0xC9 0xC9` (a magic to disambiguate from other PGNs that share the source). The next three bytes are the first three octets of AgIO's IP.

On receipt the TC sets and saves `settings.subnet = [IP0, IP1, IP2]` and re-runs NIC enumeration for the address shown in the UI. The socket stays bound to `0.0.0.0`, so nothing is rebound. Useful for plug-and-play scenarios where the host may move between subnets.

#### `0xD6` — GPS/IMU data

Built by AgIO's NMEA parser from the GPS receiver's NMEA sentences (serial and UDP input both go through it), source `0x7C` (not `0x7F`). No hardware sends this PGN directly.

AgIO always sends it to AOG over loopback, but only sends it to the module network on 8888 when the AgIO profile setting `setUDP_isSendNMEAToUDP` is on. That setting defaults to off and has had no UI since Feb 2024, so on a default AgIO install the TC never receives `0xD6`. This is tracked upstream in [AgOpenGPS#1231](https://github.com/AgOpenGPS-Official/AgOpenGPS/issues/1231).

The TC only reads byte 38: the fix-quality code (`0`=invalid, `1`=GPS, `2`=DGPS, `3`=PPS, `4`=RTK Fixed, `5`=RTK Float, `6`=Estimated, `7`=Manual, `8`=Simulated — the NMEA 2000 GNSS Method values DDI 514 uses). Values `0`–`8` are forwarded unchanged to implements as DDI 514 (GNSSQuality) — see §5.2.

Fallbacks when there is no usable fix-quality value:

| Case | Sent as DDI 514 | Why |
|---|---|---|
| AgIO reports a value above `8` | `1` | Not a defined GNSS Method; treated as the weakest real GNSS fix. |
| No `0xD6` received since the TC started | `1` | The default AgIO setup doesn't forward it to 8888 (see above), and Simulator mode doesn't produce it at all. `0` is avoided here because some implements gate TRACK/section control on GNSS quality being non-zero. |
| `0xD6` was received, but none in the last 2 s | `0` | The NMEA stream itself stopped (e.g. the receiver was unplugged), so the TC no longer claims a fix. This also happens when switching from a real receiver to Simulator mode mid-session, until the TC is restarted. |

#### `0xE5` — Section states

Reports the *actual* state of up to 64 sections. 8 bytes = 64 bits, one bit per section. The TC forwards these to the connected ISOBUS implement via the appropriate condensed work-state DDIs (DDI 160/161/290).

#### `0xF1` — Section control mode

`1` = automatic (TC drives the implement). `0` = manual (operator drives). The TC logs and propagates this to the implement.

#### `0xF2` — Process data

Wraps a single ISO 11783 DDI/value pair. The TC currently dispatches on these DDIs:

| DDI (decimal) | Name | TC behavior |
|---|---|---|
| `156` | Actual speed (mm/s) | Stored. If TECU enabled, broadcast as Ground/Wheel/Machine-selected speed (PGN 65256) + NMEA2000 SOG. Drives forward/reverse direction. Also produces J1939 PGN 65256 every 100 ms. |
| `597` | Total distance (mm) | Stored and displayed on the VT Status page. If TECU is enabled, also populated into Speed Messages distance fields. |
| Guidance line deviation | XTE (mm) | Converted to metres. Broadcast as NMEA2000 XTE (PGN 0x1F903) at 1 Hz. Also announced to implements as DDI 513 (GuidanceLineDeviation) — see §5.4.1. |

Unknown DDIs are silently ignored (PGN 0xF2 is the generic process-data channel — the TC will gain more DDIs over time).

#### `0xF3` — Field name

The whole payload is the open field's name as raw UTF-8 — no length prefix, no offset — up to 248 bytes (longer names are truncated). An empty payload means the field was closed, which also invalidates the current track context.

The TC maps each field name to a persistent 16-bit index, stored one `index,name` line per field in `field_registry.csv` next to `settings.json`. The index is folded into the upper 16 bits of DDI 508 (see `0xF4`), so a track's reference line ID stays unique across fields.

#### `0xF4` — Guidance track context

AOG's real-time AB-line/track guidance state. 12-byte payload (a 10-byte payload without the last field is also accepted):

```
 Byte 0    Sequence counter (0–255, wraps)
 Byte 1    Flags: bit0=valid, bit1=heading same way, bit2=curve mode
 Bytes 2-3 Guidance Reference Line ID (uint16 LE) — 0 = no active track
 Bytes 4-5 Actual Track Number (int16 LE, signed — can be negative and jump by more than 1)
 Bytes 6-7 Track Number Left (int16 LE, signed)
 Bytes 8-9 Track Number Right (int16 LE, signed)
 Bytes 10-11 Swath Width in mm (uint16 LE) — distance between adjacent tracks; 0 = not reported
```

AOG sends this **only when the guidance state actually changes** — there is no heartbeat. The TC rejects any packet whose sequence number isn't strictly ahead of the last accepted one (catches duplicates, freezes, and reordered/stale UDP delivery).

**Track-number offset:** the TC adds `+1` to all three track numbers (current/left/right) before announcing them — confirmed by field testing, not documented anywhere on AOG's side. As sent raw by AOG, a tramline implement's own on-board phase (which pass of N is "on") was consistently one pass out of sync with AOG's own intended on/off state, for both left and right passes; a uniform `+1` (independent of sign) brought them into agreement. See `GuidanceTrackProvider::parse()` (`AOG_TRACK_NUMBER_OFFSET`).

### 2.6 PGNs outbound (TC → client)

All PGNs sent **by the TC to AgIO/AgValonia** use source `0x80`.

| PGN | Name | Length | Frequency | Payload |
|---|---|---|---|---|
| `0xDD` (221) | Hardware message | 2 + T | On event | `[duration, colour, text0, text1, ...]` — `T` = UTF-8 text bytes |
| `0xF0` (240) | Section heartbeat / state | 2 + ⌈N/8⌉ | 100 ms | `[mode, num_sections, byte0, byte1, ...]` |

#### `0xDD` — Hardware message

Displays a text banner across the top of the AgOpenGPS map so the operator can see TC state that would otherwise only reach the console log. Payload:

- byte 0: `duration` — see the caveat below
- byte 1: `colour` — `0` renders a Salmon background (alert), any other value renders Bisque (info). The TC sends `1` for info.
- bytes 2..: the message text, UTF-8, **not** NUL-terminated

The frame's `Length` field is therefore `text_bytes + 2`, and AOG reads exactly `Length - 2` bytes starting at wire offset 7. The TC caps text at 60 bytes and truncates on a UTF-8 character boundary — splitting a multi-byte sequence would render as U+FFFD, and the display label clips long text anyway.

**`duration` is frames, not seconds.** AOG stores `duration × 10` into a counter that it decrements once per OpenGL render tick, so the banner lasts `duration × 10` redraws — roughly `duration` seconds at AOG's nominal 10 Hz, but it stretches or shrinks with frame rate. **A condition that persists must be re-sent**; do not send once with a large duration and expect the banner to hold. The operator can also dismiss a banner early by clicking it.

**AgOpenGPS ignores the source byte for this PGN** — it dispatches on the PGN byte alone. The TC still sends `0x80` per §2.2.

**Display is opt-in on the AOG side.** AgOpenGPS drops these frames unless *Config → Data → Hardware Messages* is enabled; the setting defaults to **off**. A correct implementation looks like a no-op until it is switched on, which is the first thing to check when testing. There is no corresponding TC-side setting — the TC always sends.

Messages the TC currently emits:

| Text | Colour | Duration | Trigger |
|---|---|---|---|
| `Implement: <name> (<n> sections, <w> m)` | Info | 5 | An implement with sections registers. The `, <w> m` clause is omitted when the DDOP has no usable geometry. |
| `Implement lost: <name>` | Alert | 10 | A previously seen implement disappears from the client list. |
| `TC address conflict: preferred address in use` | Alert | 20 | Another control function claiming `NAME::Function::TaskController` holds address `0xF7`. Re-sent every 15 s while true. |
| `TC address conflict resolved` | Info | 5 | The above clears. |
| `TECU failed to claim address 240` | Alert | 10 | Once at startup, when the TECU is enabled but could not claim its fixed address. |

The conflict messages surface on the operator's screen what the TC already writes to its console log; the console warning remains and keeps its own 30 s throttle.

#### `0xF0` — Section heartbeat / state

Sent every 100 ms for each connected ISOBUS implement that has sections. The payload is:

- byte 0: `1` if section control is enabled (auto), `0` if disabled (manual)
- byte 1: `num_sections` (the implement's section count)
- bytes 2..: bitfield of *actual* section ON/OFF states (1 bit per section, LSB-first within each byte)

If no implement is currently connected (or none have sections), and `aogHeartbeatEnabled` is `true` in `settings.json`, the TC still sends `0xF0` with `num_sections = 0` and no bitfield — a pure "I'm alive" beacon so AgIO can light up its ISOBUS indicator.

> **Compatibility note:** AgOpenGPS releases **before v6.8.2 beta 5** do not handle the `num_sections = 0` heartbeat correctly. Set `aogHeartbeatEnabled: false` in `settings.json` if pairing with an older AOG. AgValonia and AOG ≥ v6.8.2 beta 5 are fine.

---

## 3. Settings reference

The TC reads `settings.json` from a per-user config directory:

| OS | Path |
|---|---|
| Windows | `%APPDATA%\AOG-TaskController\settings.json` |
| Linux | `$XDG_CONFIG_HOME/AOG-TaskController/settings.json` (or `~/.config/AOG-TaskController/settings.json` if `XDG_CONFIG_HOME` is unset) |
| macOS | `~/Library/Application Support/AOG-TaskController/settings.json` |

```json
{
    "subnet": [192, 168, 5],
    "tecuEnabled": true,
    "nmeaSendEnabled": true,
    "aogHeartbeatEnabled": true,
    "vtEnabled": true,
    "tcVersion": 3,
    "tcNumber": 1,
    "languageCode": "en",
    "countryCode": "US"
}
```

| Key | Type | Default | Description |
|---|---|---|---|
| `subnet` | `int[3]` | `[192, 168, 5]` | First three octets of the LAN AgIO/AgValonia lives on. Used for NIC selection and broadcast destination. |
| `tecuEnabled` | `bool` | `true` | `true`: the TC is the tractor's Tractor ECU, the primary at address 240 (Speed Messages, NMEA2000, Class 1 BasicTractorECUServer), stepping down if the tractor has one after all. `false`: for tractors with their own TECU; the TC's TECU is a secondary that only adds what the tractor's lacks, and everything when there is none. See §5.7. |
| `nmeaSendEnabled` | `bool` | `true` | Enable cyclic NMEA2000 COG/SOG transmission (not while another Tractor ECU sends it, §5.7). The VT disables this control when no TECU interface exists. |
| `aogHeartbeatEnabled` | `bool` | `true` | Send `0xF0` heartbeat to AgIO/AgValonia every 100 ms even with no implement. Disable for AOG < v6.8.2 beta 5. |
| `vtEnabled` | `bool` | `true` | Register the Virtual Terminal client and display the TC UI when a VT is present. |
| `tcVersion` | `integer` | `3` | Task Controller version code (`0`=DIS, `1`=FDIS.1, `2`=First Edition, `3`=Second Edition Draft, `4`=Second Published Edition). |
| `tcNumber` | `integer` | `1` | Task Controller number, `1`–`32` (ISO 11783-10: the TC NAME's function instance + 1). Set `2` or higher when the tractor already has a TC, so implements can tell the two apart. `0` picks the first number no other TC on the bus has, which adds about 1.4 s to startup. Takes effect after restart. |
| `languageCode` | `string` | `"en"` | Two-character language code advertised through the ISOBUS language interface. |
| `countryCode` | `string` | `"US"` | Two-character country code advertised through the ISOBUS language interface. |

Unknown keys are ignored. Settings updates are written to a temporary file and atomically renamed over `settings.json`; the previous file is preserved if writing fails.

---

## 4. Command-line reference

```
AOG-TaskController [options]
```

| Flag | Default | Description |
|---|---|---|
| `--help` | — | Print usage and exit. |
| `--version` | — | Print git-describe version (with `-dirty` suffix on a dirty tree) and exit. |
| `--can_adapter=<name>` | none | CAN driver. One of: `peak-pcan`, `innomaker-usb2can`, `rusoku-toucan`, `sys-tec-usb2can`, `candlelight` (alias `gs_usb`; candleLight/gs_usb firmware over WinUSB) (all Windows), `socketcan` (Linux), `proemion` (Proemion CANlink protocol over TCP, Windows and Linux; test builds only, it needs an AgIsoStack driver that is not merged upstream yet). **Required** — the TC will not start without a driver. |
| `--can_channel=<id>` | — | Driver-specific channel. Numeric (`1`, `2`, ...) for Windows USB adapters (for `candlelight`, which adapter when several are plugged in; empty = `1`); interface name (`can0`, `vcan0`) for SocketCAN; `<ip-or-host>[:port]` for `proemion` (port defaults to 30000). |
| `--log_level=<lvl>` | — | One of `debug`, `info`, `warning`, `error`, `critical`. Filters AgIsoStack log output. |
| `--log2file` | off | Also write all output to `<config>/logs/AOG-TaskController_YYYY-M-D_H-M.log`. |

---

## 5. ISOBUS / CAN side overview

This section is for context. The TC implements the bus side according to ISO 11783 — that standard, plus the AgIsoStack documentation, is the authoritative reference.

### 5.1 What the TC presents on the bus

Two control functions, both claiming addresses via standard J1939-81 address claim (with the 250 ms post-claim quiet period enforced):

| CF | NAME function | Address | Notes |
|---|---|---|---|
| Task Controller | `TaskController` (function code 61) | Preferred `247` (ISO 11783-10 MappingComputer). Walks if claimed. | Always present. |
| Tractor ECU | `TractorECU` (function code 134) | `240` as the primary; an arbitrary address (preferred `128`) as a secondary, see §5.7. | Primary with `tecuEnabled: true`, secondary with `false`. |

Common NAME fields: Industry Group `2` (Agricultural), Device Class `0`, Manufacturer Code `1407`, Identity `20`. Override these in `app.cpp` if you fork.

### 5.2 What the TC sends on the bus

| PGN | Cadence | Producer | Purpose |
|---|---|---|---|
| `0xCB00` (Process Data) | 2 s | TC | ISO 11783-10 B.8.1 Task Controller Status. Status byte bit 1 = task totals active. |
| `0x1F903` (NMEA2000 XTE) | 1 Hz | TC | Cross-track error, derived from AOG's guidance-line deviation PGN. |
| `0xFEE8` (PGN 65256 Speed/Direction) | 100 ms | TECU | Ground/Wheel/Machine-selected speed + machine direction, J1939 format. Only when TECU enabled, and not while another Tractor ECU sends it (§5.7). |
| `0xFC8E` (Control Function Functionalities) | At claim + periodic | TC | Announces TaskControllerBasicServer (v1), TaskControllerSectionControlServer (v1, 1 boom / 64 sections) and functionality 27, the Task Controller TRACK server (v1). See §5.4.2. |
| `0xFC8E` (Control Function Functionalities) | At claim + periodic | TECU | Announces Class 1 BasicTractorECUServer (no options). |
| `0xFE48`, `0xFE49`, `0xF022` (PGN 65096, 65097, 61474) | 100 ms | TECU | Wheel-based speed, ground-based speed, machine selected speed (with distance and direction). As a secondary, only those no other Tractor ECU provides (§5.7). |
| `0xFE09` (PGN 65033 Tractor Facilities) | Power-up + on request, and when it changes | TECU | 8-byte facility bitmask advertising which PGNs the TECU actually broadcasts. See §5.6. |
| `0xFEE6` (PGN 65254 Time/Date) | On request only (ISO 11783-7 B.1) | TECU | UTC from the PC clock plus the local offset, including daylight saving time. A secondary TECU leaves requests to a Tractor ECU that provides it. |
| NMEA2000 COG/SOG | Periodic | TECU | Optional course/speed over ground. Not while another Tractor ECU sends it (§5.7). |
| GNSS Quality (DDI 514, via `0xCB00` Process Data) | 250 ms | TC | GPS fix quality from AgIO (PGN `0xD6`, see §2.5), sent to each client whose DDOP declares DDI 514 as settable. Falls back to `1` if `0xD6` has never arrived, and to `0` once it stops arriving (see §2.5). |
| Guidance track data (DDI 507-513, via `0xCB00` Process Data) | 250 ms, while AOG has a valid track | TC | Track number, adjacent tracks, reference line, swath width and line deviation from AOG's PGN `0xF4`/`0xF2`, sent to each client whose DDOP declares them as settable. See §5.4.1. |
| Track control level and state (DDI 506, 515, via `0xCB00` Process Data) | Level once, state on each AOG section-control mode packet | TC | The track control level the TC picked, then the on/off state — only to clients that completed the negotiation. See §5.4.2. |

The TC also receives all ISOBUS Process Data (PGN 0xCB00) and Section Control commands from connected implements.

### 5.3 What the TC handles inbound from implements

- **Device Descriptor Object Pool (DDOP)** uploads from clients (stored per client).
- **Condensed actual work-state DDIs** (160, 161, 290, plus the extended range 16001–16016 per the standard): mapped into the per-client section model and forwarded to AgIO/AgValonia as PGN `0xF0`.
- **Section control state DDI**: tracked per client.
- **Track control DDIs (505, 506, 515)**: negotiated and tracked per client — see §5.4.2.
- **Process data acknowledges (PDACK)**: logged.
- **PGN 65033 requests**: answered with the Tractor Facilities response (§5.6). An implement may also send PGN 65032 (Required Tractor Facilities) to advertise what it needs; the TC logs this at debug level and answers with PGN 65033.

### 5.4 ISOBUS feature scope

| Capability | Value |
|---|---|
| ISO 11783-10 version | 2 (Second Edition) |
| Generation | 1 (TC-SC), plus TRACK (Track Control) Level 1 |
| Max booms | 1 |
| Max sections | 64 |
| Supported DDIs | 160 / 161 / 290 (condensed section setpoint and actual states); 505 / 506 / 515 (track control, see §5.4.2); 507-511 / 513 / 514 (guidance data, see §5.4.1); plus speed/distance/guidance DDIs from the tractor side |

#### 5.4.1 Guidance data sent to implements

The TC pushes guidance data to each client whose DDOP declares the DDI as settable. Clients can't request values from the TC, so a DDI a client doesn't declare, or declares as not settable, is never sent to it. Only clients with sections (implements, not tractors) are considered, as with the other DDI mappings.

| DDI | Name | Sent when |
|---|---|---|
| 507 | GuidanceTrackSequenceNumber | Valid track. Increments whenever the actual track number or the reference line ID changes — not on section-control toggles. |
| 508 | UniqueGuidanceReferenceLineID | Valid track. AOG's 16-bit reference line ID in the low 16 bits, the persistent field index (see `0xF3`) in the high 16 bits. |
| 509 | ActualGuidanceTrackNumber | Valid track. Signed; can be negative and can jump by more than 1 in a single update (e.g. skipping several tracks on a headland turn). |
| 510 / 511 | GuidanceTrackNumberToTheRight / ...ToTheLeft | Valid track. |
| 512 | GuidanceLineSwathWidth | Valid track, and AOG reported a non-zero swath width in `0xF4`. AOG's track spacing (tool width minus overlap), the same spacing the track numbers are derived from. |
| 513 | GuidanceLineDeviation | Valid track. AOG's XTE in mm (PGN `0xF2`, see §2.5). |
| 514 | GNSSQuality | Always — see `0xD6`. |

"Valid track" means the TC holds an accepted PGN `0xF4` payload with the valid flag set, a non-zero reference line ID, and an open field (PGN `0xF3`) to scope the ID to. Since AOG only sends `0xF4` on change, validity is *not* cleared just because no new `0xF4` has arrived; it is cleared only by an explicit "guidance off" packet, by the field closing, or by AOG disconnecting entirely (no packets of any kind for 3 s).

#### 5.4.2 Track control level negotiation

At TC control-function claim, PGN 64654 (Control Function Functionalities, source = the TC's own address — see §5.2) announces functionality 27, the Task Controller TRACK server, to tell implements this TC supports track control.

For each client whose DDOP declares DDI 505 and 506 the TC negotiates a level:

1. The implement reports DDI 505 (`SupportedTrackControlLevels`) as a **bitmask** (bit 0 = Level 1, bit 1 = Level 2, bit 2 = Level 3).
2. The TC writes DDI 506 (`SetpointTrackControlLevel`) back as an **enum** (`0` = no common level, `1` = Level 1, `2` = Level 2, `3` = Level 3). Only Level 1 is implemented, so this is `1` whenever the implement supports Level 1, even if it also advertises Level 2 or 3.
3. The implement's DDI 506 echo completes the negotiation, if it echoes `1`.

Only DDI 515 (`TrackControlState`: `0` = manual/off, `1` = automatic/on) depends on the negotiation: it is written to clients that completed it, each time AOG's section control mode (PGN `0xF1`, see §2.5) arrives. The guidance data in §5.4.1 is sent whether or not a client negotiated a level.

### 5.5 Virtual Terminal UI

The roughly 12 KB VT object pool is embedded in the executable, so deployment does not require a separate `AOG_TC.iop` file. The committed `src/AOG_TC.iop` remains its build-time source of truth, while `src/AOG_TC.iop.h` contains the ISO-Designer-generated object IDs and authored geometry.

The pool was authored for a 480-pixel data mask and an 80-pixel softkey designator. The client asks AgIsoStack to scale both before initialization, and includes that scaling contract in the VT cache version so a terminal cannot reuse a pool cached by an older unscaled build. The UI defines five virtual navigation softkeys; terminals with fewer than five physical softkeys must support paging.

At connection, the TC logs the VT version, screen dimensions, softkey dimensions, and virtual/physical softkey counts. It warns when fewer than five virtual softkeys are available. If a VT address is detected but the client has not connected after 30 seconds, it logs the reported capabilities and recovery guidance. Clear the terminal's stored/cached object pools first when diagnosing an upload failure, because stale pools and full non-volatile pool storage can prevent an otherwise compatible upload.

### 5.6 Tractor Facilities (PGN 65033)

When the TECU is enabled, the TC responds to PGN 65033 requests (ISO 11783-7 B.24.3) and broadcasts the response once on power-up. The 8-byte payload is a bitfield where each bit signals that the TECU actually transmits the corresponding PGN at its defined repetition rate.

**Facilities advertised (bits set to 1):**

| Byte | Bit(s) | Facility | Condition |
|---|---|---|---|
| 1 | 8,7 | TECU class | Always `00` (Class 1). |
| 1 | 2 | Ground-based speed (PGN 65097) | The TECU sends it: always as the primary; as a secondary only if no other Tractor ECU provides it (§5.7). |
| 1 | 3 | Wheel-based speed (PGN 65096) | Same rule. |
| 3 | 8 | Time/date (PGN 65254) | Our TECU answers requests for it: as the primary always, as a secondary only when no lower Tractor ECU advertises or sends it. |
| 3 | 7,6 | Ground-based distance + direction | Same as ground-based speed. |
| 3 | 5,4 | Wheel-based distance + direction | Same as wheel-based speed. |
| 5 | 3 | Selected speed (machine selected speed, PGN 61474) | Same rule. |

**Facilities NOT advertised (bits always 0):**

- Engine speed — no engine CAN access.
- Power management — no key switch or power timer signals.
- Hitch position / in-work / draft — the hydraulic lift output is a command we issue, not measured feedback; implements would trust it for work-state logic.
- PTO shaft speed / engagement — no PTO sensor.
- Lighting — no lighting controller.
- Language command storage (PGN 65039) — not broadcast by the TECU.
- Auxiliary valve commands / status — no valve interface.
- Selected speed control — the TECU does not accept Machine Selected Speed Command (PGN 64835).
- Navigation position data / high-output position — NMEA 2000 position PGNs are not forwarded over Fast Packet.
- Front hitch / PTO — no front hitch or PTO sensors.
- All reserved bits (byte 2 bits 2–1, byte 4 bits 3–1, byte 5 bit 5, byte 7, byte 8 including the reserved-bit indicator at bit 1).

**Default payload** (TECU enabled as the primary): `[0x06, 0x00, 0xF8, 0x00, 0x04, 0x00, 0x00, 0x00]`. The message is sent at priority 3 (ISO 11783-7 B.24.3 default).

**PGN 65032 (Required Tractor Facilities):** When an implement broadcasts what it needs, the TC logs the request at debug level and answers with one PGN 65033 (ISO 11783-9, 4.4.2.1). Requests from several implements within 250 ms share one answer. The response is not modified based on the implement's requirements — a facility bit is set to 1 only when backed by a live broadcast.

### 5.7 Sharing the bus with a tractor's Tractor ECU

ISO 11783-9:2012 §4.4.2.1 allows several Tractor ECUs on the implement bus. The one with function instance 0 is the primary; one with a higher instance "shall not provide any messages which are provided by a Tractor ECU with a lower function instance", requests PGN 65033 from those, and sets only the facility bits they lack (the standard's example is a display adding ground-based speed from GNSS to a tractor without radar).

- **`tecuEnabled` picks the role.** `true`: AOG is the tractor's TECU. At startup the TC's own address claim makes every control function on the bus announce itself; if no other Tractor ECU (function code 134) is there, our TECU claims `240` as the primary (function instance 0) and sends everything in §5.2, otherwise it starts as a secondary. `false` ("the tractor has its own TECU"): always a secondary at an arbitrary address, with a function instance above every Tractor ECU on the bus. With no other Tractor ECU there, every message is a gap and it sends them all; once the tractor's appears, it cuts back to what that one lacks.
- **Never taking `240` from a tractor:** our TECU NAME is arbitrary-address-capable in both roles. That is the most significant NAME bit, so in an address claim contest for `240` our primary loses to a fixed-address Tractor ECU and moves elsewhere, instead of knocking the tractor's ECU off the bus.
- **Stepping down at runtime** (`tecuEnabled: true`): once a second the TC checks for other Tractor ECUs. If another one with function instance 0 appears while ours is the primary, or ours lost `240`, our TECU is rebuilt as a secondary above every Tractor ECU's function instance. Another secondary appearing is no reason to step down. The operator sees a hardware message ("Tractor ECU found: AOG adds only missing data").
- **What a secondary sends:** nothing until the other Tractor ECUs have answered PGN 65033 (and at least 1 s has passed) or 2.5 s have passed. Then each of ground-based speed, wheel-based speed, machine selected speed, J1939 vehicle direction/speed and NMEA 2000 COG/SOG is sent only if no Tractor ECU with a lower function instance advertises it in PGN 65033 *and* none has sent it in the last 3 s. Answering requests for time/date follows the same rule, except that a lower Tractor ECU that has sent time/date counts as providing it until it leaves the bus: it may only send it when asked, so no time window would do. Time/date is advertised only while it can be answered (request handler registered, PC clock between 1985 and 2235). Only lower instances count, so two secondaries never wait on each other. Its PGN 65033 advertises exactly what it sends, and is re-sent when that changes.
- A secondary does not step back up to primary if the tractor's Tractor ECU leaves; it then sends everything, still as a secondary.

---

## 6. Example clients

These examples talk to a TC listening on subnet `192.168.5.x`. Adjust the broadcast address to your LAN.

### 6.1 Python — minimal heartbeat sender + section reader

```python
"""
Sends a subnet-detection packet, then prints every PGN 0xF0 heartbeat
that the TC broadcasts. Useful for confirming the TC is alive on your LAN.
"""
import socket
import struct
import threading

TC_HOST_BCAST = ("192.168.5.255", 8888)
LISTEN_PORT = 9999
SRC_AGIO = 0x7F
PGN_SUBNET_DETECT = 0xC9
PGN_SECTION_HEARTBEAT = 0xF0

def frame(src: int, pgn: int, payload: bytes) -> bytes:
    header = bytes([0x80, 0x81, src, pgn, len(payload)])
    crc = sum(header[2:] + payload) & 0xFF
    return header + payload + bytes([crc])

def announce_subnet():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    # IP0 IP1 IP2 = first three octets of OUR (AgIO/AgValonia) IP
    payload = bytes([0xC9, 0xC9, 192, 168, 5])
    s.sendto(frame(SRC_AGIO, PGN_SUBNET_DETECT, payload), TC_HOST_BCAST)
    s.close()

def listen():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("0.0.0.0", LISTEN_PORT))
    while True:
        data, addr = s.recvfrom(512)
        if len(data) < 6 or data[0] != 0x80 or data[1] != 0x81:
            continue
        src, pgn, length = data[2], data[3], data[4]
        payload = data[5:5 + length]
        if pgn == PGN_SECTION_HEARTBEAT:
            mode = "AUTO" if payload[0] == 1 else "MANUAL"
            n = payload[1]
            states = []
            for i in range(n):
                byte = payload[2 + (i // 8)]
                states.append("1" if byte & (1 << (i % 8)) else "0")
            print(f"{addr[0]}  heartbeat  mode={mode}  sections={n}  bits={''.join(states) or '(none)'}")

threading.Thread(target=listen, daemon=True).start()
announce_subnet()
import time; time.sleep(60)
```

### 6.2 C# — frame builder for AgValonia / .NET

```csharp
// Reusable AgIO/AgValonia frame builder. Targets .NET 8+.
// Drop into a System.Net.Sockets.UdpClient and you're done.

using System;

public static class TaskControllerFrame
{
    public const byte SrcAgio = 0x7F;
    public const byte SrcTc   = 0x80;

    public const byte PgnSubnetDetect      = 0xC9;
    public const byte PgnSectionStates     = 0xE5;
    public const byte PgnSectionControl    = 0xF1;
    public const byte PgnProcessData       = 0xF2;
    public const byte PgnSectionHeartbeat  = 0xF0;

    /// <summary>Build a complete framed packet ready for UdpClient.Send.</summary>
    public static byte[] Build(byte src, byte pgn, ReadOnlySpan<byte> payload)
    {
        if (payload.Length > 250)
            throw new ArgumentException("payload too large");

        var buf = new byte[6 + payload.Length];
        buf[0] = 0x80;
        buf[1] = 0x81;
        buf[2] = src;
        buf[3] = pgn;
        buf[4] = (byte)payload.Length;
        payload.CopyTo(buf.AsSpan(5));

        int sum = 0;
        for (int i = 2; i < 5 + payload.Length; i++) sum += buf[i];
        buf[5 + payload.Length] = (byte)(sum & 0xFF);
        return buf;
    }

    /// <summary>Tell the TC which subnet AgValonia lives on.</summary>
    public static byte[] SubnetDetect(byte ip0, byte ip1, byte ip2) =>
        Build(SrcAgio, PgnSubnetDetect, new byte[] { 0xC9, 0xC9, ip0, ip1, ip2 });

    /// <summary>Enable (true) or disable (false) automatic section control.</summary>
    public static byte[] SectionControlMode(bool enabled) =>
        Build(SrcAgio, PgnSectionControl, new byte[] { (byte)(enabled ? 1 : 0) });

    /// <summary>Set the actual ON/OFF state of up to 64 sections.</summary>
    public static byte[] SectionStates(ulong bitmap)
    {
        var b = new byte[8];
        for (int i = 0; i < 8; i++) b[i] = (byte)(bitmap >> (i * 8));
        return Build(SrcAgio, PgnSectionStates, b);
    }

    /// <summary>Send a single process-data (DDI, value) pair to the TC.</summary>
    public static byte[] ProcessData(ushort ddi, int value)
    {
        var p = new byte[6];
        p[0] = (byte)(ddi & 0xFF);
        p[1] = (byte)(ddi >> 8);
        p[2] = (byte)(value);
        p[3] = (byte)(value >> 8);
        p[4] = (byte)(value >> 16);
        p[5] = (byte)(value >> 24);
        return Build(SrcAgio, PgnProcessData, p);
    }
}
```

### 6.3 Quick command-line sanity check

```bash
# Listen for TC heartbeats with a one-liner (Linux/macOS):
nc -ul 9999 | xxd | head

# Send a subnet-detect packet with socat:
printf '\x80\x81\x7f\xc9\x05\xc9\xc9\xc0\xa8\x05\x4c' | socat - UDP-DATAGRAM:192.168.5.255:8888,broadcast
```

(The CRC byte `0x4c` is `0x7F + 0xC9 + 0x05 + 0xC9 + 0xC9 + 0xC0 + 0xA8 + 0x05` = `0x44C`, mod 256.)

---

## 7. Future direction

- The CRC is checked: a packet with a wrong CRC is dropped with the rest of its datagram, except AgIO's fixed `0x47` on `0xC8`/`0xC9`/`0xCA` (see §2.1).
- New DDIs are routinely added to PGN `0xF2`. The set in §2.5 is a snapshot — check `src/app.cpp` for the current dispatcher.
- macOS builds are not in CI yet, but the source compiles cleanly on macOS (with `CAN_DRIVER=MacCANPCAN`) and the config paths follow Apple conventions.
