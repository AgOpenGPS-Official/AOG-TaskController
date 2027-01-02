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
| `0x70` (112) | **RateController** — rate setpoints and DDI 158 on `0xF2`, rate channel info on `0xF4`, rate source choices on `0xF7`. Accepted only from this source |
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

All PGNs sent **by AgIO/AgValonia to the TC** use source `0x7F`, except `0xD6` (GPS/IMU data), which AgIO's NMEA parser sends with source `0x7C`. RateController's rate setpoints, DDI 158, `0xF4` and `0xF7` use source `0x70` and are ignored from any other source. AOG's own `0xF4` (Guidance Track Context, source `0x7F`, forwarded by AgIO) is ignored by the TC.

| PGN | Name | Length | Payload |
|---|---|---|---|
| `0x64` (100) | Corrected position | 16 or 24 | `[longitude f64, latitude f64, heading f64]` in degrees, little-endian. Older AOG versions send no heading. See below. |
| `0xC9` (201) | Subnet detection | 5 | `[0xC9, 0xC9, IP0, IP1, IP2]` |
| `0xD6` (214) | GPS/IMU data | variable (≥39 used) | `[longitude f64, latitude f64, dual-antenna heading f32 (not used), course f32]`, and the fix quality in byte 38. The rest is not used. Source `0x7C`. See below. |
| `0xE5` (229) | Section states (64 sections) | 8 | Bitfield: bit `8·j + i` of byte `j` is section `(8j + i)` ON/OFF |
| `0xF1` (241) | Section control mode | 1 | `[mode]` where `1` = enabled, `0` = disabled |
| `0xF2` (242) | Process data | 6 or 7 | `[DDI_lo, DDI_hi, val0, val1, val2, val3]` — DDI is little-endian `uint16`; value is little-endian `int32`. Rate setpoints add `[channel]` (see below) |
| `0xF3` (243) | Field name | variable | The open field's name as raw UTF-8; empty = field closed. Starts, resumes or pauses the field's task. |
| `0xF4` (244) | Guidance track context (from AgIO, source `0x7F`) | 12 | Real-time AB-line/track guidance state, announced to implements as DDI 507-513 — see §5.4.1. |
| `0xF4` (244) | Rate channel info | 3 + name | `[channel, DDI_lo, DDI_hi, name...]` — from RateController (source `0x70`); see "Rate channel info" below |
| `0xF7` (247) | Rate source choice | 14 (15 accepted) | `[NAME u64, element u16, DDI u16, mode, source]` — from RateController (source `0x70`); see "Rate source choice" below |

#### `0xC9` — Subnet detection

Tells the TC which `/24` subnet AgIO/AgValonia lives on. The first two payload bytes are `0xC9 0xC9` (a magic to disambiguate from other PGNs that share the source). The next three bytes are the first three octets of AgIO's IP.

On receipt the TC sets and saves `settings.subnet = [IP0, IP1, IP2]` and re-runs NIC enumeration for the address shown in the UI. The socket stays bound to `0.0.0.0`, so nothing is rebound. Useful for plug-and-play scenarios where the host may move between subnets.

#### `0x64` — Corrected position

AOG sends it with every GPS fix, and AgIO forwards it to 8888 by default. AgOpenWeb sends it only when "Send corrected position" is ticked under Network IO, which is off by default. It is the message GPS_Out uses for its "Roll Corrected" position.

It is the antenna position, corrected for roll and the antenna's sideways offset. It is **not** the pivot axle or the implement. AOG sends it without roll data too, then without the roll correction.

The TC uses the same rule for every sender: the corrected position from `0x64` while it arrives, else the receiver's own from `0xD6`, else none. Each is kept for 2 s. The log says which one is in use. By default AOG with AgIO gives `0x64`, and AgOpenWeb gives `0xD6`.

The TC sends it to the bus as NMEA 2000 position (PGN 129025 and 129029, see §5.2) while all of these are true:

- `nmeaSendEnabled` is on and the TC's Tractor ECU runs
- there is a valid position
- the last fix quality from `0xD6` is not `0`. When `0xD6` doesn't arrive, the position goes out with quality `1`
- no other device on the bus sent PGN 129025 or 129029 in the last 5 s; the TC also listens for 5 s before it starts

AOG's simulator sends `0x64` too, and nothing in the message says it is simulated. A simulated position goes out like a real one.

#### `0xD6` — GPS/IMU data

Built by AgIO's NMEA parser from the GPS receiver's NMEA sentences (serial and UDP input both go through it), source `0x7C` (not `0x7F`). No hardware sends this PGN directly.

AgIO always sends it to AOG over loopback, but only sends it to the module network on 8888 when the AgIO profile setting `setUDP_isSendNMEAToUDP` is on. That setting defaults to off and has had no UI since Feb 2024, so on a default AgIO install the TC never receives `0xD6`. This is tracked upstream in [AgOpenGPS#1231](https://github.com/AgOpenGPS-Official/AgOpenGPS/issues/1231). AgOpenWeb always sends it to the TC.

Its position is the antenna position as the receiver gave it, without roll or antenna offset correction. The TC uses it only while no `0x64` arrives, and not when the fix quality is `0`. The course is the receiver's course over ground. The dual-antenna heading is not used: it has no correction for how the antennas are mounted, AgOpenGPS and AgOpenWeb add that later. Without a course the TC has no heading.

Byte 38 is the fix-quality code (`0`=invalid, `1`=GPS, `2`=DGPS, `3`=PPS, `4`=RTK Fixed, `5`=RTK Float, `6`=Estimated, `7`=Manual, `8`=Simulated — the NMEA 2000 GNSS Method values DDI 514 uses). Values `0`–`8` are forwarded unchanged to implements as DDI 514 (GNSSQuality) — see §5.2.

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
| `397` | Actual speed (mm/s) | Stored. If TECU enabled, broadcast as Ground/Wheel/Machine-selected speed (PGN 65256) + NMEA2000 SOG. Drives forward/reverse direction. Also produces J1939 PGN 65256 every 100 ms. |
| `597` | Total distance (mm) | Stored and displayed on the VT Status page. If TECU is enabled, also populated into Speed Messages distance fields. |
| Guidance line deviation | XTE (mm × 100; 32000 mm = no distance to the line) | Broadcast as NMEA2000 XTE (PGN 0x1F903) at 1 Hz. Also announced to implements as DDI 513 (GuidanceLineDeviation) — see §5.4.1. |
| `1`, `6`, `11` | Setpoint volume (mm³/m²), mass (mg/m²) or count (/m²) per area application rate | Rate setpoint for a rate channel (see below). Not counted as AOG traffic. |
| `158` | Prescription control state | RateController's prescription request for a rate channel (see below): `0` = VR off, `1` = ask again, `2` = OffMap (an RC value, never an ISO 158 value). Not counted as AOG traffic. |

**Rate setpoints (DDI 1/6/11).** Sent by RateController (source `0x70`; DDI 1/6/11 and 158 from any other source are ignored) while its VR (Rx) button is on, one message per product, every 1 s and on change, in the DDI's ISO unit (e.g. 1 L/ha = 100 mm³/m² = DDI 1 value `10000` at 0.01 mm³/m² per bit). An optional 7th byte is the **rate channel**, `1`–`5` (RateController's product + 1); without it, channel 1. Other channel numbers are ignored.

- When a DDOP is activated, the TC lists every element with a settable DDI 1, 6 or 11 (log tag `[Rate]`) and matches each to a channel (see "Rate channel info"). For each it also finds DDI 158 (prescription control state), 287 (setpoint prescription mode, settable) and 288 (actual prescription mode) on the element or its nearest parent, and the default rate (DDI 3 / 8 / 13, a property, or process data the TC asks for and then on change). 158, 288 and a process-data default rate are asked for on change; a new default rate is sent at once to that element only while it is on its default rate (DEFAULT, FALLBACK, BLOCKED, NOT_RELEASED). **Nothing is sent to the implement for rates until RateController is heard** (any `0xF2` or `0xF4`): these subscriptions and requests, and those for the actual rate, total, width and area, go out then (and at once for an implement that connects later). A process-data default that hasn't arrived is asked for again every 1 s for 10 s from the first request, then every 10 s until it does (logged once at 10 s); an implement may not answer just after its pool is activated. This is per element of each connected implement, and it stops when the implement disconnects. The matches are logged at activation; on AOG an element without a channel ("no RC product of this type", "assignment needed") is shown only once RC's channel info is all in (2.5 s after RC is first heard), once per activation. An AOG user without RateController sees and sends nothing for rates.
- A setpoint goes only to elements on the channel's DDI that take RateController's rate (STARTING or ACTIVE below), when it changes and then every 1 s. Negative values are sent as 0.

**Prescription request (DDI 158).** `[0x9E, 0x00][int32 0, 1 or 2][channel]`. RateController sends `0` every 1 s per product while VR is off (only a change acts), `1` once for "Ask again", and `2` (**OffMap**) every 1 s while VR is on and the product is off the map (no zone; only the first acts). `0` is a real hand-back: 158 = 0 to the implement, which runs its own rate (normal under ISO, not a fault). **OffMap is a RateController command value only: it is never sent as, or to be read as, ISO DDI 158 = 2 (error).** The TC keeps 158 = 1 and sends 287 = 2 (Prescription Default) with the element's default rate as the setpoint; the implement applies it and reports 288 = 1.

**A shared 158 or 287.** DDI 158 and 287 are found on the rate element or its nearest parent that has them, so several rate elements can be under one 158 (often one on the boom over two bins) or one 287. Each rate element only says what it wants (the TC's rate, or the implement's own); each 158 and each 287 on the implement is commanded once for all the elements under it:
- **158 = 1 while any element under it wants the TC's rate** (STARTING, ACTIVE, DEFAULT, FALLBACK on a default rate), **0 only when none does.** Sent only when that changes (or on "Ask again"), and confirmed once (see "Confirming 158").
- **287 = 1 while any element under it is on the TC's rate** (STARTING, ACTIVE), 2 while all of those under the TC's control are on their default rate; sent only when that changes (and with each resend of an ON). An element on its default rate under 287 = 1 still gets its default as its setpoint: the numbers are right, only its label isn't.
- An element without 158 or 287 of its own is in a group of one: the same as an element with its own.

**Channel states, per element:**

| State | How it gets there | What the TC does |
|---|---|---|
| OFF | Start; RC sends 158 = 0 (VR off); the element leaves its channel, or its channel changes rate DDI | Its 158 goes to 0 once no element under it wants the TC's rate (else BLOCKED); no 0 setpoint, so the implement uses its own rate. An element without 158 gets no setpoint at all: its default rate once if it has one, else it keeps the last rate (`0xF5` states bit 3, logged and shown as an alarm hardware message once) |
| STARTING | A setpoint arrives for an element that is OFF, in FALLBACK, DEFAULT, BLOCKED or NOT_RELEASED; a new implement / DDOP; "Ask again" | 287 = 1 (if settable), 158 = 1, then the setpoint straight after; confirm. When its 158 is shared and already confirmed on: ACTIVE at once |
| ACTIVE | The implement reports 158 = 1. An element without 158 is ACTIVE at once | Setpoints as above |
| REFUSED | The implement reports 158 = 0, 2 or 3 (not installed) in answer to 158 = 1, or changes it to one of those by itself while the element wants the TC's rate, or never replies | Setpoints stop. Every element under that 158 that wanted the TC's rate is REFUSED together, with one log line and one alarm hardware message naming them (`[Rate] 158 on element 3: implement turned prescription control off (Bin 1, Bin 2)`). **Never asked again by the TC**; only RateController's "Ask again" restarts it |
| FALLBACK | Nothing from RateController for the channel for 3 s (no setpoint, no 158) while STARTING or ACTIVE | With a default rate: 287 = 2 and the default rate. Without: it wants the implement's own rate (158 = 0, or BLOCKED). Without either: no setpoint, it keeps the last rate (`0xF5` states bit 3). Alarm hardware message. The next setpoint starts it again |
| DEFAULT | RC sends OffMap for an element that isn't REFUSED; an element joins a channel that is off the map | 287 = 2 (if settable), 158 = 1, the default rate (re-sent when the implement reports a new one); confirm. Without a default rate: wants the implement's own rate (OFF, or BLOCKED); without 158 either: no setpoint, it keeps the last rate. A default the implement reports later (process data) puts it on that default then (also in FALLBACK). The next setpoint (back on the map) starts it again with 287 = 1. A refusal while DEFAULT makes it REFUSED |
| BLOCKED | The element wants the implement's own rate, but another element under the same 158 still wants the TC's rate, so the 158 stays 1 | Its default rate if it has one (re-sent when the implement reports a new one), else nothing: the implement holds the last rate. Never 0. Reported in `0xF5` (states bits 0 and 2). OFF when the 158 goes 0; the next setpoint or "Ask again" starts it again |
| NOT_RELEASED | The implement answered 1 or 2 to the 158 = 0 for the element | Rate as BLOCKED (`0xF5` states bit 1). The OFF isn't resent by itself; a later 0 or 3 from the implement makes it OFF; the next setpoint or "Ask again" starts it again. Logged and shown as an alarm hardware message, never as "no reply" |

**Confirming 158.** A lost command changes nothing, so the implement would report nothing. 1.25 s after each 158 command without the new state reported (ISO 11783-3 5.12.2 / 6.8), the TC requests 158; if that gets no reply within 1.25 s, it resends the command (for ON: 158 and, for each element under it that wants the TC's rate, 287 and its setpoint). After 3 commands without a reply, for ON every element under it that wanted the TC's rate is REFUSED with **no reply** set (`0xF5` flags bit 5), logged `no reply to prescription control state`. For OFF the TC stops anyway. Before the TC's request, a report that differs from the command is stored but not judged: without a sequence number it may predate the command. After it, any report answers ON (a refusal is an answer); OFF is answered by 0 or 3 (not installed), and 1 or 2 makes the elements that wanted out NOT_RELEASED. "No reply" clears when 158 is reported or a new command goes out. While a command waits for its answer, `0xF5` states bit 5 is set.

The sender must send continuously (RateController sends every second), not only on change: 3 s of silence is a lost RateController.

Unknown DDIs are silently ignored (PGN 0xF2 is the generic process-data channel — the TC will gain more DDIs over time).

#### `0xF3` — Field name

The whole payload is the open field's name as raw UTF-8 — no length prefix, no offset — up to 248 bytes (longer names are truncated). An empty payload means the field was closed, which also invalidates the current track context.

A new field name also switches section control on, as if AOG's SC button was pressed, when the `sectionControlOnFieldOpen` setting is on (see the settings table in `readme.md`).

The TC maps each field name to a persistent 16-bit index, stored one `index,name` line per field in `field_registry.csv` next to `settings.json`. The index is folded into the upper 16 bits of DDI 508 (see `0xF4`), so a track's reference line ID stays unique across fields.

**Task totals.** A new field name starts a task for that field, or resumes the one it already has. An empty payload pauses it. The TC Status task totals active bit is 1 while a task runs. When it goes to 1, implements set their settable totals to 0 (ISO 11783-10 6.8.3.1); on a resume the TC then sets each one back to its stored value. If an implement doesn't take that value, the TC adds it to what the implement reports from then on.

While the field is open the TC requests every total with the Total trigger method once a minute, and once more after it closes, for at most 15 s. Manufacturer-specific DDIs (`0xE000` and up) are skipped, as nothing says what they mean. The totals are stored per field in `tasks.json` (see §3). An implement whose DDOP can't be exported as valid ISOXML, for example one that uses an element number twice, is left out. From a sender without `0xF3` the bit stays 1 and no totals are stored.

A task goes on each time its field opens again, until the operator finishes it on the VT's Task page. Finishing doesn't stop a task whose field is open: it stops when the field closes, and the next time that field opens a new task starts. "Keep task open" takes the finish back.

The operator can move the visit that runs, or the last one, to a task from farm management software and back (see "Task files" in §3). The bit doesn't change for that. An implement that has counted nothing in this visit is set to that task's totals at once: the TC requests its totals first and sets nothing if one has moved. An implement that has counted gets nothing: it counts on from the value it had, and the TC corrects what it reports until the field closes. The next time the field opens, the task of the last visit to that field goes on. When that one is finished, or from an older office file, the field's last task without an office task goes on, or a new one starts.

If the TC stops while a task runs (a power cut, or the PC shut down with the field open), the period ends at the last save. After the next start, once AgOpenGPS reports no open field, the VT asks the operator to open that field again or to finish the task. When AgOpenGPS still has the field open, the task just goes on.

#### `0xF4` — Guidance track context

Sent by AgIO from source `0x7F`. A `0xF4` from RateController (source `0x70`) is rate channel info, below.

AOG's real-time AB-line/track guidance state. 12-byte payload:

```
 Byte 0    Sequence counter (0–255, wraps)
 Byte 1    Flags: bit0=valid, bit1=heading same way, bit2=curve mode
 Bytes 2-3 Guidance Reference Line ID (uint16 LE) — 0 = no active track
 Bytes 4-5 Actual Track Number (int16 LE, signed — can be negative and jump by more than 1)
 Bytes 6-7 Track Number Left (int16 LE, signed)
 Bytes 8-9 Track Number Right (int16 LE, signed)
 Bytes 10-11 Swath Width in mm (uint16 LE) — distance between adjacent tracks; 0 = not reported
```

AOG sends this when the guidance state changes and at least once per second, also in free drive (AgOpenGPS-Official/AgOpenGPS#1218). The TC rejects any packet whose sequence number isn't strictly ahead of the last accepted one (catches duplicates, freezes, and reordered/stale UDP delivery). A rejected or too-short packet is ignored: the TC keeps the track it has until the next packet. A packet is logged only when its content changes.

**Track-number offset:** the TC adds `+1` to all three track numbers (current/left/right) before announcing them. ISO TRACK (AEF Guideline 053) numbers the reference line's own pass as track 0, right positive. When AOG saves a line it shifts it half a working width toward the chosen reference side (default right), and `howManyPathsAway` puts pass n's centre at (n + 0.5) × width from the saved line, so the pass driven to record the line is AOG pass -1. With a line saved on the left reference side the driven pass is AOG pass 0 and the offset is one track off; AOG doesn't store the side, so the TC can't correct for it. See `GuidanceTrackProvider::parse()` (`AOG_TRACK_NUMBER_OFFSET`).

#### `0xF4` — Rate channel info

Sent by RateController (source `0x70`) for each rate channel while any of its products is an ISOBUS product (whatever VR is, so a channel keeps its elements and its actuals with VR off): on a change and every 2 s. When its last ISOBUS product stops, every channel is sent once with DDI 0.

| Byte | Field | Notes |
|---|---|---|
| 0 | Channel | `1`–`5` (RateController's product + 1) |
| 1–2 | DDI | The channel's type: `1` volume, `6` mass, `11` count per area. `0` = channel not in use |
| 3.. | Name | RateController's product name, UTF-8, 0–24 bytes, not NUL-terminated |

**Matching.** Each rate element has a rate source, chosen by the operator (`0xF7`, or a rate source page through the same TC call) and stored per implement:
- **Auto** (the default): the channel of the same type (DDI). An element with no channel of its type, or with two or more (e.g. seed and fertiliser both by mass), is on no channel and gets no setpoint: two channels of one type need a choice ("choose a source"). Auto never puts two elements of one type on one channel, on any connected implement: while another element of the same type is on Auto too, both are on no channel ("choose a source"); while another element has that channel chosen as its source, this one is on no channel ("Source n already feeds <label>"). The operator (or RateController, `0xF7`) chooses; a choice is always taken. While its implement is applying, an element on Auto keeps the channel it is on when another implement connects or a second channel of its type appears, and is matched again once the implement stops applying ("choose a source. It keeps Source n until it stops applying"). It doesn't keep a channel that another element has chosen, as both would get its rate. An element on no channel can still get one while applying.
- **Source n:** channel `n` while it is announced with the element's type; else no channel ("Source n not available").
- **None:** no channel: the implement uses its own rate.

Several elements may share a channel when chosen (a group: side by side, each the channel's full rate). Without channel info (an older sender), a channel's type is taken from its setpoints.

**After RateController starts or comes back** (first heard, heard again after 3 s of silence, or its `0xF4` comes from another port) an element on Auto gets no new channel until the info of all 5 channels has arrived, or for 2.5 s with a sender that doesn't announce them all. Until then another channel could look like the only one of its type: RateController first sends only channel 1 with DDI 0, and the TC still has the channels from before. An element keeps a channel it is on while that is announced with its type, and chosen sources aren't affected. A channel that isn't announced again in that time, while others are, is taken as not in use.

Matching runs for every implement when a DDOP is activated, when an implement goes away, whenever a channel's type changes, once RateController's channels are known after it starts or comes back, when an element's rate source changes, and when an implement with an element kept on its channel while applying stops applying. An element that leaves a channel goes OFF (its 158 = 0 once no element under it wants the TC's rate, else BLOCKED; it stays under its 158, so the hand-back is confirmed; without 158, its default rate once, else no setpoint); one that joins a channel with a current setpoint (VR on) goes STARTING at once, and one that joins a channel that is off the map goes DEFAULT. Every result is logged (`[Rate] Element 7 "Bin 1" (DDI 6) -> channel 1 "Fert"`) and shown on AgOpenGPS's map as a hardware message (`0xDD`, info).

#### `0xF7` — Rate source choice

Sent by RateController (source `0x70`) when the operator chooses a rate source for one element of an implement (the element as listed in `0xF6`).

| Byte | Field | Notes |
|---|---|---|
| 0–7 | Implement NAME | `uint64`, little-endian, as in `0xF6` |
| 8–9 | Element | Element number, little-endian |
| 10–11 | DDI | The element's rate DDI (`1`, `6` or `11`), little-endian; must match the element's |
| 12 | Mode | `0` Auto, `1` Source, `2` None; other values are ignored |
| 13 | Source | Mode 1: the channel, `1`–`5`; else ignored |
| 14 | (old share) | Optional; ignored. Older RateController versions send it |

There is no reply: the changed row goes back in `0xF6` at once, and every choice is logged with its result (`[Rate] RateController: element 7 (DDI 6) of <NAME> -> Source 2: done`). The results:
- **Done.** The choice is stored and matching runs again (an element that leaves its channel goes OFF or BLOCKED as above; one that joins goes STARTING or DEFAULT).
- **Unchanged.** Already the element's choice.
- **Refused while applying.** A change of source (mode or channel) is refused while the implement is applying (its work state, or any section, reported on): the row stays as it was.
- **Not found.** No such implement, element or DDI, or Source with a channel outside `1`–`5`.

**Stored per implement** in `<config>/<NAME>/rate_assignments.json` (NAME as a decimal number), saved on each change and loaded when the implement's DDOP is activated. Only elements that aren't on Auto are listed: element, DDI, designator, mode (`none` / `source`), source and `sourceName` (for the reader only: the number is what counts). A `share` written by an older version is ignored. An entry for an element that isn't in the pool now (or whose rate DDI changed) is kept in the file with a log line, and that element is on Auto meanwhile: when it comes back with the same element number and DDI it gets its choice again, not Auto. The file is written to a temporary file and renamed, so a failed write leaves the old one; a designator that isn't valid UTF-8 is written with U+FFFD (only the element number and DDI are matched). A file that can't be read leaves every element on Auto.

### 2.6 PGNs outbound (TC → client)

All PGNs sent **by the TC to AgIO/AgValonia** use source `0x80`.

| PGN | Name | Length | Frequency | Payload |
|---|---|---|---|---|
| `0xDD` (221) | Hardware message | 2 + T | On event | `[duration, colour, text0, text1, ...]` — `T` = UTF-8 text bytes |
| `0xF0` (240) | Section heartbeat / state | 2 + ⌈N/8⌉ | 100 ms | `[mode, num_sections, byte0, byte1, ...]` |
| `0xF5` (245) | Rate channel actuals, to RateController | 35 + n | 1 s per channel | See "Rate channel actuals" below. Sent to RateController's address, not broadcast |
| `0xF6` (246) | Implement list, to RateController | 4, or 24 + text | On change and every 2 s | One message per rate element. See "Implement list" below. Sent to RateController's address, not broadcast |

#### `0xF5` — Rate channel actuals

What the implement reports for each RateController rate channel (see `0xF4`), so RateController records the applied rate and quantity rather than its target. Sent every second for each channel RateController has announced (`0xF4` with DDI ≠ 0), with elements `0` when none are matched (so RateController can tell "TC there, nothing matched" from "no TC"), and once more after a channel loses its elements. Sent **to the address and port the last `0xF4` came from** (RateController's own socket), not to the `.255:9999` broadcast.

| Byte | Field | Notes |
|---|---|---|
| 0 | Channel | `1`–`5` |
| 1–2 | Actual rate DDI | `2` volume, `7` mass, `12` count per area (the setpoint DDI + 1) |
| 3–6 | Rate | `int32`, raw in that DDI's unit, from the channel's elements that reported in the last 3 s, or at any time while connected for one reporting on change only (see "Several elements on one channel") |
| 7–8 | Total DDI | `351` (mL), `352` (g) or `82` (count); `0` = no total |
| 9–12 | Total | `int32`: sum of the elements' application totals in that unit (a total on a shared parent element counted once; DDI 80 (L) and 81 (kg) are converted to mL and g). Drops to 0 when a field's task starts; when one resumes it drops to 0, then jumps to the restored value (see `0xF3`), or stays at the implement's own count when it doesn't take that value |
| 13 | Elements | Elements matched to the channel |
| 14 | Flags | bit 0 rate valid, bit 1 total valid, bits 2–3 DDI 158 as reported (0 off, 1 on, 2 error, 3 not installed; with several elements, 1 only if every element with 158 reports 1, else the lowest other value), bit 4 channel has 158, bit 5 no reply to 158 (any element), bit 6 width valid, bit 7 area valid |
| 15 | Prescription mode | DDI 288 as the first element with it reports it (1 TC rate, 2 manual, 3 peer, 4/5 max/min override); `0` = unknown or not present |
| 16–19 | Working width | `int32`, mm: the width the channel's implements work with now (see below) |
| 20–23 | Area | `int32`, m²: the area the channel's implements have worked (see below) |
| 24–27 | Default rate | `int32`, raw in the setpoint DDI's unit (as bytes 3–6): the default rate (DDI 3 / 8 / 13) of the first element on the channel that declares one, i.e. what the implement applies when the channel hands back (158 = 0); on RateController's board this is the operator's VT base rate. `-1` = not known. A change on the implement reaches the TC only with its next DDOP upload |
| 28 | VT units | Byte 4 of the Language Command (PGN 0xFE0F) of the VT the TC is connected to, as sent: bits 0–1 mass (0 kg/t, 1 imperial lb, 2 US lb), 2–3 volume (0 L, 1 imperial gal, 2 US gal), 4–5 area (0 ha, 1 ac), 6–7 distance (0 metric, 1 imperial/US); 3 in a field = no action. `0xFF` = no setup heard from a VT since the TC started (the TC asks its VT until it answers: every second for the first 10 tries, then every 10 s), or the VT sent "no action" in all four fields. When another VT takes over, the old value stays until the new one answers. The same for every channel |
| 29–32 | Rate DVP scale | `float32`, little-endian: the Device Value Presentation of the setpoint rate of the first element on the channel that declares one; shown value = raw × scale (the DVP offset is not sent). `0` = no DVP |
| 33 | DVP text length | `n`, 0–32 |
| 34… | DVP text | `n` bytes: the DVP's unit text as the implement shows it (e.g. `US Gal/ac`, `Imp Gal/ha`, `kg/ha`), trailing spaces removed. Empty = the implement declares no presentation: use byte 28 (the VT's units) instead |
| 34 + n | States | Each bit set while **at least one** of the channel's elements is in that case (see "Prescription states" below): bit 0 blocked, bit 1 not released, bit 2 held rate, bit 3 no 158, keeps the last rate, bit 4 not used (0), bit 5 confirming 158, bits 6–7 reserved (0). `0` for a channel without elements |

The frame is 35 + n bytes. A receiver should check that the length is at least 34 + byte 33 before reading the DVP text, and read the states byte only when the length is at least 35 + byte 33 (a TC from before this byte sends 34 + n: read it as 0). Bytes after the ones a receiver knows are ignored, so fields can be added at the end.

**Prescription states** (byte 34 + n). They tell RateController why a product isn't where its VR asks, where the 158 bits alone can't:
- **Blocked:** the element wants the implement's own rate (VR off, off its channel, RateController lost without a default rate), but it shares its DDI 158 with another element that still wants the TC's rate, so 158 stays 1. It gets its default rate if it has one, else it holds the last rate (bit 2). Never a 0 setpoint.
- **Not released:** the TC sent 158 = 0 and the implement answered 1 or 2: it keeps prescription control. Rate as blocked. The TC doesn't resend the OFF by itself; a later 0 or 3 from the implement ends it.
- **Held rate:** a blocked or not-released element has no default rate, so the implement keeps applying the TC's last setpoint.
- **No 158, keeps the last rate:** an element without DDI 158 and without a default rate was handed back or lost RateController. The TC stops sending setpoints (it never sends 0 as a hand-back), so the implement keeps the last rate. Also an alert on AgOpenGPS's map, once per element.
- **Confirming 158:** a 158 command (ON or OFF) is waiting for its answer (see "Confirming 158"), before "no reply" (flags bit 5). A receiver should wait rather than call a mismatch a refusal.

**Several elements on one channel.** A channel may drive several elements (e.g. two bins on one boom, or two implements). For now:
- **Rate:** of the elements that reported in the last 3 s, weighted by each element's width (elements on one channel are side by side, each at the full rate: 6 m at 100 and 12 m at 130 give 120); the plain mean when any of them has a width of 0 or none (the width as under "Width": its DDI 67, else its implement's sections on) (an element reporting on change only counts with its last value while it is connected: a steady rate isn't sent again; the same for totals).
- **Total:** the sum (a total on a shared parent element counted once).
- **158 / no reply / 288:** as in the flags row and byte 15; 158 and no reply come from the 158 each element is under (one shared 158 counts once in effect: every element under it reports the same).
- **Width and area:** see "Width and area" below.
- **Default rate and DVP:** the first element that declares one.

**Rate DVP.** Read from the implement's DDOP when its rate elements are found, so a change of unit on the implement arrives with its next DDOP upload (on RateController's board: at master off after the operator changes the product's unit). Logged per element (`[Rate] Rate element 20 "Prod1": DDI 1 (…), DVP "US Gal/ac" x 1.06907e-05`, or `no DVP`).

**Width and area.** Per rate element the TC looks for DDI 67 Actual Working Width and DDI 116 Total Area, each on the element or the nearest parent element that has it (usually 67 on the boom, 116 on the bin or the device), and subscribes as for the total.
- **Width:** each width element counted once, so two bins under one boom give one boom width and implements side by side add up. An implement without DDI 67: the DDOP widths (DDI 68) of its sections reporting on.
- **Area:** per implement the largest of its elements' areas (its bins work the same ground), added up over implements. An implement without DDI 116: the TC counts width × the tractor's speed (from AOG, PGN 242 DDI 397) × time, from 0 when the implement connects.
- Both are states, not rates: valid from the first value while the implement stays connected (bits 6–7 set whenever the channel has elements).
- **A drop in the area is a reset** (e.g. the operator reset the implement's area, or a fallback count restarted on reconnect): a receiver adds up the increases between frames and ignores a drop.
- Logged per channel when they become valid or are lost, on a width change over 1 %, and at most every 30 s while the area changes (`[Rate] Channel 1: width 30480 mm, area 0.84 ha`).

**Subscriptions.** For each rate element the TC looks for its actual rate DDI (on the element) and an application total of the same kind (DDI 351 or 80 for volume, 352 or 81 for mass, 82 for count; on the element, else the nearest parent element that has one). Each is asked for every 1 s by time-interval measurement command if the DDOP offers that trigger, else on change, else the TC requests the value every second. Each element's result is logged (`[Rate] Element 20 "Rate 1": actual DDI 2 every 1 s, total DDI 351 on element 20 every 1 s`, then `width DDI 67 on element 1 on change, area DDI 116 on element 20 every 1 s`).

#### `0xF6` — Implement list

Every rate element of every connected implement, with its rate source and state, so RateController can show them and send `0xF7`. One message per element, sent while RateController sends `0xF4` (to the address and port the last `0xF4` came from, as `0xF5`): the whole list when any row changes (checked every 250 ms, at once after a `0xF7`) and every 2 s. With no rate elements, one message of 4 bytes with rows `0`.

| Byte | Field | Notes |
|---|---|---|
| 0–1 | Generation | `uint16`, little-endian: changes whenever any row's content changes. A receiver keeps the rows of one generation and starts over on a new one |
| 2 | Row | `0`–`rows − 1` |
| 3 | Rows | Rate elements in the list (at most 255); `0` = none (no bytes follow) |
| 4–11 | Implement NAME | `uint64`, little-endian: the implement's ISO NAME, as `0xF7` sends it back |
| 12–13 | Element | Element number, little-endian |
| 14–15 | DDI | The element's rate DDI: `1` volume, `6` mass, `11` count per area |
| 16 | Mode | `0` Auto, `1` Source, `2` None (see `0xF7`) |
| 17 | Source | The chosen channel `1`–`5` (mode 1), else `0` |
| 18 | Resolved | The channel that drives the element now, `0` = none |
| 19 | Rx state | `0` Off, `1` Starting, `2` Active, `3` Refused, `4` Fallback, `5` Default, `6` Blocked, `7` Not released (see "Channel states") |
| 20 | Flags | bit 0 applying (a source change would be refused), bit 1 not installed (the implement reports 158 = 3), bit 2 held rate (blocked or not released without a default rate), bits 3–7 reserved (0) |
| 21 | Implement no. | `1`-based position among the connected implements |
| 22 | (old share) | Always 100; kept so the frame layout doesn't change |
| 23 | Designator length | `d`, 0–32 |
| 24… | Designator | `d` bytes: the element's DDOP designator, UTF-8, cut on a character boundary |
| 24 + d… | Implement name | To the end of the frame, 0–32 bytes: the implement's DDOP device designator, UTF-8 |

The frame is 24 + d + the name's length. The name runs to the end of the frame, so new fields can't be added after it.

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
| `TC number <n> is also used by maker <code> at address <a>` | Alert | 20 | Another task controller on the bus has our TC number (NAME function instance + 1, ISO 11783-10). Sent once per conflict. Another TC merely holding address `0xF7` is not a conflict: ours then runs on another address. |
| `TC number conflict resolved` | Info | 5 | The above clears. |
| `TECU failed to claim address 240` | Alert | 10 | Once at startup, when the TECU is enabled but could not claim its fixed address. |

The conflict messages are also written to the console log, and the conflict is listed on the VT's Events page while it lasts.

#### `0xF0` — Section heartbeat / state

Sent every 100 ms for each connected ISOBUS implement that has sections. The payload is:

- byte 0: `1` if section control is enabled (auto), `0` if disabled (manual)
- byte 1: `num_sections` (the implement's section count)
- bytes 2..: bitfield of *actual* section ON/OFF states (1 bit per section, LSB-first within each byte)

If no implement is currently connected (or none have sections), and `aogHeartbeatEnabled` is `true` in `settings.json`, the TC still sends `0xF0` with `num_sections = 0` and no bitfield — a pure "I'm alive" beacon so AgIO can light up its ISOBUS indicator.

While the TC holds its TC Status so implements reconnect (6.5 s at startup and when an implement missed a TC restart), it reports no sections the same way, so AOG maps coverage on its own. With `aogHeartbeatEnabled: false` it sends no `0xF0` during that time.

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
    "tecuNumber": 0,
    "languageCode": "en",
    "countryCode": "US",
    "languageFormats": [80, 3, 0, 0]
}
```

| Key | Type | Default | Description |
|---|---|---|---|
| `subnet` | `int[3]` | `[192, 168, 5]` | First three octets of the LAN AgIO/AgValonia lives on. Used for NIC selection and broadcast destination. |
| `tecuEnabled` | `bool` | `true` | `true`: the TC is the tractor's Tractor ECU, the primary at address 240 (Speed Messages, NMEA2000, Class 1 BasicTractorECUServer), stepping down if the tractor has one after all. `false`: for tractors with their own TECU; the TC's TECU is a secondary that only adds what the tractor's lacks, and everything when there is none. See §5.7. |
| `nmeaSendEnabled` | `bool` | `true` | Enable cyclic NMEA2000 position and COG/SOG transmission (not while another Tractor ECU sends it, §5.7). The VT disables this control when no TECU interface exists. |
| `aogHeartbeatEnabled` | `bool` | `true` | Send `0xF0` heartbeat to AgIO/AgValonia every 100 ms even with no implement. Disable for AOG < v6.8.2 beta 5. |
| `vtEnabled` | `bool` | `true` | Register the Virtual Terminal client and display the TC UI when a VT is present. |
| `tcVersion` | `integer` | `3` | Task Controller version code (`0`=DIS, `1`=FDIS.1, `2`=First Edition, `3`=Second Edition Draft, `4`=Second Published Edition). |
| `tcNumber` | `integer` | `1` | Task Controller number, `1`–`32` (ISO 11783-10: the TC NAME's function instance + 1). Set `2` or higher when the tractor already has a TC, so implements can tell the two apart; the TC then asks for CAN address 210 instead of 247, which it could lose to that TC. `0` uses the number of the last start, or the first one no other TC on the bus has when that is taken, which adds about 1.4 s to startup. When a TC with our number comes on the bus later, another number is saved for the next start. Can also be set on the Settings page on the VT. Takes effect after restart. |
| `lastAutomaticTcNumber` | `integer` | `0` | Written by the program: the number `tcNumber` `0` tries first at the next start. `0`: none yet. |
| `tecuNumber` | `integer` | `0` | Tractor ECU number, `1`–`32` (the TECU NAME's function instance + 1). `0` picks it from `tecuEnabled` and the other Tractor ECUs on the bus. `1` is the primary, `2` or higher a secondary that only adds what lower-numbered Tractor ECUs lack; `tecuEnabled` then no longer matters. A number another Tractor ECU has already falls back to automatic. Can also be set on the Settings page on the VT. Takes effect after restart. |
| `tcAddresses` | `object` | `{}` | Written by the program: the CAN address the TC last had with each TC number, which it claims first at the next start. Without one, TC number 1 asks for 247 and the others for 210. Some VTs reject our pages when the address of a TC number changes; another `tcNumber` helps then. |
| `languageCode` | `string` | `"en"` | Two-character language code advertised through the ISOBUS language interface. |
| `countryCode` | `string` | `"US"` | Two-character country code advertised through the ISOBUS language interface. Empty = not specified. |
| `languageFormats` | `int[4]` | `[80, 3, 0, 0]` | Bytes 3 to 6 of the Language Command: decimal symbol and time format, date format, units. |

`languageCode`, `countryCode` and `languageFormats` are taken from the connected VT, stored when they change, and used until a VT is heard. A hand edit lasts only until a VT with another setup connects. The TC sends them on the bus when it first hears the VT, when they change, when an implement answers our version request or asks for its stored pool (once the VT was heard), and on request. For the first 6.5 seconds after the start, a request is answered only once the VT was heard.

Unknown keys are ignored. Settings updates are written to a temporary file and atomically renamed over `settings.json`; the previous file is preserved if writing fails. A `settings.json` that is not valid JSON is renamed to `settings.json.<Unix time>.bad` and the TC starts with the default settings.

### Task files

The totals the TC collects per field (see `0xF3`) are kept next to `settings.json`:

| File | Contents |
|---|---|
| `tasks.json` | One task per field, or more once one is finished or an office task is picked, with a period for each time the field was open: start, stop, when each implement was connected, and the totals. A task the operator picked from an office file also has an `office` object: the folder, the task's ID and name, and the totals the office sent. Read at start-up. |
| `TASKDATA/TASKDATA.XML` | The same tasks, implements and totals as ISOXML (ISO 11783-10, version 3.3), with a device allocation (`DAN`) for each time an implement was connected, for farm management software. The TC only writes it. |

Both are saved when a field opens, once a minute while it is open, and when it closes. A `tasks.json` that can't be read is renamed to `tasks.json.<Unix time>.bad` and the TC starts with an empty one.

To take the export to farm management software, close the field, wait until the VT's Task page shows PAUSED or FINISHED (the final totals take up to 15 s), then copy the whole `TASKDATA` folder to the root of a USB stick.

The TC can also take in the `TASKDATA` folder your farm management software made. It checks it and keeps it, and the operator can pick its tasks on the VT.

```
office/
  import/              put the TASKDATA folder here
  0001_2026-12-22/     one folder per file taken in
    original/          as it came, never changed
```

Unzip the export first. Put the whole `TASKDATA` folder in `office/import/`, next to `settings.json`. The TC ignores everything else there: a zip, files outside a `TASKDATA` folder, and a `TASKDATA` folder inside another folder.

The TC takes nothing in by itself. Once the copy has finished, press Import on the VT's Task page, with no field open in AgOpenGPS (when AgOpenGPS has been silent for 3 s, the field counts as closed). The TC can't tell a missing or cut-off map file, so wait until the copy is done. The VT's events then say what happened, and the Task page shows the last result above the button:

| Event | What happened |
|---|---|
| Office file ready | There is a `TASKDATA` folder to import. |
| Office file imported | It is in a new numbered folder, and replaces the one before. |
| Office file already imported | Nothing in it changed. It stays in `office/import/`. |
| Office file not imported | The event says why. The folder stays in `office/import/` and the one before stays in use: put it right and press Import again. |

If another program has the current file open when the TC starts, the TC tries it again every second while no field is open, and uses no older one until then.

When a field opens that has tasks in the current office file, the VT's events and the Home page say so. The operator picks one under Task, Task list. The names match when they are the same, in any mix of capitals, or when AgOpenGPS's name goes on after a space, as in "North 2026-12-22". The list has the tasks for this field first and all others below, so a field with another name can be picked for too. Tasks with the same name and field show their ID behind the name. Completed tasks aren't listed.

Picking moves this visit and what was counted in it, not the older ones. It works while the field is open and after it closed, until another field opens, and also after a restart. "No office task" moves it back. When the task has totals from the office for the same implement (NAME, structure label, element and DDI), the TC counts on from them. An average, a maximum or a minimum can't be split, so it stays as the implement reports it. If the implement counted nothing in this visit, the task keeps its own.

The picked work is still in `TASKDATA/TASKDATA.XML` like all other work. The TC doesn't write a file back to the office yet.

The TC never deletes a file in `office/`. The XML files must be UTF-8 without a DOCTYPE, at most 10 MB together and 32 levels deep.

---

## 4. Command-line reference

```
AOG-TaskController [options]
```

| Flag | Default | Description |
|---|---|---|
| `--help` | — | Print usage and exit. |
| `--version` | — | Print git-describe version (with `-dirty` suffix on a dirty tree) and exit. |
| `--can_adapter=<name>` | none | CAN driver. One of: `peak-pcan`, `innomaker-usb2can`, `rusoku-toucan`, `sys-tec-usb2can`, `candlelight` (alias `gs_usb`; candleLight/gs_usb firmware over WinUSB) (all Windows), `kvaser` (Kvaser interfaces through CANlib, needs the Kvaser driver, Windows), `socketcan` (Linux), `proemion` (Proemion CANlink WiFi-CAN devices over TCP, Windows and Linux; the TC keeps trying for 60 s when it can't be reached at the start), `isobridge` (Teensy ISOBridge over UDP, see [ISOBRIDGE_TESTING.md](ISOBRIDGE_TESTING.md)). **Required** — the TC will not start without a driver. |
| `--can_channel=<id>` | — | Driver-specific channel. Numeric (`1`, `2`, ...) for Windows USB adapters (for `candlelight`, which adapter when several are plugged in; empty = `1`; for `kvaser`, `1` = CANlib channel 0); interface name (`can0`, `vcan0`) for SocketCAN; `<ip-or-host>[:port]` for `proemion` (port defaults to 30000); the Teensy's IPv4 address for `isobridge`. |
| `--tecu_enabled=<true\|false>` | — | Saves the `tecuEnabled` setting (§5.7) before the start, as from the VT. |
| `--log_level=<lvl>` | — | One of `debug`, `info`, `warning`, `error`, `critical`. Filters AgIsoStack log output. |
| `--log2file` | off | Also write all output to `<config>/logs/AOG-TaskController_YYYY-M-D_H-M.log`. |

---

## 5. ISOBUS / CAN side overview

This section is for context. The TC implements the bus side according to ISO 11783 — that standard, plus the AgIsoStack documentation, is the authoritative reference.

### 5.1 What the TC presents on the bus

Two control functions, both claiming addresses via standard J1939-81 address claim (with the 250 ms post-claim quiet period enforced):

| CF | NAME function | Address | Notes |
|---|---|---|---|
| Task Controller | `TaskController` (function code 61) | Its last address with this TC number, at first `247` for TC number 1 (ISO 11783-10 MappingComputer) and `210` for the others. Walks if claimed, and keeps the new address (ISO 11783-5). | Always present. |
| Tractor ECU | `TractorECU` (function code 134) | `240` as the primary; an arbitrary address (preferred `128`) as a secondary, see §5.7. | Primary with `tecuEnabled: true`, secondary with `false`. |

Common NAME fields: Industry Group `2` (Agricultural), Device Class `0`, Manufacturer Code `1407`, Identity `20`. Override these in `app.cpp` if you fork.

### 5.2 What the TC sends on the bus

| PGN | Cadence | Producer | Purpose |
|---|---|---|---|
| `0xCB00` (Process Data) | 2 s, and when the status changes | TC | ISO 11783-10 B.8.1 Task Controller Status, sent by the stack's TC server. Status byte bit 1 = task totals active. |
| `0x1F903` (NMEA2000 XTE) | 1 Hz | TC | Cross-track error, derived from AOG's guidance-line deviation PGN. Starts with the first deviation AOG sends. Without a distance to the line, or when AOG disconnects, Navigation Terminated is `1` and the error is `0x7FFFFFFF` (not available). |
| `0xFEE8` (PGN 65256 Speed/Direction) | 100 ms | TECU | Ground/Wheel/Machine-selected speed + machine direction, J1939 format. Only when TECU enabled, and not while another Tractor ECU sends it (§5.7). |
| `0xFE48`, `0xFE49`, `0xF022` (PGN 65096, 65097, 61474) | 100 ms | TECU | Wheel-based speed, ground-based speed, machine selected speed (with distance and direction). As a secondary, only those no other Tractor ECU provides (§5.7). |
| `0xFC8E` (Control Function Functionalities) | On request | TC | Announces TaskControllerBasicServer (v1), TaskControllerSectionControlServer (v1, 1 boom / 64 sections) and functionality 27, the Task Controller TRACK server (v1). See §5.4.2. |
| `0xFC8E` (Control Function Functionalities) | On request | TECU | Announces Class 1 BasicTractorECUServer, with the navigation option (Class 1N) while the position goes out. |
| `0xFDC5` (ECU Identification), `0xFEDA` (Software Identification), `0xFC8D` (Product Identification), `0xFD32` (Diagnostic Protocol Identification), `0xFD42` (Compliance Certification) | On request | TC, TECU | Part number and product code `AOG-TC`, maker and brand `AgOpenGPS`, model `Task Controller` or `Tractor ECU`, software `AOG-TC <version> (<git hash>)`. The certification says not available: we have none. |
| `0xFE09` (PGN 65033 Tractor Facilities) | Power-up + on request, and when it changes | TECU | 8-byte facility bitmask advertising which PGNs the TECU actually broadcasts. See §5.6. |
| `0xFEE6` (PGN 65254 Time/Date) | On request only (ISO 11783-7 B.1) | TECU | UTC from the PC clock plus the local offset, including daylight saving time. A secondary TECU leaves requests to a Tractor ECU that provides it. |
| `0x1F802` (129026, NMEA2000 COG/SOG) | 250 ms | TECU | Speed over ground, and the course: the heading that came with the position, turned round in reverse unless it is a course already (§2.5). Without a heading the course is not available. Not while another Tractor ECU sends it (§5.7). |
| `0x1F801` (129025, NMEA2000 position, rapid update) | 100 ms | TECU | The position from `0x64`, or from `0xD6` without it, about 1 cm resolution. Conditions in §2.5, `0x64`. |
| `0x1F805` (129029, NMEA2000 GNSS position data) | 1 s | TECU | The same position in full resolution, with the fix quality (`1` when AgIO doesn't forward `0xD6`) and the PC's UTC time. Altitude, satellites and DOP are not available. |
| GNSS Quality (DDI 514, via `0xCB00` Process Data) | 250 ms | TC | GPS fix quality from AgIO (PGN `0xD6`, see §2.5), sent to each client whose DDOP declares DDI 514 as settable. Falls back to `1` if `0xD6` has never arrived, and to `0` once it stops arriving (see §2.5). |
| Guidance track data (DDI 507-513, via `0xCB00` Process Data) | 250 ms, while AOG has a valid track | TC | Track number, adjacent tracks, reference line, swath width and line deviation from AOG's PGN `0xF4`/`0xF2`, sent to each client whose DDOP declares them as settable. See §5.4.1. |
| Track control level and state (DDI 506, 515, via `0xCB00` Process Data) | Level whenever the implement's DDI 505 changes the answer; state together with DDI 160 | TC | The track control level the TC picked, then the on/off state — only to clients that completed the negotiation. See §5.4.2. |
| Task totals (via `0xCB00` Process Data) | While a field is open: once a minute, at its start and after its end | TC | Requests each total with the Total trigger method, and on a resume sets the settable ones to their stored values. See `0xF3`. |
| `0xEA00` (Request) | Up to twice per item, once per device and run | TC | Asks every other TC and Tractor ECU for its functionalities (`0xFC8E`), product (`0xFC8D`), software (`0xFEDA`) and ECU (`0xFDC5`) identification and compliance certification (`0xFD42`), a Tractor ECU also for its facilities (`0xFE09`). The answers, and whether another TC sends TC Status, only go to the log, tagged `[Bus ID]`. |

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
| Functionalities | TC-BAS generation 1 (totals per field, see `0xF3`; also the documentation bit in the Version message), TC-SC generation 1, plus TRACK (Track Control) Level 1 |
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
| 513 | GuidanceLineDeviation | Valid track, and AOG has a distance to the line. AOG's last XTE (PGN `0xF2`, see §2.5), which AOG sends in mm × 100 and only on change, converted to mm. AOG's 32000 mm ("no distance") is not sent. |
| 514 | GNSSQuality | Always — see `0xD6`. |

"Valid track" means the TC holds an accepted PGN `0xF4` payload with the valid flag set, a non-zero reference line ID, and an open field (PGN `0xF3`) to scope the ID to. Validity is cleared by an explicit "guidance off" packet or by the field closing. While AOG is disconnected (no packets of any kind for 3 s) nothing is sent, and the line deviation is dropped until AOG sends a new one. The field index in DDI 508 is applied when sending, so it follows a field change.

#### 5.4.2 Track control level negotiation

On request, PGN 64654 (Control Function Functionalities, source = the TC's own address — see §5.2) announces functionality 27, the Task Controller TRACK server, to tell implements this TC supports track control.

For each client whose DDOP declares DDI 505 and 506 the TC negotiates a level:

1. The implement reports DDI 505 (`SupportedTrackControlLevels`) as a **bitmask** (bit 0 = Level 1, bit 1 = Level 2, bit 2 = Level 3). A DDI 505 property (DPT) in the DDOP counts as the first report; a value the implement sends later replaces it.
2. The TC writes DDI 506 (`SetpointTrackControlLevel`) back as an **enum** (`0` = no common level, `1` = Level 1, `2` = Level 2, `3` = Level 3). Only Level 1 is implemented, so this is `1` whenever the implement supports Level 1, even if it also advertises Level 2 or 3.
3. The implement's DDI 506 echo completes the negotiation, if it echoes `1`. When DDI 506 has no on-change trigger in the DDOP, the TC asks for its value after writing `1`: every 500 ms until the implement answers `1`, at most 5 times.

DDI 505 can change while the implement is connected. Whenever the answer it gives changes (for example the implement reports Level 1 only after a first report without it), the TC writes DDI 506 again and the negotiation stays open until the implement echoes the new level.

Only DDI 515 (`TrackControlState`: `0` = manual/off, `1` = automatic/on) depends on the negotiation: it is written to clients that completed it, together with DDI 160 (`SectionControlState`) wherever the TC sends that: AOG's section control mode (PGN `0xF1`, see §2.5), opening a field, the initial state on connect and developer mode. When the negotiation completes while AOG's Auto is on, the TC writes `1` straight away, since DDI 160 may have gone out before the echo arrived. The guidance data in §5.4.1 is sent whether or not a client negotiated a level.

### 5.5 Virtual Terminal UI

The VT object pool in `vt/pool/AOG_TC.iop` and its header `vt/pool/AOG_TC.iop.h` (object IDs and string capacities) are embedded into the executable at build time, so deployment does not require a separate `.iop` file. Both files are generated by `vt/pool/build_pool.py` and are not edited by hand: change the script, run `uv run vt/pool/build_pool.py` (it needs the DejaVu Sans Bold font) and commit the script with both files.

The pool was authored for a 480-pixel data mask and an 80-pixel softkey designator. The client asks AgIsoStack to scale both before initialization, and includes that scaling contract in the VT cache version so a terminal cannot reuse a pool cached by an older unscaled build. The UI defines six virtual navigation softkeys; terminals with fewer than six physical softkeys must support paging.

At connection, the TC logs the VT version, screen dimensions, softkey dimensions, and virtual/physical softkey counts. It warns when fewer than six virtual softkeys are available. If a VT address is detected but the client has not connected after 30 seconds, it logs the reported capabilities and recovery guidance. Clear the terminal's stored/cached object pools first when diagnosing an upload failure, because stale pools and full non-volatile pool storage can prevent an otherwise compatible upload.

Holding the Settings soft key for 5 seconds turns developer mode on or off. While it is on, the TC ignores the sections, section control and speed from AgOpenGPS: the speed sent on the bus is the test speed set on the Settings page, and a tap on a section on the Sections page switches it. The task totals active bit stays 1 without an open field too, as some implements only switch sections while a task runs. Guidance, GNSS quality, distance and the field name still come from AgOpenGPS. Every page header turns navy and the Working Set tile blue. The test speed is only sent when the TC's own Tractor ECU is running. Developer mode is refused, and ends, while AgOpenGPS or another Tractor ECU (PGN 65096 or 65097) reports more than 1 km/h. It also ends after 10 minutes without a key press on the VT, is off at every start and turns off whenever the VT disconnects.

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
- Front hitch / PTO — no front hitch or PTO sensors.
- All reserved bits (byte 2 bits 2–1, byte 4 bits 3–1, byte 5 bit 5, byte 7, byte 8 including the reserved-bit indicator at bit 1).

**Default payload** (TECU enabled as the primary): `[0x06, 0x00, 0xF8, 0x00, 0x04, 0x00, 0x00, 0x00]`. While the position goes out (PGN 129025 and 129029), byte 5 is `0xC4`; the message is sent again when that starts or stops. The message is sent at priority 3 (ISO 11783-7 B.24.3 default).

**PGN 65032 (Required Tractor Facilities):** When an implement broadcasts what it needs, the TC logs the request at debug level and answers with one PGN 65033 (ISO 11783-9, 4.4.2.1). Requests from several implements within 250 ms share one answer. The response is not modified based on the implement's requirements — a facility bit is set to 1 only when backed by a live broadcast.

### 5.7 Sharing the bus with a tractor's Tractor ECU

ISO 11783-9:2012 §4.4.2.1 allows several Tractor ECUs on the implement bus. The one with function instance 0 is the primary; one with a higher instance "shall not provide any messages which are provided by a Tractor ECU with a lower function instance", requests PGN 65033 from those, and sets only the facility bits they lack (the standard's example is a display adding ground-based speed from GNSS to a tractor without radar).

- **`tecuEnabled` picks the role.** `true`: AOG is the tractor's TECU. At startup the TC's own address claim makes every control function on the bus announce itself; if no other Tractor ECU (function code 134) is there, our TECU claims `240` as the primary (function instance 0) and sends everything in §5.2, otherwise it starts as a secondary. `false` ("the tractor has its own TECU"): always a secondary at an arbitrary address, with a function instance above every Tractor ECU on the bus. With no other Tractor ECU there, every message is a gap and it sends them all; once the tractor's appears, it cuts back to what that one lacks.
- **`tecuNumber` overrides that.** With a number set (1–32, function instance + 1), `1` is the primary and anything higher a secondary with that number, whatever `tecuEnabled` says. If another Tractor ECU has the number already, it is picked automatically as above.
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
