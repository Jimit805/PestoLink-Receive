# PestoLink Dash Protocol — version 1

This file is the single source of truth for the bytes exchanged between the robot library
(`PestoLink-Receive`) and the website (`PestoLink-Online`). The constants here are mirrored in
`src/PestoDashProtocol.h` (robot) and `src/dashboard/protocol.js` (website). **If you change one,
change all three, and bump the protocol version if old peers would misread the new bytes.**

Status: **approved** (PRD task 0.1). Version 1.

---

## 1. Where it lives

Dash adds two Bluetooth channels (characteristics) to the existing PestoLink service
`27df26c5-83f4-4964-bae0-d7b7cb0a1f54`. The three existing channels (Gamepad, Telemetry,
Terminal) are **not changed at all**.

| Channel | UUID | Direction | Properties | Max size |
|---|---|---|---|---|
| **Dash Out** | `0e020055-381a-4427-804b-1922fd8f3811` | robot → website | notify | MTU − 3 bytes |
| **Dash In**  | `0acd8020-a612-4f70-85dd-52ad30abb75a` | website → robot | write, write without response | 20 bytes |

- **Detecting support.** The website asks for the Dash Out channel after connecting. If it
  isn't there, the robot runs an old library: hide the dashboard and drive normally.
- **Dash In is capped at 20 bytes** so every write fits the smallest possible Bluetooth packet.
  Nothing the website sends ever needs more.

## 2. Basics

- All numbers are **little-endian** (low byte first). This matches both the ESP32 and
  JavaScript's `DataView` with `littleEndian = true`.
- Every message starts with a 2-byte header: `[type u8][seq u8]`.
  - `type` says what the message is (tables below). Dash Out types are `0x01–0x7F`, Dash In
    types are `0x80–0xFF`, so a byte can never be mistaken for the other direction.
  - `seq` counts up by 1 for every message that side sends on that channel, wrapping
    255 → 0. The receiver uses gaps to count lost or dropped messages (link health, PRD W9).
    Each direction has its own counter, and both restart at 0 on every new connection.
- **Strings** are `[len u8][len bytes of UTF-8]`, with no terminating zero. Length limits are in §6.
- **Values** are always 4 bytes. How to read them depends on the entry's value type:

| Value type | Code | 4 bytes mean |
|---|---|---|
| F32  | 0 | IEEE-754 float |
| I32  | 1 | signed 32-bit integer (also used for dropdowns: the option index) |
| BOOL | 2 | 0 = false, 1 = true (the other 3 bytes are 0) |

- **Entry ids** are `u8`, assigned by the robot in registration order starting at 0.
  `0xFF` is reserved: it means "the whole robot, not one entry" (used by SAVE / CLEAR_SAVED ACKs).

## 3. Size limit: the MTU

A Bluetooth connection agrees on a maximum packet size, the **MTU**. One notification can
carry at most **MTU − 3** bytes, the *payload limit*. ArduinoBLE **silently cuts off**
anything longer (checked in ArduinoBLE 2.1.1, `ATTClass::handleNotify`), so:

- The robot reads the real MTU for each connection and never sends a Dash Out message longer
  than MTU − 3.
- The protocol must still work at the smallest MTU (23, which gives a **20-byte payload**).
  That's why long schema entries can be split into parts (§5.2).
- DATA messages pack as many values as fit (§5.4).

Chrome usually negotiates a much larger MTU (often 247 or 517 before the robot's own limit
applies). The real number gets measured in PRD task 1.3.

## 4. Connection sequence

```
website                                         robot
   |  connect, find service + Dash Out/In          |
   |  start notifications on Dash Out              |
   |-- REQUEST_SCHEMA (website's proto version) -->|
   |<---------------- HELLO -----------------------|
   |<---------------- SCHEMA_ENTRY × N ------------|   (some may be split into parts)
   |<---------------- SCHEMA_END ------------------|
   |<---------------- STATUS ----------------------|
   |<---------------- DATA (every value once) -----|
   |                                               |
   |-- CONTROL (enable=0, counter) every 100 ms -->|   heartbeat starts at once, always disabled
   |<---------------- DATA (by rate/change) -------|
   |<---------------- STATUS (on change, + 2 Hz) --|
```

- The robot sends **nothing** on Dash Out until it gets REQUEST_SCHEMA on this connection.
  Old websites never ask, so they never get Dash traffic.
- If HELLO's `protocol version` is **higher** than the website understands, the website shows
  "This robot uses a newer PestoLink, update the website" and stops using Dash (driving still works).
- If REQUEST_SCHEMA's version is higher than the robot understands, the robot still answers
  with its own version, and the website handles it (the website is the side that adapts).
- The website may send REQUEST_SCHEMA again at any time, e.g. if SCHEMA_END's hash doesn't
  match. The robot restarts the whole sequence.

## 5. Dash Out messages (robot → website)

Sizes include the 2-byte header.

### 5.1 HELLO `0x01` — 11 bytes

| Offset | Field | Type | Notes |
|---|---|---|---|
| 2 | protocol version | u8 | `1` |
| 3 | entry count | u8 | number of SCHEMA_ENTRY messages that follow (not counting parts) |
| 4 | schema hash | u32 | FNV-1a 32-bit over every SCHEMA_ENTRY **body** (bytes from offset 6 on, parts joined) in id order |
| 8 | max payload | u16 | robot's payload limit for this connection (MTU − 3), for the link-health display |
| 10 | flags | u8 | bit 0 = save-to-flash supported. Other bits reserved (0) |

### 5.2 SCHEMA_ENTRY `0x02` — variable

Each entry is sent as one or more **parts**. Each part is a full notification:

| Offset | Field | Type |
|---|---|---|
| 2 | entry id | u8 |
| 3 | part index | u8 (0, 1, 2, …) |
| 4 | part count | u8 (≥ 1) |
| 5 | body length in this part | u8 |
| 6… | body bytes | — |

Parts of one entry are sent in order, with nothing else in between. The website joins the bodies, then decodes:

| Field | Type | Notes |
|---|---|---|
| kind | u8 | §5.2.1 |
| value type | u8 | F32 / I32 / BOOL |
| flags | u8 | §5.2.2 |
| rate | u16 | Hz × 10 (so 0.5 Hz = 5, 20 Hz = 200). 0 for tunables/buttons |
| min | value (4 B) | in the entry's value type. Unused = 0 |
| max | value (4 B) | |
| step | value (4 B) | |
| default | value (4 B) | the **code** value at boot (for the "changed from code" dot and ↺ reset) |
| name | string | shown on the widget, ≤ 24 bytes |
| units | string | ≤ 8 bytes, may be empty |
| group | string | tab name, ≤ 16 bytes. Empty = "Other" tab |
| graph | string | graph name, ≤ 24 bytes. GRAPH entries with the same graph name share one graph. Empty = the entry's own name, so another entry can join its plot with `.graph("<that name>")` |
| var name | string | C++ name from `DASH_TUNE`, e.g. `Config::shooterKp`, ≤ 40 bytes. Empty = not exportable |
| option count | u8 | ≤ 8. Dropdowns (CHOICE): the options. Whole-number READOUTs (I32): optional labels. Otherwise 0 |
| options | string × count | each ≤ 16 bytes |

**Readout labels** (added after 1.0, still version 1): a READOUT with value type I32 may carry
options. The website then shows `options[value]` instead of the number (values outside the list
show as the number). A website that predates this still decodes the entry and simply shows the
number, so no version bump was needed. Any other kind with options (except CHOICE) is invalid.

Body size is 21 bytes fixed (kind 1 + type 1 + flags 1 + rate 2 + four values 16) plus strings.
The worst case (every string at its limit, 8 options) is
21 + 5 length bytes + (24+8+16+24+40) + 1 + 8×(1+16) = 275 bytes. Each part carries up to
payload − 6 body bytes, so even at the minimum 20-byte payload (14 body bytes per part) the
worst case needs 20 parts, well within the u8 part count. Every entry works on every connection.
Typical entries (short names, no options) fit in one part once Chrome's larger MTU is in use.

#### 5.2.1 Kinds

| Kind | Code | Widget | Website can change it? |
|---|---|---|---|
| READOUT | 0 | big number + units | no |
| GRAPH | 1 | scrolling graph | no |
| INDICATOR | 2 | green/red light (BOOL) | no |
| TUNE_NUMBER | 3 | number input + confirm | yes (SET) |
| CHOICE | 4 | dropdown + confirm (I32 index) | yes (SET) |
| TOGGLE | 5 | switch + confirm (BOOL) | yes (SET) |
| BUTTON | 6 | button, no confirm | press only (PRESS) |

#### 5.2.2 Flags

| Bit | Name | Meaning |
|---|---|---|
| 0 | DISABLED_ONLY | robot rejects SET/PRESS while enabled (status REJECTED_ENABLED) |
| 1 | HAS_VAR_NAME | registered with `DASH_TUNE`; included in `Config.h` export |
| 2–7 | — | reserved, 0 |

### 5.3 SCHEMA_END `0x03` — 6 bytes

| Offset | Field | Type |
|---|---|---|
| 2 | schema hash | u32 (same as in HELLO) |

The website checks: every id 0…count−1 was received, and its own hash of the bodies matches.
If not, it sends REQUEST_SCHEMA again (at most 3 tries, then shows an error).

### 5.4 DATA `0x04` — 7 + 5·n bytes

| Offset | Field | Type | Notes |
|---|---|---|---|
| 2 | robot time | u32 | `millis()` when the values were read |
| 6 | count n | u8 | |
| 7 | n × (entry id u8, value 4 B) | | |

- Only entries with a value to show: READOUT, GRAPH, INDICATOR **and** tunables (so the website
  sees changes the robot code makes itself, e.g. "robot: 0.42"). BUTTONs never appear.
- n is as large as fits: at a 20-byte payload that's 2 values, at 244 it's 47.
- Each entry is sent at its own `.rate()`, only when its value changed. Unchanged values are
  re-sent about once per second (keep-alive). Tunables are checked at 5 Hz.
- "Changed" means the 4 raw bytes differ, so a float that wobbles in the last digit counts as
  changed. Rates are what limit traffic.

### 5.5 ACK `0x05` — 9 bytes

| Offset | Field | Type | Notes |
|---|---|---|---|
| 2 | request id | u8 | copied from the SET / PRESS / SAVE / CLEAR_SAVED it answers |
| 3 | entry id | u8 | `0xFF` for SAVE / CLEAR_SAVED |
| 4 | status | u8 | §5.5.1 |
| 5 | applied value | value (4 B) | the value now in the variable (after clamping). 0 for PRESS / SAVE / CLEAR |

#### 5.5.1 Status codes

| Code | Name | Website shows |
|---|---|---|
| 0 | OK | green ✓ |
| 1 | CLAMPED | orange ⚠ "clamped to X" |
| 2 | REJECTED_ENABLED | red ✕ "disable robot first" |
| 3 | REJECTED_INVALID | red ✕ "invalid" (unknown id, wrong kind, NaN/∞, bad option index) |
| 4 | FAILED | red ✕ "robot couldn't save" (flash write error, SAVE / CLEAR only) |

The ACK is sent **after** the change is applied inside `Dash.update()`, so ✓ really does mean
the variable holds the value. If robot code never calls `Dash.update()`, no ACK comes, and the
website shows "No reply" after ~1 s. That's on purpose: it makes a missing `Dash.update()` obvious.

### 5.6 STATUS `0x06` — 13 bytes

| Offset | Field | Type | Notes |
|---|---|---|---|
| 2 | enabled | u8 | the robot's own `isEnabled()` result, which the banner shows |
| 3 | values source | u8 | 0 = code values, 1 = saved values |
| 4 | saved time | u32 | unix seconds from the SAVE that made them; 0 if code values |
| 8 | last heartbeat | u8 | counter of the most recent CONTROL received (website computes round-trip delay) |
| 9 | dropped | u16 | DATA messages dropped since connect because the send queue was full |
| 11 | update rate | u16 | how many times `Dash.update()` ran in the last second (0 = robot code isn't calling it) |

Sent immediately when `enabled` or `values source` changes, otherwise twice a second.

## 6. Dash In messages (website → robot)

Every Dash In message is ≤ 20 bytes.

| Type | Name | Size | Payload (from offset 2) | Write type |
|---|---|---|---|---|
| `0x81` | REQUEST_SCHEMA | 3 | website protocol version u8 | with response |
| `0x82` | SET | 8 | request id u8, entry id u8, value 4 B | with response |
| `0x83` | PRESS | 4 | request id u8, entry id u8 | with response |
| `0x84` | CONTROL | 4 | enable u8 (0/1), heartbeat counter u8 | **without** response, every 100 ms |
| `0x85` | SAVE | 7 | request id u8, unix time u32 | with response |
| `0x86` | CLEAR_SAVED | 3 | request id u8 | with response |
| `0x87` | REQUEST_VALUES | 2 | — (robot sends every value once, now) | with response |

- **Request ids** are a website-side counter (u8, wrapping) that matches each ACK to its request.
- **"With response"** only means Bluetooth confirms delivery. It is *not* the ACK. The ACK on
  Dash Out confirms the robot actually applied the change.
- **SET value** is in the entry's value type. The robot ignores SETs for non-tunable kinds
  (REJECTED_INVALID).
  - Numbers (TUNE_NUMBER, F32 or I32) are clamped to min…max → CLAMPED. NaN/∞ → REJECTED_INVALID.
  - CHOICE: an index outside 0…option count − 1 is REJECTED_INVALID, not clamped.
  - TOGGLE: byte 0 non-zero = true (same rule as DATA decoding); the robot stores exactly 0/1.
  - A rejected SET writes nothing; its ACK carries the variable's current value.
- Every SET / PRESS / SAVE / CLEAR_SAVED gets exactly one ACK. The robot never drops an ACK:
  if its priority send queue is full, it leaves the remaining commands in its inbox until the
  next `Dash.update()`.
- **SAVE** stores every tunable's current value in flash (Preferences namespace `pestodash`,
  key `values`), tagged with the running program's ID (ELF SHA-256) and the unix time from the
  message. Values are stored under the C++ name from `DASH_TUNE` if there is one, else the
  display name. ACK OK → STATUS says "saved values" with that time. ACK FAILED if flash
  couldn't be written. SAVE is allowed while enabled (writing flash pauses `loop()` briefly).
- **CLEAR_SAVED** erases the saved values. The values running right now do **not** change;
  the next reboot runs the code values. STATUS goes back to "code values".
- **On boot** (first `Dash.update()`): if the saved values came from this same program, each
  one is matched by name and loaded with the same checks as a SET (clamped to the current
  min/max; NaN, a dropdown index that no longer exists, or a different value type is skipped),
  and STATUS says "saved values". If a different program saved them (a new upload), they are
  erased and the code values run.
- A robot whose HELLO flag bit 0 is 0 (older library) answers SAVE / CLEAR_SAVED with
  REJECTED_INVALID.
- **CONTROL** is the enable heartbeat (PRD §7). The robot counts as enabled only if: connected,
  **and** the latest CONTROL has enable = 1, **and** a CONTROL arrived within the last 500 ms.
  Only the exact value `1` means enable; any other value counts as disabled (fail safe).
  Every new connection starts disabled until a CONTROL with enable = 1 arrives.

### 6.1 Website write queue (implementation rule)

Web Bluetooth allows **one** operation at a time per device. A second write while one is in
flight fails with "GATT operation already in progress". The existing gamepad write (every
100 ms) and Dash writes must therefore go through **one shared queue** in the website:

1. Gamepad packet (never delayed by Dash, per PRD N1). When a new gamepad packet arrives,
   it replaces any unsent older one.
2. CONTROL (also replaces any unsent older one).
3. Everything else, in order.

## 7. Robot-side rules

- The Bluetooth task only **copies bytes**: Dash In writes go into a small locked queue,
  and Dash Out messages come from a ring buffer filled by `Dash.update()`.
  User variables are only read and written inside `Dash.update()` (PRD L7).
- **Exception: CONTROL is recorded by the Bluetooth task the moment it arrives** (enable flag,
  counter, arrival time; no user variables) and never enters the queue. So `isEnabled()` is
  right, and the 500 ms timeout is on time, even if `loop()` is slow or never calls
  `Dash.update()`. (Added in PRD task 2.1; the website's fake robot mirrors it.)
- STATUS is also sent from `Dash.update()` the moment `isEnabled()` changes, including when
  the heartbeat times out, not only when a CONTROL arrives.
- If the Dash Out ring buffer is full, new DATA messages are **dropped** (counted in STATUS
  `dropped`). ACK, STATUS and schema messages are never dropped; the buffer keeps room for them.
- **At most one STATUS waits to be sent.** A newer STATUS replaces an unsent older one, so on a
  slow link STATUS can't pile up and delay ACKs. (Found with the fake robot at 5 messages/s.)
- Total Dash Out traffic is capped (PRD L5). The cap value is set in task 1.3.

## 8. Example bytes

SET entry 3 (an F32) to 0.42 with request id 7:
```
82 05 07 03 3D 0A D7 3E
│  │  │  │  └──────── 0.42f little-endian
│  │  │  └─ entry id 3
│  │  └─ request id 7
│  └─ seq 5
└─ SET
```
The robot clamps it to max 0.4 and replies:
```
05 2A 07 03 01 CD CC CC 3E      ACK, seq 42, req 7, entry 3, CLAMPED, applied 0.4f
```

## 9. Decisions made in review

1. **Smallest supported MTU** — *decided:* part index and part count are a full byte each
   (§5.2), so the 20-byte minimum payload works and no "packet size too small" error is needed.
2. **PRESS has a request id and gets an ACK** (PRD draft had only an entry id). The ACK
   lets the button show that the robot actually ran the callback, and makes "disable robot first"
   work for `.disabledOnly()` buttons.
3. **Every DATA message carries the robot's time.** That lets graphs use the robot's clock
   rather than arrival time, so Bluetooth bunching doesn't make lines jagged.
