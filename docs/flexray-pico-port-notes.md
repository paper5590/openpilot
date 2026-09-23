# FlexRay Support — pico-flexray Study & CMA Port Notes

Working notes on adding FlexRay support to the Volvo CMA fork, based on a study of the
[`dynm/pico-flexray`](https://github.com/dynm/pico-flexray/tree/Czok-v1) project (`Czok-v1` branch)
and a code-truthful comparison against our existing Volvo CAN carcontroller.

> Status: research / design sketch. No code written yet. The one car-specific unknown that gates
> everything is the Volvo FlexRay steering frame layout (frame ID + which bytes carry the command).

---

## 1. What pico-flexray is

A Raspberry Pi Pico (RP2040/RP2350) acting as a **transparent inline FlexRay bridge**, cut into the
wire between one ECU (the ADAS/steering module) and the rest of the vehicle's FlexRay bus. It
presents over USB as a **panda-compatible device**, so openpilot's existing `pandad`/`Panda`
plumbing can talk to it. Companion openpilot branch: `dynm/openpilot @ cabana-flexray`.

### Why FlexRay needs special handling (vs CAN)

- **CAN**: nodes talk whenever the bus is idle; hardware arbitration resolves collisions; timing is
  loose. You can cut the wire, put a controller+transceiver on each end, and store-and-forward.
- **FlexRay**: **TDMA** — a fixed repeating schedule assigns each frame ID a time slot. No
  arbitration. You **cannot** buffer-and-resend; a frame must go out in its slot or the schedule
  desyncs and the cluster throws faults. So the bridge must pass bits through inline with ~zero
  delay.

### Three layers of the design

1. **Sniff** (`flexray_bss_streamer.pio`): a PIO state machine bit-bangs RXD at 100 MHz, detects
   idle (bus high ≥ 11 bit-times) → TSS → aligns on the FSS rising edge, strips the BSS (`10`
   prefix on every byte), and DMAs raw payload bytes to RAM. FES triggers a CPU IRQ. CPU is out of
   the hot path.
2. **Transparent forward** (MITM bridge): two transceivers (ECU side / vehicle side), two mirror PIO
   SMs forward each direction. The transceiver echoes its own TX onto its RX, which caused a
   feedback loop (cluster DTCs); fixed with a PIO `irq set` / `wait irq` **mutex** so only one
   direction transmits at a time. Each frame is tagged with which transceiver it came from
   (`source` = `FROM_ECU` / `FROM_VEHICLE`), which is how you tell ECU-origin from vehicle-origin
   frames on a shared broadcast bus.
3. **Frame substitution**: payloads use AutoSAR **E2E protection** (`[CRC8][alive counter][data]`),
   where the CRC8 sits at the front but covers the whole payload — so on-the-fly modification is
   impossible (you'd need the CRC8 before you've seen the data). Solution is **cache → modify →
   inject**.

### FlexRay frame structure (from `flexray_frame.h`)

`TSS + FSS + n*(BSS + 8-bit data) + FES`. After stripping framing:

- 11-bit **frame ID**, 7-bit payload length (in 16-bit words), 11-bit header CRC,
  6-bit **cycle count** (not covered by header CRC; used for multiplexing),
  payload up to **254 bytes**, 24-bit **frame CRC** over header+payload.

---

## 2. The key insight: our CMA carcontroller already does cache-modify-inject

Our Volvo CAN code (`opendbc/car/volvo/volvocan.py`) already implements the exact pattern
pico-flexray needs, just for CAN:

1. **Cache** — `msg_lca`, `msg_lca_2`, `msg_pscm_related` are stock frame values read off the bus in
   `carstate.py`.
2. **Modify** — overwrite only chosen signals (e.g. `PILOT_ASSIST_ENGAGED=1`, `LCA_STEER`), keep the
   rest of the stock frame.
3. **Roll counter** — `counter_1`/`counter_2` grabbed from CarState, incremented forward (+2 / +4
   mod 16), persisted in the CarController across frames.
4. **Recompute checksum** — pack the frame, read the bytes back, run `checksum_lca_2_message(b0,b5)`
   / `checksum_2_0x69_message(...)`, then re-pack.
5. **Send** on bus 2 (party, where PSCM sits) via `packer.make_can_msg('LCA_2', 2, values)`.

That is cache-modify-inject. We already built it for CAN.

### Side-by-side

| Step | CAN today (`volvocan.py`) | FlexRay |
|---|---|---|
| Cache stock frame | `msg_lca_2` from carstate | Pico caches the stock FlexRay frame (template) |
| Modify signals | overwrite via CANPacker dict | pack from a DBC (see §3 for who does this) |
| Roll counter | `counter_1 += 2 % 16` in CarController | E2E "alive counter" instead of nibble counter |
| Checksum | one custom checksum, subset of bytes | E2E **CRC8** (whole payload) **+** FlexRay **CRC24** (whole frame) |
| When it sends | every 100 Hz frame, anytime | only in the frame's **time slot**, ~1 cycle later (5–20 ms) |
| Where it sends | panda bus 2 | Pico injects into the FlexRay segment |

---

## 3. Code-truthful: how "modify signals" actually works

**The Pico does not modify signals. It splices a raw byte range.** The firmware has no concept of a
DBC, signal name, or bit position.

### What the firmware does (`try_inject_frame`, `flexray_fowarder_with_injector.c`)

```c
memcpy(tpl_payload + replace_offset, replace_bytes, replace_len);   // the "modify" = one memcpy
fix_e2e_payload(tpl_payload + e2e_offset, e2e_init_value, e2e_len); // alive counter + E2E CRC8
fix_cycle_count(tpl->data, cycle_count);                           // low 6 bits of byte 4
fix_flexray_frame_crc(tpl->data, tpl->len);                        // CRC24 over whole frame
inject_frame(tpl->data, tpl->len, direction);                      // DMA out in slot
```

### The trigger rule (`flexray_injector_rules.h`) — their real BMW entry

```c
{ .trigger_id=0x47, .target_id=0x48, .cycle_mask=0b11, .cycle_base=1,
  .e2e_offset=0, .e2e_len=15, .replace_offset=2, .replace_len=14,
  .direction=INJECT_DIRECTION_TO_ECU }
```

- `trigger_id=0x47`: when this frame arrives (the one *before* the target in the schedule), the
  target's slot is next → time to inject.
- `target_id=0x48` = decimal 72 = the `ACC` message in their `dbc/lateral.dbc`
  (`steering_angle_req`, `steer_torque_req`, …).
- payload byte 0 = E2E CRC8, byte 1 = alive counter, **bytes 2–15 = the 14 host-supplied bytes**.
  Their DBC was authored so the steering signals sit in that contiguous window on purpose.
- Known limitation: the **lowest frame ID cannot be injected** — it has no predecessor to trigger on.

### The host protocol (`panda_usb.c`)

```
Vendor OUT op 0x90: [0x90][u16 id][u8 base][u16 len][len bytes slice]
op 0x91: [0x91][u8 enabled]   // injector enable
```

`injector_submit_override()` expects the slice as `[crc8_guard][full payload bytes]`, where
`crc8_guard = e2e_crc8(rest, init=0xf1)` is a **transport integrity check** between host and Pico
(not the frame's own E2E). It then extracts `bytes + 1 + replace_offset` for `replace_len`.

### What it looks like in our Python (opendbc)

Almost identical to `create_lca_message`, except it goes out a USB control transfer instead of
`make_can_msg`, and (in this firmware) it does **not** compute the app checksum or roll the counter —
the Pico's `fix_e2e_payload` owns those.

```python
# opendbc/car/volvo/volvoflexray.py  (new file, mirrors volvocan.py)

FLEXRAY_ACC_ID = 0x48
CYCLE_BASE     = 1
REPLACE_OFFSET = 2      # from the trigger rule
REPLACE_LEN    = 14

def create_acc_override(packer, apply_angle, apply_torque, msg_acc, lat_active):
    # 1. CACHE: msg_acc = stock ACC(0x48) signals read in carstate (same pattern as msg_lca today)
    values = dict(msg_acc)

    # 2. MODIFY SIGNALS by NAME via the DBC — the only place signals exist
    values['steering_angle_req'] = apply_angle  if lat_active else msg_acc['steering_angle_req']
    values['steer_torque_req']   = apply_torque if lat_active else msg_acc['steer_torque_req']
    values['steering_engaged']   = 1            if lat_active else msg_acc['steering_engaged']

    # 3. PACK the full frame with opendbc (lateral.dbc), like make_can_msg today
    _addr, payload, _bus = packer.make_can_msg('ACC', FLEXRAY_BUS, values)

    # 4. Prepend the transport CRC8 guard the Pico checks (init 0xf1 over the payload)
    guard = autosar_e2e_crc8(payload, 0xf1)
    slice_to_pico = bytes([guard]) + payload     # 1 + 16 = 17 bytes

    # 5. Ship via the FlexRay-panda vendor OUT (op 0x90), NOT can_sends
    return build_vendor_out_0x90(FLEXRAY_ACC_ID, CYCLE_BASE, slice_to_pico)
```

Steps 2–3 are identical to `create_lca_2_message` today. What drops out is the `checksum_*` /
counter-rolling dance. What's added is the guard byte + USB transfer.

### Who owns what (this firmware, as written)

| Field | CAN today | FlexRay (their firmware) |
|---|---|---|
| Signal values | Python (DBC dict) | **Python** (DBC dict) — same |
| App counter (alive) | Python (`counter_1+=2`) | **Pico** (`fix_e2e_payload` nibble++) |
| App checksum (E2E CRC8) | Python (`checksum_*`) | **Pico** (`fix_e2e_payload`) |
| Cycle count | n/a | **Pico** (`fix_cycle_count`) |
| Frame CRC24 | n/a | **Pico** (`fix_flexray_frame_crc`) |
| Slot timing | n/a (send anytime) | **Pico** (triggered by `trigger_id`) |

---

## 4. Answers to the framing questions

- **Keep CAN panda + add a FlexRay-panda?** Yes — intended topology. Two USB devices: existing panda
  on CAN (bus 0 main / 1 pt / 2 party), Pico on the FlexRay segment. `pandad` handles multiple pandas
  by serial. (Confirm whether CMA routes steering/ADAS over FlexRay at all — our topology notes have
  PSCM on CAN bus 2.)
- **Logs FlexRay into rlogs like CAN?** Yes, cheaply: frames arrive via the panda path and pack into
  the existing `can` message, so `loggerd` logs them and cabana shows them with no new message type.
  Caveats to decide early: 254-byte payloads vs CAN's 8; where the cycle-count field lives. The
  `cabana-flexray` branch already made these choices — read it rather than guess.
- **Is message rewrite like CAN?** Same shape (pack from a DBC, roll a counter, set a checksum),
  stricter rules (inject in-slot, two checksum layers, ~1 cycle latency). The slot timing + CRC24
  live in the Pico, not openpilot.

---

## 5. Open decisions / constraints for the CMA port

1. **Contiguous byte window.** A rule is a single `replace_offset`/`replace_len` range. Their DBC was
   authored so the steering signals are contiguous (bytes 2–15). If Volvo's FlexRay steering frame
   scatters the needed bits across non-contiguous bytes, we either widen the window (hand more of the
   frame to openpilot) or add a second rule — a **firmware edit** to `INJECT_TRIGGERS[]`.
2. **Who owns E2E.** As written, the Pico owns E2E CRC8 + alive counter. If we prefer opendbc to own
   them (reviewable, per-variant, no reflash — like `checksum_lca_2_message` today), drop
   `fix_e2e_payload` from `try_inject_frame` and compute CRC8 + alive counter in `volvoflexray.py`.
   That's a firmware-side change; decide before wiring the DBC.
3. **~1 cycle latency** (5–20 ms) on injected commands. Our counter/envelope logic doesn't care, but
   it's a timing fact.

---

## 6. Next steps

1. **Confirm the CMA FlexRay map** — does the XC40 carry steering/ADAS on FlexRay, and which frame
   IDs? Answer by sniffing the car read-only (single transceiver) first. This is also the safe first
   milestone: pure logging, nothing injected.
2. **Diff `dynm/openpilot @ cabana-flexray` against our base** to get the exact list of touched files
   (cereal / pandad / cabana / opendbc) and how they chose to log FlexRay frames.
3. **Author the Volvo `INJECT_TRIGGERS[]` entry** once the steering frame ID + byte layout are known
   (the one genuinely car-specific piece).

## Reference files (in pico-flexray `Czok-v1`)

- `src/flexray_bss_streamer.pio` — sniffer PIO
- `src/flexray_fowarder_with_injector.c` — forwarder + injector (`try_inject_frame`, `fix_e2e_payload`)
- `src/flexray_injector_rules.h` — `INJECT_TRIGGERS[]` (the host/firmware contract)
- `src/panda_usb.c` — panda-compatible USB, vendor OUT ops 0x90/0x91
- `src/flexray_frame.h` / `flexray_frame.c` — frame struct, CRC24 + E2E CRC8
- `dbc/lateral.dbc` — example steering DBC (`ACC` id 72 / 0x48)
- `build_replay_payload.py` — FlexRay wire encoder (CRC11/CRC24 tables)
