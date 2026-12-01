# TODO

**Product name: GAACE Gateway (2026-11-05).** The firmware repository and
files keep the working name USBrepeater; "USBrepeater" below means this
firmware or the product. `GVER` and the factory-default `GNAME` now say
`GAACEgateway`; a board with a saved name keeps it until `SNAME` + `SAVE`.

**REF reference on `A1`: 2.5 V (ISL21070CIH325Z), confirmed 2026-11-06.**
A change to 1.25 V was noted on 2026-11-05, but that was a part-number
mix-up; the board has, and will keep, the 2.5 V reference (reads 3110
counts). The REF correction is ratiometric (`RefCal`/`REF_now`), so the
firmware doesn't depend on the voltage either way.

Design notes and open decisions for planned USBrepeater features. The
architecture below (4-device hub + Ethernet) is a **settled design as of
2026-09-25** — captured from design discussion so implementation can start
without re-deriving the reasoning.

**Status update (2026-10-05)**: the Ethernet *half* of this design is now
implemented for the current single downstream device — see
`src/USBrepeater.cpp` Section 6c and the README's Ethernet section. That
covers: QNEthernet bring-up (DHCP or static), a control-port TCP server
mirroring `SerialUSB1`, a data-port TCP server as a second passthrough
source, "last speaker wins" reply routing shared with `Serial` via `pcSide`,
and `GBAUD`/`SBAUD` for the baud-rate gap called out below. **Not yet
implemented**: the 4-device hub expansion itself (still blocked on sourcing
the 4-port hub) and everything below that's specifically about *multiple*
devices — per-device ring buffers, `SDEV` USB switching, one TCP port per
device instead of the single pair that exists now.

**Real-hardware validation (2026-10-05)**: tested on the actual Teensy 4.1
with the magjack installed. Confirmed working: link detection, DHCP lease
acquisition (`GETHSTAT` -> `LINKUP,DHCP,192.168.68.61,FALSE,FALSE`), and —
just as importantly — `setup()` completing without a crash on first contact
with real silicon (this was the real risk; `EthernetSetup()` and
`GAACE_Script`'s slot-0 preload had only ever been build-verified before
this). `GVER`/`GLINK`/`GBAUD`/`GSCRIPTST,0` all round-tripped correctly over
`SerialUSB1` in the same session.

Found one real, unrelated hardware/workflow issue along the way:
`pio run -t upload` intermittently failed to find the board automatically
(timeout, then one "error writing to Teensy" mid-programming on this dev
machine/cable) — resolved by manually double-tapping the Teensy's reset
button to force HalfKay bootloader mode before uploading, which then
succeeded reliably. Documented in the README's Building section. Not
investigated further (cable/hub-side, not a firmware issue).

**Full end-to-end validation (2026-10-06)**: both items above are now
resolved — a real downstream MIPS device was connected and a second machine
with an actual route to the Teensy's subnet was available. All four paths
confirmed on real hardware in one session:

- [x] USB passthrough — `GVER` sent into `Serial` was relayed to the MIPS
      device over `userial`; its reply (`Version 1.267,Sept 1,2026`) came
      back correctly.
- [x] TCP control port (`EthCtrlPort`) — `GVER` over TCP got the identical
      `commandProcessor` response as `SerialUSB1`.
- [x] TCP passthrough port (`EthDataPort`) — `GVER` over TCP was relayed to
      the same MIPS device and its reply came back over that TCP
      connection — the Ethernet-to-serial-converter use case this was
      built for, confirmed working.
- [x] Reply routing (`pcSide`, "last speaker wins") — switches correctly in
      both directions: after the Ethernet test, a follow-up USB request
      correctly got its reply back on USB, not the (by then closed)
      Ethernet connection.

Nothing left unverified from the original single-device design discussion.
Remaining open work in this file is specifically the multi-device
generalization (per-device ring buffers, `SDEV`, one TCP port per device).

## Hardware-verified development plan (2026-10-27) — USBrepeater Hub Carrier

Real hardware is designed, boards are on order. This section reviews the
actual schematic (`/Users/gordonanderson/GAACE_Local/Products/USBrepeater/KiCad/USBrepeater`,
exported and verified pin-by-pin via `kicad-cli sch export netlist`, not just
read visually), `UsbHubBoot.h`/`.cpp` (the hub boot helper, lives alongside
the schematic, not yet in this firmware repo), and
`USBrepeater_Hub_KiCad_Design_Guide_4.docx` (the design narrative) — and
replaces the speculative parts of "Settled design" below with what's
actually built. The multi-device *topology* decisions in that section
(per-device ring buffers, `SDEV`, one TCP port per device) still stand; this
section is the hardware ground truth they need to build against.

### Correction: the design guide's V1/V2 hub-strapping scheme is superseded

The docx (dated 2026-09-27) describes a two-variant plan: V1 = pure resistor
straps with the Teensy physically disconnected from the hub's SDA/SCL pins,
V2 = add population options later for real SMBus control. **The schematic
that was actually built does neither.** Verified via the exported netlist:
the Teensy drives all four hub strap pins directly as GPIO, every time, on
every board — there is no resistor-strap-only variant and no DNP population
option scheme in the real design:

| Teensy pin | Net (verified) | Hub pin (U6) |
| --- | --- | --- |
| 18 | `U4-18_A4_SDA` | 22 — SDA/SMBDATA/NON_REM1 |
| 19 | `U4-19_A5_SCL` | 24 — SCL/SMBCLK/CFG_SEL0 |
| 34 | `U4-34_RX8` | 25 — HS_IND/CFG_SEL1 |
| 35 | `U4-35_TX8` | 28 — SUSP_IND/LOCAL_PWR/NON_REM0 |
| 36 | via R12 (100k) | 26 — RESET_N (C8 0.1µF to GND at the node) |
| 32 | via R7 (4.7k) | 27 — VBUS_DET (R8 100k pull-down at the node) |

This is exactly what `UsbHubBoot.h`'s header comment and `UsbHubBoot.cpp`'s
`run()`/`attach()`/`detach()` implement — drive the straps while holding
reset, release reset, hold the strap levels past the hold time, then
tri-state the strap pins (which become the hub's `HS_IND`/`SUSP_IND` status
outputs on pins 34/35, and real SDA/SCL on 18/19 if a future build ever
wants actual SMBus). Treat `UsbHubBoot.h`/`.cpp` and the netlist as the
source of truth over the docx for anything hub-strapping-related.

**Standing constraint, not just a one-time setup step**: pins 18/19 and
34/35 are permanently committed to the hub interface on this board. Current
firmware uses neither (`Wire`/`Serial8` are never initialized anywhere in
`src/USBrepeater.cpp`), so there's no conflict today — but any future
feature must not claim `Wire` (default pins 18/19) or `Serial8` (pins
34/35). `UsbHubBoot.h`'s comment ("do not enable Serial8 or Wire before
run() returns") understates this: it's not just before `run()` returns,
it's never, for the life of this firmware, unless a real SMBus hub-control
feature is deliberately added later using those same pins for their real
function.

**Also confirmed not wired on the real board** (present in the docx's
§5.8 pin table, absent from the netlist — `unconnected-(U4-...)` entries
for every one of these): the Board-ID strap (pins 28/29) and all four
per-port `FLG` over-current flags (pins 37–40). Two consequences for
firmware: there's no way to detect hardware revision at boot (don't build
a feature assuming one exists), and over-current protection is fully
autonomous at the hub+switch level — firmware has no visibility into a
per-port fault, only `GLINK`-style "is something enumerated" after the
fact.

### Phase 0 — Hub bring-up (do this first; blocks everything else)

**Done (2026-10-27), compile-verified only — no hub board to test against
yet.**

- [x] Copied `UsbHubBoot.h`/`UsbHubBoot.cpp` verbatim from
      `/Users/gordonanderson/GAACE_Local/Products/USBrepeater/` into
      `include/`/`src/` of this repo.
- [x] Wired the exact sequence from `UsbHubBoot_example.ino` into
      `RepeaterModeSetup()` (`src/USBrepeater.cpp`, Section 6):
      `UsbHubBoot::run();` **before** `myusb.begin()`,
      `UsbHubBoot::attach();` **after**.
- [x] Confirmed no other use of pins 18/19/32/34/35/36 anywhere in
      firmware (`Wire`/`Serial8` are never initialized) — no conflict today.
- [x] Builds clean, no new warnings.
- [x] **Confirmed (2026-10-27, per the user): `UsbHubBoot::Options.nonRem`
      stays at its default** (`0`, all 4 ports removable/hot-pluggable) —
      correct for 4 USB-A connectors meant for pluggable downstream
      devices. No code change.
- [x] **Hardware-tested (2026-11-05)**: the first Hub Carrier board arrived
      and the Teensy is mounted on it.

### Phase 1 — Validate the hub itself before going to 4 devices

Bring-up order from the docx's own §9 is worth following literally: with
hub bring-up (Phase 0) done, plug in **one** downstream device to any one
of the 4 ports and run **today's existing single-`userial` firmware**
unchanged. This isolates "does the hub attach and pass traffic at all"
from "does 4-device multiplexing work" — don't debug both at once.

- [x] **Hardware-tested (2026-11-05)**: a real GAACE/MIPS command-processor
      device on downstream port 1. Pass criterion met exactly as specified:
      `GLINK` -> `TRUE`, `GDEVSTAT` -> `1,TRUE,0,0`, and `GVER` sent into
      the bridged `Serial` passthrough port got relayed through the
      USB2514B hub to the real device and its actual reply
      (`Version 1.269,Oct 30,2026`) came back correctly — same test as
      2026-10-06, now with the real hub in the path instead of a direct
      connection.

### Phase 2 — Multi-device support (4× `USBSerial_BigBuffer`)

**Implemented (2026-10-27), compile-verified only — no 4-device hardware to
test against yet.** `src/USBrepeater.cpp` Section 6 now has `userial1..4`,
one `DevPort` (ring buffer + connection state) per port, and `SDEV`/`GDEV`
(active device) plus `SADCDEV`/`GADCDEV` (independent `ADCThread`/script
target) commands. `GDEVSTAT` reports `dev,connected,bytesWaiting,
bytesDropped` per port.

**The device-identification question is resolved — by decision, not by
testing.** The `hub_port`-is-protected problem below turned out not to
matter: it's explicitly **the host's job**, not firmware's, to map port
number to device identity/function. The host switches `SDEV` through 1-4
and asks each one `GNAME`/`GVER` itself over the ordinary passthrough path,
building its own table. Firmware never tries to identify what's plugged
in — no injected identify-query, no caching, no parsing. This is simpler
than anything on the table before and sidesteps the `hub_port` limitation
entirely. (Original finding, kept for context: `Device_t` has a `hub_port`
field but it's `protected`, not reachable through `USBSerial_BigBuffer`;
the only identification it exposes publicly is `idVendor()`/`idProduct()`/
`manufacturer()`/`product()`/`serialNumber()` — moot now, but would matter
again if firmware-side identification is ever revisited.)

**Ring buffer / overflow design (decided):**
- Every port captures incoming bytes continuously into its own ring buffer
  (`DEVPORT_RINGBUF_SIZE`, `#define`, currently 2048 bytes — tunable),
  regardless of whether it's selected. Only the selected port's buffer gets
  flushed to the upstream, every tick — which naturally delivers backlog
  the moment `SDEV` switches to a port, with no special "flush on switch"
  code needed.
- Overflow policy: **drop incoming bytes once full**, preserving the order
  of what's already queued (rejected the drop-oldest/overwrite
  alternative — explicitly "this is bad no matter what," so correctness
  under pressure (preserve order) was prioritized over always having the
  freshest sample). `GDEVSTAT`'s `bytesDropped` is a monotonic since-boot
  counter, never auto-cleared (including on flush/select), so the loss is
  never silently hidden.
- The injection swallow-window (ADC/script replies that must never reach
  the host) happens at buffer-*push* time now, not flush time — a byte
  arriving during a port's swallow window is discarded before it can enter
  that port's ring buffer at all, so it can never leak out later even if
  that port becomes selected afterward.

- [x] **Hardware-tested (2026-11-05), partially** — one real device on
      port 1 (no devices on 2-4 yet). Confirmed on real hardware: `SDEV`
      switching across all 4 ports (including to an empty port and back),
      `GDEVSTAT` correctly distinguishing the connected port from the
      three empty ones, both switchable USB paths (`SDEV`/`Serial` and
      `SDEV2`/`SerialUSB2`) independently bridging real command/response
      traffic to the same real device, and the `ActiveDevice`/
      `ActiveDevice2` mutual-exclusivity check correctly rejecting a
      conflicting assignment (`SDEV2,1` NAKed while `SDEV` already held
      port 1; `SDEV,2` NAKed while `SDEV2` already held port 2). Also
      confirmed a real hot-unplug/replug cycle on real hardware: fully
      unplugging the one device correctly dropped `GDEVSTAT`/`GLINK` to
      `FALSE`, and replugging it (into either physical connector) had it
      re-enumerate, `GVER` passthrough work again, with `ADCUpdate` and the
      restored scripts (`Script0`/`Script1`) still ticking throughout —
      the whole-board state is unaffected by one port's USB device
      disconnecting.

      **Important finding, not a bug: `DevPort` 1-4 is not tied to which
      physical USB-A connector a device is in.** Confirmed by reading
      `USBHost_t36`'s own source (`enumeration.cpp`'s `claim_drivers()`):
      an attached device is handed to whichever `USBSerial_BigBuffer`
      instance (`userial1..userial4`) is first in an internal
      `available_drivers` list — ordered purely by construction/claim
      order, never consulting `Device_t::hub_port` (which the serial
      driver's own `claim()` never reads either). With one device
      connected, it will essentially always land on `userial1`
      (`DevPort 1`) no matter which of the 4 physical ports it's actually
      plugged into — confirmed directly: moving the single device from
      port 1 to port 2 left `GDEVSTAT`/`GDEV` reporting port 1 unchanged,
      because nothing else was occupying `userial1` to force it onto
      `userial2`. **This means single-device port-shuffling cannot test
      `DevPort` 2/3/4's code paths at all** — reaching them requires
      *multiple simultaneously-connected* devices (so earlier `userial*`
      slots are already claimed), not moving one device between
      connectors. Still not yet tested: whether/how a device's physical
      port can be recovered at all if a future feature ever needs it
      (today's architecture deliberately doesn't try — see the
      `hub_port`-is-protected note above, now backed by this confirmation
      that nothing downstream of that even attempts to use it).

      **Hardware-tested (2026-11-05), second device added — exercises
      `DevPort 2` for the first time.** With a second real MIPS device
      plugged into a different physical port, `userial1` was already
      claimed by the first device, so it correctly landed on `userial2`
      (`DevPort 2`): `GDEVSTAT` showed both `1,TRUE` and `2,TRUE`
      simultaneously (`3`/`4` still `FALSE`), and `Serial`/`SerialUSB2`
      bridged two *different* real devices at once with correct, distinct
      `GVER` replies (`Version 1.269,Oct 30,2026` vs.
      `Version 1.262,Feb 7,2026`). Then swapped which switchable port
      pointed at which device (`SDEV`/`SDEV2`, routed through a spare port
      to dodge the mutual-exclusivity check) and confirmed the replies
      swapped correctly too — no port/device cross-wiring. `ADCUpdate` and
      the restored scripts kept ticking throughout, `bytesDropped` stayed
      `0` on both. Still not yet tested: a 4th device,
      `bytesWaiting`/`bytesDropped` under actual sustained load, and
      hot-unplugging one of two simultaneously-connected devices
      specifically (today's hot-replug test, above, only ever had one
      device in play at a time).

      **Fixed (2026-11-05): devices with their own internal USB hub never
      enumerated — a software bug, not the board.** A 3rd MIPS unit (and
      the isolated electrometer, likely the same cause) was never detected
      on connectors 3/4, which first looked like a board assembly fault.
      Diagnosed with a one-off build routing `USBHost_t36`'s own
      enumeration trace to `SerialUSB2`
      (`PLATFORMIO_BUILD_FLAGS="-D USBHOST_PRINT_DEBUG
      -D USBHDBGSerial=SerialUSB2" pio run -t upload`, no repo change):
      the USB2514B correctly saw the connection on its port 3 and the
      device enumerated at 480 Mbit/s, so the connector was fine, but it
      identified as VID `1A40`/PID `0101`, a class-9 "USB 2.0 Hub"
      (Terminus FE1.1s). That MIPS unit has its own internal hub. The
      firmware had exactly one `USBHub` driver (`hub1`), already claimed
      by the board's own hub, so the nested hub was only offered to the
      free `USBSerial` instances, which correctly rejected it, and nothing
      behind it ever enumerated. A Mac handles nested hubs on its own,
      which is why these devices worked when plugged straight in. Fix:
      `hub2`-`hub5` added (one nested hub per downstream port), costing
      about 4 KB RAM. Verified on hardware: all 3 MIPS units connected at
      once (`GDEVSTAT` 1-3 `TRUE`), each reachable over USB and over its
      own Ethernet data port (5001-5003) with distinct `GVER` replies
      (v1.269, v1.262, v1.263). The nested-hub unit exposes a single CDC
      device behind its hub, so it uses one `DevPort` like the others;
      a device exposing several CDC devices would use more than one, so
      4 such devices could exceed `DEVPORT_COUNT` (see below).

      **Fixed (2026-11-05): full-speed serial devices were silently
      rejected — a second software bug.** The nested-hub fix didn't help
      the IsoElectrometer. Its trace showed it enumerating fine (VID
      `239A`/PID `801E`, a full-speed SAMD board, standard IAD CDC-ACM), but
      the serial driver rejected its 64-byte bulk endpoints.
      `USBSerial_BigBuffer`'s constructor defaults to `min_rxtx = 65`, so by
      design it only claims high-speed (512-byte) devices and leaves
      full-speed ones to the plain `USBSerial` class, which this firmware
      never instantiated. That excluded the electrometer and most
      FTDI/CP210x/CH340 USB-serial adapters. Fix: `userialN(myusb, 1)`.

      **Changed (2026-11-05): `DEVPORT_COUNT` 4 -> 6.** With the full-speed
      fix, the 3rd MIPS unit turned out to expose *two* serial devices
      behind its internal hub: an FTDI FT232R "USB-RS485 Cable" (VID
      `0403`/PID `6001`) and its controller, "MIPS, native USB" (VID
      `2341`/PID `003E`). With 4 instruments that made 5 serial devices for 4
      slots, and whichever arrived last went unclaimed. Decision (per the
      user): option A, raise the slot count to 6 rather than filter out
      non-CDC adapters. Slots are decoupled from the 4 physical connectors;
      `userial5/6` added, TCP data ports now 5001-5006, `GDEVSTAT`/`GETHSTAT`
      report 6 slots (a host-visible format change), help strings come
      from `DEVPORT_RANGE_STR`. The `Data` struct is unaffected (no
      signature bump). Ethernet budget: QNEthernet's default
      `MEMP_NUM_TCP_PCB` of 8 covers 1 control + 6 data connections, so 6
      is the ceiling without raising its lwIP limits. RAM cost about 14 KB
      (174 KB free). **Hardware-tested**: all 4 instruments connected at
      once, 5 slots populated, every command-capable device reachable
      over its own TCP port (slot 1 MIPS v1.269, slot 2 MIPS v1.262, slot
      3 IsoElectrometer v1.2, slot 5 MIPS v1.263); slot 4 is the RS-485
      adapter (silent, as expected); `SDEV,5`/`SDEV2,3` bridged USB
      correctly and `SDEV,7` was rejected. Not yet tested: slot 6, and
      concurrent load across many slots.
- [x] **Connector detection probe (2026-11-05), hardware-tested.** First
      step of the connector-based slots design (see "Planned: connector
      slots, device names, per-MIPS arbiter" below). `TrackedHub`/
      `SlotSerial` are thin subclasses that expose USBHost_t36's protected
      `Device_t` read-only; `devicePath()` walks a device's `hub_address`
      chain up to the board hub (the hub on the root port, `hub_address`
      0) and reports the board-hub port as the connector, plus the
      inner-hub port for a device behind its own hub. New diagnostic
      `GDEVPATH` lists every slot and hub. Slot assignment is unchanged.
      Verified with one MIPS (native USB, VID `2341`/PID `003E`) moved
      through all 4 connectors: it stayed in slot 1 and `GDEVPATH`
      reported connector 1, 2, 3, 4 matching the board labels (USB2514B
      `0424`/`2514` at address 1, hub port = connector), so no
      translation table is needed. Passthrough kept working. Not yet
      tested: a MIPS with an internal hub (inner-port reporting).
- [ ] `SDEV`'s reply-delivery-on-switch behavior (the core of the "nothing
      is lost" design) only really proves itself with a device that
      actually sends meaningful unsolicited chatter while not selected —
      worth a deliberate test for this specifically, not just "does it
      enumerate."

### Phase 3 — Analog input (AIN, SMA) hardware alignment

**Already done**, confirmed in `src/USBrepeater.cpp` (commit `8bc42ec`):
12-bit resolution, 32× hardware averaging, 16× software averaging,
one shared `readAdcCounts()` read path — exactly what the design guide's
§5.6.2 recommends. No firmware change needed for this part.

**Implemented (2026-10-27), compile-verified only — no AIN hardware here
yet to test against.** `src/USBrepeater.cpp` Section 5:
- [x] **`AinRange` promoted from "population option, no firmware change
      needed" to an explicit build-time `#define`.** Still true that
      `AdcScaleM`/`AdcScaleB` fully absorb gain/offset/sign either way
      (nothing *requires* the `#define`) — but `AIN_RANGE_UNIPOLAR` /
      `AIN_RANGE_BIPOLAR` (`platformio.ini`, default `BIPOLAR`) now selects
      the correct starting-point `AdcScaleM`/`AdcScaleB` as the factory
      default, so a fresh board reads real volts out of the box instead of
      raw counts until someone manually calibrates it. `SADCM`/`SADCB`
      still override live afterward, same as before. Starting-point values
      (12-bit-adjusted from the docx's §5.6/§5.6.2 transfer functions —
      confirm against the actual populated range before trusting them):
      - ±10 V range (`AIN_RANGE_BIPOLAR`, the default): `AdcScaleM=0.005348,
        AdcScaleB=-10.96`
      - 0–10 V range (`AIN_RANGE_UNIPOLAR`): `AdcScaleM=0.002705,
        AdcScaleB=-0.496`
      **Confirmed (2026-10-27, per the user): the board design supports
      either range, and the first board ordered is ±10V.**
      `platformio.ini` now sets `-D AIN_RANGE_BIPOLAR` explicitly (rather
      than relying on the identical default) so this stays correct if a
      future board picks `UNIPOLAR` and the code's own default ever
      changes.
- [x] **REF channel (A1) ratiometric correction — implemented.** Added
      `RefCal` to `Data` (`Signature` bumped `0xAA55A5AB` -> `0xAA55A5AC`
      alongside the filter field below), `readRefCounts()` (same averaged-
      read path as AIN, on `AIN_REF_PIN`=`A1`), `CALREF` (captures the
      current A1 average into `data.RefCal`, live; `SAVE` to persist), and
      `GREFCAL` (reads it back). `scaleAdcValue()` is now the single shared
      function computing `AdcScaleM*counts+AdcScaleB` and then, if
      `RefCal > 0`, multiplying by `RefCal/REF_now` per the docx's §5.6.1
      formula — used by `GADC`, `ADCUpdate()`, and the script
      `scale_send()` syscall, so all three apply the correction (or don't,
      before `CALREF` has ever been run) identically. `RefCal <= 0` (the
      factory default) disables the correction entirely — until `CALREF`
      is run, the channel is wired but unused, exactly as before this
      change.
- [x] **First power-supply test (2026-11-05): the AIN path works and is
      linear, but its gain and offset don't match the design.** A bench
      supply on AIN, stepped 0-4 V in 1 V steps (default scaling, filter
      and REF correction off):

      | Supply | Counts |
      |---|---|
      | 0 V | 2742.7 |
      | 1 V | 2999.7 |
      | 2 V | 3256.5 |
      | 3 V | 3514.6 |
      | 4 V | 3770.2 |
      | 5 V | 4028.4 |

      That's 256-258 counts per volt (very linear) with 0 V at 2743 counts,
      so the ADC saturates at about +5.3 V. The schematic's front end
      (J1 -> R4 49.9k into a node with R5 15.4k to +3.3 V and R6 21.1k to
      GND, buffered by U3A, an OPA2376 follower, then R9 10k / C1 1 nF into
      A0) should give about 188 counts/V with 0 V near 2009 counts, a
      ±10 V range. **Open: the user is checking the board against the
      build** (part values/population on R4/R5/R6). Safety: U3 runs from
      +3.3 V, so A0 can't exceed 3.3 V; inputs past ~5.3 V just saturate.
      If the hardware is right as built, a two-point fit from this data is
      `SADCM,0.003891` / `SADCB,-10.672`. Noise was about ±0.3 counts.
      Still to do: calibration once the hardware is confirmed,
      `CALREF`/REF-correction testing, and the filter on a noisy signal.
- [x] **ADC-driven script tracking a real input (2026-11-05).** With the
      ADC demo armed and `SADCCMD,SRFADRV,1` targeting a MIPS, the MIPS's
      RF drive followed every supply step within one script run (3.71,
      5.08, 6.45, 7.83, 9.20, then back down to 7.84) and never resent
      during a 12 s steady hold (noise well under the 20-count threshold).
      The log stopped after 26 s only because the MIPS host application
      opened the same USB passthrough port mid-test; the board was fine.
- [x] ~~**`GADCM`/`GADCB` show only 2 decimal places**~~ (2026-11-06).
      They are now function commands that print 7 significant digits
      (`GADCM` -> `0.0053988`). `SADCM`/`SADCB` also NAK a non-number:
      the old `CMDfloat` path used `String::toFloat()`, so `SADCM,abc`
      silently set the slope to 0.
- [x] **AIN calibration, ±10 V board (2026-11-06).** Bench source at the
      AIN connector, 30 `GADC` reads per point, filter off:

      | Input | Counts | Default scale | Calibrated |
      |---|---|---|---|
      | open | 2083.6 | +0.183 V | |
      | 0 V | 2070.91 | +0.115 V | -0.006 V |
      | +10 V | 3921.45 | +10.012 V | +10.003 V |
      | -10 V | 216.92 | -9.800 V | -10.003 V |
      | +5 V (check point, not in the fit) | 2995.97 | | +5.0004 V |

      Least-squares fit: `SADCM,0.0053988` / `SADCB,-11.1742` (defaults
      were 0.005348 / -10.96, about 1 % low in gain). Error within ±6 mV
      over ±10 V; the two halves differ by 0.19 % in slope, which is the
      6 mV bow at 0 V. Noise about 0.1 count (0.5 mV) std. Range about
      -11.17 V to +10.93 V before the ADC clips. Then `CALREF` (RefCal =
      3110.06 counts), `SAVE`, and a reboot: all three values came back,
      and an unsaved change was discarded as expected.
- [x] **AIN calibration, second unit (serial 21630090), 2026-12-01.** Same
      method (bench source + meter at AIN, 30 `GADC` reads per point, filter
      off):

      | Input | Counts | Default scale | Calibrated |
      |---|---|---|---|
      | 0 V | 2069.04 | +0.105 V | -0.004 V |
      | +10 V | 3913.81 | +9.971 V | +10.002 V |
      | -10 V | 221.96 | -9.773 V | -10.002 V |
      | +5 V (check point, not in the fit) | 2991.64 | | +5.002 V |

      Fit `SADCM,0.0054173` / `SADCB,-11.20453`: within +/-4 mV over +/-10 V,
      halves differ 0.13 % in slope, noise about 0.1 count. Range about
      -11.20 V to +10.98 V. `CALREF` = 3106.94. Saved; survived a reboot.
- [x] **REF reads 3110 counts, about 2.51 V** — as expected for the 2.5 V
      reference this board has (the 1.25 V note was a part-number mix-up).

### Phase 3a — AIN low-pass filter (tunable without reflashing)

**Implemented (2026-10-27), compile-verified only.** Not something the
docx specified — raised directly by the user: oversampling (already done,
Phase 3 above) addresses quantization noise within one read; it does
nothing for noise *between* reads on a genuinely noisy signal, which is
what a low-pass filter is for, and it needed to be tunable live, not a
rebuild-to-change `#define`.

`applyAdcLowPass()` (`src/USBrepeater.cpp`, Section 5) is a dt-corrected
exponential moving average applied on top of `readAveragedCounts()` inside
`readAdcCounts()` — so `GADC`/`ADCUpdate()`/the script `read_adc()`
syscall all get the filtered value identically, same single-source-of-
truth pattern as everything else in this file. New persisted field
`AdcFilterTauMs` (time constant in mS; `<= 0` disables it, today's
original raw-averaged behavior), settable live via `GADCFILTER`/
`SADCFILTER` — no reflash needed, per the requirement. dt-corrected
(computed from actual elapsed `millis()` each call, not a fixed per-call
coefficient) because `GADC` can be called on demand at any time, not just
on `ADCThread`'s own schedule — a fixed coefficient would make the
filter's real time constant drift with whichever caller happens to trigger
a given read. Deliberately *not* applied to the REF channel
(`readRefCounts()`) — REF is a slowly-drifting calibration factor, not a
noisy signal to track quickly, so plain averaging is the right amount of
smoothing there; only `readAdcCounts()` (AIN) runs through the filter.

- [x] **Tested on real hardware (2026-11-06).** 1 Hz sine, 2.07 Vpp on
      a 1.97 V offset, into AIN; `GADC` polled at about 186 reads/s (each
      read is about 5.3 ms, mostly the ADC averaging). One continuous
      capture on a shared clock, switching `SADCFILTER` between 6 s
      segments with filter-off segments between them as the phase
      reference, and a sine fitted to each:

      | Tau | Amplitude ratio (expected) | Lag (expected) |
      |---|---|---|
      | 0 | 1.000 | 0° (reference) |
      | 50 ms | 0.950 (0.954) | 17.3° (17.4°) |
      | 200 ms | 0.618 (0.623) | 50.9° (51.5°) |
      | 1000 ms | 0.159 (0.157) | 79.6° (81.0°) |

      A first-order low-pass with the configured time constant. DC level
      unchanged. Step response not measured separately (it follows from
      the same first-order filter).
- [ ] **The filter only updates when the ADC is read** (`GADC`, the ADC
      thread, or a script's `read_adc()`). With the ADC thread alone at
      its default 1000 ms interval, the filter sees one sample per second,
      so it can't remove noise faster than that (it aliases instead).
      For filtering to help in that setup, read faster than the noise
      (a shorter `SADCINT`), or sample the ADC on its own fast timer and
      filter there. Not changed yet.

### Phase 4 — Digital I/O (DIO, SMA)

Confirmed via the netlist: Teensy pin 2 → `74AHCT1G125` tri-state driver
(`DIO_OUT`), pin 3 → that driver's `OE_N` (`DIO_OE_N`; pulled up to 3.3V
on-board via **R15** — confirmed by re-checking the net directly against
the schematic, correcting an earlier pass through this same netlist that
missed R15 and wrongly flagged this as undriven/floating — defaults to
input/disabled at power-up, before firmware ever runs), pin 4 →
`74LVC1G17` Schmitt input (`DIO_IN`). Matches the docx's §5.8 proposal
exactly for this one connector (unlike the hub-strap and Board-ID pins,
which didn't make it into the real board as proposed).

**Implemented (2026-10-27), compile-verified only — no DIO hardware here
yet to test against.** `src/USBrepeater.cpp` Section 6d:
- [x] New `Data` field: `DioOutputEnabled` (`Signature` bumped
      `0xAA55A5AA` -> `0xAA55A5AB`).
- [x] New commands: `GDIODIR`/`SDIODIR` (`TRUE`=output enabled, drives
      `OE_N` low; `FALSE`=input/high-Z, the safe default), `GDOUT`/`SDOUT`
      (drives `DIO_OUT` when direction is output), `GDIN` (reads `DIO_IN`,
      meaningful in both directions — with output enabled it reads back
      the actual line level, so a shorted or contended output is
      detectable). Implemented as `CMDfunction` pairs, not bidirectional
      `CMDbool` fields as originally sketched — direction/level changes
      have an immediate hardware side effect (driving a pin) that a plain
      field write can't do on its own, same reasoning as `SADCINT`.
- [x] Boot safety: `dioInit()` sets `DIO_OE_N` `OUTPUT`/`HIGH` (disabled)
      *before* touching `DIO_OUT` at all, called from `setup()`
      independent of mode, before command registration.
- [x] **Design decision (2026-10-27, per the user): direction is
      scriptable, not just control-port-settable.** `dio_set_dir()`,
      `dio_write()`, and `dio_read()` are all exposed as `GAACE_Script`
      syscalls (ids 3-5, alongside the ADC demo's 0-2), sharing the exact
      same `dioSetDirection()`/`dioWrite()`/`dioRead()` functions the
      control-port commands call — so a script loaded at startup can
      configure its own direction without depending on the host having
      set it first. This was a deliberate choice, not the default
      considered earlier in this file (which would have kept direction
      control-port-only); the user's stated reason: a script needs to be
      able to set up its direction on load.
- [ ] Not needed for V1: pin 2 is PWM-capable and pin 4 is
      interrupt/capture-capable specifically so a later feature (pulse
      output, edge-triggered ADC sampling — the docx explicitly raises "DIO
      edge triggers an ADC sample/send" as a future idea) doesn't need a
      board respin. Kept the V1 command/syscall handlers simple (static
      levels only); did not build the PWM/capture path now.
- [x] **Control-port test on real hardware (2026-11-06).** Line open,
      loopback through `GDIN`: with direction input, `SDOUT,TRUE` leaves
      the line low; `SDIODIR,TRUE` drives it high; `SDOUT` FALSE/TRUE and
      `1`/`0` follow on `GDIN` and `GDOUT`; `SDOUT,maybe` NAKs;
      `SDIODIR,FALSE` releases the line (stays low with `SDOUT,TRUE`).
      Meter on the SMA: 0 V with output disabled, 5 V output high, 0 V
      output low. External source with direction input: 5 V reads `TRUE`
      and 0 V reads `FALSE` (3 reads each).
- [x] **Script-side DIO test on real hardware (2026-11-06).** Three
      scripts in slot 1 (RAM only), each checked against the control port
      and a meter on the SMA:

      | Script | `r = dio_read()` | `GDIODIR` / `GDOUT` / `GDIN` | Meter |
      |---|---|---|---|
      | `dio_set_dir(true); dio_write(true);` | 1 | TRUE / TRUE / TRUE | 5 V |
      | `dio_write(false);` | 0 | TRUE / FALSE / FALSE | 0 V |
      | `dio_write(true); dio_set_dir(false);` | 0 | FALSE / TRUE / FALSE | 0 V |

      Scripts and the control port share one state, and turning the
      output off releases the line even with the level set high.

### Phase 5 — Documentation follow-up

- [ ] `USBrepeater_Hub_KiCad_Design_Guide_4.docx` should get a revision (or
      at least an errata note) reflecting the hub-strapping correction
      above, so nobody builds a future SMBus/Board-ID feature against the
      stale V1/V2 plan without checking the real schematic first. Low
      urgency — this TODO.md section is the correction of record in the
      meantime.

## Planned: connector slots, device names, per-MIPS arbiter

Agreed in design discussion (2026-11-05). **Reverses** the earlier
"firmware never identifies devices; the host maps slots itself" decision
(see "The device-identification question is resolved" in Phase 2): slot
numbers today are USB claim order, so which MIPS lands on slot 1 / data
port 1 / TCP 5001 depends on boot timing, replug order and devices that
expose two serial ports. That's unstable for hosts and unsafe for scripts
that change instrument settings.

Facts this design relies on (per the user):
- The only known nested-hub case is a MIPS with an internal temperature
  controller on a USB-to-RS-485 (FTDI) adapter behind the MIPS's own hub.
- Every GAACE device answers `GNAME`, and names are unique per system
  (collisions possible but assumed not to happen; no handling for them).
- About 90% of use is two MIPS on the two USB data ports, which should be
  transparent to the host software. With 4 MIPS, Ethernet (one TCP port
  per system) is the clean path.

**Part A — stable slots and names (build now):**
1. [x] Connector detection (`devicePath()`, `GDEVPATH`), verified above.
2. [x] Slots by connector: the GAACE device on connector N is slot N, an
       RS-485 adapter behind that connector's MIPS is slot N+4 (8 slots,
       TCP 5001-5008). Any device can go in any connector; the connector
       decides its number. `GDEVSTAT`/`GETHSTAT` grow to 8 entries
       (host-visible). **Done (2026-11-05).** USBHost_t36's driver objects
       (`userial1..8`, claim order) are now separate from slots:
       `updateSlotMap()` files each attached driver under its connector's
       slot every loop pass, and every former `userialPtr[slot]` use goes
       through `slotSerial()`/`slotConnected()`. Rule for the extra slot:
       a known bridge chip (FTDI `0403`, CP210x `10C4`, CH340 `1A86`,
       PL2303 `067B`) *behind an inner hub* prefers N+4, anything else N;
       if the preferred slot is taken the other is used, and if both are
       taken the device stays unassigned (slot 0 in `GDEVPATH`). Not behind
       the board hub at all = first free slot. lwIP `MEMP_NUM_TCP_PCB` and
       `MEMP_NUM_TCP_PCB_LISTEN` raised to 12 (`platformio.ini`). RAM1
       free 174 KB -> 155 KB.
3. [x] Data ports follow the lowest occupied connectors: data port 1
       takes the lowest-numbered connector with a device, data port 2 the
       next. Deterministic from cabling alone; adding a device on a lower
       connector shifts the assignment. A saved `SDEV`/`SDEV2` overrides.
       **Done (2026-11-05).** `SDEV`/`SDEV2` take 0 = automatic (now the
       factory default, no `Data` layout change, so no signature bump;
       a board with saved 1/2 keeps them until `SDEV,0`/`SDEV2,0` +
       `SAVE`). `GDEV`/`GDEV2` reply `<setting>,<effective slot>`
       (host-visible format change). When a data port's effective slot
       changes, its "last speaker" resets to the USB port, so an Ethernet
       client of the old slot never gets the new slot's output.

   **Hardware-tested (2026-11-05)**, QUAD (MIPS) and IsoElectrometer:
   - QUAD on connector 1, electrometer on connector 4: slots 1 and 4
     (under claim order the electrometer had been slot 2); `GDEV`/`GDEV2`
     `0,1`/`0,4`; `GNAME` through data port 1/2 answered `QUAD`/
     `IsoElectrometer` with no setup.
   - `SDEV2,1` pinned data port 2 to QUAD and data port 1 moved to the
     electrometer automatically; `SDEV,1` was then NAKed (port 2 held slot
     1); `SDEV,9` NAKed; `SDEV,0`/`SDEV2,0` restored the default layout.
   - Electrometer moved from connector 4 to connector 2 live: it became
     slot 2, slot 4 cleared, data port 2 followed it (`GDEV2` `0,2`,
     `GNAME` `IsoElectrometer`), QUAD undisturbed on slot 1/data port 1.
   - Ethernet (DHCP, 192.168.68.56): TCP 5001 answered `GNAME` `QUAD` and
     5002 `IsoElectrometer` (slots 1/2 = connectors 1/2); 5003-5008
     accepted connections and stayed silent (empty slots). All 9
     connections (control 5000 + data 5001-5008) open at once worked:
     `GETHSTAT` over TCP showed ctrl and all 8 data clients `TRUE`, and
     5001/5002 still answered, confirming the raised lwIP limits.
   - Power cycle with both plugged in (connectors 1/2): same layout after
     boot (fresh USB addresses 2/3): slots 1/2, `GDEV`/`GDEV2` `0,1`/`0,2`,
     data ports 1/2 and TCP 5001/5002 answered `QUAD`/`IsoElectrometer`.
   - **Slot N+4 rule tested (2026-11-06)** with the MIPS that has the
     internal hub (`1A40:0101`) and the RS-485 temperature-controller
     adapter (FTDI `0403:6001`): on connector 3 the MIPS was slot 3 and the
     adapter slot 7; on connector 1, slots 1 and 5. The adapter shows
     `NOTQUERIED` (no `GNAME` onto the RS-485 bus). Talking to the
     temperature controller through its data port is not yet tested.
   - **Found and worked around (2026-11-06): unplugging that MIPS could
     freeze USB detection.** With the MIPS alone, about 2 unplugs in 3
     went unseen, and after that no plug or unplug on any connector was
     seen until a reboot (the Teensy LED stayed on). Diagnosed with
     temporary instrumentation: the USB controller got stuck retrying a
     split transaction to the adapter (full speed, behind the MIPS's own
     hub) after it vanished. USBHost_t36 queues with unlimited retries, so
     the controller never reached hub1's queued "what changed on this
     port?" request. Not seen with a second instrument (the Astraea)
     plugged in, or with the library's debug output on (timing).
     Fix: `hubWatchdog()` (Section 6, `TrackedHub::stalled()`/
     `restartAt()`): a hub request queued and active but not started for
     100 ms restarts the controller's async schedule at that hub's queue.
     Refreshing the queue's overlay or ringing the async-advance doorbell
     did not clear it on their own. Tested: 9 of 9 plug/unplug cycles
     detected, 21 recoveries (about 3 per stalled unplug, one per hub
     request, so about 0.3 s of extra delay). `GDEVPATH`'s hub rows now
     end with a `stallRecoveries` count.
   - **Added (2026-12-01): scripts can talk to an instrument without knowing
     its name.** `device("*")` = the connected instrument on the lowest
     slot; `device("#n")` = whatever is on slot n. Both resolved on every
     command, in `handleSlot()` (Section 6e); no compiler change. Tested on
     unit 21142560 with RFgen on connector 1: `"*"`, `"#1"` and `"RFgen"` all
     `ready` = 1 and `GFREQ` = 1172000, `dcmdf(*, GDRV)` = 6.92; `"#2"`
     (empty) and `"#9"` (no such slot) `ready` = 0, `dcmd` = 0. Not yet tested:
     `"*"` following an instrument to another connector.
   - **Fixed (2026-11-25): long control-port replies over TCP lost their end.**
     Ethernet test on the second unit (serial 21630090, DHCP 192.168.68.68):
     `GETHSTAT` stopped after the first data-port flag, `GDEVPATH` gave 95 of
     ~500 bytes, `GARBSTAT` two rows. Command replies are many small
     `print()`s; QNEthernet queues each as its own piece of a TCP segment,
     lwIP allows 16 (`TCP_SND_QUEUELEN`), and QNEthernet drops the rest
     without notice. Now the control client goes through `CtrlTcpStream`
     (Section 6c), which collects a reply and sends it in one write from
     `loop()`. Tested: `GETHSTAT` (all 8 data flags), `GARBSTAT`, `GDEVPATH`
     complete; `GCMDS` (5523 bytes) identical over TCP and USB. Control port
     `GVER` 3.2 ms median, data port 5001 to the MIPS 3.9 ms median, typed
     `GVER` on 5001 answered 2.6 ms after Enter. Data ports already wrote
     whole chunks and weren't affected.
   - **Fixed (2026-11-25): typing commands in a terminal took seconds.**
     The MIPS host app's terminal sends each keystroke as it's typed and
     Enter as a lone `\r`. The arbiter forwarded each keystroke after 50 ms
     as a "line" and waited 1 s for a reply the device never gives, so
     `GVER` typed by hand took about 4 s (`GARBLOG,1` showed `"G"`,`"V"`
     timing out, then `"ER\r"` answered in 20 ms); same with an RF
     generator. Now `\r` ends a line like `\n` (a `\n` right behind it is
     kept with it), a partial line opens no reply wait and the rest of the
     sender's line follows at once (ahead of other requesters), and the
     Enter that finishes it waits for the reply. Tested: typed `GVER` with
     150, 300 and 1500 ms between keys answered 0.8 ms after Enter; whole
     lines ending `\r`, `\r\n`, `\n` 0.7-0.9 ms; no timeouts. Added
     `GARBLOG,<slot>` (last 16 exchanges per slot) to find it.
   - **Fixed (2026-11-06): commands to instruments went out 3.5 ms late.**
     USBHost_t36 holds a partial USB packet for `DEFAULT_WRITE_TIMEOUT`
     (3500 us) after the last byte, and a command line is always a partial
     packet. The user's 900-point QUAD scan took 9.6 s through the Gateway
     vs 3.7 s direct. Now `writeTimeOut(100)` on every instrument driver
     (`setup()`). Measured through USB data port 1 to the QUAD: median
     round trip 0.7 ms (`GNAME`/`GVER`, back to back). Every 100 ms two
     commands take 15-19 ms instead; the control port never does and no
     other requester was active (`GARBSTAT` exchanges matched the test's
     own count), so this looks like the QUAD's own periodic work, which a
     direct connection would see too. **Scan with the fix: 4.0 s** (was
     9.6 s; 3.7 s direct), measured by the user.
   - [ ] **The watchdog reads USBHub's private `sending_control_transfer`**
     (USBHost_t36.h is included with `#define private public`), so it is
     tied to this library version's member names: re-check it if the
     Teensy platform's USBHost_t36 is updated. Worth reporting upstream
     (PJRC): bulk/interrupt qTDs are queued with CErr = 0 (unlimited
     retries), so one vanished full-speed device behind a hub's TT can
     starve the whole async schedule.
4. [x] `GNAME` queried on attach (retry while the MIPS boots, reply
       swallowed, slot held out of passthrough until answered or timed
       out); no reply = not a GAACE device. New `GDEVLIST` (slot,
       connector, name, VID/PID, main/extra).
       **Done (2026-11-05).** Per-slot `DevIdent` state machine (Section
       6): first `GNAME` 300 ms after attach, 300 ms reply timeout, retry
       every 700 ms, 8 tries (~8 s), then `NONAME`; a NAK is `NONAME`
       straight away. Only a complete ACK/NAK line settles it, so a boot
       banner or an echoed command is ignored. While `PENDING`, the slot's
       bytes go to the parser, and `slotReady()` holds it out of host
       passthrough, Ethernet, `ADCUpdate()` and the script syscalls; the
       automatic data-port layout still counts it as occupied, so nothing
       shifts. Slots 5-8 are not queried (would put `GNAME` on a temperature
       controller's RS-485 bus); `DEVIDENT,<slot>` forces it. Also
       `GDEVSLOT,<name>` (case-insensitive, lowest slot wins on a
       duplicate) and `slotByName()` for the scripts work in Part B.
       Fixed along the way: `sys_scale_send()` wrote to the target slot
       without checking a device was there; with connector slots an empty
       slot has no driver object, so a script would have crashed the board.
       It now checks `slotReady()`.

       **Hardware-tested (2026-11-05)**, QUAD on connector 1 and
       IsoElectrometer on connector 2: both identified at boot (`GDEVLIST`
       `NAMED,QUAD` / `NAMED,IsoElectrometer`); `GDEVSLOT,QUAD` -> 1,
       `GDEVSLOT,isoelectrometer` -> 2, `GDEVSLOT,NOPE` NAKed. First run
       leaked one `\n` to the open data port (GAACE replies end `\r\n` and
       the parser settled on `\r`); fixed by also dropping the `\n` after a
       settled reply. Retested: `DEVIDENT,1`/`DEVIDENT,2` went `PENDING` ->
       `NAMED` with zero bytes reaching either open data port, and `GVER`
       passthrough was clean afterwards on both. Hot-plug: the electrometer
       moved live from connector 2 to 3 was re-identified on its new slot
       (`3,3,MAIN,239A,801E,NAMED,IsoElectrometer`), `GDEVSLOT` followed it
       (-> 3), data port 2 followed automatically (`GDEV2` `0,3`, `GVER`
       clean) and TCP 5003 answered `GNAME`; nothing left buffered.

**Part B — scripts that talk to several MIPS (after Part A is proven):**
- [x] **B1. Per-MIPS arbiter — done (2026-11-05), hardware-tested.**
  One command in progress per device; host passthrough and the repeater's
  own sends queue. As built (`src/USBrepeater.cpp` Section 6, "PER-SLOT
  ARBITER"): line sources for data port 1, data port 2, each slot's TCP
  client, and one internal source per slot (ADC/script sends; a newer
  value replaces one still waiting). An exchange ends at the reply's
  newline plus 20 ms of quiet (`ARB_QUIET_MS`; covers multi-line replies)
  or after 1 s (`ARB_TIMEOUT_MS`, counted in `GARBSTAT`). Fast path: the
  same requester's next line, with nobody else waiting, goes straight out
  without the quiet gap. Output is flushed to the exchange's owner before
  the arbiter can hand the device to someone else; unsolicited output
  goes to the last owner, else the bridged USB port, else the TCP client.
  Whitespace-only lines open no exchange. Partial lines are forwarded
  after 50 ms idle. Replaces `pcSide`/`pcSide2` and the ADC quiet-guard/
  swallow-window heuristics (`DevPort` fields removed). New `GARBSTAT`.
  The same internal path is what B3's `dcmd()` will use.

  Found and fixed on the way: **every TCP reply waited ~250 ms**
  (QNEthernet holds written data until `flush()` or lwIP's 250 ms TCP
  timer; this predates the arbiter). TCP clients are now flushed after
  each write (data ports in `devPortFlush()`, the control port in
  `loop()`) and get `setNoDelay(true)` on accept: data port 250 -> 10 ms,
  control port 250 -> 3.7 ms per command.

  Hardware results (QUAD on slot 1, IsoElectrometer on slot 3):
  - Single host: USB 5.9 ms/command, TCP ~10-12 ms.
  - USB data port 1 (`GVER`) and TCP 5001 (`GNAME`) hammering QUAD at
    once, 100 each: 0 misrouted replies.
  - Four requesters on two devices at once (USB1 + TCP 5001 on QUAD, USB2
    + TCP 5003 on the electrometer), 150 each: 600 exchanges, 0 misrouted,
    0 timeouts, ~22-33 ms/command each under contention.
  - ADC sends (`GVER,<value>` every 50 ms, harmless: NAKed) interleaved
    with 200 host `GNAME`s to the electrometer: 330 exchanges, 0 bad host
    replies, 0 stray bytes, 0 timeouts. ADC settings restored afterwards
    (target 1, `SETVAL`, 1000 ms; never saved).
  - Not yet tested: the MIPS host application itself through the arbiter
    (data port 1 and over TCP), and a device that sends unsolicited
    output.
- [x] **B2. VM "waiting" state — done (2026-11-05)**, GAACE_Script
  `1a38a1d`. A syscall calls `vmRequestWait(token)`; the VM stops after
  that call with `VM_WAITING`, keeping its place, and `vmResume()` pushes
  the result later. `ScriptRuntime::setWaitPoll()`/`poll()` (called every
  `loop()` pass) resume a waiting slot once its result is ready; its
  periodic tick doesn't restart it. Native tests only (no device use yet).
- [x] **B3. Language — done (2026-11-05), hardware-tested.** GAACE_Script
  `7fe6c2b`: built-ins `device("NAME")`, `ready(dev)`,
  `dcmd(dev, "CMD", args)`, `dcmdf(...)` (new opcodes appended; a
  `DeviceBridge` the project registers), plus `GSCRIPTVAR,<slot>,<var>` for
  debugging. **Built-ins, not syscalls: the syscall table hash did not
  change** (still `6501A214`), so saved scripts didn't need recompiling,
  contrary to the plan above. USBrepeater side (Section 6e): handles stand
  for a name (looked up by `GNAME` on every use, so they survive a
  replug); each `dcmd()` becomes a script request (`SCRIPT_REQS` = 8 in
  flight) queued in the device's arbiter, answered at the reply's first
  newline, and the script resumes via `scripts.poll()`. Device absent or
  gone -> 0 without pausing; no reply -> 0 after `ARB_TIMEOUT_MS`.
  `GARBSTAT` shows `SCRIPT` as owner.

  Found and fixed on hardware: the MIPS firmware ends a bare ACK and a NAK
  with `\n\r` (but value replies with `\r\n`), so after a script request
  settled on `\n` a lone `\r` could reach the device's next requester. The
  same applied to the `GNAME` query on attach. Both now drop the other
  line-ending character if it arrives next.

  Hardware results (QUAD on slot 1, IsoElectrometer on slot 3):
  - Lookup: handles 1/2/3 for QUAD/IsoElectrometer/NOPE; `ready()` 1/1/0;
    `dcmdf(q,"GRFADRV",1)` matched a direct read; absent device -> 0.
  - Write and read back by name, script every 100 ms, 28 runs:
    `dcmd(q,"SRFADRV",1,2.5)` then `dcmdf(q,"GRFADRV",1)` = 2.5 every
    time, while data port 1 sent 200 `GVER`s to QUAD: 0 bad host replies,
    0 timeouts. RF drive restored to 0.00 afterwards.
  - Leak test after the fix: set + NAK + read every 100 ms (about 10 Hz
    with 3 device exchanges per run), 163 exchanges, 0 bytes reaching the
    idle data port 1, 0 timeouts.
  - Slot 1 currently holds a test script in RAM (disabled, not saved); the
    saved slot 1 script comes back on the next boot.
  - ~~Known: a set command's bare ACK reads as 0, same as a NAK~~ —
    **changed (2026-11-05, per the user): a bare ACK now returns 1** in
    both `cmd()` (GAACE_Script `1d6974c`) and `dcmd()` (`parseReply()`,
    Section 6e). Hardware-tested from a script: repeater set (`SADCEN`) ->
    1, MIPS set (`SRFADRV`, with the MIPS's `\n\r` ending) -> 1, unknown
    commands on either -> 0, `cmdf("GADCINT")` -> 1000.0. Behavior change
    for any script that relied on a set returning 0.
- [x] **B4. ADC target by name — done (2026-11-05), hardware-tested.**
  `SADCDEV,<name>` targets an instrument by its `GNAME` (case-insensitive);
  `SADCDEV,<n>` still targets slot n and clears the name. `GADCDEV` now
  replies `<setting>,<effective slot>` (host-visible format change).
  `adcTargetIdx()` resolves it for `ADCUpdate()`, `link_ready()` and
  `scale_send()`; an absent named target sends nothing. The name is a new
  setting, so it lives in a separate EEPROM record (`ExtData`, right after
  `Data`, own signature `EXT_SIGNATURE`) instead of in `Data`: changing
  `Data` would have meant a new `SIGNATURE` and every board resetting to
  defaults on its next boot. `SAVE` writes both, boot/`RESTORE` read both,
  and a board that never saved `ExtData` behaves exactly as before. Future
  settings can be appended to `ExtData` the same way.
  Hardware results: `SADCDEV,QUAD` -> `QUAD,1`, `SADCDEV,isoelectrometer`
  -> `isoelectrometer,3`, `SADCDEV,NOPE` -> `NOPE,0`; slot 9 and a 24-char
  name NAKed. With `SADCCMD,GVER` every 50 ms: targeting the electrometer by
  name gave 47 arbiter exchanges on its slot in 2 s; targeting `NOPE`
  sent nothing to any device. ADC settings restored afterwards (target 1,
  `SETVAL`, 1000 ms, disabled; never saved). Not yet tested: `SAVE` +
  reboot keeping the name (left alone so as not to overwrite the board's
  saved settings).
- [x] Scripts run once a second up to about 10 Hz; measure real MIPS reply
  times early. **Measured:** about 6 ms per MIPS exchange over USB; a
  3-exchange script sustains about 10 Hz.

Open questions:
- [x] Does the MIPS host app send non-command data (binary, firmware
      uploads) through the passthrough? If so, a raw mode that bypasses
      the arbiter is needed. **Answered (2026-11-05, per the user): no,
      ASCII text only.** No raw mode for now; host traffic can be handled
      line by line. Revisit if a host ever needs binary transfers.
- [x] Host-side features (`SDEV` by name, name-to-TCP-port lookup) are
      to be decided. Don't switch a data port while a host app has it
      open. **Done (2026-11-05, per the user):** `SDEV,<name>` /
      `SDEV2,<name>` pin a data port to an instrument by `GNAME`
      (overrides the number; `SDEV,<n>` or `SDEV,0` clears it), and
      `GDEVPORT,<name>` returns its TCP data port. Names saved in
      `ExtData` (`DevName`/`Dev2Name`; `EXT_SIGNATURE` bumped to
      `0x5A5AE002`, since the record grew the same day it was added).
      `SDEV`/`SDEV2` refuse a setting that collides now (same name, same
      pinned slot, or a name in the other port's pinned slot); a later
      collision leaves data port 2 idle. Hardware-tested: swapped both data
      ports by name (each answered the right `GNAME`), all three collision
      cases NAKed, an absent name left data port 1 idle without touching
      data port 2, `GDEVPORT,QUAD` -> 5001 and TCP 5001 answered `QUAD`;
      restored to automatic afterwards. **Replug tested (2026-11-06):**
      with `SDEV,Astraea` (16C0:0483) on connector 1, `GDEV` read
      `Astraea,1` and `GNAME` through USB data port 1 answered `Astraea`;
      after moving it to connector 3, `GDEV` read `Astraea,3`,
      `GDEVPORT,Astraea` 5003, and data port 1 still answered `Astraea`.
      Not saved.
- [ ] Unsolicited device output and no-reply timeouts under the arbiter.

## Settled design: 4 downstream devices via hub + Ethernet

**Real hardware now exists for this** — see "Hardware-verified development
plan" above for the actual schematic facts (hub strapping, AIN/REF/DIO
connectors, what's and isn't wired to the Teensy) and the phased work order.
This section is the topology/architecture design; that one is the hardware
ground truth it needs to build against.

**Goal**: support 4 downstream USB devices connected through a hub on the
Teensy's host port, reachable from the PC over both USB and Ethernet, with
enough spare Teensy headroom to eventually run control algorithms against all
4 devices — not just the current single-device ADC-injection feature.

**Note**: the Ethernet mechanics described below (QNEthernet, Stream-based
`cp.registerStream()`, last-speaker-wins reply routing, the baud-rate gap)
are no longer purely prospective — they're implemented for one device today
(see the status update above). What's left here is specifically the
multi-device generalization: one TCP port *per device* instead of today's
single data port, and the USB-side `SDEV` switching since USB can't give
every device its own port the way Ethernet can.

**Resolved (2026-10-27): per-device Ethernet data ports.** Implemented,
compile-verified only (no 4-port hub hardware yet to test against — same
caveat as Phase 2's USB-side multi-device work above). `data.EthDataPort`
was renamed `data.EthDataPortBase`: device 1 gets that port, devices 2-4 get
`EthDataPortBase`+1/+2/+3 (5001-5004 by default) — `EthernetServer
ethDataServer[DEVPORT_COUNT]` / `EthernetClient ethDataClient[DEVPORT_COUNT]`
in `src/USBrepeater.cpp` Section 6c, each bound/accepted independently in
`EthernetSetup()`/`EthernetUpdate()`. Every port is always reachable
regardless of `SDEV` — exactly the "no switching needed" design below.
`pcSide` (the single "last speaker wins" `Stream *`, Section 6) turned out
not to need becoming a per-device array: arbitration between `Serial` and
an Ethernet client only ever matters for `data.ActiveDevice` (the one device
`Serial` can currently reach at all), so `pcSide` stays scoped to whichever
device is selected *right now* and is simply never consulted for any other
port — those just always flush to their own dedicated Ethernet client once
it's connected (same "stays buffered until read" policy as everything else,
not forced onto `Serial` or discarded). `GETHSTAT` extended to report one
`dataConnected` flag per device instead of one overall. Build: `pio run`
clean, no new warnings.
- [x] **Hardware-tested (2026-11-05), partially** — real Hub Carrier
      board, 2 real downstream devices (ports 1/2), DHCP lease acquired
      (`GETHSTAT` -> `LINKUP,DHCP,192.168.68.59,...`), same machine
      reachable over the LAN. Confirmed: TCP control port (5000) gives
      identical responses to the USB control port; TCP data ports 5001/
      5002 each reach their own device with correct, distinct `GVER`
      replies; **data-port reachability confirmed independent of `SDEV`**
      — pointed `Serial` at device 3 (empty) and TCP port 5001 still
      reached device 1 correctly, exactly the "no switching needed"
      design point. Also re-confirmed "last speaker wins" reply routing,
      generalized to the per-device-port design: alternating
      USB -> Ethernet -> USB requests to the *same* device each got their
      reply back on the transport that sent that request, no leakage
      either direction. Still not yet tested: ports 3/4's TCP data ports
      (need a 3rd/4th device), concurrent *simultaneous* TCP connections
      to multiple data ports at once (today's test was sequential, one
      connection at a time), and sustained traffic/load.

### Device (downstream) side

- All 4 downstream devices stay connected continuously via a hub on the
  Teensy's USB **host** port — one `USBSerial_BigBuffer` object per device
  (`userial1..userial4`), each claimed and alive all the time, regardless of
  which device currently has interactive focus.
- Each device gets its own application-level **ring buffer** capturing
  incoming bytes at all times, including while not the currently-selected
  device. This is needed because a device can keep sending unsolicited bytes
  (status chatter, replies) even when nothing is actively reading it right
  now; without a buffer those bytes are lost or (worse) show up stale/mixed
  in once the device is reselected. Size generously — Teensy 4.1 has RAM to
  spare (~135 KB / 512 KB used today).
- Powered/self-powered hub strongly recommended — the Teensy's own host-port
  power budget can't reliably supply 4 downstream USB-serial devices.

### Host (PC) side — USB

- **Hardware ceiling: 3 total CDC ports.** Checked `usb_desc.h` in the
  installed Teensyduino core (`framework-arduinoteensy/cores/teensy4`): the
  i.MXRT1062's USB device controller gives Teensyduino 7 usable endpoint
  numbers beyond EP0, and each independent CDC-ACM port costs 2 (one ACM
  notification endpoint, one bulk data endpoint). `USB_TRIPLE_SERIAL` (3
  ports) uses 6 of 7 endpoints — one port short of what a 4th would need.
  There is no `USB_QUAD_SERIAL`; this is a real hardware limit, not a missing
  Tools-menu option. More physical CDC ports than 3 would require an add-on
  USB-to-serial bridge chip (separate BOM item), not attempted here.
- Decided allocation: **1 control port + 1 switchable data port.** Since
  host-side access to the 4 devices is sequential, not simultaneous, one
  data port that can be pointed at any of the 4 devices is sufficient.
  (Budget headroom exists for a 2nd data port later if simultaneous
  dual-device USB access is ever needed — 3-port ceiling allows control + 2
  data.)
- Device selection: a control-port command (e.g. `SDEV,<n>`) picks which of
  `userial1..userial4` the switchable data port is currently bridged to.
  Selecting a different device does not disconnect/reconnect the downstream
  USB device — it's a pointer change in firmware, same pattern as the
  existing `pcSide`/reply-routing logic.
- Persistence: active-device selection has a power-up default, stored in
  `Data` and saved/restored the same way as everything else today (`SAVE` /
  `RESTORE`).

### Host (PC) side — Ethernet

- One IP address, one TCP port per downstream device (4 total), always
  mapped 1:1 — no switching needed since Ethernet isn't endpoint-limited the
  way USB is. Control port is also reachable as its own TCP port.
- **Hardware**: Teensy 4.1 has a built-in Ethernet MAC (i.MXRT1062 ENET) and
  onboard PHY — no shield needed, just the RJ45 magjack module (sold
  separately by PJRC) soldered onto the board's bottom-side pads.
- **Library**: [QNEthernet](https://github.com/ssilverman/QNEthernet)
  (recommended — modern, actively maintained, lwIP-based) or
  [NativeEthernet](https://github.com/vjmuzik/NativeEthernet) (classic
  Arduino `Ethernet` API).
  **Licensing decision (2026-10-27, per the user): stay on QNEthernet
  (AGPL-3.0-or-later) for now** — noted, not acted on. If this needs
  revisiting (e.g. before a closed-source commercial release — the AGPL
  network-use clause matters most once the firmware source isn't already
  public), checked both alternatives' actual repos rather than going from
  memory: `NativeEthernet` is MIT, built on `vjmuzik/FNET` (a fork of
  `butok/FNET`) which is Apache-2.0 — neither carries AGPL's clause. API-
  wise it bills itself as "a direct replacement for the normal Ethernet.h
  library" (the modern, 2018+, Arduino Ethernet API — has `EthernetServer::
  accept()` and `Ethernet.linkStatus()` with the same semantics this
  firmware already relies on from QNEthernet's `accept()`/`linkState()`).
  A real port, not a one-line swap, though: the lwIP symbol-collision
  workaround (Section 1 of `src/USBrepeater.cpp`) is QNEthernet-specific
  and would simply go away; `linkState()` -> `linkStatus() == LinkON`;
  and `Ethernet.begin()` with no arguments (QNEthernet auto-uses Teensy's
  built-in MAC) would need to become `Ethernet.begin(mac)` with an
  explicitly-read MAC array, since the classic Ethernet-shield API predates
  chips with a MAC burned in. Whether `Ethernet.loop()`'s equivalent is
  needed on `EthernetThread` wasn't confirmed — would need checking against
  NativeEthernet's actual source before attempting the swap.
- `EthernetClient`/`EthernetServer` implement the Arduino `Stream` interface,
  same as `Serial`/`SerialUSB1` — each TCP connection can be handed to
  `cp.registerStream()` exactly like the control port is today, and to the
  same byte-pump logic used for USB passthrough. `GVER`, `GMODE`, `SADCxxx`,
  etc. work verbatim over the network with no command-processor changes.
- DHCP lease maintenance / link-state polling is a natural fit for another
  `Thread` on the existing `ThreadController` — no new scheduling mechanism
  needed. IP configuration (static vs. DHCP, address) is a few more fields
  on `Data`, persisted through the existing `SAVE`/`RESTORE` mechanism.

### Reply routing / arbitration

- Reuses the already-decided "last speaker wins" pattern (mirrors
  `commandProcessor::processStreams()`'s existing
  `serial = streams[i]; // route replies back to the stream that sent the command`)
  — a per-device `Stream *` pointer updated to whichever source (the
  switchable USB data port, or that device's dedicated Ethernet TCP port)
  most recently forwarded bytes to it. This only matters when both the USB
  data port and a device's Ethernet port are used against the *same* device
  concurrently; each device's Ethernet port is otherwise independent of the
  others.
- Same caveat as before: this solves who gets the reply, not simultaneous
  writes. Sustained concurrent traffic from both USB and Ethernet to the
  same device in the same loop iteration can still interleave on the wire.
  Accepted as a known edge case, as it was for the single-device design.
- Baud rate wrinkle also carries over per-device: `Serial.baud()` follows
  the PC's chosen baud for USB; TCP has no equivalent, so Ethernet-driven
  sessions need either a fixed configured baud per device or an explicit
  `SBAUD,<n>,<baud>` command.

### Background/control features (decoupled from interactive selection)

- The existing `ADCThread` feature (periodic ADC read -> command sent to a
  downstream device) must gain its own target-device setting (e.g.
  `SADCDEV,<n>` / `GADCDEV`), **independent of** whichever device currently
  has interactive focus via `SDEV`. Confirmed direction: independent, not
  coupled — the Teensy has plenty of spare headroom, and coupling it to the
  interactive selection would break background monitoring every time the
  operator switches devices.
- This generalizes: any future background feature (closed-loop control
  algorithms, per-device monitoring, etc.) follows the same pattern — its
  own configurable target device(s), running on the existing
  `ThreadController`, independent of interactive USB/Ethernet selection.
  This is the actual long-term motivation for the 4-device architecture —
  not just multiplexed passthrough, but a platform for running control
  algorithms against all 4 devices from the Teensy itself.

### Open implementation details (not yet decided)

- [x] Exact ring buffer size per device — `DEVPORT_RINGBUF_SIZE`, 2048 bytes,
      tunable `#define` (Section 6)
- [x] Exact command names/args — `SDEV`/`GDEV`, `SADCDEV`/`GADCDEV`,
      `SBAUD`/`GBAUD`, `?ETHCTRLPORT`/`?ETHDATAPORT` (the latter now the
      per-device base port), `?ETHDHCP`/`SETHIP`/`SETHMASK`/`SETHGW` — all
      implemented
- [x] `Data` struct layout additions — `ActiveDevice`, `AdcTargetDevice`,
      `EthDataPortBase` (renamed from the single-device `EthDataPort`); no
      per-device baud field was needed (`curBaud` stays shared across all 4
      ports, same as before)
- [x] **Resolved (2026-10-27, per the user): the 2nd USB data-port headroom
      is used now.** `USB_TRIPLE_SERIAL` (was `USB_DUAL_SERIAL`) gives
      `SerialUSB2`, a second switchable passthrough port alongside `Serial`
      — `SDEV2`/`GDEV2` select which downstream port (1-4) it's bridged to,
      mirroring `SDEV`/`GDEV` exactly. New persisted `Data` field
      `ActiveDevice2` (`Signature` bumped `0xAA55A5AC` -> `0xAA55A5AD`),
      default `2` (distinct from `ActiveDevice`'s default `1`). New
      `GLINK2` mirrors `GLINK` for the second port's connection state.
      See "Resolved: second switchable USB data port" below for the full
      design (the mutual-exclusivity constraint that makes this tractable,
      and what was explicitly *not* built).
- [ ] Confirm power budget / recommend a specific powered hub part in
      hardware docs once hardware is sourced

## Resolved: second switchable USB data port

**Implemented (2026-10-27), compile-verified only — no 4-port hub/4
downstream devices here yet to test two simultaneous USB sessions against.**

**The design problem and why it's tractable.** Before this, `pcSide`
(Section 6's "last speaker wins" pointer) only ever had to arbitrate
between `Serial` and one Ethernet client, for one selected device — a
clean 2-way case. Adding a second independently-switchable USB port
(`SerialUSB2`/`SDEV2`) risked turning that into 3-way arbitration (`Serial`,
`SerialUSB2`, and that device's own Ethernet client all able to write to
the *same* device at once, with only one ring buffer and one "last
speaker" slot to flush it to) — and a stale per-device `pcSide` array was
considered and rejected for the same reason the per-device-Ethernet-port
work rejected it: a device that stops being selected by one port but was
last written to via that port would otherwise keep flushing to it even
after the port moved on to a different device.

**Resolution (per the user): disallow the same device being selected by
both switchable USB ports at once.** `data.ActiveDevice` and
`data.ActiveDevice2` are kept mutually exclusive — `SDEV`/`SDEV2` NAK a
value that would make them equal (`src/USBrepeater.cpp`, `cmdSetDev()`/
`cmdSetDev2()`). This collapses the problem back to two independent
copies of the already-solved 2-way case: `pcSide` arbitrates `Serial` vs.
`ActiveDevice`'s own Ethernet client; `pcSide2` arbitrates `SerialUSB2` vs.
`ActiveDevice2`'s own Ethernet client; every other device (selected by
neither switchable port) just flushes to its own Ethernet client
unconditionally, exactly as before. No per-device array, no staleness
problem, no 3-way case to solve.

**What changed:**
- `platformio.ini`: `USB_TRIPLE_SERIAL` instead of `USB_DUAL_SERIAL` —
  within the hardware's already-documented 3-CDC-port ceiling (control +
  2 data; see "Host (PC) side — USB" above), so this uses the full
  available budget, not an over-budget 4th port.
- New persisted field `Data.ActiveDevice2` (`Signature` bumped
  `0xAA55A5AC` -> `0xAA55A5AD`), default `2`.
- New commands: `GDEV2`/`SDEV2` (mirrors `GDEV`/`SDEV`, with the mutual-
  exclusivity check), `GLINK2` (mirrors `GLINK`).
- `RepeaterModeLoop()` (Section 6) gained a second, structurally identical
  host<->device block for `SerialUSB2`/`ActiveDevice2`/`pcSide2`, and the
  existing "every other device, over its own Ethernet port" loop now skips
  both `selIdx` and `selIdx2` instead of just `selIdx`.
- `RepeaterModeSetup()`: added `SerialUSB2.begin(115200)` alongside
  `Serial.begin(115200)`.

**Deliberately not built:**
- **No per-device baud rate.** `curBaud` stays the single value shared
  across all 4 downstream ports (unchanged from before this round) — if
  `Serial` and `SerialUSB2` are both genuinely in use against two devices
  that need two different baud rates, `Serial.baud()`'s auto-follow (which
  only ever watches `Serial`, never `SerialUSB2`) will still only track
  one of them; `SBAUD` is the explicit escape hatch for the other, same as
  it already is for Ethernet-only use. Noted as a known limitation in the
  code (`curBaud`'s own comment, Section 6), not solved here — revisit if
  this stops being an acceptable tradeoff.
- **No second status LED.** `LED_BUILTIN` still only reflects
  `ActiveDevice`'s (port 1's) connection state; Teensy 4.1 has one builtin
  LED, and adding a second indicator would need an actual hardware pin
  decision, out of scope for this round.
- [ ] **Not yet tested on real hardware** — no 4-port hub/4 downstream
      devices here yet. First real test, once hardware arrives: open
      independent USB connections to `Serial` and `SerialUSB2` against two
      *different* devices simultaneously (confirming `SDEV`/`SDEV2`'s
      mutual-exclusivity rejection actually prevents pointing both at the
      same one), and confirm each session only ever sees its own device's
      traffic with no cross-talk.

## Future option (not committed): custom bytecode VM scripting layer

**Not part of the settled design above.** Captured here because it came up
in design discussion and the design is worth keeping, but it is a later
phase, contingent on the 4-device hub/Ethernet work above landing first —
not something to build alongside it.

**Scaffolded as its own library, now wired into this firmware as a real
(parallel) demo, not just an isolated example**: local sibling project
`../GAACE_Script`, pushed to
[GitHub](https://github.com/GordonAnderson/GAACE_Script). The VM core,
opcode encoding, syscall boundary, host-side compiler (`tools/gsc.py` —
variables, `if`/`else`, bounded `while`, `var` declarations for state that
persists across `vmRun()` calls), and a standardized N-slot runtime
(`GAACEScript::ScriptRuntime`, see below) are implemented and tested there.

**Standardized runtime, not a one-off** — decided this should become the
default way *any* GAACE project embeds scripting, not a per-project
reinvention each time (see design discussion: N script slots and per-VM
limits are per-project `#define`s with defaults, since resources vary
system to system; starting/stopping a script and changing its rate reuse
GAACE_Core's existing `threadCommands` rather than inventing new commands,
because each script slot is just another named `Thread`; the only
genuinely new commands are loading a script and querying limits/status).
Implemented in `GAACE_Script` as `ScriptRuntime` (constructor takes
`(&cp, &control)`, mirrors `threadCommands`'s own shape exactly):
- `SCRIPTLOAD,<slot>,<hex>` / `GSCRIPTLIMITS` / `GSCRIPTST,<slot>` — the new
  commands. Bytecode travels as hex over the existing ASCII line protocol
  (`gsc.py --format hex` already produces exactly this).
- `?TENA,Script<n>,...` / `?TINT,Script<n>,...` — start/stop/rate, free
  from `threadCommands`, since each slot is a named `Thread`
  ("Script0".."Script<N-1>") added to the project's `ThreadController`.
- `GAACE_SCRIPT_SLOTS`, `GAACE_SCRIPT_MAX_CODE_LEN`,
  `GAACE_SCRIPT_STACK_SIZE`, `GAACE_SCRIPT_VAR_SLOTS`,
  `GAACE_SCRIPT_MAX_SYSCALLS` — the per-project defines, all with defaults.

Found and fixed a real bug along the way: `commandProcessor::getValue(int*,
ll, ul)` treats `ll==0 && ul==0` as "skip the range check" by convention,
which would have silently disabled slot-index bounds checking whenever
`GAACE_SCRIPT_SLOTS==1` — a very plausible configuration on a tight board.
Both `SCRIPTLOAD` and `GSCRIPTST` validate the slot index explicitly
instead of relying on that convention.

**USBrepeater migrated onto it (Section 6b/8 in `src/USBrepeater.cpp`)**:
`gaace_scripts/adc_demo.gs` (compiled to `include/ScriptBytecode.h`) is
preloaded into slot 0 ("Script0") at boot, alongside `ADCThread`. The old
bespoke `?SCRIPTEN`/`GSCRIPTINT`/`SSCRIPTINT`/`GSCRIPTST` commands and the
hand-rolled `ScriptThread`/`scriptVm` are gone — replaced by the
standardized commands above, net removing code rather than adding it. The
three syscalls (`link_ready`, `read_adc`, `scale_send`) are unchanged: they
still drive the real downstream link, calibration fields, and guard/swallow
state `ADCUpdate()` uses. Slot 0 starts disabled (`Thread::enabled`, not a
persisted `Data` field anymore — see the open item below); enable with
`STENA,Script0,TRUE`. Not at the same time as `ADCEN,TRUE` against the same
downstream command — still double-sends.

Verified: builds successfully for `teensy41`; `GAACE_Script`'s own
`ScriptRuntime` was proven to actually link (not dead-code-eliminated) by
building its `BasicScript` example for both Teensy 4.1 and an Adafruit
Feather M0 (SAMD21) with real memory-usage deltas. The demo script's
compiled bytecode was dry-run against a simulated reading sequence through
the real VM before being embedded, confirming the threshold/persistence
logic behaves as intended. Not yet tested on real hardware — no downstream
device attached during this work.

**Motivation**: today's `ADCThread` is a single fixed pattern (read ADC ->
scale -> send one command to one device). With 4 persistently-connected
devices and per-device ring buffers already in place, the Teensy has real
spare headroom to run actual host-downloaded control logic against multiple
devices — conditionals, loops, math — instead of only ever the one hardcoded
ADC-injection behavior.

**Superseded direction: uLisp.** [uLisp](http://www.ulisp.com/)
(`technoblogy/ulisp-arm`) was researched first and does run on Teensy 4.0/4.1
(and, for what it's worth, already has ready-made support for common
SAMD21/SAMD51 Arduino boards too). But its default Teensy 4.x heap
(`WORKSPACESIZE 60000` objects x 8 bytes = ~469 KB) would overflow this
project's primary RAM bank even after shrinking it, its GC introduces
non-deterministic pauses that sit awkwardly next to this firmware's existing
timing-sensitive guards (ADC quiet guard / swallow window), and it's a much
bigger, more general piece of machinery than a fixed control-script use case
actually needs. Decided against it in favor of a minimal custom VM, sized to
exactly what's needed and small enough to be a reusable library rather than
a per-project integration exercise.

**Core design — a small stack machine, not an interpreter with a heap**:

```c
struct VM {
  int32_t stack[32];      // operand stack
  int32_t vars[16];       // local variable slots
  const uint8_t *code;    // script bytecode
  uint16_t pc, sp;
};
```

No dynamic allocation, no garbage collector — total footprint per running
script is under ~1 KB, vs. uLisp's ~469 KB default heap. This is the "not a
big footprint solution" requirement.

**Opcode set** (~20 opcodes; `IF`/`WHILE` are not opcodes — they compile down
to plain jumps, same as any real compiler's control-flow lowering):

| Category | Opcodes |
| --- | --- |
| Stack | `PUSH_I32 <i32>`, `DUP`, `POP` |
| Variables | `LOAD <slot>`, `STORE <slot>` |
| Arithmetic | `ADD SUB MUL DIV MOD NEG` |
| Compare | `EQ NE LT LE GT GE` (push 1/0) |
| Logic | `AND OR NOT` |
| Control flow | `JMP <offset>`, `JZ <offset>`, `JNZ <offset>` |
| Extension | `CALL <syscall_id> <argc>`, `HALT` |

Example lowering (confirms loop and if/then/else are covered, as required):

```
if (a > b) { send(0, X) } else { send(1, Y) }       while (cond) { body }
---------------------------------------------        --------------------
LOAD a                                                loop:
LOAD b                                                  <cond>
GT                                                      JZ  end
JZ  else                                                <body>
  <then body>                                           JMP loop
  JMP end                                              end:
else:
  <else body>
end:
```

**The syscall boundary — this is what makes it a reusable library, not a
one-off**: `CALL` invokes a function pointer from a table the *embedding
project* supplies, not anything the VM core knows about:

```c
typedef int32_t (*syscall_fn)(int32_t *args, uint8_t argc);
```

The VM core (opcode enum, `struct VM`, `vmRun()`) has zero hardware-specific
code in it — no `Serial`, no `USBHost_t36`, no Teensy headers anywhere.
USBrepeater registers its own syscall table (`read_adc`, `send_device`,
`read_ring_buffer`, `get_setting`, `set_setting`, ...); a future SAM-based
GAACE project would register a completely different table suited to its own
hardware, against the identical VM core. Ship it as its own repo
(`GAACE_Script` or similar) pulled in via `lib_deps`, exactly like
`GAACE_Core`/`ArduinoThread` are shared across projects today.

**Compiler lives on the host, not the device** — the Teensy only ever needs
the ~20-opcode interpreter loop; there's no parser on-device. A small
PC-side tool compiles a readable script into the bytecode array and sends it
over the existing control port with a new command (e.g.
`LOADPROG,<n>,<hexbytes>`) — the same ASCII-line transport already used for
everything else.

**Constraint carried over from the existing cooperative-threading design**:
`vmRun()` must return promptly each time it's invoked (called periodically
from a `Thread`, same as `ADCThread` today) — loops inside a script must be
bounded (fixed iteration counts), not "loop forever." Same no-blocking
discipline the rest of the codebase already follows for `ArduinoThread`, not
a new constraint.

### Open implementation details (not yet decided)

- [x] Full opcode encoding — settled in `GAACE_Script`: 1 opcode byte +
      little-endian operand bytes (`PUSH_I32`=5B, `LOAD`/`STORE`=2B,
      `JMP`/`JZ`/`JNZ`=3B absolute target, `CALL`=3B, everything else 1B)
- [x] Number of variable slots / stack depth — 16 vars, 32-deep operand
      stack in the current scaffold; revisit only if a real script needs
      more
- [x] Repo/library structure and naming — `GAACE_Script`, laid out like
      `GAACE_Core`/`ArduinoThread` (`library.json` + `src/` at repo root),
      plus `examples/`, `test/test_vm/` (native Unity tests), and a
      `lib/GAACE_Script_core -> ../src` symlink so PlatformIO's Library
      Dependency Finder picks up the core under every environment,
      including `native` (a self-referential `lib_deps = symlink://.`
      — the pattern `ArduinoThread`/`GAACE_Core` use for their hardware
      examples — did not reliably expose headers/sources to the `native`
      test env; the `lib/` symlink works uniformly for all environments)
- [x] Syscall table contents for USBrepeater specifically — decided and
      implemented for the ADC demo (`link_ready`, `read_adc`, `scale_send`);
      a different feature would still need its own table designed
- [x] Host-side compiler — `tools/gsc.py` in `GAACE_Script`: variables,
      `if`/`else`, bounded `while`, `var` declarations, syscall
      declarations, bin/hex/carray output, a disassembler
- [x] Push `GAACE_Script` to GitHub — done,
      [github.com/GordonAnderson/GAACE_Script](https://github.com/GordonAnderson/GAACE_Script)
- [x] Runtime host-downloadable scripts — `SCRIPTLOAD,<slot>,<hex>` now
      exists and works (RAM-only; see the still-open persistence item
      below). USBrepeater's own ADC demo still preloads slot 0 at compile
      time (`gaace_scripts/adc_demo.gs` -> `include/ScriptBytecode.h`)
      rather than exercising `SCRIPTLOAD` live, but the capability itself —
      the original "download without reflashing" motivation — is real now,
      not just proposed
- [x] **Resolved (2026-10-27): `SCRIPTLOAD`'s single-call size ceiling.**
      `SCRIPTLOAD`'s hex argument is decoded through `commandProcessor`'s
      shared 512-byte `charAllocate` scratch arena, so one call can only
      ever deliver roughly 250 decoded bytes — raising
      `GAACE_SCRIPT_MAX_CODE_LEN` alone doesn't help, since the payload
      can't arrive in one piece regardless of the destination buffer size.
      `GAACE_Script` gained `SCRIPTAPPEND,<slot>,<offset>,<hexchunk>` +
      `SCRIPTCOMMIT,<slot>,<totalLen>` to assemble a slot's buffer across
      many small calls instead, each individually under the arena's
      ceiling regardless of total script size; a partially-written buffer
      is marked not-loaded until `SCRIPTCOMMIT` succeeds. `gsc.py --upload`
      picks single-`SCRIPTLOAD` vs. chunked automatically based on size.
      This firmware's `platformio.ini` now sets
      `GAACE_SCRIPT_MAX_CODE_LEN=2048` (up from the library default 128) —
      meaningfully raisable now that it bounds what `SCRIPTAPPEND` can
      assemble, not what one command can transfer. Verified: fresh
      `GAACE_Script` pull (commit `24a5135`), full build with the new
      define, RAM delta exactly matching the expected `+7680` bytes
      (4 slots x (2048-128)). **Not yet hardware-tested** — real-hardware
      validation is on hold until the first Hub Carrier boards are
      built (expected ~1-2 weeks from 2026-10-27); a flash attempt this
      session got stuck waiting for the Teensy to enter bootloader mode
      and was abandoned rather than chased further, since hardware
      validation overall is blocked on boards anyway.
- [x] Standard command set for load/start/stop/rate/limits, and whether N
      and per-VM limits should be per-project defines — all decided and
      implemented in `GAACE_Script`'s `ScriptRuntime` (see above): `N`
      (`GAACE_SCRIPT_SLOTS`), max script size, stack/var/syscall counts are
      all `#define`s with defaults; start/stop/rate reuse `threadCommands`
      rather than adding new commands
- [x] **Resolved (2026-10-27): script persistence across reboot.**
      `SCRIPTSAVE,<slot>` / `SCRIPTRESTORE,<slot>` (`src/USBrepeater.cpp`,
      "Script slot persistence" in Section 6b) save/reload a slot's exact
      buffer to/from a `LittleFS_Program` filesystem reserved in on-chip
      flash (`SCRIPT_FS_RESERVE_BYTES`, 256 KB, tunable `#define`) — one
      file per slot (`/script<N>.bin`). No new wire format: a slot's
      `code[]` buffer already *is* the `[codeLen][code][pool]` payload
      `SCRIPTLOAD` uses, so persisting it is plain whole-buffer file I/O,
      exactly as anticipated below. `VM::codeLen`/`VM::poolLen` (public
      fields in `GAACEScript.h`) recover the exact byte count to write,
      since `ScriptSlot` itself doesn't retain `poolLen` after a load.
      **Boot-time auto-restore**: `setup()` attempts every slot; slot 0
      falls back to the compiled-in ADC demo only if it has no saved file.
      A restored script is left **enabled** (Thread's own default),
      unlike a fresh `SCRIPTLOAD` (which always starts disabled) — a
      deliberate difference, since the entire point of persistence is a
      script that resumes working on its own after a reboot (e.g. setting
      up its own DIO direction on load, the user's original motivating
      example), not one that still needs a manual `STENA` every boot.
      Implemented entirely in USBrepeater, not `GAACE_Script` itself — see
      that repo's own `TODO.md`/`WORKFLOW.md` for why (keeping the library
      hardware-agnostic).
      - [x] **Hardware-tested (2026-11-05)** on the real Teensy 4.1,
            control port over USB (no downstream device needed for this
            feature). Found and fixed a real bug in the process:
            `saveScriptSlotToFlash()` assumed every loaded slot's in-RAM
            `code[]` buffer already started with the `[codeLen:u16]`
            wire-format header — true for a `SCRIPTLOAD`/`SCRIPTAPPEND`-
            loaded script, but *not* for a slot preloaded directly via
            `vmInit()` (this file's compiled-in ADC demo in slot 0,
            Section 8) — so saving the demo wrote 2 bytes of its own
            bytecode misread as a bogus length header, and
            `SCRIPTRESTORE`/boot-time restore then rejected it as corrupt.
            Fixed by rebuilding the header/code/pool payload from the
            VM's own authoritative `vm.code`/`vm.codeLen`/`vm.pool`/
            `vm.poolLen` on every save, instead of trusting `code[]`'s
            layout. Verified end to end: `SCRIPTSAVE,0` /
            `SCRIPTRESTORE,0` round-trip ACKs; a script loaded via
            `gsc.py --upload` into slot 1 and saved there also survived a
            full reflash-triggered reboot, re-restoring with
            `loaded=TRUE` and `lastStatus=VM_HALTED` (ran to completion
            unattended, enabled by default per the restore design) with
            no commands sent after boot; slots never saved (2, 3) stayed
            unloaded as expected.
      - [x] **Real power-loss test (2026-11-05)** — the original
            motivating use case. A script that sets DIO to output-high once
            (guarded by a `var` flag) was saved to slot 1 and the board's
            power fully removed (USB and the Hub Carrier supply). After
            power returned, with no commands sent, DIO read output-high
            (power-up default is input/low) and the slot showed restored,
            enabled, `VM_HALTED`. Scripts can configure the board on their
            own at power-up.
      - [x] **Added (2026-11-05): `SCRIPTERASE,<slot>`.** There was no
            way to remove a saved script — only overwrite it — so a test or
            unwanted script would come back and auto-enable on every boot
            (found when the slot 0 demo, saved during the persistence test,
            was still auto-running and sending `SETVAL` to a real MIPS).
            Deletes the slot's `.bin` and `.sig`; the RAM copy keeps
            running until disabled. Hardware-tested: erase ACKs (also with
            nothing saved), `SCRIPTRESTORE` then NAKs, a bad slot NAKs, and
            an erased slot 0 falls back to the compiled-in demo (disabled)
            at boot.
      - [x] **`cmd()`/`cmdf()` on hardware (2026-11-05).** A script
            calling the repeater's own commands ran correctly:
            `cmdf("GADC")` returned the averaged counts as a float,
            `cmd("SADCINT", ...)` wrote through the command processor and
            `cmd("GADCINT")` read it back, and the result drove DIO via the
            syscalls. Run cadence measured at exactly the 1000 ms interval,
            plus one immediate run when armed. Limitation found: `cmd()` can
            only pass numbers, so commands that take `TRUE`/`FALSE`
            (`SDIODIR`, `SDOUT`, `SADCEN`) couldn't be driven from a script,
            and reading one (`cmd("GADCEN")`) always returned 0.
      - [x] **Fixed (2026-11-05), compile-verified only: `cmd()` with
            bool commands.** Three parts, no bytecode or syscall-hash
            change (saved scripts still restore):
            - GAACE_Script's `cmd()` bridge maps a `TRUE`/`FALSE` reply
              to 1/0 (for `cmdf()` too).
            - GAACE_Core's `CMDbool` and `STENA`, and this project's
              `parseBoolArg()` (`SDIODIR`/`SDOUT`), accept `1`/`0` as well
              as `TRUE`/`FALSE`. Exactly `1`/`0`; anything else still NAKs.
              Replies are unchanged.
            - `gsc.py` has `true`/`false` literals (1/0), so a script reads
              `cmd("SADCEN", true)`.

            GAACE_Core is shared by about 20 other products that track
            `main` unpinned, so they pick up the `1`/`0` change on their
            next library update. It only adds accepted input; the risk
            note is in GAACE_Core's README ("Behavior changes"). Products
            with their own `TRUE`/`FALSE` parsers (the MIPS firmware,
            FETpulser, MFT, DMSDMS) don't get it. The `stm32` branch
            (MIPS_STM32) doesn't have it yet. Tests: `gsc.py` 73 and
            native VM 30 pass; the new on-device tests (GAACE_Core bool
            `1`/`0`, GAACE_Script `test_cmd_bool_get_and_set`) compile but
            weren't run (they need the QT Py M0).
            - [ ] **Hardware test**: from a script, `cmd("SADCEN", true)`
                  then `cmd("GADCEN")` should return 1; then the same for
                  `SDIODIR`/`SDOUT` against `GDIODIR`/`GDOUT`, and rerun
                  the existing `cmd()`/`cmdf()` test for regressions.
- [x] **Resolved (2026-10-28): syscall table + persisted-script safety.**
      The six script syscalls are now one `scriptSyscalls[]` table in
      `setup()` (`GAACEScript::SyscallDesc`: name, function, argc, returns
      float) instead of six hand-ordered `registerSyscall()` calls — ids are
      unchanged (the table keeps the old order) so the compiled-in ADC demo
      still works. `GSYSCALLS` reports the table and `gsc.py --upload`
      compiles scripts against it (no per-script declarations); uploads carry
      the table's hash and the board NAKs a mismatch. Persistence now stores
      each slot's hash in `/script<N>.sig` beside its `.bin`, and
      `restoreScriptSlotFromFlash()` refuses a script whose hash no longer
      matches (`ScriptRestoreResult`: OK / NONE / STALE) — so a firmware
      update that reorders syscalls can't make a saved script quietly call
      the wrong function; `SCRIPTRESTORE` NAKs `ERR_BADARG` for that case
      (vs. `ERR_NOSDCARD` for "nothing saved"). Files saved before this
      existed have no `.sig` and restore unchecked, as before.
      - [x] **Hardware-tested (2026-11-05)**, partially. Pulled the
            GAACE_Script commit adding `registerSyscalls()`/`GSYSCALLS`
            (`a9b56d1`); on real Teensy 4.1, `GSYSCALLS` reports 6
            syscalls with hash `6501A214`, `gsc.py --upload` reads that
            table and loads a script against it (no per-script syscall
            declarations needed), and `SCRIPTSAVE`/`SCRIPTRESTORE` round-
            trip a `.sig`-hashed slot correctly across a reboot. Not yet
            tested: actually reordering the syscall table and reflashing
            to confirm `SCRIPTRESTORE` NAKs a now-stale saved script
            (`SCRIPT_RESTORE_STALE`) instead of silently misrunning it.
- [x] **A saved script comes back at the default 1000 mS interval; its own
      interval (and enabled state) aren't saved (noted 2026-11-08).**
      `SCRIPTSAVE` stores the code and string pool (plus the syscall-table
      `.sig`), nothing about the slot's thread. At boot `setup()` (Section 5b)
      restores each slot and leaves it at `Thread`'s defaults: enabled, 1000 mS.
      That is wrong for the most common intended use -- an analog input
      controlling a parameter, which wants a much shorter interval (say
      10-50 mS): the loop would run 20-100x slower after every power cycle
      until a host sends `STINT,Script<n>,<mS>`, and unattended installs have
      no host. A script cannot fix this itself: `cmd()` arguments are numbers
      only, and `STINT` takes the slot's name (`Script1`) as a string.
      Options, simplest first:
      1. Save the slot's interval and enabled flag with the script -- e.g. a
         small `/script<N>.cfg` next to the `.bin`/`.sig` (versioned, so a
         future field can be added), written by `SCRIPTSAVE` from the thread's
         *current* state and applied after a successful restore. Saves from
         before this has no `.cfg` and keep today's behaviour (enabled, 1000 mS).
      2. `SCRIPTSAVE,<slot>[,<mS>]` taking the interval explicitly (less to
         get wrong, but the host has to remember to pass it).
      3. A `set_interval(mS)` syscall acting on the calling slot (puts the
         setting in the script's source, but changes the syscall table and so
         its hash, and the runtime must know which slot is calling).
      Also decide: should a slot that was *stopped* when saved come back
      stopped? (Today a restored script is always enabled; that is deliberate
      for a "configure and run" script.) Whatever is chosen: bound the interval
      to what the main loop and the ADC read can service, and test on hardware
      with `GTINT,Script<n>` after a power cycle. The MIPS app's Device
      Scripts dialog has no interval control or "save to flash" button yet
      either (`SCRIPTSAVE` and `STINT` have to be typed in the Terminal tab).
      **Done 2026-11-09 (option 1, interval only).** `SCRIPTSAVE` also writes
      `/script<N>.cfg` (`[version=1][intervalMs:u32]`) from the slot's current
      interval; a restore applies it, clamped to 5 mS..1 h. The enabled flag is
      not saved: a restored script still always starts, because SCRIPTLOAD
      leaves a slot disabled and "upload, then SCRIPTSAVE" would otherwise
      come back stopped. Older saves (no `.cfg`) restore at 1000 mS as before;
      `SCRIPTERASE` removes the `.cfg` too. Tested on hardware: `STINT,Script1,50`
      + `SCRIPTSAVE,1`, power cycle -> `GTINT,Script1` = 50. Still open: the MIPS
      app has no interval control or save-to-flash button.
- [ ] A general "device just rebooted" notification — raised during design
      discussion as a real gap (a host has no way to know a script's state
      was lost to an unexpected reset), but it's a GAACE_Core-level concern
      independent of scripting specifically, not started
- [ ] License for the new `GAACE_Script` repo — placeholder `MIT` in
      `library.json` for now; existing GAACE libraries aren't consistent
      (`GAACE_Core` is GPLv3, `ArduinoThread` is Public Domain), so this
      needs an actual decision, not just carrying the placeholder forward
- [x] **Real-hardware validation against an actual downstream device
      (2026-11-05).** Target: a MIPS unit (disabled system, so safe) via
      `SRFADRV,1,<0-100>`, the command the user chose. Needed one fix first:
      `?ADCCMD` was a plain `CMDstr`, which takes exactly one token, so a
      channel-indexed prefix like `SRFADRV,1` couldn't be set at all.
      Replaced with `GADCCMD`/`SADCCMD` functions that join extra arguments
      with commas (`SADCCMD,SRFADRV,1`), still limited to the 19-character
      `AdcCmdName` (an over-long prefix is NAKed and leaves the old one).
      Then verified, reading the MIPS back through the passthrough with
      `GRFADRV,1`: the ADC demo script (slot 0) sent the scaled reading
      (MIPS went 0.00 -> 3.97, matching `GADC`'s 3.97), the MIPS's reply
      was swallowed (`bytesWaiting` 0), and with a steady input it did not
      resend over 3 runs, confirming its >20-count change threshold. The
      unconditional `ADCUpdate` thread (`SADCEN,TRUE`) also delivered 3.97.
      The value isn't clamped: with the ±10 V input range a negative or
      out-of-range reading is sent as-is, so the downstream device must
      reject it, or a script should clamp before sending.
