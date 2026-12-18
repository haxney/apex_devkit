# APEX host emulator (NUCLEO-G071RB)

Firmware that **emulates an APEX host** (the drone / flight controller) so payload
devices can be exercised for conformance — primarily **activation-class** devices.
It is the mirror image of [`reference_device`](../reference_device) (the reference
*device*): wire the two boards together for an end-to-end loopback.

You drive it interactively from a **REPL on the ST-Link Virtual COM Port** and watch
verbose protocol logs as it discovers a device, reads its capabilities, walks the
airframe through its flight stages, and fires the matching host actions.

Built for the `//platforms:stm32g071` platform (the `armclang` toolchain entry
in MODULE.bazel carries the cortex-m0plus + `-DSTM32G071xx` flags; compiler is
the open-source Arm Toolchain for Embedded, clang-based). The G071 has a **real 12-bit DAC**, so
the motor-current line is driven directly (no PWM/RC filter), and every rig
signal lands on the Arduino headers — no soldering.

## What it does

- Speaks the APEX wire protocol on **USART1** (the link to the device under test).
- Runs the host-side stack: discovery / device-ID assignment, `HOST_STATE`
  broadcast, the activation-class host (CAPABILITY / COMMAND / STATUS / ACK /
  DISPLAY_TEXT / HOST_DISPLAY_INFO).
- Models a flight controller — `armed`, `throttle %`, `flight_state` — and
  evaluates the **host conditions** an activation device can gate on:
  - `PROPS_ON_GROUND`     — FC armed, props at idle.
  - `PROPS_WITH_THROTTLE` — FC armed and throttle ≥ the device's % threshold.
  - `PROPS_ON_FLYING`     — `HOST_STATE == PROPS_ON_FLYING`.
- When a device declares a precondition bound to one of those conditions with
  `auto_trigger`, the emulator fires `START_PRECONDITION` autonomously as soon as
  the condition is met (just like a real host). It also drives the connector
  discrete lines and the motor-current analog line so GPIO-backed preconditions
  validate.
- Optional **monitor mode** (`mon on`) streams every frame in both directions
  and every host-model change as machine-readable `#` records, feeding the
  curses dashboard in [`tools/`](#curses-front-end-tools).

## Build & flash

```sh
bazel build //host_emulator:host_emulator       # .hex  (NUCLEO-G071RB)
bazel build //host_emulator:host_emulator_bin   # .bin
```

Flashing: the `.hex`/`.bin`/`.elf` outputs are plain artifacts — use any SWD
programmer (STM32CubeProgrammer, probe-rs, OpenOCD).

### NUCLEO-G491RE variant

The emulator also builds for the NUCLEO-G491RE (STM32G4, Cortex-M4F) — handy
when a G071 board isn't at hand. Same App/ layer and identical Arduino-header
pinout; only the Core BSP differs (`Core_g4/`: M4F 170 MHz clock tree,
hard-float, USART AF7, per-channel DMA vectors), selected by
`//platforms:stm32g491`.

```sh
bazel build //host_emulator:host_emulator_g491       # .hex  (NUCLEO-G491RE)
bazel build //host_emulator:host_emulator_g491_bin   # .bin
```

The reference device builds for the G071 and the H533 (not the G491), so a
mixed rig (G491 host emulator + G071 reference device) is a supported pairing —
verified end-to-end in hardware-in-the-loop (discovery → CONFIG → full
activation walk).

### NUCLEO-H533RE variant

A third build targets the NUCLEO-H533RE (STM32H5, Cortex-M33 at 240 MHz from
the 64 MHz HSI). Same App/ layer; the `Core_h5/` BSP differs more than the G4
one did, because the H5 has a GPDMA instead of the classic DMA (the UART RX
rings are one-node circular linked lists), per-line EXTI vectors, and a
Cortex-M33 stack limit (`MSPLIM`) that turns the linker's stack reservation
into a hard fault boundary. Selected by `//platforms:stm32h533`.

```sh
bazel build //host_emulator:host_emulator_h533       # .hex  (NUCLEO-H533RE)
bazel build //host_emulator:host_emulator_h533_bin   # .bin
```

**The Arduino-header landing is the same (D0/D1 UART, D3/D4 Pin 3/4, D13 LED),
but the MCU pins behind D0/D1 and the DAC pin differ — see the wiring table
below.** Verified on hardware: 240 MHz boot, VCP REPL, monitor mode
(`#MON on board=H533`), GPDMA RX rings, DAC and GPIO commands, and the full
`example_conformance` walk against an H533 reference device
(`//reference_device:reference_device_h533`).

Flashing with STM32CubeProgrammer works as usual
(`STM32_Programmer_CLI -c port=SWD mode=UR -w host_emulator_h533.hex -v -rst`).
**Do not hot-plug the programmer onto a running H533** (`mode=HOTPLUG`, or
CubeProgrammer's GUI "Connect" with the board already running): on this part
every such connection clears the NVIC interrupt enables, so the UART idle-line
and GPDMA interrupts stop and both the REPL and the APEX link go deaf while the
polled TX (banner, 1 Hz HOST_STATE) keeps running — it looks like a firmware
hang but is a debugger side effect. Reset the board (`-rst`, or the black
button) to recover. The G0/G4 boards are not affected.

The APEX library is fetched from the public
[APEX](https://github.com/Neros-Technologies/APEX) release via
`new_git_repository` in `//MODULE.bazel`. To build against a **local**
apex checkout (e.g. while iterating on the spec):

```sh
bazel build //host_emulator:host_emulator \
  --override_repository=apex=/path/to/apex
```

## Wiring (NUCLEO-G071RB)

| Signal                      | Pin       | Notes                                              |
| --------------------------- | --------- | -------------------------------------------------- |
| APEX UART TX                | PC4 (D1)  | → device RX (USART1 AF1, 115200 8N1)               |
| APEX UART RX                | PC5 (D0)  | ← device TX                                        |
| REPL + log                  | PA2 / PA3 | ST-Link VCP (USART2, 115200 8N1) — on-board        |
| Connector Pin 3 drive       | PB3 (D3)  | output → device Pin-3 input                        |
| Connector Pin 4 drive       | PB5 (D4)  | output → device Pin-4 input                        |
| Motor-current analog (Pin 1)| PA4 (A2)  | **DAC1_OUT1** (real DAC) → device analog in (A2)   |
| LED (heartbeat)             | PA5       | on-board LD4 (green)                               |
| User button                 | PC13      | on-board B1 (**active-low**) — kicks off `run`     |

Common ground between the two boards. The motor-current line is now a true
analog output — wire **PA4 → device analog input** directly (no RC filter):
0 %→0 V, 100 %→3.3 V by default (rescale with `aout scale`).

### Wiring (NUCLEO-H533RE)

| Signal                      | Pin        | Notes                                              |
| --------------------------- | ---------- | -------------------------------------------------- |
| APEX UART TX                | PB14 (D1)  | → device RX (USART1 AF4, 115200 8N1)               |
| APEX UART RX                | PB15 (D0)  | ← device TX                                        |
| REPL + log                  | PA2 / PA3  | ST-Link VCP (USART2, 115200 8N1) — on-board        |
| Connector Pin 3 drive       | PB3 (D3)   | output → device Pin-3 input                        |
| Connector Pin 4 drive       | PB5 (D4)   | output → device Pin-4 input                        |
| Motor-current analog (Pin 1)| PA4        | **DAC1_OUT1** — on ST morpho **CN7 pin 32**, not A2 (A2 is PB1 on this board) |
| LED (heartbeat)             | PA5        | on-board LD2 (green)                               |
| User button                 | PC13       | on-board B1 (**active-high** on this board) — kicks off `run` |

Same Arduino D0/D1/D3/D4/D13 landing as the G0/G4 boards, so a rig cabled by
header label carries over; only the analog line moves to the morpho header.

### Clock note

The PLL is driven from the **HSI16** (not HSE), so bring-up does not depend on
the NUCLEO's oscillator solder-bridge configuration. HSI 16 MHz ×8 /2 → 64 MHz
SYSCLK. UART baud tolerance is fine on the HSI's ~1 % accuracy. (G491: HSI16
→ 170 MHz; H533: HSI64 /4 ×30 /2 → 240 MHz, VOS0, 5 flash wait states.)

## REPL

Open the ST-Link VCP at **115200 8N1** (e.g. `tio /dev/ttyACM0`), or run the
curses dashboard in [`tools/`](#curses-front-end-tools) which drives the same
REPL for you. Type `help`:

```
stage <standby|gnd|throttle|flying>   set the logical flight stage
arm | disarm                          FC armed flag
throttle <pct>                        0..100
power <W>                             emulated motor power draw (drives the current-sense line)
flight <unknown|standby|gnd|flying|fault>   raw HOST_STATE
gpio <3|4> <0|1>                      manually drive a connector line
aout <mV> | aout raw <code> | aout auto | aout scale <mV>   motor-current line ('dac' alias)
start <dev> <idx>                     send START_PRECONDITION
enable <dev> | disable <dev> | trigger <dev>
display <dev> [chars] [banners]       send HOST_DISPLAY_INFO (OSD real estate; defaults 32/2, or 10/1 under `airframe on`)
phys <dev>                            request PHYS_INFO (mass + inertia)
name <dev> [bytes]                    request NAME_REPLY
airframe <on|off>                        airframe host profile (see below)
hb <on|off>                           host heartbeat: the 1 Hz HOST_STATE broadcast (off = go silent)
warn <hex>                            HOST_STATE warnings bitfield (01 = RC_LINK_LOSS)
rstreq [dev|all]                      send RESET_REQUEST: one device re-enumerates, or the whole bus
osd [dev]                             show latest OSD strings pushed via DISPLAY_TEXT
diag [on|off]                         link diagnostics: one-shot snapshot, or toggle the 2 s auto-print (default off)
mon <on|off|status> | mon mask <hex>  machine-readable frame/state monitor for the PC dashboard (see below)
auto <on|off>                         autonomous host-condition firing (default on)
retx <on|off>                         re-send a COMMAND whose ACK is lost: 300 ms, 3 attempts (default on)
status                                host model + discovered devices
run [dev]                             hands-free full-stage conformance walk
reset                                 back to STANDBY / disarmed (also hb on, warn 0)
```

### airframe host profile (`airframe on`)

`airframe on` makes the emulator behave like the production airframe host
where the two differ, so a device is exercised against what it will meet in
the field:

| Aspect | default | `airframe on` |
| --- | --- | --- |
| Interfaces granted in CONFIG_REPLY | I2C, GPIO, USB, CVBS | I2C, GPIO, CVBS — a device requesting USB gets `REJECT_INTERFACE` |
| Discovery | `ACK_OK` straight away | `ACK_PROVISIONAL`, then `PHYS_REQUEST` (3 × 500 ms), then `PHYS_ACK`/`CONFIG_REPLY` with `ACK_OK` |
| HOST_DISPLAY_INFO on CAPABILITY | 32 chars, 2 banners | 10 chars, 1 banner |
| `auto` START_PRECONDITION | re-fires when a host condition drops and re-arms | once per binding per session, never re-armed |
| Connector pins 3/4 | asserted while the bound host condition holds or the precondition is Running | asserted while FC armed and the precondition is Running or Valid |

The profile is applied when a DEVICE_INFO is next handled, so follow it with
`rstreq all` for an already-connected device. `hb off` silences the host's only
heartbeat so a device's 5 s watchdog and re-discovery can be observed (the
airframe host FAULTs the slot after 5 s). `warn 01` sets the RC_LINK_LOSS bit the
airframe host sends during failsafe.

### Monitor mode

`mon on` adds a machine-readable stream on top of the human log, so a PC tool
can follow every APEX frame and every host-model change without scraping
prose. Each record is one line, `#TAG body`, terminated `\r\n`:

| Record | When | Body |
| --- | --- | --- |
| `#RX <hex>` | every complete device → host frame, at its `0x00` delimiter | the COBS-encoded frame bytes, delimiter excluded |
| `#TX <hex>` | every host → device frame the stack transmits | same convention |
| `#ST k=v …` | on every host-model change, and once on `mon on` | `armed=0\|1 thr=<pct> flight=<wire u8> power=<W> auto=0\|1 aout=auto\|manual mv=<mV> gpio3=auto\|0\|1 gpio4=auto\|0\|1 run=0\|1 airframe=0\|1 hb=0\|1 warn=<hex u8>` |
| `#MON on\|off board=G071\|G491\|H533 proto=1 maxenc=264 mask=<hex>` | on `mon on`, `mon off`, `mon status`, `mon mask` | handshake — a PC tool waits for `#MON on` |
| `#DROP rx_ovf=<n> masked=<n> ring_ovf=<n> bp=<n>` | at most once a second while any counter moves | cumulative, all four: `rx_ovf` monitor frames longer than the 264 B encoded max (counted, not emitted truncated); `masked` frames hidden by the `mon mask`; `ring_ovf` APEX RX-ring laps where unread bytes were overwritten — **real data loss**; `bp` monitor hex-emit skips when the drain fell behind (no data loss, only the monitor view drops frames) |

Notes for anyone writing a parser:

- Unsolicited records are bracketed exactly like the `[host]`/`[run]`/`[diag]`
  lines: `\r\x1b[K` before, then `apex> ` plus any half-typed input after. The
  record text is whatever follows the **last** `\x1b[K` on the row, with leading
  `apex> ` prompts stripped. No other output line starts with `#`.
- `flight` in `#ST` is the wire value (Core §3.2.5: 0 UNKNOWN, 1 STANDBY,
  2 PROPS_ON_GND, 3 PROPS_ON_FLYING, 255 FAULT). `armed`, `thr` and `power` never
  cross the APEX wire — they are the emulator's local FC model.
- `#RX`/`#TX` carry the encoded bytes; decode with COBS, then check the
  CRC-16/CCITT-FALSE. Header-prefix transparency (Core §3.1.6) means encoded
  offsets 1..3 are `PV TT ID` verbatim even before decoding.
- **Bandwidth.** The VCP is 115 200 baud (~11.5 kB/s) and every record blocks the
  cooperative main loop for its duration (~5 ms for a typical 20-byte frame,
  ~50 ms for a max-size 264-byte one). Ordinary activation traffic (1 Hz
  HOST_STATE + STATUS) is well under 1 % load. An ANALOG_HMI device streaming
  CONTROL_DATA at 50–100 Hz would take 40–80 % and starve the REPL: for such a
  stream the `mon mask` is **required, not optional** — hide the busy class with
  `mon mask f7` (bit n passes `traffic_type` n; bit 0 covers vendor/unknown;
  `06` = CONFIG + ACTIVATION only). Frames hidden by the mask are counted in
  `#DROP masked=`. If a stream outruns the drain anyway, the monitor skips its
  hex output to catch up (counted in `#DROP bp=`, no data lost); only if the RX
  ring itself laps are APEX bytes actually lost, counted in `#DROP ring_ovf=`.
- The REPL input ring is 128 bytes and is drained once per main-loop pass, so a
  PC tool must send one command at a time and wait for the `apex> ` prompt.

### Typical conformance session

1. Power the device under test; it is discovered and its CAPABILITY logged.
2. `status` to see its preconditions, host-condition bindings, and GPIO bindings.
3. `run` — the emulator walks STANDBY → PROPS_ON_GND → PROPS_WITH_THROTTLE →
   PROPS_ON_FLYING, auto-fires the preconditions each stage unlocks, drives the
   GPIO/analog lines, then `SET_ENABLED` once the device is READY and `TRIGGER`
   once ENABLED — logging every frame.
4. Or drive each step by hand (`stage gnd`, `throttle 60`, `start 1 0`,
   `enable 1`, `trigger 1`, …) and read the `STATUS`/`ACK` lines to judge
   conformance.

The firmware only drives and observes — it prints everything (TX/RX, device
state, precondition states, ACK results) for a human to judge. Pass/fail
judgement lives in the PC-side conformance walks (below), in particular
`example_conformance`.

## Curses front end (`tools/`)

A Python dashboard for the board over the same micro-USB cable. It puts the
emulator into monitor mode and shows, side by side:

- **Menu** (left): flight state (`UNKNOWN` / `STANDBY` / `PROPS_ON_GND` /
  `PROPS_ON_FLYING` / `FAULT`), throttle, the `stage` presets, arm/disarm,
  power, per-device commands (start precondition, enable, disable, trigger,
  display info, phys request, OSD dump), automation (`auto`, `run`, `reset`),
  and rig outputs / diagnostics (GPIO 3/4, `aout`, `mon mask`, `diag`, `status`).
- **Host state** (top right): armed, throttle, flight state, power, auto-fire,
  the DAC/GPIO outputs, monitor mask, link health — updated live from `#ST`.
- **Devices** (top right): per discovered device the host lifecycle status,
  class, activation state, remaining activations, fault bits, per-precondition
  states, host-condition and GPIO bindings from CAPABILITY, and the latest
  DISPLAY_TEXT strings.
- **Traffic** (bottom right): every frame in both directions, decoded to one
  line (`12:03:44.130  D→H  dev 02  ACT  STATUS state=READY rem=3 p0=Valid`),
  interleaved with the emulator's `[host]`/`[run]` log lines and REPL replies.
  Device → host frames are always shown; host → device frames toggle with `h`.

```sh
# Via Bazel (hermetic Python + pinned pyserial; nothing to install):
bazel run //host_emulator/tools:apex_host_tui                    # auto-detects the ST-Link VCP (see below for two boards)
bazel run //host_emulator/tools:apex_host_tui -- --port /dev/cu.usbmodem1103
bazel run //host_emulator/tools:apex_host_tui -- --replay logdump --speed 4   # newest session, no hardware

# Or straight from the checkout with your own Python 3.9+:
pip install -r tools/requirements.txt          # pyserial; curses is stdlib (macOS/Linux)
python3 tools/apex_host_tui.py
```

The console program itself — every function, flag, and key — is documented in
[`tools/apex_host_tui_README.md`](tools/apex_host_tui_README.md).

With **two boards plugged in** (host emulator + reference device) there are two
ST-Link VCPs. Without `--port`, the tools ask each board what it is (`mon
status`: the reference device answers `role=device`, the emulator does not)
and take the host; the device dashboard
([`reference_device/tools`](../reference_device/README.md#curses-dashboard-tools))
takes the other. Pass `--port` to choose explicitly.

Every live session is logged to `logdump/apex_host_<YYYYmmdd-HHMMSS>.log`
(git-ignored), so runs accumulate and any of them can be replayed later:
`--replay <file>`, or `--replay logdump` for the newest. `--log FILE` picks an
exact path, `--log-dir DIR` another directory, `--no-log` disables it. Relative
paths under `bazel run` resolve from the directory you ran the command in.

Keys: `Up`/`Down` select or scroll, `Enter` run, `Tab` switch menu ↔ feed,
`:` raw REPL command, `h` hide/show host TX, `x` cycle the feed view
(decoded, decoded + hex, raw byte stream of each frame; `--raw` starts there;
the same settings are under the menu's VIEW group),
`p` pause, `c` clear, `a` abort walk, `Esc`/`Left` leave a submenu, `?` help,
`q` quit (sends `mon off`). Minimum terminal
size is 100×30. `--no-mon` skips `mon on` for firmware without monitor mode
(the panel then relies on `status` text and `[host]` lines). `--ascii` avoids
non-ASCII glyphs. Windows needs the `windows-curses` package.

### Payload decoder (`apex_payload_tui`)

A read-only protocol decoder for a **payload emulator** board (any firmware with
the `role=device` monitor mode: `#RX`/`#TX`/`#DS` records). It puts the payload
in `mon on` and shows the payload's link and activation state on top, then every
frame on its APEX UART decoded to one line: `RX host->pay` is what the payload
received, `TX pay->host` what it sent. The header turns red when nothing has
arrived from the host for 3 s, which is the usual sign of a wiring problem.

```sh
bazel run //host_emulator/tools:apex_payload_tui -- --port /dev/cu.usbmodem3102
bazel run //host_emulator/tools:apex_payload_tui -- --port /dev/cu.usbmodem3102 --plain --quiet   # stdout
bazel run //host_emulator/tools:apex_payload_tui -- --replay logdump    # newest apex_payload_*.log
```

With two boards plugged in, `--port` is required (auto-detect finds both). The
decoder locks its port, so a second copy waits instead of sharing it.
`--swap` sends `uart swap on` on every (re)connect, for a straight-through UART
cable; with a crossover cable leave it off, because the swap then breaks the
link. Sessions log to `logdump/apex_payload_<stamp>.log`. Keys: `p` pause,
`PgUp`/`PgDn` scroll, `b` hide beacons/heartbeats/HOST_STATE, `e` hide events,
`x` cycle the view, `c` clear, `:` raw console command, `?` help, `q` quit.

**What the bytes should look like on the wire.** `x` (or `--wire` / `--fields`)
adds, under each decoded line, the exact bytes on the UART — the COBS encoding
plus the trailing `0x00` delimiter that the `#RX`/`#TX` records omit — and then
a field breakdown (COBS code byte, decoded header, payload, CRC check):

```
TX pay->host CFG dev ff  VERSION_BEACON min=1 max=1
     wire 07 ff 01 ff 05 0c 01 02 01 03 42 fb 00   (13 B, 1.13 ms @ 115200 8N1)
     header  PV=ff (beacon)  TT=01 (CONFIG)  ID=ff  LEN=5
     crc     fb42 (little-endian, CRC-16/CCITT-FALSE over header+payload) ok
```

**Checking a capture from elsewhere.** `--decode` takes bytes seen on another
device or a logic analyzer, as hex text (`"07 ff 01 ..."`, `0x07,0xff`, or a
dump with an `offset:` column), a hex or raw-binary file, or `-` for stdin. It
splits them on `0x00`, applies the same drop rules as the APEX library's
receiver, and says which frames are valid. Exit status 0 means every complete
frame was valid. No hardware needed:

```sh
bazel run //host_emulator/tools:apex_payload_tui -- --decode "07 ff 01 ff 05 0c 01 02 01 03 42 fb 00"
bazel run //host_emulator/tools:apex_payload_tui -- --decode capture.bin
```

A fragment before the first `0x00` (capture started mid-frame) or after the
last one is reported but not counted as an error. Long runs with no `0x00` at
all, or every frame failing, usually mean a baud-rate mismatch (APEX is 115200
8N1), a missing common ground, or the wrong pin.

### Conformance walks

The firmware's fixed `run` sequence is also available as a **scripted walk**: a
Python profile in `tools/walks/` built from the `apex_walk` keywords, executed by
the dashboard (menu `AUTOMATION > conformance walk`) or headlessly:

```python
"""One line shown in the menu."""
from apex_walk import *

def walk():
    wait_for_device(timeout=15)
    set(host.stage, Stage.GND)
    sleep(30)
    set(host.throttle, 60)
    sleep(10)
    set(host.stage, Stage.FLYING)
    wait_until(device.state == DeviceState.READY, timeout=6)
    enable(device)
    wait_until(device.state == DeviceState.ENABLED, timeout=6)
    trigger(device)
    expect(device.state != DeviceState.FAULT, "device faulted after TRIGGER")
```

`set()` sends the matching REPL command and verifies the `#ST` echo; waits and
`expect()` read the live model (device STATUS frames, host state). A failed wait
or `expect()` fails the walk. Every step is logged as a `[walk]` line in the feed
and the session log, so a walk can be replayed. Authoring guide: `tools/walks/README.md`, or the same content as a styled page
in `tools/walks/guide.html`; `tools/walks/_template.py` is a copy-ready start.

Walks can also record **soft checks** — `check(cond, "id", "message",
level=REQUIRED|RECOMMENDED, ref="…")` — which are logged as
`[walk] CHECK PASS|FAIL|WARN …`, summarised in a `[walk] REPORT` block at the
end, and turn a completed walk FAILED when a REQUIRED check did not hold.

```sh
bazel run //host_emulator/tools:apex_walk -- example_conformance       # headless; exit 0 = PASSED
bazel run //host_emulator/tools:apex_walk -- path/to/my_walk.py -v      # -v adds frames, -q walk lines only
bazel run //host_emulator/tools:apex_walk -- my_walk --replay logdump   # re-run the checks over a recorded session
bazel run //host_emulator/tools:apex_host_tui -- --walks-dir ~/my_walks # extra profiles in the menu
```

In the dashboard the submenu lists every profile (docstring as the hint), plus
"run from path...", the firmware's built-in `run`, and "abort walk" (`a`). The
state panel shows the running step and countdown, the check counters, then
PASSED / FAILED / ABORTED.

#### Example conformance walk

`example_conformance` is a worked example of a full conformance walk for an
activation-class device. It switches the emulator to the example host profile
(`airframe on`), forces a clean re-discovery and then checks, in
nine phases, everything the example host relies on: the discovery sequence
(beacon before DEVICE_INFO, non-zero mass, the interfaces the host grants, the
PROVISIONAL + PHYS phase, one CONFIG_ACK, one well-formed CAPABILITY with a
HOST_COMMAND trigger source), the 1 Hz STATUS / transmit floor, one ACK per
COMMAND within 300 ms, rejection of out-of-state commands without faulting,
one-shot precondition starts and latching, SET_ENABLED within
2 × `enable_time_ms`, tolerance of the host's command retries (duplicate
SET_ENABLED and back-to-back TRIGGERs), the RC_LINK_LOSS warning, re-discovery
after RESET_REQUEST and after 5 s of host silence (with `activations_remaining`
preserved), and EXHAUSTED → EXPENDED. It takes about two minutes.

**PASSED means every REQUIRED check held.** RECOMMENDED checks (PHYS_INFO
support, OSD strings within 10 characters, sub-second CAPABILITY/CONNECT
timing, host conditions the host can evaluate, …) only warn. Not covered:
baud changes, multi-class devices, non-activation classes, HOVER / ALT / GPS
conditions (proxied by the FLYING stage), the Pin 9 power cycle, real RC
switches, and malformed-frame injection. The full checklist with references is
in `tools/walks/README.md`.

```sh
bazel run //host_emulator/tools:apex_walk -- example_conformance -v
```

Unit tests for the frame decoder, the REPL line normaliser, the walk DSL, and
the example walk itself (run end to end against a scripted device, compliant
and deliberately broken):

```sh
bazel test //host_emulator/tools:test_apex_codec //host_emulator/tools:test_apex_walk
bazel test //host_emulator/tools:test_example_walk     # ~4 min of real-time waits
```

The pyserial pin lives in `tools/requirements_lock.txt`; after editing
`tools/requirements.txt`, refresh it with
`bazel run //host_emulator/tools:requirements_lock.update`.
