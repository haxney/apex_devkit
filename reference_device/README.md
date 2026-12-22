# APEX reference device (NUCLEO-G071RB / NUCLEO-H533RE)

Firmware for a known-good **activation-class APEX device**: the mirror image of
the [`host_emulator`](../host_emulator). Wire the two boards together and the
emulator's `example_conformance` walk runs against it end to end and passes
every check, REQUIRED and RECOMMENDED.

It is also a bench tool in its own right. The **precondition set is
configurable at runtime**, so one board can stand in for many kinds of payload:
how many preconditions it has, how each one validates (a timer, a connector
pin, or you), who starts it, and which host flight condition it is bound to.

You drive it from a **REPL on the ST-Link Virtual COM Port**, or from the
[curses dashboard](#curses-dashboard-tools) that sits on top of that REPL.

## What it does

- Speaks the APEX wire protocol on **USART1** as a device: beaconing,
  discovery, the PROVISIONAL / PHYS phase (it answers `PHYS_REQUEST`), the 1 Hz
  transmit floor, the 5 s host watchdog, and `RESET_REQUEST` re-enumeration.
- Runs the activation-class device: CAPABILITY, STATUS, one ACK per COMMAND,
  DISPLAY_TEXT (`"<label> PEND|RUN|OK|FAIL"` per precondition, plus the state
  on the banner line).
- Two trigger sources: `HOST_COMMAND` (index 0) and `HARDWARE_INPUT` (index 1,
  the B1 button). EXECUTING is a 1 s LED fast-blink by default.
- Reads connector **Pin 3 / Pin 4** for GPIO-backed preconditions and samples
  the **motor-current** analog line.
- Optional **monitor mode** (`mon on`) streams every frame in both directions
  and every device-state change as machine-readable `#` records for the
  dashboard.
- **Flight log** (NUCLEO-H533RE): records the APEX traffic it sees into flash,
  so it can fly on a drone with no PC attached and be read out after landing.
  See [Flight log](#flight-log).

LED: off in STANDBY, a short blip every 2 s while VALIDATING, 1 Hz blink when
READY, 2 Hz during ENABLING / DISABLING, solid when ENABLED, fast blink while
EXECUTING, off when EXHAUSTED or FAULT.

## Build & flash

```sh
bazel build //reference_device:reference_device        # .hex  (NUCLEO-G071RB)
bazel build //reference_device:reference_device_h533   # .hex  (NUCLEO-H533RE)
```

`_bin` and `_elf` variants exist for both (`reference_device_bin`,
`reference_device_h533_elf`, ...). The outputs are plain artifacts: flash with
any SWD programmer, for example

```sh
STM32_Programmer_CLI -c port=SWD mode=UR -w bazel-bin/reference_device/reference_device_h533.hex -v -rst
```

With two ST-Links attached, add `sn=<serial>` to pick the board
(`STM32_Programmer_CLI -l` lists them). On the H533 connect under reset
(`mode=UR`) and finish with `-rst`; see the hot-plug note in the
[host emulator README](../host_emulator/README.md#nucleo-h533re-variant).

### Without probe software (ROM bootloader)

Where no SWD programmer works (probe-rs and CubeProgrammer both fail on some
Macs), flash the H533 through its built-in bootloader over the ST-Link's
serial port: jumper CN7 pin 5 (VDD) to CN7 pin 7 (BOOT0), press RESET, then

```sh
bazel run //reference_device/tools:stm32_uart_flash -- --port /dev/cu.usbmodemXXXX
```

and remove the jumper and press RESET. It erases bank 1 only, so the flight
log in bank 2 survives a reflash.

### Bring-up of a new board

Plug the new H533 in beside the host emulator, wire its APEX connector, and
run one command:

```sh
bazel run //reference_device/tools:apex_bringup
```

It finds the two boards (the host emulator answers as the host; the other
ST-Link is the new board), then:

1. **flash**: walks you through the BOOT0 jumper and RESET, flashes the
   reference device over the bootloader and reads it back. Skipped, with no
   jumper, when the board already runs this build: the tool asks its REPL
   for `fwcrc <image length>` and compares the CRC with the image's;
2. **board**: the firmware answers as an H533 reference device;
3. **uart**: the APEX link comes up. If not, it says which direction is
   silent, or that TX/RX are reversed;
4. **pins**: the host drives Pin 3 and Pin 4 high and low, one at a time and
   together, and the device must read each. Open, stuck-high, crossed and
   shorted lines are named;
5. **analog**: the host's motor-current DAC at 500 and 2000 mV, read by the
   device's ADC on A2. Wire it from host D13 on an H533 host (host A2 on a
   G071/G491). An H533 host still running firmware that drives PA4 (on no
   header of that board) is reported as out of date rather than blamed on the
   payload;
6. **walk**: the host emulator's `example_conformance` walk, about a minute
   (tried twice: a pass on the second try is a warning);
7. **flight log**: the walk was recorded; it is dumped, CRC-checked and decoded;
8. **erase**: the flight log is emptied and recording paused until the next
   power-up, so the board ships with an empty log. Skipped if anything
   failed, so the log is there to look at.

Each step prints PASS / FAIL / WARN / SKIP, and a summary closes the run
(exit 0 = nothing failed). Walk reports go in `logdump/bringup/`. Options:
`--no-flash` (never flash), `--force-flash` (flash even when the build
matches), `--skip pins,analog,walk` (lines this board
does not have), `--port` / `--host-port` if the boards are not found.

Both boards share the `App/` layer; only the BSP differs (`Core/` for the G0,
`Core_h5/` for the H5). The H533 build has been run on hardware against an H533
host emulator. The G071 build compiles from the same `App/` sources and is the
original target of this firmware.

## Wiring

| Signal | G071RB pin | H533RE pin | Notes |
| --- | --- | --- | --- |
| APEX UART TX | PC4 (D1) | PB14 (D1) | → host RX (D0) |
| APEX UART RX | PC5 (D0) | PB15 (D0) | ← host TX (D1) |
| REPL + log | PA2 / PA3 | PA2 / PA3 | ST-Link VCP (USART2, 115200 8N1), on-board |
| Connector Pin 3 | PB3 (D3) | PB3 (D3) | input, pull-down; the host drives it |
| Connector Pin 4 | PB5 (D4) | PB5 (D4) | input, pull-down; the host drives it |
| Motor-current analog | PA4 (A2) | PB1 (A2 = morpho CN7-32) | ADC input; optional. PA4 is on no header of the H533RE (UM3121 Table 17) |
| LED | PA5 | PA5 | activation-state indicator |
| User button B1 | PC13 (active-low) | PC13 (active-high) | hardware trigger; reloads when EXHAUSTED / FAULT |
| UART swap jumper | — | PC6 (morpho CN10-19, beside GND on CN10-20; the row level with D9) | input, pull-up; read at power-up. Jumper fitted = TX/RX swapped |

Common ground between the boards. The UART is a **crossover** (D1 → D0 both
ways). If your cable is straight-through (D0–D0, D1–D1) you do not need to
rewire it: `uart swap on` swaps TX and RX inside the device's USART. The
setting is not stored, so send it again after a reset (the dashboard's `--swap`
does that for you). `diag` shows `apex_rx=0` while the device hears nothing.

On the H533RE a jumper does the same without USB: fit one across CN10 pins 19
and 20 (PC6 and GND) and the device swaps
TX and RX at every power-up, logging `swap jumper fitted`. The morpho pins are
unlabelled: it is the middle row of CN10 (10th of 19, so either end counts),
level with Arduino D9. The row next to it, level with D8, is PC7 / PB2 and does
nothing. The board's spare
jumper is parked on CN12 (GND only). Without the jumper there is no swap.
`uart swap on|off` still overrides it until the next reset, and `diag` shows
the result as `swap=`. The G071 build has no swap jumper.

Only the UART pair and ground are required. Without the Pin 3 / Pin 4 wires,
use the `nogpio` preset; the analog line is only displayed.

## REPL

Open the ST-Link VCP at **115200 8N1** and type `help`:

```
help | status                 this list | link, state, preconditions, pins
pre                           list the active profile (and staged edits)
pre add <label> [k=v ..]      stage a new precondition
pre set <i> [k=v ..]          stage changes to precondition i
pre del <i> | pre clear       stage a removal
preset <default|nogpio|selftest|none>
set <act|exec|enable|disable> <n>   stage budget (1..254|inf) / durations in ms
apply | revert                activate / discard the staged profile
start <i> | pass <i> | fail <i>     drive precondition i locally
trig [src]                    fire a trigger source (default 1 = button)
disarm                        device-initiated SET_DISABLE
fault [hex]                   latch fault flags (default 10 = INTERNAL_ERROR)
rearm                         fresh activation state, same profile (re-enumerates)
reenum                        announce RESET_REQUEST; state survives
mass [<g> [live]]             show / set the DEVICE_INFO mass (1..65535 g)
uart swap <on|off>            swap the APEX UART TX/RX pins (straight-through cable)
txmute <on|off>               test hook: stop transmitting on the APEX UART
ackdrop <n>                   test hook: drop the next n activation ACKs
prof [list|show|save|load|use|boot|del|wipe]   saved profiles in flash (see Saved profiles)
reboot                        MCU reset (back to the power-up profile)
diag [on|off]                 link counters: one-shot, or a 1 Hz print
mon <on|off|status>           machine-readable records for the PC dashboard
fwcrc <bytes>                 #FWCRC len=<bytes> crc=<CRC-32 of program flash from 0x08000000>
flog [status|on|off|dump|erase|fill <KB>]   flight log in flash (H533 only; see Flight log)
```

The prompt, the echo and the way unsolicited lines are bracketed are the same
as the host emulator's REPL, so one serial layer drives both boards. A rejected
command answers with a line starting `??`.

## Configurable preconditions

The device's **profile** is its precondition list plus four settings. Two
copies exist:

- **active** — what the device advertises in CAPABILITY right now;
- **staged** — your edits. Nothing changes on the wire until `apply`.

CAPABILITY cannot change within a session, so `apply` gives the device a fresh
activation state and announces `RESET_REQUEST`; the host re-discovers it (under
a new id) and reads the new CAPABILITY. `revert` drops the staged edits.

Each precondition is a handful of `key=value` settings:

| Key | Values | Meaning |
| --- | --- | --- |
| `label` | 1–4 letters/digits | OSD name: `THR` shows as `THR PEND`, `THR RUN`, `THR OK`, `THR FAIL` |
| `src` | `timer` \| `gpio` \| `manual` | How it goes Running → Valid: after `ms`; when the pin holds its level for `ms`; or when you type `pass <i>` |
| `ms` | 0–600000 | Timer duration, or GPIO stable time |
| `pin` | `3` \| `4` | Connector pin (`src=gpio`) |
| `level` | `hi` \| `lo` | Active level (`src=gpio`) |
| `start` | `auto` \| `host` | `auto`: starts itself on connect. `host`: waits for START_PRECONDITION |
| `cond` | `none` `gnd` `throttle` `flying` `flying_timer` `hover` `alt_above` `alt_below` `gps_fix` `custom` | Host condition declared in CAPABILITY for a `start=host` precondition. `none` declares no binding |
| `param` | 0–65535 | `condition_param` (throttle %, metres, seconds) |
| `auto` | `0` \| `1` | `auto_trigger`: the host sends START_PRECONDITION by itself when the condition holds |

Defaults for `pre add` are `src=timer ms=500 start=host cond=none`. Up to 16
preconditions. A `start=auto` precondition cannot carry a host condition
(`apply` says so).

The four settings (`set <name> <n>`):

| Setting | Default | Meaning |
| --- | --- | --- |
| `act` | 3 | Activation budget, `1`–`254` or `inf`. The device goes EXHAUSTED at 0 |
| `exec` | 1000 | EXECUTING duration, ms |
| `enable` | 0 | ENABLING duration, ms. 0 = instant (READY → ENABLED); nonzero also declares `enable_time_ms` |
| `disable` | 0 | DISABLING duration, ms. 0 = instant |

Presets replace the whole staged profile:

| Preset | Preconditions |
| --- | --- |
| `default` | `SLF` timer 500 ms auto-start · `THR` GPIO Pin 3, host `throttle(5)` · `FLY` GPIO Pin 4, host `flying` |
| `nogpio` | The same three, validated by timers: the rig needs only the UART pair |
| `selftest` | `SLF` only |
| `none` | No preconditions: READY as soon as it connects |

Example — add an operator-confirmed precondition to the default set:

```
apex> pre add OPR src=manual cond=custom auto=0
apex> apply
...the host starts it (or you type `start 3`), then:
apex> pass 3
```

`pre` prints the profile as `#CFG` / `#PRE` lines. The part of a `#PRE` line
after the index is exactly what `pre add` accepts, so a listing can be replayed:

```
#CFG active n=3 act=3 exec=1000 enable=0 disable=0
#PRE active 0 label=SLF src=timer ms=500 start=auto
#PRE active 1 label=THR src=gpio pin=3 level=hi ms=100 start=host cond=throttle param=5 auto=1
#PRE active 2 label=FLY src=gpio pin=4 level=hi ms=100 start=host cond=flying param=0 auto=1
```

The profile you edit lives in **RAM**. A reset, `reboot` or power cut returns
to the **power-up profile**: the saved slot chosen with `prof boot`, or the
built-in `default` if there is none. The dashboard can also save a profile to a
file and re-apply it on connect.

### Saved profiles

Up to 8 profiles can be kept in the board's own flash, so it flies a chosen
profile with no PC attached and you can switch between them in the field from
any serial terminal (or the dashboard's **SAVED ON DEVICE** menu), with no
profile files or network needed.

| Command | Does |
| --- | --- |
| `prof` / `prof list` | The 8 slots; `*` marks the one applied at power-up |
| `prof save <n> [name]` | Save the **active** profile in slot `n` (name: 1–15 letters, digits, `_ - .`). Staged edits are not saved: `apply` first |
| `prof use <n>` | Stage and apply slot `n` in one step (re-enumerates, like `apply`) |
| `prof load <n>` | Stage slot `n` only; `apply` to use it |
| `prof show <n>` | Print slot `n` as a `#CFG slot<n>` / `#PRE slot<n>` listing |
| `prof boot <n\|off>` | Apply slot `n` at every power-up; `off` = the built-in default |
| `prof del <n>` / `prof wipe` | Empty one slot / erase the whole store |

Typical setup on the bench, once per board:

```
apex> preset nogpio
apex> apply
apex> prof save 1 uart
...load or type the next profile, apply it, then:
apex> prof save 2 gpio
apex> prof boot 2
```

and in the field: `prof use 1` to switch now, `prof boot 1` to make it stick.
`status` shows which slot the board powered up with.

**Where it lives.** Two copies of the store, written in turn: the H533 uses
bank 1 sectors 30–31 (`0x0803C000`, 8 KB each; bank 2 stays the flight
log's), the G071 its top 8 KB (pages 60–63, `0x0801E000`). Every change
writes the whole store to the copy not in use, slots first and the header
(sequence number + CRC-32) last; at power-up the newest copy whose CRC holds
wins. A power cut mid-save leaves the previous store in charge, and a copy
that fails ECC is treated as damaged rather than hanging the board. At boot the
power-up slot is checked like `apply` would check it; if it does not load, the
board says so on the VCP and uses the built-in default.

**Limits.** Erasing flash stalls the CPU for tens of milliseconds (the
firmware runs from the same flash), so `save`, `boot`, `del` and `wipe` are
refused while the payload is ENABLING, ENABLED or EXECUTING. `prof use` and
`prof load` only read flash and work any time `apply` does. The mass
(`mass`) is not part of a profile. Reflashing the firmware leaves the store
alone unless the flashing tool does a full-chip erase.

The store's logic (`App/Src/prof_store.c`) is tested on the PC against a
simulated flash, including a power cut at every step of a save:

```sh
bazel test //reference_device/tools:prof_store_test
```

### Device state and lifecycle

Latched preconditions, the remaining activations, EXHAUSTED and faults survive
a session loss, as the Activation class requires. Three commands cover the
rest:

| Command | Effect |
| --- | --- |
| `rearm` | Fresh activation state with the same profile: the software equivalent of a power cycle. Use it after EXHAUSTED or FAULT. Pressing **B1** while EXHAUSTED or FAULT does the same |
| `reenum` | Announces RESET_REQUEST and re-discovers; state survives |
| `mass [<g> [live]]` | Shows or sets the payload mass declared in DEVICE_INFO. Applied at once, not staged: a payload with a live session re-enumerates so the host reads a fresh DEVICE_INFO; `<g> live` instead sends an in-flight PHYS_INFO update (CONNECTED only). Lasts until reset; the boot value is 250 g (`--copt=-DAPP_MASS_GRAMS=<g>`). `#DS` carries it as `mass=`, and `apex_device_tui` can set it (LOCAL DRIVE > mass) |
| `reboot` | MCU reset: default profile, `uart swap` off |

## Running the conformance walk against it

The walk is run **from the host side**: it drives the host emulator, which
talks to this device over the APEX link.

```sh
bazel run //host_emulator/tools:apex_walk -- example_conformance -v     # exit 0 = PASSED
```

With both boards on USB the tool finds the host emulator by itself; add
`--port /dev/ttyACM1` (or whichever it is) to choose. Expected result with the
`default` profile:

```
[walk] REPORT example_conformance: 141 checks - required 123 pass / 0 FAIL, recommended 18 pass / 0 warn
[walk] PASSED example_conformance  67 steps in 40.9 s
```

Two things to know:

- **Start from a fresh device.** The walk ends by spending the activations, so
  the device finishes EXHAUSTED. Before the next run: `rearm` (or B1, or a
  reset). `apply` also leaves the device fresh.
- **Other profiles pass too**, as long as the host can drive them: timers and
  GPIO pins validate by themselves; a `manual` precondition needs you to
  `pass` it (and `start` it, if no host condition starts it) inside the walk's
  20 s wait for READY. A profile with `act inf` skips the exhaustion phase. `none` goes READY at once, which the walk's
  rejected-in-STANDBY phase does not expect.

The device dashboard can stay attached while the walk runs; the walk passes
with monitor mode on.

## Testing a host with it (device-side walk)

The mirror image of the walk above: `host_conformance` scripts **this device**
and judges what the **host** does on the wire. Use it to check a host
implementation (or the host emulator itself) against the Core and Activation
specs.

```sh
bazel run //reference_device/tools:apex_device_walk -- host_conformance -v     # exit 0 = PASSED
```

Expected result against the host emulator on the two-board rig:

```
[walk] REPORT host_conformance: 98 checks - required 59 pass / 0 FAIL, recommended 39 pass / 0 warn
[walk] PASSED host_conformance  80 steps in 45.9 s
```

The walk gives the device its own six-precondition profile, then restores
`default` at the end, so the device finishes fresh. What it covers:

| Phase | What the host is judged on |
| --- | --- |
| 1 discovery | CONFIG_REPLY addressing, length and latency; id withheld on ACK_PROVISIONAL; class-version selection; id range; no class traffic before CONFIG_ACK; HOST_DISPLAY_INFO after CAPABILITY |
| 2 steady state | 1 Hz transmit floor; HOST_STATE rate, broadcast address and values; no beacons inside a session; nothing armed while VALIDATING |
| 3 host conditions | START_PRECONDITION sent when each `auto_trigger` condition is met and not before (ground, throttle threshold, flying); Pin 4 driven for the GPIO binding; `auto_trigger = 0` and `CUSTOM` left to the pilot |
| 4 commands | lost-ACK retransmit (the device drops one ACK); SET_ENABLED through ENABLING; one TRIGGER fires once; SET_DISABLED |
| 5 device RESET_REQUEST | slot freed, fresh discovery, no re-START of preconditions already Valid, nothing re-armed |
| 6 silence | the device stops transmitting: host drops it after the 5 s watchdog and beacons again; when it speaks under the stale id the host sends a reactive RESET_REQUEST |
| 7 device FAULT | session kept, nothing armed; a re-armed device is served from scratch |
| 8 exhaustion | EXHAUSTED → host lifecycle EXPENDED; the port beacons for a replacement |

**The operator.** Phases 3, 4 and 8 need someone to fly the host (stages, enable,
trigger). `--operator` says who:

| `--operator` | Behaviour |
| --- | --- |
| `auto` (default) | `emulator` when a host emulator is on USB, else `none` |
| `emulator` | Sends the actions to the host emulator's REPL (`--host-port`, or auto-detected) and reads the lifecycle it reports (`[host] device N -> EXPENDED`). The walk turns `airframe on` / `auto on` for the run and restores them |
| `manual` | For a real host: each action is logged as `ACTION: ...` and the walk waits `--patience` seconds (default 60) for it to show on the wire |
| `none` | Skips those phases; the device validates its own preconditions. 51 checks instead of 98 |

Other flags: `--port` (the device's REPL), `--swap` (send `uart swap on`
first), `-v` / `-q`, `--report FILE`, `--log` / `--no-log` (session logs go to
`logdump/device/`), `--replay FILE|DIR` (re-judge a recorded session; pass the
`--operator` it was recorded with).

Things to know:

- **Phases 4 and 6 use the `txmute` / `ackdrop` test hooks.** Firmware without
  them still runs the rest; the walk says which phases it skipped.
- **A host that power-cycles Pin 9** on a silent device reboots this board in
  phase 6, which drops monitor mode and the walk's profile. The walk is written
  for hosts that mark the device FAULT instead.
- **`silence.not_early` and the reactive reset are slow by design**: the host
  holds a silent device for 5 s and its FAULT slot for about 5 s more.
- Writing your own device-side walk: see [`tools/walks/README.md`](tools/walks/README.md).

## Curses dashboard (`tools/`)

A Python dashboard for the board over the same micro-USB cable: the device-side
twin of the host emulator's dashboard, built on the same shell, so the keys and
the traffic feed are the same.

```sh
bazel run //reference_device/tools:apex_device_tui                      # finds the device's VCP
bazel run //reference_device/tools:apex_device_tui -- --port /dev/ttyACM0
bazel run //reference_device/tools:apex_device_tui -- --swap --profile my.profile

# Or straight from the checkout with your own Python 3.9+ and pyserial:
python3 reference_device/tools/apex_device_tui.py
```

- **Menu** (left): stage profile edits (add / edit / delete a precondition,
  presets, budget and durations, `apply`, `revert`), save and load profile
  files, drive preconditions locally (start / pass / fail), trigger, disarm,
  fault, `rearm`, `reenum`, `reboot`, `uart swap`, diagnostics, and the feed
  view options.
- **Device** (top right): link state and id, activation state, remaining
  activations, fault bits, last trigger source, Pin 3 / Pin 4 levels, the
  motor-current reading, the last HOST_STATE, and one row per precondition with
  its live state, how it validates, who starts it, and its OSD string. Staged
  edits are listed underneath until you apply or revert them.
- **Traffic** (bottom right): every frame in both directions, decoded
  (`D→H` device to host, `H→D` host to device), interleaved with the device's
  `[apex_dev]` log lines and REPL replies.

Keys: `Up`/`Down` select or scroll, `Enter` run, `Tab` switch menu ↔ feed,
`:` raw REPL command, `h` hide/show host frames, `x` cycle the feed view,
`p` pause, `c` clear, `s` save the profile, `Esc`/`Left` leave a submenu,
`?` help, `q` quit (sends `mon off`). Minimum terminal size is 100×30.

| Flag | Meaning |
| --- | --- |
| `--port DEV` | Serial device. Omitted: the single ST-Link VCP, or with several attached the one that answers as the device |
| `--swap` | Send `uart swap on` on every (re)connect: for a straight-through UART cable |
| `--profile FILE` | Stage and apply this saved profile on connect; also the default path for save / load |
| `--log FILE`, `--log-dir DIR`, `--no-log` | Session log (default `logdump/device/apex_device_<stamp>.log`) |
| `--replay FILE\|DIR`, `--speed N`, `--loop` | Drive the UI from a session log instead of hardware |
| `--ascii`, `--raw`, `--no-mon`, `--baud N` | As on the host dashboard |

A profile file is plain REPL commands (`pre clear`, `set ...`, `pre add ...`),
so it can also be pasted into the REPL by hand.

```sh
bazel test //reference_device/tools:test_apex_device_model
```

### Monitor mode

`mon on` adds machine-readable records to the human log. Each is one line,
`#TAG body`, bracketed exactly like the host emulator's records.

| Record | When | Body |
| --- | --- | --- |
| `#RX <hex>` | every complete **host → device** frame | COBS-encoded bytes, delimiter excluded |
| `#TX <hex>` | every **device → host** frame | same convention |
| `#DS k=v …` | on every device-state change, and once on `mon on` | `link=<0 DISCOVERING, 1 PROVISIONAL, 2 CONNECTED, 3 REJECTED, 4 INCOMPATIBLE> id=<n> state=<wire u8> rem=<n> fault=<hex u16> trig=<n> pre=<one digit per precondition, 0 NotStarted … 3 Failed, or -> pin3=0\|1 pin4=0\|1 flight=<wire u8 or -> warn=<hex u8> dirty=0\|1 mute=0\|1` |
| `#AN mv=<n>` | at most 1 Hz, when the reading moved by 50 mV | motor-current line, millivolts |
| `#MON on\|off role=device board=G071\|H533 proto=1 maxenc=264` | on `mon on`, `mon off`, `mon status` | handshake; `role=device` is how the PC tools tell this board from the host emulator |
| `#CFG` / `#PRE` | on `pre`, after every profile edit, and on `mon on` | the profile listing shown above (printed with or without monitor mode) |

`#RX` / `#TX` are from the device's point of view, the opposite of the host
emulator's. Every record blocks the main loop for its duration (about 5 ms for
a typical frame); ordinary activation traffic is far below what that allows.

## Flight log

On the **NUCLEO-H533RE** the device records what it sees on the APEX link into
its own flash, with no PC attached: fly it, land, plug it into the PC, read it
out. (The NUCLEO-G071RB has no room for it; `flog` there says so.)

**What is recorded:** every frame in both directions, byte for byte, each with
its own time in ms since power-up; connector Pin 3 / Pin 4 changes; UART
receive errors. A **session** is one power-up: it opens at the first complete
frame from the host, so powering the board from USB on the bench writes
nothing, and neither do the device's own beacons before the host answers.
Each later power-up adds a new session after the previous ones, numbered on
from the last (the number survives the log wrapping).

**Size:** the log has flash bank 2 to itself (256 KB; the firmware runs from
bank 1, so writing it never stalls the link). An unchanged heartbeat (host
STATUS, device HEARTBEAT, device STATUS) is stored as a "the last 3 frames
again" REPEAT record that costs only each copy's time stamp, one or two bytes.
Replaying the captured bench sessions through the encoder came to 280–790
bytes per minute of link traffic, about 50× smaller than the text log: **5½
to 15 hours** of flight (about 12 hours of a board left idling on the bench).

**When it fills, the oldest is written over**, so the log always holds the
latest flights and a board left powered never stops recording. The bank is a
ring of 32 × 8 KB sectors (`App/Src/flog_ring.c`): starting a sector erases
the next one, so the oldest data goes 8 KB at a time, a sector ahead of the
writer. The erase runs in the background (2–3 ms per sector on the bench,
27 ms once) while new writes wait in RAM, so the link never stalls. After a wrap the
oldest session usually starts part-way: its beginning is gone, so it cannot be
decoded and the tool says how many bytes it skipped.

**Power cuts:** pulling the battery loses at most the last ~5 s (a heartbeat
run is written out at least every 5 s, a part-filled 16-byte flash write after
2 s). A write cut short is detected and only ends that session; a sector erase
cut short leaves a sector that is never read and is erased again on its turn.

### After landing

Plug the board in by its ST-Link USB, then:

```sh
bazel run //reference_device/tools:apex_flight_log           # read and decode
bazel run //reference_device/tools:apex_flight_log -- --erase   # ... and empty it once verified
```

It reads the log (`flog dump`, oldest first, CRC-checked; about 50 s for a
full 256 KB),
keeps the raw dump in `logdump/device/<board>/flight/apex_flog_<stamp>.bin`, and
writes each session as readable text,
`logdump/device/<board>/apex_device_flight_<stamp>_s<n>.txt`, one decoded APEX
frame a line, with a one-line summary each:

```
00:00:00.303  dev>host  ACT  CAPABILITY uuid=5e70114a.. npre=3 trig=[HOST_COMMAND,HARDWARE_INPUT] ...
00:00:00.317  dev>host  ACT  STATUS state=VALIDATING rem=3 trig=- fault=0 p0=Running p1=NotStarted p2=NotStarted
00:00:00.317  host>dev  CFG  HOST_STATE flight=STANDBY warn=0
00:14:05.813  --        flight log: event rx_error
```

`host>dev` is a frame the payload received, `dev>host` one it sent; `--` lines
come from the log itself. `<board>` is the board's ST-Link USB serial (printed
at the start of the run), so each payload's logs stay in a folder of their own;
`--board NAME` names the folder yourself, e.g. `--board payload5`.

`--replay-log` also writes each session as a dashboard session log (`.log`),
which replays like any bench session:

```sh
bazel run //reference_device/tools:apex_device_tui -- --replay logdump/device/<board>/apex_device_flight_<stamp>_s<n>.log
```

`apex_log_text` turns any device session log (these, or the dashboard's own)
into the same text; `--changes` keeps only the frames that differ from the last
of their kind:

```sh
bazel run //reference_device/tools:apex_log_text -- --changes logdump/device/apex_device_<stamp>.log
```

The board has no clock, so times are uptime, shown as a date of 2000-01-01
(00:00:00 = power-up). `--start YYYY-mm-ddTHH:MM:SS` (with `--session N` if
there are several) anchors a session to the wall-clock time it was powered up.
`--from FILE` decodes a saved `.bin` (or a terminal capture of `flog dump`)
again, into the board folder the `.bin` sits in; add `--replay-log` to make the
`.log` files from it later.

### Offline field kit

To switch profiles and read logs where there is no network (and no time to
build), make a kit beforehand, while online:

```sh
reference_device/tools/make_offline_kit.sh            # -> ~/apex_flight_kit (about 100 MB)
```

It builds `apex_device_tui` and `apex_flight_log`, copies them out of Bazel
with their own Python 3.13 and pyserial, adds `flight_test_profiles/`, checks
that both start in a bare environment, and records the commit in `VERSION`.
Running it again replaces the kit but keeps its `logdump/`. In the field:

```sh
cd ~/apex_flight_kit
./apex_device_tui --profile flight_test_profiles/3_gpio_handshake.txt
./apex_flight_log                     # logs go in ./logdump/device/<board>
```

No Bazel, compiler or network is needed. The launchers start from
`/usr/bin/python3` (Xcode command-line tools), and the bundled Python is built
for this machine's OS and CPU, so make the kit on the Mac that goes to the
field. Remake it whenever the tools change.

### REPL

| Command | Does |
| --- | --- |
| `flog` / `flog status` | on / off / recording / waiting, bytes used, sessions in flash, whether it has wrapped, sector erases and their times |
| `flog off` / `flog on` | pause / resume recording until the next reset (always on after power-up) |
| `flog dump` | the whole log as `#FLOG` hex lines (what the tool reads); blocks the REPL and the APEX link while it runs |
| `flog erase` | empty the log |
| `flog fill <KB>` | test aid: write `KB` of padding through the ring, to make it wrap in seconds (the decoder skips padding) |

`status` also shows a `flog:` line.

### Format

Records are a byte stream (`App/Inc/flog_enc.h` has the authoritative table;
`v` is an unsigned LEB128 varint, `dt` ms since the previous stamp):

| Bytes | Record |
| --- | --- |
| `00` | padding to the end of a 16-byte flash write |
| `01 'F' 'L' 'G' ver pins seq:u16 uptime_ms:u32` | BOOT: starts a session, 16-byte aligned |
| `02 dt:v len:v bytes` / `03 …` | an RX / TX frame (COBS-encoded, delimiter excluded, as `#RX` / `#TX`) |
| `04 period:u8 count:v dt:v × count` | REPEAT: `count` frames, each a copy of the frame `period` (1–8) places before it |
| `05 dt:v pins:u8` | Pin 3 (bit 0) / Pin 4 (bit 1) changed |
| `06 dt:v code:u8` | event: 1 UART receive error, 2 oversize frame dropped |
| `FF` | erased flash: skip to the next 16 bytes |

In flash, each 8 KB sector begins with a 16-byte header, `07 'F' 'L' 'S'
seq:u32 ~seq:u32 session:u16 00 00`, before its share of the stream. The
sector with the highest `seq` is where writing continues. `flog dump` sends the
sectors in `seq` order with the headers left out, so the tool sees one stream.

The encoder (`App/Src/flog_enc.c`) and the ring (`App/Src/flog_ring.c`) have
no hardware dependencies: the test builds them for the PC and checks the
decoder (`tools/flight_log.py`) against the encoder, and the ring against a
simulated flash (wrapping, slow erases, power cuts mid-erase and mid-write,
ECC-failed flash, an old-format log):

```sh
bazel test //reference_device/tools:test_flight_log
```
