# Example: HOST_SS_EVT3_DECODE

The reference application for this driver: a dual-core CH32H417 project that reads an IDS uEye XCP-E
(Prophesee IMX636) over USB3 and turns the EVT3 stream into event frames, shown as a live ASCII view on the
UART. The driver README ("Reading on the second core", "Faster consumer") has the measurements and design notes.

```
camera --USB3--> [V3F: reads packets, nothing else] --> shared-RAM slot ring --> [V5F: fused decode + accumulate, UART, display]
```

| Where | What |
|---|---|
| `HOST_SS_EVT3_DECODE/V3F/User/main.c` | the USB reader: enumerate/init/start on request, then `EvtCam_StreamIn` back to back into ring slots; drops (and counts) packets if V5F falls behind |
| `HOST_SS_EVT3_DECODE/V5F/User/main.c` | consumer, UART commands, `APP_MODE` (debug diagnostics or the frame display), `[BENCH]` equivalence checks |
| `HOST_SS_EVT3_DECODE/V5F/User/frame_view.c` | interrupt-driven UART TX (15 fps ASCII view) and RX ring |
| `HOST_SS_EVT3_DECODE/Common/Common/shared_ring.h` | the shared-memory layout both cores use (ring, control block, log ring, crash record) |
| `HOST_SS_EVT3_DECODE/tools/` | `loop.sh` (build both cores, merge, flash), `merge.sh`, `recover-erase.sh` |

## Build and flash

```
bash tools/loop.sh          # from HOST_SS_EVT3_DECODE: builds V3F and V5F, merges, flashes
```

Or open the `V3F` and `V5F` projects (the `.wvproj` files) in MounRiver Studio 2. Each core's project links this driver folder as
`EvtCamDriver` (the example folder itself is excluded from those builds).

The command-line build uses the generated makefiles in `V3F/obj` and `V5F/obj`. They are hand-edited (the driver's
files are listed explicitly, V3F builds only the USB driver files, V5F only the decoder/accumulator), so a source
added to either core needs an entry in its `obj/<dir>/subdir.mk`.

Per-machine settings are not tracked (see "Setting this up" below): `mounriver.toml` in each core folder and `tools/local.env`.

## Use

Terminal: 921600 baud, 8N1, an ANSI terminal such as PuTTY. Power the camera after the board boots (or use
`wlink set-power disable5v/enable5v --chip CH32H41X` to re-enumerate it).

```
s   start streaming              x   stop                     ?   show settings
f   toggle the live ASCII view (frame build) / dump one frame (debug build)
w <us>                       accumulator window (default 33333)
b <on> <diff> <off> <refr>   biases, live      on|diff|off|refr <n>   one bias
r <n>                        event-rate limit per 1000 us (r 4000 = about 4 Mev/s, r 0 = off)
```

Set `APP_MODE` (and the `TEST_READ_ONLY` level) at the top of `V5F/User/main.c`: `APP_MODE_FRAME` for the
display, `APP_MODE_DEBUG` for the per-second `[STAT]`/`[RD]`/`[LOAD]`/`[COVER]` diagnostics.

On a busy scene the consumer keeps up to about 6 Mev/s; above that packets are dropped and counted rather than the
camera's output collapsing. Set `r` to what you need. A V3F crash is reported by V5F at the next boot
(`V3F HARD FAULT ... mepc=`).

## Setting this up on another machine

Everything tracked here is relative to the checkout, so it can live anywhere. The command-line makefiles in
`V3F/obj` and `V5F/obj` reach the shared sources through `../../` (this example) and `../../../../` (the driver's
`src/` and `inc/`), so keep the `evt3_camera_driver/example/HOST_SS_EVT3_DECODE/{V3F,V5F}/obj` nesting.

Per-machine settings are ignored by git; copy the examples and edit them:

| Copy | To | What to set |
|---|---|---|
| `V3F/mounriver.toml.example`, `V5F/mounriver.toml.example` | `V3F/mounriver.toml`, `V5F/mounriver.toml` | MounRiver Studio 2 install folder, the GCC12 toolchain `bin` folder, the wlink path |
| `tools/local.env.example` | `tools/local.env` | `MOUNRIVER_SKILL_BIN` (the `mounriver` skill's `bin/` folder, used by `tools/loop.sh`) and `WLINK` (used by `tools/recover-erase.sh`) |

On Windows use the 32-bit (x86) `wlink` build: it works with WCH's official WCH-Link driver, while the x86_64 build
needs a WinUSB/Zadig driver swap. Then `bash tools/loop.sh` builds, merges and flashes.

The MounRiver solution file (`*.wvsln`) is IDE-generated and holds absolute paths, so it is not tracked: open the
`V3F` and `V5F` projects (the `.wvproj` files) directly. Letting the IDE regenerate the makefiles overwrites the
hand-edited file lists described above (and reintroduces absolute paths), so re-check that V3F still builds only the
USB driver files and V5F only the decoder/accumulator.

Build output (`*.o`, `*.elf`, `*.bin`, `*.hex`, `*.map`, `*.lst`, `Merge.Bin`) and `.mrs/` are not tracked (see
`../.gitignore`); `bash tools/loop.sh` recreates them.
