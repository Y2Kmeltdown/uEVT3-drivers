# Example: HOST_SS_EVT3_DECODE

The reference application for this driver: a dual-core CH32H417 project that reads an IDS uEye XCP-E
(Prophesee IMX636) over USB3 and turns the EVT3 stream into event frames, shown live on a small LCD or as an ASCII
view on the UART. The driver README ("Reading on the second core", "Faster consumer") has the measurements and design notes.

```
camera --USB3--> [V3F: reads packets, nothing else] --> shared-RAM slot ring --> [V5F: fused decode + accumulate, UART, display]
```

| Where | What |
|---|---|
| `HOST_SS_EVT3_DECODE/V3F/User/main.c` | the USB reader: enumerate/init/start on request, then `EvtCam_StreamIn` back to back into ring slots; drops (and counts) packets if V5F falls behind |
| `HOST_SS_EVT3_DECODE/V5F/User/main.c` | consumer, UART commands, `APP_MODE` (debug diagnostics or the frame display), `[BENCH]` equivalence checks |
| `HOST_SS_EVT3_DECODE/V5F/User/frame_view.c` | interrupt-driven UART TX (15 fps ASCII view) and RX ring |
| `HOST_SS_EVT3_DECODE/V5F/User/lcd_view.c` | 30 fps view on a 240x240 ST7789 LCD over SPI2 |
| `HOST_SS_EVT3_DECODE/Common/Common/shared_ring.h` | the shared-memory layout both cores use (ring, control block, log ring, crash record) |
| `HOST_SS_EVT3_DECODE/ch32.json` | which driver files each core builds, for the command-line tool |

## Build and flash

**From the command line**, with the [ch32h417 tool](https://github.com/Y2Kmeltdown/ch32h417-skill). Its README lists
what to install and how to set it up once per computer. Then, from `HOST_SS_EVT3_DECODE`:

```
python <ch32h417-skill>/skills/ch32h417/scripts/ch32.py doctor
python <ch32h417-skill>/skills/ch32h417/scripts/ch32.py build --flash
```

This builds both cores, merges them into `build/Merge.bin`, flashes that and power-cycles the board. In Claude Code with
the skill installed, just ask for it. A new `.c` file in a `User` folder is picked up by itself; a new driver file
needs adding to `ch32.json`.

**In MounRiver Studio 2**, open the `V3F` and `V5F` projects (the `.wvproj` files). Each links this driver folder as
`EvtCamDriver`, by a relative path, and builds only its own core's driver files.

## Use

**Display.** `FRAME_OUT` at the top of `V5F/User/main.c` chooses where frames go:

| `FRAME_OUT` | What happens |
|---|---|
| `FRAME_OUT_LCD` (default) | Streaming starts by itself when the camera is connected. Frames go to the LCD, and `f` does nothing |
| `FRAME_OUT_ASCII` | No LCD needed. Type `s` to start and `f` to show the view in the terminal |

LCD wiring: SCK PB13, MOSI PB15, CS PB12, DC PD9, RESET PD8. No backlight pin is driven, so tie it on. To change pins,
edit the `LCD_*` macros in `V5F/User/lcd_view.c`.

**Terminal:** 921600 baud, 8N1, an ANSI terminal such as PuTTY. Power the camera after the board boots (or use
`wlink set-power disable5v/enable5v --chip CH32H41X` to re-enumerate it).

```
s   start streaming              x   stop                     ?   show settings
f   toggle the ASCII view (FRAME_OUT_ASCII) / dump one frame (debug build)
w <us>                       accumulator window (default 33333)
b <on> <diff> <off> <refr>   biases, live      on|diff|off|refr <n>   one bias
r <n>                        event-rate limit per 1000 us (r 4000 = about 4 Mev/s, r 0 = off)
```

Set `APP_MODE` (and the `TEST_READ_ONLY` level) at the top of `V5F/User/main.c`: `APP_MODE_FRAME` for the
display, `APP_MODE_DEBUG` for the per-second `[STAT]`/`[RD]`/`[LOAD]`/`[COVER]` diagnostics.

On a busy scene the consumer keeps up to about 6 Mev/s; above that packets are dropped and counted rather than the
camera's output collapsing. Set `r` to what you need. A V3F crash is reported by V5F at the next boot
(`V3F HARD FAULT ... mepc=`).

## Portability

Everything tracked here is relative to the checkout, so it can live anywhere, as long as the folders inside the
repository stay where they are. Generated files that hold absolute paths are ignored by git (`../.gitignore`):
MounRiver's `obj/`, `.mrs/` and `*.wvsln`. The command-line tool keeps each computer's paths in the user's home folder.
