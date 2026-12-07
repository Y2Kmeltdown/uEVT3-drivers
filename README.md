# evt3_camera_driver

CH32H417 USB3 SuperSpeed host driver for a Prophesee IMX636/IMX646-based event
camera (specifically verified against an IDS uEye XCP-E/XLS-E), extracted from
an earlier all-in-one firmware (not part of this repo) so it can be reused with minimal config in
other projects that just need "drive this camera over USB3" without pulling in
SD recording, Ethernet, an IPC mailbox, or anything else that project also
happens to do.

![uEVK Hello World demo](media/uEVK-Hello-World.gif)

## Supported cameras

`EvtCam_Enumerate()` accepts the USB IDs in the `camIds[]` table (`src/evt3_camera.c`): all cameras that speak the
Prophesee EVK4 vendor protocol, which this driver was ported from.

| Camera | USB ID | Status |
|---|---|---|
| IDS uEye XCP-E / XLS-E | 1409:8E00 | verified on hardware |
| Prophesee EVK4 | 04B4:00F4, 04B4:00F5 | accepted, untested |
| SilkyEvCam HD / HD Lite | 31F7:0003, 31F7:0004 | accepted, untested |

The sensor must report IMX636 or IMX646. Cameras with the same sensor but a USB3 Vision / GenICam interface use a
different protocol and are not supported. To add a device that does speak this protocol, add a row to `camIds[]`.

## What's in here

**Designing a board around this MCU?** See [`docs/pcb-pin-allocation.md`](docs/pcb-pin-allocation.md): a pin allocation for the
camera, UHS-I SD, external SDRAM, LCD and buttons (datasheet-derived, untested on hardware).

**A complete working application is in [`example/`](example/README.md)** (dual-core: V3F reads USB, V5F decodes and displays).

```
inc/
  usbss_host.h   - USB3 SuperSpeed host link/PHY/endpoint register driver
  usb_enum.h     - USB3 enumeration + bulk-transfer primitives
  evt3_camera.h  - the camera protocol driver's public API (read this one)
  evt3_decode.h  - EVT3 stream decoder API (raw bytes -> x/y/polarity/time events)
  evt3_accum.h   - event-frame accumulator API (decoded events -> time-windowed frames)
src/
  usbss_host.c
  usb_enum.c
  evt3_camera.c
  evt3_decode.c       - decoder: reference implementation + the -O2 production build
  evt3_decode_impl.h  - the fast decoder body (private; included by evt3_decode.c)
  evt3_accum.c        - accumulator (+ the original implementation kept for benchmarking)
  evt3_accum_impl.h   - the restructured hot path (private; included by evt3_accum.c)
```

`usbss_host`/`usb_enum` are generic CH32H417 USB3 host plumbing with no camera
awareness at all - `evt3_camera` is the actual Prophesee protocol layer built
on top of them (register read/write over the command channel, the ~784-row
sensor init sequence, EVT3 stream reads, bias/ERC tuning). `evt3_decode` is
independent of the USB code (pure C over a byte buffer) and can be used on its
own, e.g. to decode a recording. `evt3_accum` sits on top of `evt3_decode`
(it consumes `Evt3Event`s) and is equally independent of the USB code.

## Public API

| Function | Purpose |
|---|---|
| `EvtCam_Init()` | One-time USBSS host bring-up. Call once at startup. |
| `EvtCam_SetLogHook(fn)` | Send the driver's messages to `fn(const char *line)` instead of `printf` (for a core with no UART). |
| `EvtCam_Enumerate()` | Enumerate + identify the camera. Call once per physical connect. |
| `EvtCam_InitSequence()` | Full sensor init (handshake, biases, ERC, stream drain). Re-run before every `EvtCam_StartStream()`, not just once. |
| `EvtCam_StartStream()` | Start the EVT3 event stream. |
| `EvtCam_StopStream()` | Best-effort shutdown (ignores errors, like the reference driver's `Drop`). |
| **`EvtCam_StreamReadSafe()`** | **Use this to read the stream.** Up to N 1024-byte packets as back-to-back single-packet transfers; returns exactly the bytes received, contiguous. A short packet ends the read. |
| `EvtCam_StreamRead()` / `EvtCam_StreamReadEx()` | Bounded multi-packet bulk-IN read on EP 0x81. **Known bug: can return stale bytes after a short packet in the middle of a submission - do not use for anything that interprets the data** (see below). |
| `EvtCam_StreamResync()` | Recover a wedged stream (endpoint halt clear + sequence reset). |
| `EvtCam_WriteReg()` / `EvtCam_ReadReg()` | Raw register access over the command channel. |
| `EvtCam_InfoCmd()` | Raw info command + reply drain. |
| `EvtCam_SetBiasesLive()` | Update sensor biases without a restart (the sensor genuinely supports this live). |
| `gDeviceConnectstatus` / `gDeviceUsbType` | Link-state signal (from `usb_enum.h`) - poll these for connect/disconnect and SuperSpeed-vs-fallback. |
| `gCamBiasDiffOn/Diff/DiffOff/Refr`, `gCamErcMaxEvents` | Bias/ERC tunables. **The driver sets no defaults (they start at 0) - the application must set them before `EvtCam_InitSequence()`**; change them later and re-run `EvtCam_InitSequence()` to apply (biases can also be changed live via `EvtCam_SetBiasesLive()`). |

### EVT3 decoder API (`evt3_decode.h`)

| Function / type | Purpose |
|---|---|
| `Evt3Decoder` | All decoder state (current y, x base + polarity for vector words, TIME_HIGH/TIME_LOW, counters). One per stream. |
| `Evt3_Init(&dec)` | Zero the state. Call at every stream start (the sensor timeline restarts with `EvtCam_InitSequence()`). |
| `Evt3_Decode(&dec, buf, len, ring, mask, &head)` | Decode `len` bytes (even, word-aligned). Writes each event to `ring[(head++) & mask]` and returns how many were produced. State persists across calls, so feed it in any word-aligned chunks. |
| `Evt3Event` | `{ uint32_t t; x (16 bit); yp (16 bit) }`. `t` is 24-bit sensor microseconds; `yp` has y in bits 10:0 and polarity in bit 15 (1 = ON). `.xy` reads/writes x and yp as one 32-bit word. |
| `Evt3Stats` (`dec.st`) | Monotonic counters: events, ON events, out-of-range drops, stream markers, timestamp back-steps (should be 0), wraps, and the integrity measures described below. Diff two snapshots for rates. `backMaxUs` is a running max you may reset per interval. |
| `Evt3_DecodeRef(...)` | Straightforward reference implementation with the same signature. Ground truth for testing; about 2x slower. |

## EVT3 decoder: usage

```c
#include "evt3_decode.h"

#define RING 4096                        /* power of two; see sizing note below */
static Evt3Event ring[RING];
static Evt3Decoder dec;
static uint32_t head;

Evt3_Init(&dec);  head = 0;              /* at every stream start */

/* ... after EvtCam_StartStream(), in the read loop: */
uint32_t off, sl, n, head0;
for (off = 0; off < len; off += 512) {   /* slice, so the ring can never overrun */
    sl = (len - off < 512) ? len - off : 512;
    head0 = head;
    n = Evt3_Decode(&dec, buf + off, sl & ~1u, ring, RING - 1, &head);
    /* events are ring[(head0 + i) & (RING-1)] for i in 0..n-1: consume them now,
       before the next call can overwrite them */
    consume(ring, RING - 1, head0, n);
}
```

**Ring sizing.** One 16-bit word can produce up to 12 events (a `VECT_12`), so a
slice of `S` bytes can produce up to `S/2 * 12` events. The ring must hold at
least that many or a busy slice overwrites events before you read them:
`RING >= (S/2)*12` (512-byte slices need 3072, so 4096). Typical busy-scene
streams here are almost all single Y+X word pairs (about 0.2 events per byte),
but do not rely on it.

**Cost.** About 6 CPU cycles per input byte on the V5F at 400 MHz, on a busy
scene (about 14 MB/s, 2.6M events/s is roughly 20% of the core). The fast body
is built at `-O2` regardless of the project's optimisation level. It matches
`Evt3_DecodeRef` bit for bit; if you change either, re-run the check below.

**Read the stream with `EvtCam_StreamReadSafe()`, and know why.** The multi-packet
`EvtCam_StreamRead/ReadEx` submissions can return stale bytes from an earlier fill
of the buffer after a short packet in the middle of a read (a bug documented in
`evt3_camera.c`). Those bytes are valid-looking old EVT3 words, so downstream they
look like sensor behaviour: `TIME_LOW` stepping back or jumping by milliseconds,
`TIME_HIGH` going backwards, whole-period gaps, and event counts that disagree with
the sensor's own. Measured on hardware with 8-packet `ReadEx` reads: about 7% of the
packet boundaries inside a read were timestamp-discontinuous (0.0% between separate
reads), only 92.5% of the sensor's E014 event-count reports matched the decoded
count, and 0.33% of events were unaccounted for. With `ReadSafe` (or one packet per
read): 0 back-steps, 0 timestamp errors in 6M `TIME_LOW` words, 99.999% of counts
exact. **If your timestamps look non-monotonic, first check how you read the stream.**

## High event rates: the read loop must never pause (measured)

Measured on the IDS uEye XCP-E / IMX636 against a source of about 35 million events/s (100 MB/s
of EVT3, ERC off). All numbers below are from `HOST_SS_EVT3_DECODE`'s debug build; the switches
`TEST_READ_ONLY` / `TEST_DELAY_US` in its `main.c` reproduce them.

- **The read path itself sustains ~100 MB/s.** With nothing but `EvtCam_StreamReadSafe()` in the
  loop (8 packets per call): 99-102 MB/s, about 12,600 reads/s, **99% of the sensor's timeline
  delivered**, clean timestamps (0 back-steps in sampled buffers). A full 8 KB read takes about
  25 us (330 MB/s) when the camera has data waiting. The USB link stays in U0 throughout.
- **Any pause between reads longer than about 30-50 us collapses ingest.** Artificial pause after
  each 8 KB read: 25 us = 99.8 MB/s; 50 us = 6.6; 100 us = 3.8; 200 us = 1.5; 400 us = 0.7 MB/s
  (coverage 99% -> 85% -> 79% -> 65% -> 45%). After a pause, each following read takes
  milliseconds. It is a cliff, not a slope, and it is far more than the CPU time lost: it looks
  like the camera's output buffering (roughly 4 KB at this rate, inferred, not read from a
  datasheet) overflowing and then recovering slowly. Cause not confirmed; power states are ruled out.
- **So processing on the same core as the reads is limited to what fits between two reads.**
  Full pipeline (decode + accumulate + debug diagnostics) with the sensor's own rate limiter set:
  2 Mev/s = 99.6% coverage; 4 Mev/s = 98.8%; **8 Mev/s = 84%, and only 1.1 M events/s decoded;
  16 Mev/s = 49%, 0.4 M events/s decoded.** Offering the pipeline more than about 4-6 Mev/s makes
  it deliver LESS, not the same. (Debug build; the production build has more headroom, not measured.)
- **Consequences.**
  1. Set the sensor's event-rate controller (`gCamErcMaxEvents`, e.g. 4000 = 4 Mev/s) to what the
     consumer can actually process. The ERC drops events cleanly at the source; overflow drops them
     unpredictably and can starve the whole stream.
  2. To capture high-rate bursts at all, separate the two jobs: one context does nothing but service
     the endpoint into a large ring (the USB DMA writes straight into it), another decodes from the
     ring at its own pace, so the ring absorbs bursts. On this chip that means giving the reads to
     the other core; the ring must be in memory both can see. Not built yet.
  3. Even then, 100 MB/s of EVT3 cannot be decoded on one V5F (about 6-11 cycles/byte at 400 MHz
     is 35-65 MB/s at best), so a sustained 35 Mev/s stream needs the ERC (or a lighter consumer,
     e.g. counting events instead of decoding them).
- **Unexplained:** with the pipeline overloaded, the events that do get through are a sparse sample of
  the true stream, not the head of each burst as I first assumed; the stream's own E014 event
  counts also fail to reconcile in that state. Do not trust event counts from an overloaded pipeline.

**Timestamps.**
- `t` is a 24-bit microsecond time (wraps every 16.7 s; compare with signed 24-bit
  differences, e.g. `(int32_t)((a - b) << 8) >> 8`). It is exactly what the EVT3 spec
  and Prophesee's own decoder define: the last `TIME_HIGH` joined with `TIME_LOW`
  (`TIME_LOW` reset to 0 when `TIME_HIGH` changes, as in OpenEB). `TIME_HIGH` repeats
  every 16 us, so silences need no special handling. No accumulation, resync or
  reorder logic.
- On a **clean** stream it is monotonic: 0 back-steps, 0 one-period errors. Do not add
  a reorder buffer to compensate for back-steps a clean stream does not have.
- **Do not "repair" timestamps in the decoder.** I once built a step-accumulating
  timeline with ambiguity and resync rules to cope with back-steps and gaps that turned
  out to be stale bytes from the multi-packet read bug (above); it also misread real
  silences as backward steps, and was removed. If `Evt3Stats.backSteps` or `lagBand`
  is non-zero, suspect the transport first.
- **Quality measures** in `Evt3Stats`, all ~0 on a clean stream: `backSteps` /
  `backMaxUs`, `lagBand / tlWords` (timestamps 3.5-4.7 ms behind the newest seen), and
  `cntExact / cntNear / cntFar` (the sensor's `E014` count vs events decoded between
  markers). The last was exact (99.999%) when `E014` markers came every ~200 us, but is
  **not reliable** on a bursty scene where `E014` came only ~100 times a second and its
  count was consistently smaller than mine (e.g. 430 vs 8356) - cause not investigated.
- **Not yet verified:** `EvtCam_StreamReadSafe()` at high data rates. The clean runs so far
  were up to ~2M events/s (earlier, quiet) and ~250k events/s / 1 MB/s (bursty). The two
  earlier attempts to fix the multi-packet read collapsed throughput at high rates; the
  back-to-back single-packet approach may or may not sustain 20+ MB/s. Measure it.

**Stream markers (`0xE` words).** `E014` = `MASTER_IN_CD_EVENT_COUNT` and `E016` =
`MASTER_RATE_CONTROL_CD_EVENT_COUNT` (Prophesee OpenEB `evt3_event_types.h`): each is
followed by `F<lo12> F<mid12> 7<hi4>` carrying a 28-bit count of CD events (before /
after the rate controller; equal with ERC off). The decoder parses `E014` and checks it
against its own event count. `E0FF` is very frequent (about one per timestamp group)
and undocumented; it is counted and skipped.

**Checking a change.** Decode a real buffer and a synthetic one with both
`Evt3_DecodeRef` and `Evt3_Decode` from a fresh state, then compare the
returned ring contents, the final `Evt3Decoder` struct (`memcmp`) and the head.
`example/HOST_SS_EVT3_DECODE/V5F/User/main.c` (`RunBench`, `SynthFixture`) does exactly
this on each stream start and prints `[BENCH] ... matches ref`; copy it.

## Reading on the second core (V3F reads, V5F decodes) - measured

`example/HOST_SS_EVT3_DECODE` splits the work across the two cores so that decode and display can never
pause the USB reads (the cause of the collapse in the section above):

```
camera --USB3--> [V3F: EvtCam_StreamIn, nothing else] --> 256 x 1 KB slot ring --> [V5F: decode, accumulate, display, UART]
```

- **V3F** owns the driver (`EvtCam_Init/Enumerate/InitSequence/StartStream/StreamIn/StopStream`). It reads one
  1 KB packet straight into the next ring slot, publishes it, and reads again. When V5F falls behind and the
  ring is full it drops that packet (counted) and keeps reading: it never stalls.
- **V5F** consumes slots, and sends commands (start, stop, biases, rate limit) through a control block.
- The ring and control block live in the chip's inter-core shared RAM (`0x200C0000-0x20180000`, zero wait
  states for both cores) at `0x2013F000`; the V3F linker script stops V3F's own RAM there. Definitions:
  `example/HOST_SS_EVT3_DECODE/Common/Common/shared_ring.h` (each field has one writer; single producer / single
  consumer, so no locks, only a `fence` before publishing an index).
- V3F must not use the UART, so its driver messages go through `EvtCam_SetLogHook()` into a text ring that
  V5F prints.

Measured with the camera on a busy scene (about 35 Mev/s, 100 MB/s if it could all be read):

| | single core (read + process in one loop) | V3F reader |
|---|---|---|
| USB read rate, no ERC | collapses to 0.5-1 MB/s once processing is added | **115-119 MB/s**, 113k reads/s, 0 timeouts |
| gap between reads | tens to hundreds of us (processing) | **210 ns** average |
| ERC 8 Mev/s, decoded | 1.06 Mev/s (84% sensor-time coverage) | 3.6 Mev/s, the rest dropped by V5F and counted |
| ERC 16 Mev/s or no ERC, decoded | 0.42 Mev/s (49% coverage) | 3.3-3.6 Mev/s, the rest dropped and counted |
| ERC 4 Mev/s | stable | stable: 0 drops, ring peak 68/255 |
| ERC 2 Mev/s | stable | stable: 0 drops, ring peak 22/255 |

So the consumer (decode + accumulate + frame display on V5F) is the limit at roughly 3.5-4 Mev/s (about
14 MB/s), the same figure as before, but overload is now a counted, controlled drop of whole packets rather than
the camera's output collapsing. To capture everything you still need the ERC (`r 4000` here) or a lighter
consumer; a sustained 35 Mev/s is beyond one V5F either way.

Things learned building it (each cost a debugging round):

- **V3F has no `mcycle`/`cycle` CSR**: reading it is an illegal-instruction fault (`mcause=2`, `mtval` = the
  `csrr` opcode). The HardFault handler resets the chip, which looks like a random reboot. Use `SysTick0->CNT`
  for timing on V3F, and note `Delay_Us/Delay_Ms` reprogram and stop that same counter.
- **V3F's linker stack is 2 KB**: the driver's `vsnprintf` log hook overflowed it. The project uses 8 KB.
- **Reading the shared SRAM a halfword at a time is slow for V5F** (the decoder took ~40 cycles/byte from it
  against ~13 from local RAM). Copy each slot into V5F's own RAM with 32-bit loads first (about 1 cycle/byte)
  and release the slot straight after the copy.
- V3F's HardFault handler writes `mcause/mepc/mtval` to `SR_CRASH` (`0x2013FFC0`, not cleared at boot) and V5F
  prints them after the reset, so a V3F crash is visible even though V3F has no UART.
- The ERC command `r` is applied when the stream starts (`ercMax` in the control block is copied into
  `gCamErcMaxEvents` by V3F before `EvtCam_InitSequence()`).

### Faster consumer: fused decode + accumulate (`Acc_DecodeConsume`)

With the reader on V3F the limit is V5F's decode + accumulate. `Acc_DecodeConsume(&dec, buf, len)` does both in
one pass over the raw words (`evt3_accum_fused_impl.h`): events go straight into the frame buffer with no event
ring, the timestamp work (frame-close check, lateness, which buffer) is done once per timestamp group instead of
per event, the row offset once per ADDR_Y, and the word types are dispatched with a chain of direct branches
instead of a `switch` (on a busy scene about 70% of words change type from the previous one, and this core's
indirect jump mispredicts almost every time). The frames, accumulator statistics and decoder timeline state are
identical to `Evt3_Decode()` + `Acc_Consume()` (the example's `[BENCH]` checks it on live and synthetic data with
three window/slack settings). It does not keep the decoder's diagnostics (timestamp-quality counters, the E014
count check); use the two-step path for those.

Measured (FRAME build, busy scene, reader on V3F, share of packets the ring had to drop):

| rate limit | two-step | fused |
|---|---|---|
| none | 87% | 81% (111M events consumed vs 59M in the same run length) |
| 6000 (about 6 Mev/s) | 23% | **0%** |
| 8000 | 39% | 12% |
| 10000 | not measured | 26% |

The stable range went from about 4 to 6-7 Mev/s (about 21 MB/s, ~16 cycles/byte, ~45 cycles/event, V5F at
87% decode + 7% slot copy). Still per-event bound: a single-issue core running ~35 instructions per event.

## Event-frame accumulator (`evt3_accum.h`)

Bins decoded events into fixed time windows and hands each finished window to
your callback as an image. Each pixel is a signed `int8` count (+1 per ON event,
-1 per OFF event, saturating at +-127) at 1/4 resolution (`ACC_SHIFT 2`:
320x180 for the 1280x720 sensor). Full resolution does not fit in the V5F's
256 KB DTCM; change `ACC_SHIFT` to trade resolution for RAM (it is 2 x 57.6 KB
at the default).

| Function / type | Purpose |
|---|---|
| `Acc_Init(windowUs, slackUs, onFrame)` | Reset and configure. Call at every stream start (it clears both frame buffers, ~115 KB). |
| `Acc_Consume(ring, mask, head0, n)` | Consume `n` events from the decoder's ring starting at ring index `head0` (exactly the `head0` / return value pair from `Evt3_Decode`). |
| `AccFrame` | Passed to the callback: `px` (row-major `ACC_H` x `ACC_W` `int8`), `startT` (24-bit sensor us), `events`, `activePx` (non-zero pixels). |
| `gAcc` (`AccStats`) | Monotonic counters (frames, skipped windows, events, late events, summed active pixels) plus `lateMaxUs` / `lagMaxUs`, which you can reset for a per-interval maximum. |

```c
#include "evt3_decode.h"
#include "evt3_accum.h"

static void OnFrame(const AccFrame *f)
{
    /* f->px is valid ONLY inside this call: use it or copy it now */
}

Acc_Init(33333, 2500, OnFrame);          /* ~30 fps windows, 2.5 ms reorder slack */

/* in the read loop, right after each Evt3_Decode slice (see the decoder usage above): */
head0 = head;
n = Evt3_Decode(&dec, buf + off, sl & ~1u, ring, RING - 1, &head);
Acc_Consume(ring, RING - 1, head0, n);   /* may call OnFrame */
```

**How windows work.**
- Frame boundaries use the signed 24-bit distance from the frame start, so the
  16.7 s timestamp wrap needs no special handling.
- Two frame buffers ping-pong: frame A is current, B receives events that fall
  in the slack region after A's end. A is closed (and `onFrame` called) only when
  an event arrives at least `window + slack` past its start, so events that are
  slightly out of order still land in the right frame. On a clean stream (read
  with `EvtCam_StreamReadSafe`, see the decoder section) the timestamps are
  monotonic and `gAcc.lagMaxUs` reads 0, so the slack is only a safety margin;
  it was set to 2500 us while corrupted reads made events look up to 1.3-3 ms
  out of order. `lagMaxUs` reports what your stream actually needs.
- Events older than the open frame (later than the slack allows) are dropped and
  counted in `gAcc.late`, with `lateMaxUs` giving how late.
- **Frames only close when events arrive.** In a silent scene no frame is
  emitted, and long silences are skipped in O(1) (`framesSkipped`) rather than
  producing empty frames. A display therefore needs its own idle timer (see
  `example/HOST_SS_EVT3_DECODE/V5F/User/frame_view.c`, `View_Tick`).
- The callback runs synchronously inside `Acc_Consume`, on the caller's
  context: keep it short, or hand the frame off. There is one accumulator
  instance (module-level state).

**Cost.** About 32 CPU cycles per event on the V5F at 400 MHz (measured; the
hot loop is roughly 38 instructions), plus a per-frame-close cost for clearing
57.6 KB (not measured separately; on the order of tens of thousands of cycles,
estimated from the size). At a 33 ms window the per-frame part is small next to
tens of thousands of events; at a very short window it would dominate. The active-pixel count is maintained per event
(a pixel going 0 -> non-zero or back), so no per-frame scan is needed.

**Structure note.** The per-event loop is deliberately call-free: it runs until
an event needs a frame closed, returns its index, and the caller advances the
frames (slow path, may call `onFrame`) and re-enters. An earlier single-function
version with the close call inside the loop spilled its state to the stack and
was 26% slower (43 vs 32 cycles/event), at any optimisation level. The old
version is kept as `Acc_ConsumeV0` (and the new one is also built as
`Acc_ConsumeV1_Os` / `Acc_ConsumeV1_O2`) together with `Acc_Checksum()`, so the
equivalence of two implementations can be checked: run each from `Acc_Init` on
the same events and compare checksums (see `RunAccBench` in
`example/HOST_SS_EVT3_DECODE/V5F/User/main.c`, which also exercises frame closes and
the late-event path by using zero slack and a tiny window).

**Worked application.** `example/HOST_SS_EVT3_DECODE/V5F/User/` is a complete example:
`main.c` (stream loop, UART commands, `APP_MODE` debug/frame build switch) and
`frame_view.c` (a live 80x20 ASCII view of the accumulated frames at 15 fps
over an interrupt-driven UART queue).

## Wiring a new project (MounRiver Studio / Eclipse CDT `.cproject`)

1. Add a linked resource in the consuming project pointing at this folder
   (e.g. named `EvtCamDriver`). The example's link is relative
   (`PARENT-3-PROJECT_LOC`) and only works from inside this repository. If the
   project is on another drive, put an absolute path in `.project`:
   `<location>D:/path/to/evt3_camera_driver</location>`.
2. Add `.../EvtCamDriver/inc` to the C (and C++, if the project has one) compiler
   include-path list, in **every** build configuration (Release/Debug).
3. **Exclude `EvtCamDriver/example` from the build** (the `excluding` list of the
   `sourceEntries` entry in `.cproject`). The wildcard there picks up every `.c`
   file below the linked folder, and `example/` is a complete second project:
   without this the link fails with `multiple definition of ...` errors.
   Afterwards check that `obj/EvtCamDriver/src/*.o` exists and
   `obj/EvtCamDriver/example` does not.
4. Choose the core(s).
   - **Everything on one core:** no linker script changes, no extra libraries.
   - **V3F reads, V5F decodes** (as in `example/`): also exclude
     `src/evt3_decode.c` and `src/evt3_accum.c` from V3F, and `src/usbss_host.c`,
     `src/usb_enum.c` and `src/evt3_camera.c` from V5F. End V3F's RAM where the
     shared ring starts, and raise its stack; copy both from the example's
     `V3F/Ld/Link_v3f.ld`.
5. **If V5F prints, define `DEBUG=1` for the whole V5F project.** The MounRiver
   template's `debug.h` sends V5F's `printf` to USART8 (PB4), but the WCH-LinkE
   serial port is on USART1 (PA9), so nothing appears. A `#define` in `main.c` is
   not enough: `debug.c` is compiled separately.
6. **After flashing or resetting the MCU, power-cycle the camera.** The USB3 link
   does not come back from an MCU reset alone. If the probe powers the board:
   `wlink set-power disable5v --chip CH32H41X`, then the same with `enable5v`.
7. **Command-line builds:** use the
   [ch32h417 tool](https://github.com/Y2Kmeltdown/ch32h417-skill), which needs no
   makefiles. List the driver files for each core in a `ch32.json`, as in
   [the example's](example/HOST_SS_EVT3_DECODE/ch32.json). Do not commit the
   makefiles MounRiver Studio writes to `obj/`: they contain absolute paths.
8. `evt3_decode.c` uses `__builtin_popcount`/`__builtin_ctz`, which compile to
   single instructions when the target has Zbb (the V5F build flags include
   `_zbb`) and to slower library code otherwise; it is correct either way. It
   also uses `#pragma GCC optimize("O2")`, so it is fast even in an `-Os`
   project. The `[BENCH]` numbers in this README were measured on the V5F.

## Minimal usage

```c
#include "evt3_camera.h"

EvtCam_Init();                      /* once, at startup */
gCamBiasDiffOn = 90; gCamBiasDiff = 77; gCamBiasDiffOff = 90; gCamBiasRefr = 20;
gCamErcMaxEvents = 10000;           /* app-chosen: driver has NO defaults (start at 0) */

/* ... wait for gDeviceConnectstatus == USB_INT_CONNECT
       && gDeviceUsbType == USB_U30_SPEED ... */

EvtCam_Enumerate();                 /* once per physical connect */

EvtCam_InitSequence();              /* every time, before starting */
EvtCam_StartStream();

uint8_t buf[8192];
uint32_t len = 0, gotPkts = 0;
/* spin budget is a TOTAL per call (split per packet) and must scale with
   packets: 2,000,000 * packets / 32. A tiny value (e.g. 5000) abandons reads
   mid-burst and the stream wedges into a permanent timeout storm. */
EvtCam_StreamReadSafe(buf, 8, &len, &gotPkts, 2000000UL * 8 / 32);   /* poll in a loop */

EvtCam_StopStream();
/* to start again: EvtCam_InitSequence() then EvtCam_StartStream() again -
   re-enumeration is NOT needed and NOT safe (SetAddress only works once
   per physical connection) */
```

**Why re-run `EvtCam_InitSequence()` every time, not just once**: it's the
only thing that resets the sensor's free-running EVT3 timestamp counter back
near zero. Downstream EVT3 decoders assume a stream's first `TIME_HIGH` is
close to zero and only accept later jumps within a bounded delta - skip the
re-init and a decoder can't establish a baseline, producing a long dead zone
followed by a huge jump instead of a clean stream.

## Hazards (read before changing anything below the API layer)

- **Never call `USBHS_Host_Init()` or `GPIO_Remap_SWJ_Disable()` alongside
  this driver.** On boards where SWD shares pins with USB2 D+/D- (e.g.
  PB8/PB9 on the CH32H417), either of those locks out the debug probe. This
  driver deliberately never touches the USB2 HS host.
- **`EvtCam_StreamReadEx()`'s `burst` parameter is hard-clamped to 1
  internally.** Any SS burst > 1 in the hardware's `UH_RX_CTRL` bits 28:24
  deterministically hard-resets the whole chip on the verified hardware -
  this is a confirmed erratum, not a conservative default. Do not "fix" it
  back to a real burst value.
- `evt3_camera.c`'s diagnostic tracking of "which stage did the last start
  attempt fail at" is deliberately **not** part of this driver -
  `EvtCam_InitSequence()`/`EvtCam_StartStream()` already return a status
  code directly; a consumer wanting a sticky "last error" needs to track
  that itself around its own call sites (the `example/` application does
  this in its V3F `StartAndStream()`).
