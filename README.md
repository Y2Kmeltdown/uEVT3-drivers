# evt3_camera_driver

CH32H417 USB3 SuperSpeed host driver for a Prophesee IMX636/IMX646-based event
camera (specifically verified against an IDS uEye XCP-E/XLS-E), extracted from
the `HOST_SS_ACCESS_SECTOR` project so it can be reused with minimal config in
other projects that just need "drive this camera over USB3" without pulling in
SD recording, Ethernet, an IPC mailbox, or anything else that project also
happens to do.

## What's in here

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
`HOST_SS_EVT3_DECODE/V5F/User/main.c` (`RunBench`, `SynthFixture`) does exactly
this on each stream start and prints `[BENCH] ... matches ref`; copy it.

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
  `HOST_SS_EVT3_DECODE/V5F/User/frame_view.c`, `View_Tick`).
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
`HOST_SS_EVT3_DECODE/V5F/User/main.c`, which also exercises frame closes and
the late-event path by using zero slack and a tiny window).

**Worked application.** `HOST_SS_EVT3_DECODE/V5F/User/` is a complete example:
`main.c` (stream loop, UART commands, `APP_MODE` debug/frame build switch) and
`frame_view.c` (a live 80x20 ASCII view of the accumulated frames at 15 fps
over an interrupt-driven UART queue).

## Wiring a new project (MounRiver Studio / Eclipse CDT `.cproject`)

1. Add a linked resource in the consuming project pointing at this folder
   (e.g. named `EvtCamDriver`).
2. Add `.../EvtCamDriver/inc` to the C (and C++, if the project has one) compiler
   include-path list, in **every** build configuration (Release/Debug).
3. That's it - the project's existing whole-workspace `sourceEntries` wildcard
   picks up `EvtCamDriver/src/*.c` automatically once the linked resource
   exists. Verify by checking for `obj/EvtCamDriver/src/*.o` after a build.
4. No linker script changes, no extra library links needed.
5. **Command-line builds** (the `mounriver` skill / `make` in `obj/`) use the
   IDE-generated `obj/EvtCamDriver/src/subdir.mk`, which lists each linked
   source with its own explicit rule. The IDE regenerates it when you build in
   MounRiver Studio; if you add a source file to this package and build only
   from the command line, clone an existing `EvtCamDriver/src/<file>.o:` rule
   (two lines) and add the file to the `C_SRCS`/`C_DEPS`/`OBJS` lists there, or
   open the project in the IDE once. Symptom of forgetting:
   `No rule to make target 'EvtCamDriver/src/<file>.o'`.
6. `evt3_decode.c` uses `__builtin_popcount`/`__builtin_ctz`, which compile to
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
  that itself around its own call sites (see `HOST_SS_ACCESS_SECTOR`'s
  `Camera_Main()` for a worked example).
