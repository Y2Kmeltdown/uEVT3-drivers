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
| `EvtCam_StreamRead()` / `EvtCam_StreamReadEx()` | Bounded multi-packet bulk-IN read of the EVT3 stream on EP 0x81. |
| `EvtCam_StreamResync()` | Recover a wedged stream (endpoint halt clear + sequence reset). |
| `EvtCam_WriteReg()` / `EvtCam_ReadReg()` | Raw register access over the command channel. |
| `EvtCam_InfoCmd()` | Raw info command + reply drain. |
| `EvtCam_SetBiasesLive()` | Update sensor biases without a restart (the sensor genuinely supports this live). |
| `gDeviceConnectstatus` / `gDeviceUsbType` | Link-state signal (from `usb_enum.h`) - poll these for connect/disconnect and SuperSpeed-vs-fallback. |
| `gCamBiasDiffOn/Diff/DiffOff/Refr`, `gCamErcMaxEvents` | Bias/ERC tunables. **The driver sets no defaults (they start at 0) - the application must set them before `EvtCam_InitSequence()`**; change them later and re-run `EvtCam_InitSequence()` to apply (biases can also be changed live via `EvtCam_SetBiasesLive()`). |

### EVT3 decoder API (`evt3_decode.h`)

| Function / type | Purpose |
|---|---|
| `Evt3Decoder` | All decoder state (current y, x base + polarity for vector words, the running timeline, counters). One per stream. |
| `Evt3_Init(&dec)` | Zero the state. Call at every stream start (the sensor timeline restarts with `EvtCam_InitSequence()`). |
| `Evt3_Decode(&dec, buf, len, ring, mask, &head)` | Decode `len` bytes (even, word-aligned). Writes each event to `ring[(head++) & mask]` and returns how many were produced. State persists across calls, so feed it in any word-aligned chunks. |
| `Evt3Event` | `{ uint32_t t; x (16 bit); yp (16 bit) }`. `t` is 24-bit sensor microseconds; `yp` has y in bits 10:0 and polarity in bit 15 (1 = ON). `.xy` reads/writes x and yp as one 32-bit word. |
| `Evt3Stats` (`dec.st`) | Monotonic counters: events, ON events, out-of-range drops, stream markers, timeline back-steps, resyncs, wraps. Diff two snapshots for rates. `backMaxUs` is a running max you may reset per interval. |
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

**Timestamps: read this before using `t`.**
- `t` is a running 24-bit microsecond timeline (wraps every 16.7 s; compare
  with signed 24-bit differences, e.g. `(int32_t)((a - b) << 8) >> 8`).
- It is **not monotonic**. Every ~4 ms the stream steps back, mostly by
  0.25-0.65 ms with a tail out to ~3 ms. A consumer that windows by time needs
  **a few ms of reorder allowance** (the accumulator example uses 2.5 ms and
  measured a needed lag of 1.3-1.8 ms on a busy scene, occasionally more);
  do not assume events arrive in time order.
- It is built from the steps between `TIME_LOW` words, *not* from
  `(TIME_HIGH<<12)|TIME_LOW`: this camera's `TIME_HIGH` repeats constantly and
  increments up to ~0.5 ms before `TIME_LOW` wraps, which would put events in
  the wrong 4096 us slot at every boundary. `TIME_HIGH` only syncs and resyncs
  the timeline (`EVT3_RESYNC_*` in the header). A step is only known modulo
  4096 us, so mid-size ones (`EVT3_AMBIG_*`, 512-3584 us) are decided by which
  reading lies nearer the `TIME_HIGH`-derived time.
- The stream can also contain **gaps of whole 4096 us periods** (`TIME_HIGH`
  jumps by N while `TIME_LOW` carries on; seen at stream start, and once
  measured as 12 periods = ~49 ms). Only `TIME_HIGH` shows them; the decoder
  resyncs immediately.
- **Known limitation, not fixed:** around period boundaries the timeline can
  end up one 4096 us period ahead of or behind `TIME_HIGH` and stay wrong until
  the persistence rule resyncs it (12 consecutive `TIME_HIGH` words). Measured:
  roughly 10-15 resyncs per second and, in the worst seconds on a busy scene,
  of the order of 0-1% of events in the wrong 4 ms slot. Windows much shorter
  than ~4 ms will see it; 33 ms windows mostly hide it. `Evt3Stats.resyncs`,
  `.hDiff` (TIME_HIGH vs timeline) and `.ambig` measure it. I did not find the
  boundary-case cause.

**Stream markers (`0xE` words).** `E0FF` is a per-timestamp-group marker (very
frequent); `E014`+`E016` is a 5-word record pair (each followed by an `Fxxx
F000 7000` payload) at which the timeline steps back. The decoder counts them
and skips the payload; what the payload means is unknown.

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
  an event arrives at least `window + slack` past its start. That is what makes
  the decoder's out-of-order timestamps (see above) land in the right frame:
  choose `slackUs` at least as large as the reorder you see (`gAcc.lagMaxUs`
  reports it; 2500 us covered this camera's typical 1.3-1.8 ms).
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
/* spin budget is a TOTAL per call and must scale with packets:
   2,000,000 * packets / 32. A tiny value (e.g. 5000) abandons reads mid-burst
   and the stream wedges into a permanent timeout storm. */
EvtCam_StreamReadEx(buf, 8, 1, &len, &gotPkts, 2000000UL * 8 / 32);   /* poll in a loop */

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
