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
src/
  usbss_host.c
  usb_enum.c
  evt3_camera.c
```

`usbss_host`/`usb_enum` are generic CH32H417 USB3 host plumbing with no camera
awareness at all - `evt3_camera` is the actual Prophesee protocol layer built
on top of them (register read/write over the command channel, the ~784-row
sensor init sequence, EVT3 stream reads, bias/ERC tuning).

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

## Wiring a new project (MounRiver Studio / Eclipse CDT `.cproject`)

1. Add a linked resource in the consuming project pointing at this folder
   (e.g. named `EvtCamDriver`).
2. Add `.../EvtCamDriver/inc` to the C (and C++, if the project has one) compiler
   include-path list, in **every** build configuration (Release/Debug).
3. That's it - the project's existing whole-workspace `sourceEntries` wildcard
   picks up `EvtCamDriver/src/*.c` automatically once the linked resource
   exists. Verify by checking for `obj/EvtCamDriver/src/*.o` after a build.
4. No linker script changes, no extra library links needed.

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
