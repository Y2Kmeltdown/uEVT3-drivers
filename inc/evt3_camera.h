/********************************** (C) COPYRIGHT *******************************
 * File Name          : evt3_camera.h
 * Description        : IDS uEye XCP-E (Prophesee IMX636 protocol) event camera
 *                      host driver on the CH32H417 USB3 SuperSpeed controller.
 *
 * Protocol reference: neuromorphic-drivers (Rust),
 *   drivers/src/devices/prophesee_evk4.rs
 *
 * USB layout:
 *   EP0        control      - standard/vendor requests (sensor type 0x72)
 *   0x02 OUT   bulk         - command channel (register writes/reads)
 *   0x82 IN    bulk         - command channel replies
 *   0x81 IN    bulk         - EVT3 event stream
 *
 * NOTE: this driver deliberately never touches the USB2 HS host and never
 * disables SWD (GPIO_Remap_SWJ_Disable): on boards where SWD shares pins
 * with USB2 D+/D- (e.g. PB8/PB9 on the CH32H417), either of those would
 * lock out the debug probe. The camera is SuperSpeed-only, USB2 is not
 * needed.
 *
 * Extracted from an earlier all-in-one firmware (not part of this repo).
 * See example/ for a worked application that drives this API (dual-core:
 * V3F reads the stream, V5F decodes it).
 *******************************************************************************/

#ifndef __EVT3_CAMERA_H
#define __EVT3_CAMERA_H

#include "ch32h417.h"
#include "usbss_host.h"
#include "usb_enum.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Devices EvtCam_Enumerate() accepts (table in evt3_camera.c). All are cameras that speak the Prophesee
 * EVK4 protocol (the one this driver was ported from: the neuromorphic-drivers `prophesee_evk4` device
 * lists these same IDs). ONLY the IDS uEye XCP-E has been run on hardware with this driver; the others are
 * accepted on the strength of that shared protocol and are untested here. A different sensor generation or
 * a USB3 Vision/GenICam camera will not work: this is the vendor protocol, not U3V. */
#define CAM_VID             0x1409  /* IDS Imaging Development Systems (verified on hardware) */
#define CAM_PID             0x8E00  /* uEye XCP-E / XLS-E                                     */
#define CAM_DEV_ADDR        0x08    /* address we assign                */

#define CAM_EP_STREAM       0x01    /* 0x81 IN  - EVT3 event stream    */
#define CAM_EP_CMD          0x02    /* 0x02 OUT / 0x82 IN - commands   */

#define CAM_MAX_PACK        1024    /* SS bulk max packet size          */

#define CAM_SENSOR_IMX636   0x31
#define CAM_SENSOR_IMX646   0x35

/* ---- Data-rate-at-the-source configuration ----------------------------
 * Two independent levers, both transcribed from prophesee_evk4.rs. */

/* Event Rate Controller (ERC): a hard, sensor-side ceiling on events per
 * reference period - protects the host pipeline from motion bursts
 * regardless of bias tuning. ErcReferencePeriod is a 10-bit field (max
 * 1023 us); ErcTdTargetEventRate is a 22-bit field (max ~4.19M events/
 * period). The driver provides NO default limit - the application sets
 * gCamErcMaxEvents (below); 0 = ERC off (no rate limit,
 * chosen at runtime). The earlier firmware this came from used 10000 (~10M ev/s at a
 * 1000 us reference), tuned to its own pipeline. */
#define CAM_ERC_REFERENCE_US     1000     /* ErcReferencePeriod duration, max 1023 */

/* Sensor bias tuning: raises the bar for a pixel to fire at all (fewer
 * events generated, not just fewer forwarded) or lengthens each pixel's
 * post-fire dead time (caps a single hot pixel's own max rate). The driver
 * provides NO default values - the application sets gCamBias* (below);
 * vendor default_configuration is on=90 diff=77 off=90 refr=20 (0x5A/0x4D/
 * 0x5A/0x14). DiffOn/DiffOff/Diff are the
 * contrast-threshold biases (higher = less sensitive, fewer events in
 * busy/high-contrast scenes); Refr is the refractory-period bias (higher
 * = longer pixel dead time after firing). All are raw idac byte values
 * (0-255) written into the low byte of a 0x11A1xx00-style composite
 * register - see camTabBiases in evt3_camera.c for the exact composite
 * values and the other, less rate-relevant biases (Pr/Fo/Hpf/Inv/
 * Reqpuy/Reqpux/Sendreqpdy/Unknown1/Unknown2), which are left at their
 * verified defaults. */

/* Driver-local status codes (kept clear of the USB_INT_* range 0x13-0x20). */
#define CAM_ERR_TIMEOUT     0x30    /* bounded poll spun out, no data   */
#define CAM_ERR_BAD_REPLY   0x31    /* short/mismatched reg-read reply  */

/* One-time bring-up: USBSS_PLL_Init + RCC/NVIC + USBSSH_Init. Call once
 * at startup, before EvtCam_Enumerate(). */
uint8_t EvtCam_Init(void);

/* Send the driver's progress/error messages to `hook` (one formatted line, NUL-terminated,
 * usually ending in 
) instead of printf(). For a core that must not touch the UART.
 * Pass NULL to go back to printf. */
void EvtCam_SetLogHook(void (*hook)(const char *msg));

/* Run one enumeration + identity pass. Returns USB_INT_SUCCESS when the
 * camera was found, configured and identified. Call once per physical
 * connect (a real SetAddress can only be issued once per connection -
 * re-running this on an already-addressed device fails). */
uint8_t EvtCam_Enumerate(void);

/* Register write/read over the EP 0x02 / 0x82 command channel.
 * Return USB_INT_SUCCESS or a USB_INT_x / CAM_ERR_x status. */
uint8_t EvtCam_WriteReg(uint32_t addr, uint32_t val);
uint8_t EvtCam_ReadReg(uint32_t addr, uint32_t *val);

/* Send a raw 8/12-byte info command and drain its reply. */
uint8_t EvtCam_InfoCmd(const uint8_t *bytes, uint32_t len);

/* Bounded single-packet bulk-IN on EP 0x81 (event stream). Unlike
 * U30HOST_Issue_Bulk this does not wait forever: after spinLimit poll
 * iterations without data it gives up and returns CAM_ERR_TIMEOUT. */
uint8_t EvtCam_StreamIn(uint8_t *buf, uint32_t *len, uint32_t spinLimit);

/* Bounded multi-packet bulk-IN on EP 0x81: requests up to `packets`
 * 1024-byte packets in one submission. *len returns the byte count
 * (a short packet makes *len < packets*1024), CAM_ERR_TIMEOUT when
 * nothing arrived within spinLimit. Each packet's actual length is
 * sampled and summed as it ACKs (not assumed full-1024 for all but the
 * last) - a short packet anywhere in the submission, including the
 * middle, ends the read there and the rest of the requested burst is
 * abandoned (quiesced), so the returned bytes are always exactly what
 * was received, contiguously, with no stale leftover buffer bytes
 * folded in. */
uint8_t EvtCam_StreamRead(uint8_t *buf, uint8_t packets, uint32_t *len, uint32_t spinLimit);

/* Bounded multi-packet bulk-IN. `burst` is accepted for API/documentation
 * purposes but is hard-clamped to 1 internally: any SS burst > 1 in
 * UH_RX_CTRL bits 28:24 deterministically hard-resets the whole chip on
 * this hardware (hardware-verified erratum, independent of packets or
 * the burst value - do NOT "fix" this back to a real burst value).
 * gotPkts (may be NULL) returns packets actually ACKed (0 on timeout).
 * Same quiesce semantics as EvtCam_StreamRead. */
uint8_t EvtCam_StreamReadEx(uint8_t *buf, uint8_t packets, uint8_t burst,
                            uint32_t *len, uint32_t *gotPkts, uint32_t spinLimit);

/* RECOMMENDED stream read. Up to maxPackets packets as back-to-back single-packet
 * transfers into consecutive buffer positions; *len is exactly the bytes received,
 * contiguous, with no stale data. Prefer this to EvtCam_StreamRead/ReadEx, whose
 * multi-packet submissions can return stale bytes from an earlier fill after a
 * short packet in the middle (a documented known bug that shows up as bogus
 * timestamp jumps and lost/duplicated events downstream). A short packet ends the
 * read early. spinLimit is the TOTAL budget (about 2,000,000 * maxPackets / 32),
 * split evenly per packet. Returns USB_INT_SUCCESS if at least one packet arrived
 * (partial data included), else the failing status such as CAM_ERR_TIMEOUT.
 * gotPkts (may be NULL) = packets received. */
uint8_t EvtCam_StreamReadSafe(uint8_t *buf, uint8_t maxPackets, uint32_t *len,
                              uint32_t *gotPkts, uint32_t spinLimit);

/* Endpoint resync for a wedged stream: quiesce the RX engine, then
 * CLEAR_FEATURE(ENDPOINT_HALT) on EP 0x81 (resets USB3 bulk sequence
 * numbers on both sides; the driver's own seq counter is reset to 0 too). */
uint8_t EvtCam_StreamResync(void);

/* Full camera init: handshake, biases, stop/destroy/init, ADC + sensors,
 * filters, ERC LUTs, stream drain, configuration. USB_INT_SUCCESS on ok.
 * Re-run this every time before EvtCam_StartStream(), not just once - it's
 * the only thing that resets the sensor's free-running EVT3 timestamp
 * counter back near zero, which downstream EVT3 decoders assume for a
 * stream's first TIME_HIGH. Safe to re-run: pure bulk command/response
 * traffic to an already-addressed, already-configured device, unlike
 * EvtCam_Enumerate() (SetAddress etc.), which really can only run once
 * per physical connection. */
uint8_t EvtCam_InitSequence(void);

/* Start the event stream (the 5 "start" registers, in order). */
uint8_t EvtCam_StartStream(void);

/* Best-effort shutdown (Rust Drop): all errors ignored. */
void    EvtCam_StopStream(void);

/* Bias and ERC rate-limit settings. The driver ships NO defaults: these start
 * at 0 and the application MUST set them before EvtCam_InitSequence().
 * camTabBiases/camTabErcPre (evt3_camera.c) refresh their tunable rows from
 * these right before each EvtCam_InitSequence() run, so a value changed here
 * is what a fresh init writes. */
extern volatile uint8_t  gCamBiasDiffOn;
extern volatile uint8_t  gCamBiasDiff;
extern volatile uint8_t  gCamBiasDiffOff;
extern volatile uint8_t  gCamBiasRefr;
extern volatile uint32_t gCamErcMaxEvents;

/* Write new bias values directly to the sensor right now, the same
 * mechanism the reference driver (neuromorphic-drivers) uses to update
 * biases without a restart - unlike the rate limiter, the sensor
 * genuinely supports this live. Also updates gCamBiasDiffOn/Diff/
 * DiffOff/Refr above so a later restart keeps the change. Returns
 * USB_INT_SUCCESS, or whatever EvtCam_WriteReg() itself returned (e.g. a
 * timeout if the camera isn't actually enumerated). */
uint8_t EvtCam_SetBiasesLive(uint8_t diffOn, uint8_t diff, uint8_t diffOff, uint8_t refr);

/* NOTE: the application (the earlier firmware did) tracks "which stage
 * did the last start attempt fail at" (Camera_GetLastStartStage/Err) as
 * its OWN bookkeeping around its calls to EvtCam_InitSequence()/
 * EvtCam_StartStream() - it's not something this driver tracks
 * internally (both functions already return a status code - USB_INT_ or
 * CAM_ERR_ - directly). A consumer wanting that kind of diagnostic should
 * track it the same way, around its own call sites - see Camera_Main's
 * gCamStartReq handling block (ch32h417_camera.c) for the pattern. */

#ifdef __cplusplus
}
#endif

#endif
