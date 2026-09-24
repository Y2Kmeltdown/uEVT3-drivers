/********************************** (C) COPYRIGHT *******************************
 * File Name          : main.c
 * Description        : CH32H417 EVT3 decode foundation - V3F: the USB reader.
 *
 *                      V3F owns the camera and does nothing else: it enumerates,
 *                      initialises and starts the sensor when V5F asks (shared_ring.h
 *                      control block), then reads the bulk endpoint back to back, one
 *                      1 KB packet per ring slot, with no processing between reads. The
 *                      camera collapses if reads pause for more than ~30-50 us at high
 *                      event rates (driver README, "High event rates"); on the single-core
 *                      build the decode and accumulate work caused exactly that pause.
 *                      V5F decodes from the ring, owns USART1 and takes the UART commands.
 *
 *                      V3F never touches USART1 (both cores driving it broke V5F's output
 *                      in an earlier project): the driver's messages go to a text ring
 *                      in shared memory through EvtCam_SetLogHook(), and V5F prints them.
 *
 *                      Boot: the stock wake handshake (NVIC_WakeUp_V5F, then STOP until V5F
 *                      releases HSEM_ID0). V5F initialises the shared control block BEFORE
 *                      it releases the semaphore, so V3F may use it as soon as it wakes.
 *******************************************************************************/

#include <stdint.h>
#include "ch32h417.h"
#include "debug.h"
#include "evt3_camera.h"
#include "shared_ring.h"

/* Per-packet spin budget for one bulk-IN, and how many consecutive timeouts before one
 * endpoint resync (same values the single-core build used: 2,000,000 spins per 32 packets). */
#define PKT_SPIN              (2000000UL / 32UL)
#define RESYNC_AFTER_TIMEOUTS 20

/* V3F has no mcycle/cycle CSR (reading one is an illegal-instruction fault), so time comes from the
 * core's SysTick0 counter, which counts HCLK. Delay_Us/Delay_Ms (used by the driver outside the read
 * loop) reprogram and stop that same counter, so it is restarted free-running before each stream and
 * after anything that may have delayed. Wraps every 2^32 / HCLK (about 10 s at 400 MHz). */
static void TimerRun(void)
{
    SysTick0->CTLR = 0;
    SysTick0->CMP = 0xFFFFFFFFu;
    SysTick0->CNT = 0;
    SysTick0->CTLR = (1 << 2) | (1 << 0);          /* HCLK clock, enabled */
}
static inline uint32_t Cycles(void) { return SysTick0->CNT; }

/* ---- driver messages -> shared text ring ---------------------------------------------- */
static void LogHook(const char *msg)
{
    SrControl *c = SR_CTL;
    uint32_t h = c->logHead;

    while (*msg) {
        if (h - c->logTail >= SR_LOG_BYTES) {
            /* Full. Init logs far faster than V5F can print, so wait for it, but not forever
             * (V5F might be dead): ~200 ms, then drop the rest of the line. Never called while streaming. */
            uint32_t spin = 0;
            SR_Fence(); c->logHead = h;
            while (h - c->logTail >= SR_LOG_BYTES && ++spin < 20000000u) { }
            if (h - c->logTail >= SR_LOG_BYTES) { c->logLost++; break; }
        }
        c->log[h & (SR_LOG_BYTES - 1u)] = *msg++;
        h++;
    }
    SR_Fence();
    c->logHead = h;
}

static void LogStr(const char *msg) { LogHook(msg); }

static uint8_t sEnumerated;

/* Apply a bias request from V5F (live if the camera is up, otherwise just stored for the next init). */
static void ServiceBiasRequest(void)
{
    SrControl *c = SR_CTL;
    uint32_t seq = c->biasSeq;

    if (seq == c->biasAck) return;
    if (sEnumerated) {
        uint8_t st = EvtCam_SetBiasesLive(c->bias[0], c->bias[1], c->bias[2], c->bias[3]);
        if (st != USB_INT_SUCCESS) LogStr("[CFG] live bias write failed\r\n");
    } else {
        gCamBiasDiffOn = c->bias[0]; gCamBiasDiff = c->bias[1];
        gCamBiasDiffOff = c->bias[2]; gCamBiasRefr = c->bias[3];
    }
    c->biasAck = seq;
}

/* The read loop: one packet per slot, no other work between reads. Returns when V5F asks to
 * stop or the camera is unplugged. */
static void RunStream(void)
{
    SrControl *c = SR_CTL;
    uint32_t consecTimeouts = 0, lastEnd;

    c->tail = c->head;                      /* V5F is idle here: start with an empty ring */
    c->reqStop = 0;
    SR_Fence();
    c->streaming = 1;
    TimerRun();
    lastEnd = Cycles();

    while (!c->reqStop) {
        uint32_t h = c->head, len = 0, r0 = Cycles(), r1;
        uint8_t st = EvtCam_StreamIn((uint8_t *)SR_SLOT(h), &len, PKT_SPIN);

        r1 = Cycles();
        if (st == USB_INT_SUCCESS) {
            uint32_t gap = r0 - lastEnd, dur = r1 - r0;

            if (len > 0) {
                uint32_t depth = h - c->tail + 1;

                consecTimeouts = 0;
                c->reads++; c->bytes += len;
                if (len == SR_SLOT_BYTES) c->fullReads++;
                c->readCycSum += dur; if (dur > c->readCycMax) c->readCycMax = dur;
                c->gapCycSum += gap;  if (gap > c->gapCycMax) c->gapCycMax = gap;

                if (depth <= SR_SLOTS - 1u) {       /* keep one slot free (see shared_ring.h) */
                    c->lens[h & (SR_SLOTS - 1u)] = (uint16_t)len;
                    SR_Fence();
                    c->head = h + 1;
                    if (depth > c->ringMax) c->ringMax = depth;
                } else {                            /* V5F is behind: drop this packet, keep reading */
                    c->dropSlots++; c->dropBytes += len;
                }
            }
        } else if (st == CAM_ERR_TIMEOUT) {
            c->timeouts++;
            if (++consecTimeouts == RESYNC_AFTER_TIMEOUTS) {
                EvtCam_StreamResync();
                c->stalls++;
                TimerRun();                     /* the resync delays, which stop the timer */
            }
        } else {
            c->readErrors++;
        }
        lastEnd = Cycles();

        if (gDeviceConnectstatus == USB_INT_DISCONNECT) break;
        if (c->biasSeq != c->biasAck) ServiceBiasRequest();
        if (c->reqClrStats) {
            c->reqClrStats = 0;
            c->readCycMax = 0; c->readCycSum = 0; c->gapCycMax = 0; c->gapCycSum = 0; c->ringMax = 0;
        }
    }

    EvtCam_StopStream();
    SR_Fence();
    c->streaming = 0;
}

static void StartAndStream(void)
{
    SrControl *c = SR_CTL;
    uint8_t status = USB_INT_SUCCESS;

    /* the sensor init reads these globals; V5F holds the wanted values in the control block */
    gCamBiasDiffOn = c->bias[0]; gCamBiasDiff = c->bias[1];
    gCamBiasDiffOff = c->bias[2]; gCamBiasRefr = c->bias[3];
    gCamErcMaxEvents = c->ercMax;
    c->biasAck = c->biasSeq;

    if (!sEnumerated) {
        status = EvtCam_Enumerate();
        if (status == USB_INT_SUCCESS) { sEnumerated = 1; c->enumerated = 1; }
        else { LogStr("[CAM] enumerate failed\r\n"); c->startStage = 0x100u | status; return; }
    }
    if ((status = EvtCam_InitSequence()) != USB_INT_SUCCESS) {
        LogStr("[CAM] init sequence failed\r\n"); c->startStage = 0x200u | status; return;
    }
    if ((status = EvtCam_StartStream()) != USB_INT_SUCCESS) {
        LogStr("[CAM] start stream failed\r\n"); c->startStage = 0x300u | status; return;
    }
    c->startStage = 0;
    RunStream();
}

int main(void)
{
    SrControl *c = SR_CTL;
    uint8_t lastConn = 0xFF;

    SystemInit();
    SystemAndCoreClockUpdate();
    Delay_Init();

    NVIC_WakeUp_V5F(Core_V5F_StartAddr);
    HSEM_ITConfig(HSEM_ID0, ENABLE);
    NVIC->SCTLR |= 1 << 4;
    RCC_HB1PeriphClockCmd(RCC_HB1Periph_PWR, ENABLE);
    PWR_EnterSTOPMode(PWR_Regulator_ON, PWR_STOPEntry_WFE);
    HSEM_ClearFlag(HSEM_ID0);

    /* V5F has initialised the control block and is running: bring up the camera link. */
    c->v3fClock = HCLKClock;                    /* the SysTick counter used for timing counts HCLK */
    EvtCam_SetLogHook(LogHook);
    EvtCam_Init();

    while (1) {
        c->connect = gDeviceConnectstatus;
        c->usbType = gDeviceUsbType;
        if (gDeviceConnectstatus != lastConn) {
            lastConn = gDeviceConnectstatus;
            if (gDeviceConnectstatus != USB_INT_CONNECT) { sEnumerated = 0; c->enumerated = 0; }
        }

        if (c->biasSeq != c->biasAck) ServiceBiasRequest();
        if (c->reqClrStats) {
            c->reqClrStats = 0;
            c->readCycMax = 0; c->readCycSum = 0; c->gapCycMax = 0; c->gapCycSum = 0; c->ringMax = 0;
        }
        if (c->reqStop) c->reqStop = 0;             /* nothing to stop */

        if (c->reqStart && gDeviceConnectstatus == USB_INT_CONNECT && gDeviceUsbType == USB_U30_SPEED) {
            c->starting = 1;
            SR_Fence();
            c->reqStart = 0;
            StartAndStream();
            SR_Fence();
            c->starting = 0;
        }
        Delay_Ms(3);
    }
}
