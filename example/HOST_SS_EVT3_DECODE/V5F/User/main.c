/********************************** (C) COPYRIGHT *******************************
 * File Name          : main.c
 * Description        : CH32H417 EVT3 decode foundation - V5F.
 *                      Drives the event camera via evt3_camera_driver
 *                      (this repository's src/ and inc/ folders)
 *                      and streams raw EVT3 bytes through the stateful decoder
 *                      (evt3_decode.c) under UART start/stop control, with a
 *                      once-per-second [STAT] readout (throughput, event
 *                      rate, decode cost/CPU load, stream-anomaly counters -
 *                      see evt3_decode.h). No SD recording, no
 *                      Ethernet, no IPC mailbox - this project's whole point
 *                      is a clean, minimal foundation to build real-time
 *                      EVT3 decode against next, without HOST_SS_ACCESS_
 *                      SECTOR's SD/Ethernet/UI complexity in the way.
 *
 *                      UART: USART1 @ 921600, PA9 TX (debug.c) / PA10 RX
 *                      (added here) - same pins/baud as HOST_SS_ACCESS_
 *                      SECTOR's Camera_UartPollCommands, and safe to reuse
 *                      since V3F never touches USART1 in this project (see
 *                      V3F/User/main.c).
 *
 *                      Commands: see the list above ShowSettings(). Build mode
 *                      (debug output vs live ASCII frame display): APP_MODE.
 *******************************************************************************/

/* NOTE: debug.h defaults DEBUG to DEBUG_UART8 (USART8/PB4) for Core_V5F. V5F/.cproject
 * (and the generated obj subdir.mk files) therefore pass -DDEBUG=1 (USART1/PA9, the WCH-LinkE bridge)
 * project-wide - a #define here would NOT reach debug.c, which is compiled separately. */

/* ---- BUILD MODE (edit this) -----------------------------------------------
 * APP_MODE_DEBUG : the diagnostic build. A [STAT]/[ACC]/[HIST] line every
 *                  second, decoder/accumulator [BENCH] checks at each stream
 *                  start, and `f` prints one ASCII frame.
 * APP_MODE_FRAME : the display build. All periodic debug output is compiled out.
 *                  `s` starts the stream, then `f` toggles a live 80x20 ASCII
 *                  view of the accumulated frames at 15 fps (redrawn in place
 *                  with ANSI codes: use PuTTY or another ANSI terminal).
 *                  `x` stops. Only rare messages (start/stop/errors) are printed. */
/* TEST_READ_ONLY - how much of each buffer to process, to find which stage limits the data rate:
 *   0 = everything (decode + accumulate + diagnostics), the normal build
 *   1 = read and count bytes only (plus a light time-coverage measure)
 *   2 = read + decode, no accumulate
 *   3 = the fused decode+accumulate fast path (Acc_DecodeConsume), with the debug output. The FRAME build always uses it. */
#define TEST_READ_ONLY 0
/* TEST_DELAY_US (level 1 only): busy-wait this long after every read, standing in for processing time, to
 * find how long reads can pause before the camera's buffering overflows. */
#define TEST_DELAY_US 0

#define APP_MODE_DEBUG 0
#define APP_MODE_FRAME 1
#define APP_MODE       APP_MODE_FRAME

/* FRAME build only: where the accumulated frames are shown.
 *   FRAME_OUT_ASCII : 80x20 ASCII over the UART at 15 fps. `s` starts the stream, `f` toggles the view.
 *   FRAME_OUT_LCD   : 240x240 ST7789 on SPI2 at 30 fps (lcd_view.c). The stream starts by itself when the camera
 *                     is connected and frames are always drawn: `s` and `x` still work, `f` does nothing. */
#define FRAME_OUT_ASCII 0
#define FRAME_OUT_LCD   1
#define FRAME_OUT       FRAME_OUT_LCD

#if APP_MODE == APP_MODE_FRAME && FRAME_OUT == FRAME_OUT_LCD
#define USE_LCD 1
#else
#define USE_LCD 0
#endif

/* Fast path: one pass over the raw words, no event ring (evt3_accum_fused_impl.h). The diagnostic
 * build keeps the two-step decoder + accumulator (it has the timestamp/count checks) unless level 3. */
#if APP_MODE == APP_MODE_FRAME || TEST_READ_ONLY == 3
#define USE_FUSED 1
#else
#define USE_FUSED 0
#endif

#include <stdarg.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "debug.h"
#include "evt3_camera.h"
#include "evt3_decode.h"
#include "evt3_accum.h"
#include "frame_view.h"
#include "lcd_view.h"
#include "shared_ring.h"

/* Every print goes through this: the live display sends through an interrupt-
 * driven UART queue, while debug.c's _write polls the UART directly, so the
 * queue must be empty before a blocking print or the two would interleave. */
static int AppPrint(const char *fmt, ...)
{
    va_list ap;
    int r;
    View_Drain();
    va_start(ap, fmt);
    r = vprintf(fmt, ap);
    va_end(ap);
    return r;
}
#define printf AppPrint

/* Decode -> consume queue. Each USB read is decoded in DECODE_SLICE_BYTES
 * slices and the accumulator drains the ring after every slice. A slice of N
 * bytes is N/2 words, each producing at most 12 events (VECT_12), so the ring
 * can never overrun as long as EV_RING_SIZE >= (DECODE_SLICE_BYTES/2)*12. */
#define DECODE_SLICE_BYTES 512
#define EV_RING_SIZE       4096
#if EV_RING_SIZE < (DECODE_SLICE_BYTES / 2) * 12
#error "EV_RING_SIZE too small for DECODE_SLICE_BYTES"
#endif
static Evt3Event sEvRing[EV_RING_SIZE] __attribute__((unused));   /* unused by the fused path */
static uint32_t  sEvHead;
static Evt3Decoder sDec;
/* Each slot is copied out of the shared ring into this local buffer before decoding: the shared SRAM is
 * slow for this core to read a halfword at a time (the decoder took ~40 cycles/byte from it, ~6 from local RAM). */
static uint8_t sLocal[SR_SLOT_BYTES] __attribute__((aligned(4)));

static inline uint32_t Cycles(void)
{
    uint32_t c;
    __asm__ volatile ("csrr %0, cycle" : "=r"(c));
    return c;
}

/* ---- UART command input (USART1 RX, PA10) ------------------------------
 * debug.c's USART_Printf_Init() only enables TX; RX needs its own GPIO AF
 * setup, same as the earlier firmware's Cam_UartRxInit(). */
static void UartRxInit(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF7);
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART1->CTLR1 |= USART_Mode_Rx;
    Uart_RxInit();                      /* bytes are collected by interrupt, see frame_view.c */
}

static volatile uint8_t sStartReq = 0;
static volatile uint8_t sStopReq = 0;
static volatile uint8_t sRestartReq = 0;   /* stop + immediately start again (re-runs init) */
static volatile uint8_t sStreaming = 0;
static uint8_t  sWaitStart = 0;            /* start sent to V3F, waiting for it to begin streaming (or fail) */
static uint8_t  sBias[4];                  /* wanted biases: on, diff, off, refr (V3F applies them) */
static uint32_t sErcMax;                   /* wanted ERC limit (V3F reads it at the next stream start) */
#define DEFAULT_ACC_WINDOW_US  33333    /* ~30 fps */
static uint32_t gAccWindowUs = DEFAULT_ACC_WINDOW_US;   /* frame length, us (`w <us>`) */
static volatile uint8_t sDumpReq = 0;      /* `f`: print the next completed frame */

/* ---- UART commands ------------------------------------------------------
 * Single-key (act immediately, when no line is being typed):
 *   s  start streaming          x  stop streaming          ?  show settings
 *   f  DEBUG build: print the next completed event frame once (80x20 ASCII)
 *      FRAME build: toggle the live 80x20 ASCII display at 15 fps (see APP_MODE)
 * Line commands (finish with Enter):
 *   w <us>                      accumulator frame length in us (100..1000000);
 *                               applied at the next stream start
 *   b <on> <diff> <off> <refr>  set all four biases (0-255, decimal)
 *   on|diff|off|refr <n>        set one bias
 *   r <n>                       rate limit: max events per 1000 us ERC period
 *                               (1..4194303; 10000 = ~10M ev/s). r 0 = ERC OFF, no limit
 * Biases apply LIVE (also while streaming). The rate limit is only read by
 * the sensor init, so `r` while streaming restarts the stream to apply it. */
static void ShowSettings(void)
{
    printf("[CFG] biases: on=%u diff=%u off=%u refr=%u | ",
           (unsigned)sBias[0], (unsigned)sBias[1], (unsigned)sBias[2], (unsigned)sBias[3]);
    if (sErcMax == 0)
        printf("rate limit: OFF (0)\r\n");
    else
        printf("rate limit: %lu events/%u us (~%lu ev/s)\r\n", (unsigned long)sErcMax,
               (unsigned)CAM_ERC_REFERENCE_US,
               (unsigned long)(sErcMax * (1000000UL / CAM_ERC_REFERENCE_US)));
}

static void ApplyBiases(uint8_t on, uint8_t diff, uint8_t off, uint8_t refr)
{
    SrControl *sr = SR_CTL;

    sBias[0] = on; sBias[1] = diff; sBias[2] = off; sBias[3] = refr;
    sr->bias[0] = on; sr->bias[1] = diff; sr->bias[2] = off; sr->bias[3] = refr;
    SR_Fence();
    sr->biasSeq++;                      /* V3F applies it: live if the camera is up, else at the next init */
    ShowSettings();
}

static void HandleLine(char *line)
{
    char *tok[5];
    int n = 0;
    unsigned long v[4];
    char *p = line, *e;
    int i;

    while (*p && n < 5) {
        while (*p == ' ' || *p == '\t') p++;
        if (!*p) break;
        tok[n++] = p;
        while (*p && *p != ' ' && *p != '\t') p++;
        if (*p) *p++ = 0;
    }
    if (n == 0) return;

    for (i = 1; i < n && i <= 4; i++) {
        v[i - 1] = strtoul(tok[i], &e, 10);
        if (*e) { printf("[CFG] bad number '%s'\r\n", tok[i]); return; }
    }

    if (!strcmp(tok[0], "b") && n == 5) {
        for (i = 0; i < 4; i++) if (v[i] > 255) { printf("[CFG] bias range is 0-255\r\n"); return; }
        ApplyBiases((uint8_t)v[0], (uint8_t)v[1], (uint8_t)v[2], (uint8_t)v[3]);
    } else if (n == 2 && (!strcmp(tok[0], "on") || !strcmp(tok[0], "diff") ||
                          !strcmp(tok[0], "off") || !strcmp(tok[0], "refr"))) {
        uint8_t b[4] = { sBias[0], sBias[1], sBias[2], sBias[3] };
        if (v[0] > 255) { printf("[CFG] bias range is 0-255\r\n"); return; }
        if (!strcmp(tok[0], "on")) b[0] = (uint8_t)v[0];
        else if (!strcmp(tok[0], "diff")) b[1] = (uint8_t)v[0];
        else if (!strcmp(tok[0], "off")) b[2] = (uint8_t)v[0];
        else b[3] = (uint8_t)v[0];
        ApplyBiases(b[0], b[1], b[2], b[3]);
    } else if (!strcmp(tok[0], "w") && n == 2) {
        if (v[0] < 100 || v[0] > 1000000UL) { printf("[CFG] window range is 100..1000000 us\r\n"); return; }
        gAccWindowUs = v[0];
        printf("[CFG] accumulator window = %lu us%s\r\n", (unsigned long)gAccWindowUs,
               sStreaming ? " (applies at next stream start)" : "");
    } else if (!strcmp(tok[0], "r") && n == 2) {
        if (v[0] > 0x3FFFFFUL) { printf("[CFG] rate limit range is 0..4194303 (0 = off)\r\n"); return; }
        sErcMax = v[0];
        SR_CTL->ercMax = v[0];
        ShowSettings();
        if (sStreaming) { printf("[CFG] restarting stream to apply rate limit\r\n"); sRestartReq = 1; sStopReq = 1; }
    } else {
        printf("[CFG] unknown command. s/x/f/? or: b <on> <diff> <off> <refr> | on|diff|off|refr <n> | r <n> | w <us>\r\n");
    }
}

static void PollUartCommands(void)
{
    static char line[48];
    static uint8_t len = 0;

    int c;

    while ((c = Uart_RxGet()) >= 0) {
        uint8_t rx = (uint8_t)c;

        if (len == 0 && (rx == 's' || rx == 'S')) {
            printf("[CAM] UART: start requested\r\n");
            sStartReq = 1;
        } else if (len == 0 && (rx == 'x' || rx == 'X')) {
            printf("[CAM] UART: stop requested\r\n");
            sStopReq = 1;
        } else if (len == 0 && rx == '?') {
            ShowSettings();
        } else if (len == 0 && (rx == 'f' || rx == 'F')) {
#if USE_LCD
            printf("[LCD] the display is always on\r\n");
#elif APP_MODE == APP_MODE_FRAME
            if (!sStreaming) printf("[FRAME] not streaming - start with 's' first\r\n");
            else View_Toggle();                 /* live display on / off */
#else
            sDumpReq = 1;                       /* debug: one frame */
            if (!sStreaming) printf("[FRAME] not streaming - start with 's' first\r\n");
#endif
        } else if (rx == '\r' || rx == '\n') {
            if (len) { line[len] = 0; len = 0; HandleLine(line); }
        } else if (rx == 8 || rx == 127) {
            if (len) len--;
        } else if (rx >= ' ' && len < sizeof(line) - 1) {
            line[len++] = (char)rx;
        }
    }
}

/* ---- Optional stateless cross-check -------------------------------------
 * A separate cheap counter (top-nibble classify + popcount of VECT_12/VECT_8,
 * ported from the earlier firmware's Rec_CountEvents) that shares no state
 * with Evt3_Decode. Off by default (it is a second pass over every buffer);
 * set EVT3_CROSSCHECK 1 to print stateless-vs-decoded totals in [STAT]. They
 * matched exactly on hardware (66,280,283 both ways over 28 s). */
#define EVT3_CROSSCHECK 0

#if EVT3_CROSSCHECK
static uint64_t xcheckEvents;
static uint32_t CountEvents(const uint8_t *buf, uint32_t len)
{
    const uint16_t *w = (const uint16_t *)buf;
    uint32_t n = len / 2, i, count = 0;
    for (i = 0; i < n; i++) {
        switch (w[i] >> 12) {
            case 0x2: count += 1; break;                                          /* CD event (ADDR_X) */
            case 0x4: count += (uint32_t)__builtin_popcount(w[i] & 0x0FFFu); break; /* VECT_12 */
            case 0x5: count += (uint32_t)__builtin_popcount(w[i] & 0x00FFu); break; /* VECT_8  */
            default: break;
        }
    }
    return count;
}
#endif

/* [STAT] report interval, in ms of elapsed time (see NowMs()). */
#define REPORT_MS   1000

/* ---- Event-frame accumulator settings -------------------------------------
 * Window = frame length in sensor microseconds (`w <us>` over UART, applied
 * at the next stream start). Slack = how late an event may be and still land
 * in its own frame; the stream steps back up to ~1.5 ms, so keep it >= 2500. */
#define ACC_SLACK_US           2500
/* (gAccWindowUs / sDumpReq live with the other UART-controlled state, above) */

static uint32_t NowMs(void);                    /* defined below; elapsed ms from the cycle counter */

/* Frame callback: runs inside Acc_Consume as each frame closes.
 * FRAME build: hands the frame to the live ASCII display (frame_view.c), which
 * sends it at 15 fps through the interrupt-driven UART queue.
 * DEBUG build: verifies the accumulator's incremental active-pixel count
 * against a rescan for the first frames of each stream, and prints one frame
 * on request (`f`). */
static uint32_t sAccChecked, sAccCheckBad;      /* reset at each stream start */
#if APP_MODE == APP_MODE_DEBUG
static uint32_t sFrameEvMax;                    /* most events in one accumulator frame this interval (burst peak) */
static uint32_t sReads, sFullReads;             /* slots this interval / slots that held a full 1024-byte packet */
#endif

static void OnFrame(const AccFrame *f)
{
#if USE_LCD
    LcdView_OnFrame(f, NowMs());
#elif APP_MODE == APP_MODE_FRAME
    View_OnFrame(f, NowMs());
#else
    if (f->events > sFrameEvMax) sFrameEvMax = f->events;
    /* Self-check of the incremental active-pixel count against a full rescan
     * (a rescan is ~58k reads: fine for a few frames, too costly every frame). */
    if (f->events != 0 && sAccChecked < 20) {
        uint32_t i, scan = 0;
        for (i = 0; i < ACC_W * ACC_H; i++) scan += f->px[i] != 0;
        if (scan != f->activePx) sAccCheckBad++;
        if (++sAccChecked == 20)
            printf("[ACC] self-check: %lu/20 frames had an active-pixel count mismatch\r\n", (unsigned long)sAccCheckBad);
    }

    if (sDumpReq) {
        static char text[VIEW_TEXT_MAX];
        sDumpReq = 0;
        printf("[FRAME] start=%luus events=%lu active=%lu/%lu bins (%lu%%)\r\n",
               (unsigned long)f->startT, (unsigned long)f->events, (unsigned long)f->activePx,
               (unsigned long)(ACC_W * ACC_H), (unsigned long)(f->activePx * 100 / (ACC_W * ACC_H)));
        View_Render(f, text);
        printf("%s", text);
    }
#endif
}

/* ---- DEFAULT SENSOR SETTINGS (edit these) ---------------------------------
 * The driver ships no defaults; these are applied at startup, before the
 * first init. All can be changed at runtime over UART (see the command list
 * above). Bias values are raw 0-255 idac codes; the ERC limit is events per
 * CAM_ERC_REFERENCE_US (1000 us) period, so 10000 = ~10M events/s.
 * Values below are the vendor default_configuration biases and the rate limit
 * the earlier firmware was tuned with. */
#define DEFAULT_BIAS_DIFF_ON   90
#define DEFAULT_BIAS_DIFF      77
#define DEFAULT_BIAS_DIFF_OFF  90
#define DEFAULT_BIAS_REFR      20
#define DEFAULT_ERC_MAX_EVENTS 0

/* USB reads are done by V3F (V3F/User/main.c) into the shared ring (shared_ring.h); this core only
 * consumes. Slots handled between two rounds of housekeeping (UART, display tick, report): a round
 * of 8 is the same 8 KB the single-core build read at a time. */
#define CONSUME_BATCH 8

/* Elapsed-time base: the RISC-V cycle counter (SysTick0 is owned by
 * Delay_Ms/Delay_Us). 32-bit rdcycle wraps every ~10 s at 400 MHz, so
 * accumulate deltas; NowMs() must be called more often than that (the
 * stream loop calls it every read). */
static uint64_t sCycAcc;
static uint32_t sCycLast;
static uint32_t NowMs(void)
{
    uint32_t c;
    __asm__ volatile ("csrr %0, cycle" : "=r"(c));
    sCycAcc += (uint32_t)(c - sCycLast);
    sCycLast = c;
    return (uint32_t)(sCycAcc / (SystemCoreClock / 1000));
}

#if APP_MODE == APP_MODE_DEBUG
static uint8_t sBenchBuf[SR_SLOT_BYTES] __attribute__((aligned(4)));   /* copy of one slot, for [BENCH] */
#endif

#if APP_MODE == APP_MODE_DEBUG
/* Deterministic synthetic EVT3 fixture (so [BENCH] numbers compare across builds
 * and the equivalence check also covers vectors, out-of-range x/y, TIME_HIGH
 * changes, backward time steps and E014 pairs, which a single live buffer may
 * not contain). Word mix follows what the real busy-scene stream looked like:
 * mostly Y+X pairs, ~10-15% TIME_LOW, ~10-15% E0FF, occasional vectors. */
static uint32_t SynthFixture(uint16_t *w, uint32_t nwords)
{
    uint32_t rng = 12345, i = 0, tl = 100, th = 1;
#define RND() (rng = rng * 1664525u + 1013904223u, rng >> 8)
    while (i + 12 < nwords) {
        uint32_t r = RND() % 100;
        if (r < 12) {                                   /* TIME_LOW, sometimes stepping back */
            tl = (RND() % 20 == 0) ? (tl - 300) & 0xFFF : (tl + RND() % 8) & 0xFFF;
            w[i++] = (uint16_t)(0x6000 | tl);
            if (tl < 10 && (RND() & 1)) { th = (th + 1) & 0xFFF; w[i++] = (uint16_t)(0x8000 | th); }
        } else if (r < 14) {                            /* explicit TIME_HIGH, occasionally -1 */
            th = ((RND() % 4) ? th + 1 : th - 1) & 0xFFF;
            w[i++] = (uint16_t)(0x8000 | th);
        } else if (r < 27) {                            /* E0FF marker (1 in 12: an E014/E016 pair) */
            if (RND() % 12 == 0) {
                uint16_t pay = (uint16_t)(0xF000 | (RND() & 0xFFF));
                w[i++] = 0xE014; w[i++] = pay; w[i++] = 0xF000; w[i++] = 0x7000;
                w[i++] = 0xE016; w[i++] = pay; w[i++] = 0xF000; w[i++] = 0x7000;
            } else w[i++] = 0xE0FF;
        } else {                                        /* an event group: Y, then X run or vectors */
            uint32_t y = (RND() % 100 == 0) ? 720 + RND() % 50 : RND() % 720, k;
            w[i++] = (uint16_t)y;
            if (RND() % 100 < 12) {                     /* vector group */
                uint32_t bx = (RND() % 8 == 0) ? 1260 + RND() % 30 : RND() % 1200;
                w[i++] = (uint16_t)(0x3000 | ((RND() & 1) << 11) | bx);
                for (k = RND() % 3 + 1; k; k--)
                    w[i++] = (RND() & 1) ? (uint16_t)(0x4000 | (RND() & 0xFFF)) : (uint16_t)(0x5000 | (RND() & 0xFF));
            } else {                                    /* X run, usually 1 */
                for (k = (RND() % 4 == 0) ? RND() % 3 + 2 : 1; k; k--) {
                    uint32_t x = (RND() % 100 == 0) ? 1280 + RND() % 200 : RND() % 1280;
                    w[i++] = (uint16_t)(0x2000 | ((RND() & 1) << 11) | x);
                }
            }
        }
    }
#undef RND
    return i;
}

/* ---- [BENCH]: decoder variants on one real buffer -------------------------
 * Run once per stream start, at the first [STAT] tick, on the most recent
 * stream buffer (a real busy-scene snapshot). Every variant decodes it from a
 * fresh state and must match the reference bit-for-bit (ring contents, final
 * decoder state, event count) before its timing means anything. */
typedef uint32_t (*DecFn)(Evt3Decoder *, const uint8_t *, uint32_t, Evt3Event *, uint32_t, uint32_t *);

/* [BENCH] rings hold at most this many events each (the fixtures produce far
 * fewer, so nothing wraps); independent of the production ring's size. */
#define BENCH_RING 2048

static void RunBench(const char *label, const uint8_t *fix, uint32_t len)
{
    static Evt3Decoder dRef, dTst;
    static Evt3Event ringRef[BENCH_RING], ringTst[BENCH_RING];
    static const struct { const char *name; DecFn fn; } variants[] = {
        { "reference ", Evt3_DecodeRef }, { "production", Evt3_Decode },
    };
    enum { ITERS = 100 };
    uint32_t hRef = 0, hTst, k, i, c0, cyc, evRef;

    Evt3_Init(&dRef);
    memset(ringRef, 0, sizeof(ringRef));
    evRef = Evt3_DecodeRef(&dRef, fix, len, ringRef, BENCH_RING - 1, &hRef);
    printf("[BENCH] %s fixture: %lu bytes, %lu events\r\n", label, (unsigned long)len, (unsigned long)evRef);
    {   /* word-type mix, and how often consecutive words have a different type
         * (a proxy for how unpredictable the dispatch branch is) */
        uint32_t hist[16] = {0}, changes = 0, nw = len / 2;
        const uint16_t *w = (const uint16_t *)fix;
        printf("[BENCH] word types:");
        for (i = 0; i < nw; i++) { hist[w[i] >> 12]++; if (i && (w[i] >> 12) != (w[i - 1] >> 12)) changes++; }
        for (k = 0; k < 16; k++) if (hist[k]) printf(" %lX=%lu", (unsigned long)k, (unsigned long)hist[k]);
        printf(" | type changes=%lu/%lu\r\n", (unsigned long)changes, (unsigned long)nw);
    }

    for (k = 0; k < sizeof(variants) / sizeof(variants[0]); k++) {
        int ok;
        Evt3_Init(&dTst); hTst = 0;
        memset(ringTst, 0, sizeof(ringTst));
        variants[k].fn(&dTst, fix, len, ringTst, BENCH_RING - 1, &hTst);
        ok = hTst == hRef && !memcmp(&dTst, &dRef, sizeof(dRef)) && !memcmp(ringTst, ringRef, sizeof(ringRef));

        c0 = Cycles();
        for (i = 0; i < ITERS; i++) {
            Evt3_Init(&dTst); hTst = 0;
            variants[k].fn(&dTst, fix, len, ringTst, BENCH_RING - 1, &hTst);
        }
        cyc = Cycles() - c0;
        printf("[BENCH] %s: %lu.%02lu cyc/B (%lu cyc/event)  %s\r\n", variants[k].name,
               (unsigned long)(cyc / (ITERS * len)),
               (unsigned long)((uint64_t)cyc * 100 / (ITERS * len) % 100),
               (unsigned long)(evRef ? cyc / (ITERS * evRef) : 0),
               ok ? "matches ref" : "MISMATCH vs ref");
    }
}

/* ---- [BENCH] accumulator: variants on the same decoded events -------------
 * Decodes the fixture (twice, for more events) into the production ring, then
 * feeds it to each accumulator variant. Two configurations: a 33 ms window
 * (no frame closes: steady-state per-event cost) and a 200 us window (a frame
 * close every few events: exercises AdvanceTo/skip logic). Every variant must
 * leave identical accumulator state (checksum) before its timing means
 * anything. NOTE: resets the accumulator - the caller re-initialises it. */
typedef void (*AccFn)(const Evt3Event *, uint32_t, uint32_t, uint32_t);

static void RunAccBench(const uint8_t *fix, uint32_t len)
{
    static const struct { const char *name; AccFn fn; } av[] = {
        { "V0 original       -Os", Acc_ConsumeV0 },
        { "V1 restructured   -Os", Acc_ConsumeV1_Os },
        { "V1 restructured   -O2", Acc_ConsumeV1_O2 },
    };
    static const uint32_t cfgWin[2] = { 1000000, 100 };   /* 1 s: no frame close inside the timed run */
    static const uint32_t cfgSlack[2] = { ACC_SLACK_US, 0 };   /* 0 slack: also exercises the late-event path */
    enum { ITERS = 20 };
    Evt3Decoder d;
    uint32_t head = 0, n, k, cfg, it, c0, chk[3];

    Evt3_Init(&d);
    n = Evt3_Decode(&d, fix, len & ~1u, sEvRing, EV_RING_SIZE - 1, &head);
    if (n * 2 <= EV_RING_SIZE) n += Evt3_Decode(&d, fix, len & ~1u, sEvRing, EV_RING_SIZE - 1, &head);
    if (n > EV_RING_SIZE) n = EV_RING_SIZE;
    printf("[BENCH] accumulator: %lu events\r\n", (unsigned long)n);

    for (cfg = 0; cfg < 2; cfg++) {
        int same;
        for (k = 0; k < 3; k++) {
            Acc_Init(cfgWin[cfg], cfgSlack[cfg], NULL);
            av[k].fn(sEvRing, EV_RING_SIZE - 1, 0, n);
            chk[k] = Acc_Checksum();
        }
        same = chk[0] == chk[1] && chk[0] == chk[2];
        printf("[BENCH]   window %luus (%s): frames=%lu late=%lu, variants %s\r\n", (unsigned long)cfgWin[cfg],
               cfg ? "many frame closes" : "steady state", (unsigned long)gAcc.frames,
               (unsigned long)gAcc.late, same ? "IDENTICAL" : "DIFFER");
    }
    for (k = 0; k < 3; k++) {
        uint32_t cyc = 0;
        for (it = 0; it < ITERS; it++) {
            Acc_Init(cfgWin[0], ACC_SLACK_US, NULL);
            c0 = Cycles();
            av[k].fn(sEvRing, EV_RING_SIZE - 1, 0, n);
            cyc += Cycles() - c0;
        }
        printf("[BENCH]   %s: %lu.%02lu cyc/event\r\n", av[k].name,
               (unsigned long)(cyc / (ITERS * n)), (unsigned long)((uint64_t)cyc * 100 / (ITERS * n) % 100));
    }
}


/* ---- [BENCH] fused decode+accumulate vs the two-step path ------------------
 * Same input through Evt3_Decode + Acc_Consume and through Acc_DecodeConsume, from fresh state, in
 * DECODE_SLICE_BYTES pieces. They must end with identical accumulator state (checksum: both frame buffers,
 * counters, statistics) and identical decoder state/counters before the timing means anything. Three
 * configurations: a long window (no frame closes), a 100 us window with no slack (many closes, late
 * events) and the app's own setting. */
static void RunFusedBench(const char *label, const uint8_t *fix, uint32_t len)
{
    static Evt3Decoder dA, dB;
    static const uint32_t cfgWin[3] = { 1000000, 100, 33333 }, cfgSlack[3] = { ACC_SLACK_US, 0, ACC_SLACK_US };
    enum { ITERS = 30 };
    uint32_t cfg, off, head, it, c0, cycA = 0, cycB = 0, allSame = 1;

    len &= ~1u;
    for (cfg = 0; cfg < 3; cfg++) {
        uint32_t chkA, chkB, same;

        Acc_Init(cfgWin[cfg], cfgSlack[cfg], NULL);
        Evt3_Init(&dA); head = 0;
        for (off = 0; off < len; off += DECODE_SLICE_BYTES) {
            uint32_t sl = len - off < DECODE_SLICE_BYTES ? len - off : DECODE_SLICE_BYTES, h0 = head, n;
            n = Evt3_Decode(&dA, fix + off, sl, sEvRing, EV_RING_SIZE - 1, &head);
            Acc_Consume(sEvRing, EV_RING_SIZE - 1, h0, n);
        }
        chkA = Acc_Checksum();

        Acc_Init(cfgWin[cfg], cfgSlack[cfg], NULL);
        Evt3_Init(&dB);
        for (off = 0; off < len; off += DECODE_SLICE_BYTES) {
            uint32_t sl = len - off < DECODE_SLICE_BYTES ? len - off : DECODE_SLICE_BYTES;
            (void)Acc_DecodeConsume(&dB, fix + off, sl);
        }
        chkB = Acc_Checksum();

        same = chkA == chkB && dA.st.events == dB.st.events && dA.st.onEvents == dB.st.onEvents &&
               dA.st.badRange == dB.st.badRange && dA.st.backSteps == dB.st.backSteps &&
               dA.st.wraps == dB.st.wraps && dA.st.backMaxUs == dB.st.backMaxUs &&
               dA.tRun == dB.tRun && dA.y == dB.y && dA.baseX == dB.baseX && dA.basePol == dB.basePol &&
               dA.timeHigh == dB.timeHigh && dA.timeLow == dB.timeLow && dA.haveTime == dB.haveTime;
        printf("[BENCH] fused %s, window %luus slack %lu: %s (events %lu vs %lu, frames %lu)\r\n", label,
               (unsigned long)cfgWin[cfg], (unsigned long)cfgSlack[cfg], same ? "IDENTICAL" : "DIFFER",
               (unsigned long)dA.st.events, (unsigned long)dB.st.events, (unsigned long)gAcc.frames);
        allSame &= same;
    }

    for (it = 0; it < ITERS; it++) {                    /* timing: long window, so no frame closes */
        Acc_Init(1000000, ACC_SLACK_US, NULL);
        Evt3_Init(&dA); head = 0;
        c0 = Cycles();
        for (off = 0; off < len; off += DECODE_SLICE_BYTES) {
            uint32_t sl = len - off < DECODE_SLICE_BYTES ? len - off : DECODE_SLICE_BYTES, h0 = head, n;
            n = Evt3_Decode(&dA, fix + off, sl, sEvRing, EV_RING_SIZE - 1, &head);
            Acc_Consume(sEvRing, EV_RING_SIZE - 1, h0, n);
        }
        cycA += Cycles() - c0;
        Acc_Init(1000000, ACC_SLACK_US, NULL);
        Evt3_Init(&dB);
        c0 = Cycles();
        for (off = 0; off < len; off += DECODE_SLICE_BYTES) {
            uint32_t sl = len - off < DECODE_SLICE_BYTES ? len - off : DECODE_SLICE_BYTES;
            (void)Acc_DecodeConsume(&dB, fix + off, sl);
        }
        cycB += Cycles() - c0;
    }
    printf("[BENCH] fused %s: two-step %lu.%02lu cyc/B, fused %lu.%02lu cyc/B (%lu%% of the two-step cost)%s\r\n", label,
           (unsigned long)(cycA / (ITERS * len)), (unsigned long)((uint64_t)cycA * 100 / (ITERS * len) % 100),
           (unsigned long)(cycB / (ITERS * len)), (unsigned long)((uint64_t)cycB * 100 / (ITERS * len) % 100),
           (unsigned long)((uint64_t)cycB * 100 / (cycA ? cycA : 1)), allSame ? "" : "  ** MISMATCH **");
}

#endif /* APP_MODE_DEBUG: benchmark helpers */

#if APP_MODE == APP_MODE_DEBUG
/* ---- [PKT] USB packet-boundary diagnostic --------------------------------------
 * Each stream read is up to 8 USB packets of 1024 bytes (512 words). For every
 * boundary inside a read, compare the last TIME_LOW of the previous packet with
 * the first TIME_LOW of the next: a backward step there points at the transport
 * (lost / repeated / reordered packet), not at the sensor's timestamps. Prints
 * raw words for the first few cases and keeps a histogram of the boundary step. */
#define PKT_WORDS 512
static uint32_t sPktBounds, sPktBack, sPktCaptured, sPktHist[8];    /* step buckets: see PktDiag */
/* The same comparison across the boundary BETWEEN two consecutive stream reads (where the driver re-arms the endpoint). */
static uint32_t sRdBounds, sRdBack, sRdHist[8];
static int32_t  sRdPrevLast = -1;                                    /* last TIME_LOW of the previous read, or -1 */
static uint32_t StepBucket(int32_t step)
{
    return step < -1000 ? 0 : step < -300 ? 1 : step < -20 ? 2 : step < 0 ? 3 : step < 20 ? 4 : step < 300 ? 5 : step < 1000 ? 6 : 7;
}

static void PrintWords(const uint16_t *w, uint32_t n)
{
    uint32_t i;
    for (i = 0; i < n; i++) printf(" %04X", w[i]);
}

/* Mid-packet back-steps: scan every TIME_LOW in the read, and for the first few backward steps
 * (plain signed 12-bit rule, > 20 us) print the raw words around them and where in the packet
 * they sit. */
static int32_t  sScanLast = -1;
static uint32_t sScanCaptured, sScanCount;

static void ScanBackSteps(const uint8_t *buf, uint32_t len)
{
    const uint16_t *w = (const uint16_t *)buf;
    uint32_t nw = len / 2, i;

    for (i = 0; i < nw; i++) {
        if ((w[i] >> 12) != 6) continue;
        if (sScanLast >= 0) {
            int32_t st = (int32_t)(((uint32_t)(w[i] & 0xFFF) - (uint32_t)sScanLast) & 0xFFF);   /* modular step */
            if (st >= 512 && st <= 4076) {                       /* not a small forward step: a jump, or a backward step > 20 us */
                sScanCount++;
                if (sScanCaptured < 3 && i >= 24 && i + 24 < nw) {
                    sScanCaptured++;
                    printf("[BACK] #%lu modular step %ld us at word %lu of the read (word %lu of its packet); prev TIME_LOW %03X -> %03X\r\n[BACK]   before:",
                           (unsigned long)sScanCaptured, (long)st, (unsigned long)i, (unsigned long)(i % PKT_WORDS),
                           (unsigned)sScanLast, (unsigned)(w[i] & 0xFFF));
                    PrintWords(w + i - 24, 24);
                    printf("\r\n[BACK]   this word and after:");
                    PrintWords(w + i, 24);
                    printf("\r\n");
                }
            }
        }
        sScanLast = w[i] & 0xFFF;
    }
}

static __attribute__((unused)) void PktDiag(const uint8_t *buf, uint32_t len)
{
    const uint16_t *w = (const uint16_t *)buf;
    uint32_t p, np = len / (PKT_WORDS * 2);

    ScanBackSteps(buf, len);
    {   /* boundary between this read and the previous one */
        int32_t fi0 = -1, i0, st;
        for (i0 = 0; i0 < PKT_WORDS; i0++) if ((w[i0] >> 12) == 6) { fi0 = i0; break; }
        if (sRdPrevLast >= 0 && fi0 >= 0) {
            st = (int32_t)(((uint32_t)(w[fi0] & 0xFFF) - (uint32_t)sRdPrevLast) & 0xFFF);
            if (st > 2048) st -= 4096;
            sRdBounds++; sRdHist[StepBucket(st)]++;
            if (st < -20) sRdBack++;
        }
        sRdPrevLast = -1;
        for (i0 = (int32_t)(np * PKT_WORDS) - 1; i0 >= 0; i0--) if ((w[i0] >> 12) == 6) { sRdPrevLast = w[i0] & 0xFFF; break; }
    }

    for (p = 1; p < np; p++) {
        const uint16_t *cur = w + p * PKT_WORDS, *prev = cur - PKT_WORDS;
        int32_t li = -1, fi = -1, i;
        int32_t step;
        for (i = PKT_WORDS - 1; i >= 0; i--) if ((prev[i] >> 12) == 6) { li = i; break; }
        for (i = 0; i < PKT_WORDS; i++)      if ((cur[i] >> 12) == 6)  { fi = i; break; }
        if (li < 0 || fi < 0) continue;
        step = (int32_t)(((uint32_t)(cur[fi] & 0xFFF) - (prev[li] & 0xFFF)) & 0xFFF);
        if (step > 2048) step -= 4096;
        sPktBounds++;
        sPktHist[StepBucket(step)]++;
        if (step < -20) {
            sPktBack++;
            if (sPktCaptured < 4) {
                sPktCaptured++;
                printf("[PKT] #%lu backward step %ld us at a packet boundary (packet %lu of the read, prev TIME_LOW at word %ld, next at word %ld)\r\n"
                       "[PKT]   end of previous packet:", (unsigned long)sPktCaptured, (long)step, (unsigned long)p, (long)li, (long)fi);
                PrintWords(prev + PKT_WORDS - 24, 24);
                printf("\r\n[PKT]   start of this packet  :");
                PrintWords(cur, 40);
                printf("\r\n");
            }
        }
    }
}
#endif

#if APP_MODE == APP_MODE_DEBUG
/* ---- [COVER] sensor-time coverage ---------------------------------------------------
 * How much of the sensor's timeline do the buffers we process actually cover? For each read take the
 * first and last TIME_LOW word (only the first/last 64 words are scanned, so this is cheap even at
 * 12,000 reads/s): span = last - first (what the buffer covers), gap = first - previous buffer's last
 * (what fell between two reads). Both modulo 4096 us, so a gap of 4 ms or more is under-counted:
 * the maximum gap is reported to show whether that matters. coverage = spans / (spans + gaps). */
static uint32_t sLinkHist[16];                                    /* LTSSM state after each read (0=U0 1=U1 2=U2 3=U3 8=Recovery ...) */
static int32_t  sCovPrevLast = -1;
static uint64_t sCovSpan, sCovGap;
static uint32_t sCovMaxGap, sCovReads;

static void CoverageNote(const uint8_t *buf, uint32_t len)
{
    const uint16_t *w = (const uint16_t *)buf;
    uint32_t nw = len / 2, i, lim = nw < 64 ? nw : 64;
    int32_t first = -1, last = -1;

    for (i = 0; i < lim; i++)        if ((w[i] >> 12) == 6) { first = w[i] & 0xFFF; break; }
    for (i = nw; i-- > nw - lim;)    if ((w[i] >> 12) == 6) { last = w[i] & 0xFFF; break; }
    if (first < 0 || last < 0) { sCovPrevLast = -1; return; }
    sCovReads++;
    if (sCovPrevLast >= 0) {
        uint32_t gap = ((uint32_t)first - (uint32_t)sCovPrevLast) & 0xFFF;
        sCovGap += gap;
        if (gap > sCovMaxGap) sCovMaxGap = gap;
    }
    sCovSpan += ((uint32_t)last - (uint32_t)first) & 0xFFF;
    sCovPrevLast = last;
}
#endif

#if TEST_READ_ONLY == 1
/* Read-only experiment: decode ~1 in 32 buffers with a FRESH decoder each time, to check that the
 * high-rate data is real EVT3 and to measure the true event rate: events in the buffer / the
 * sensor-time span it covers. Also counts timestamp back-steps inside sampled buffers. */
static uint32_t sRoSamples, sRoBackSteps;
static uint64_t sRoEvents, sRoSpanUs, sRoBytes;
static uint32_t sRoMaxRate;                                       /* fastest sampled buffer, events per ms */
static void RoSample(const uint8_t *buf, uint32_t len)
{
    static Evt3Decoder d;
    static uint32_t head, k;
    uint32_t i, nw = len / 2, t0 = 0, n;
    const uint16_t *w = (const uint16_t *)buf;
    int have = 0;

    if ((k++ & 31) != 0) return;
    for (i = 0; i + 1 < nw && !have; i++)                       /* first TIME_HIGH followed by a TIME_LOW */
        if ((w[i] >> 12) == 8) {
            uint32_t j;
            for (j = i + 1; j < nw && j < i + 64; j++)
                if ((w[j] >> 12) == 6) { t0 = ((w[i] & 0xFFF) << 12) | (w[j] & 0xFFF); have = 1; break; }
        }
    if (!have) return;
    Evt3_Init(&d); head = 0;
    n = Evt3_Decode(&d, buf, len & ~1u, NULL, 0, &head);
    {
        int32_t span = Evt3_S24(d.tRun - t0);
        if (span <= 0) return;
        sRoSamples++; sRoEvents += n; sRoSpanUs += (uint32_t)span; sRoBytes += len;
        sRoBackSteps += (uint32_t)d.st.backSteps;
        if ((uint64_t)n * 1000 / (uint32_t)span > sRoMaxRate) sRoMaxRate = (uint32_t)((uint64_t)n * 1000 / (uint32_t)span);
    }
}
#endif

/* Fresh shared control block. Must run BEFORE the HSEM release that wakes V3F: V3F starts using it
 * the moment it wakes. */
static void SR_Init(void)
{
    SrControl *sr = SR_CTL;

    memset((void *)sr, 0, sizeof(*sr));
    sBias[0] = DEFAULT_BIAS_DIFF_ON; sBias[1] = DEFAULT_BIAS_DIFF;
    sBias[2] = DEFAULT_BIAS_DIFF_OFF; sBias[3] = DEFAULT_BIAS_REFR;
    sErcMax = DEFAULT_ERC_MAX_EVENTS;
    sr->bias[0] = sBias[0]; sr->bias[1] = sBias[1]; sr->bias[2] = sBias[2]; sr->bias[3] = sBias[3];
    sr->ercMax = sErcMax;
}

/* Print what V3F's driver logged (V3F never touches the UART). */
static void DrainV3fLog(void)
{
    SrControl *sr = SR_CTL;
    uint32_t t = sr->logTail, h = sr->logHead, n = 0;
    char line[96];

    if (t == h) return;
    while (t != h) {
        line[n++] = sr->log[t++ & (SR_LOG_BYTES - 1u)];
        if (n == sizeof(line) - 1) { line[n] = 0; printf("%s", line); n = 0; }
    }
    if (n) { line[n] = 0; printf("%s", line); }
    SR_Fence();
    sr->logTail = t;
}

/* Bulk copy with 32-bit loads, eight in flight before the stores. len is even and at most SR_SLOT_BYTES. */
static inline void CopySlot(uint8_t *dst, const uint8_t *src, uint32_t len)
{
    uint32_t *d = (uint32_t *)dst;
    const volatile uint32_t *sp = (const volatile uint32_t *)src;
    uint32_t n = (len + 3u) / 4u, i;

    for (i = 0; i + 8 <= n; i += 8) {
        uint32_t a0 = sp[i], a1 = sp[i + 1], a2 = sp[i + 2], a3 = sp[i + 3];
        uint32_t a4 = sp[i + 4], a5 = sp[i + 5], a6 = sp[i + 6], a7 = sp[i + 7];
        d[i] = a0; d[i + 1] = a1; d[i + 2] = a2; d[i + 3] = a3;
        d[i + 4] = a4; d[i + 5] = a5; d[i + 6] = a6; d[i + 7] = a7;
    }
    for (; i < n; i++) d[i] = sp[i];
}

int main(void)
{
    uint8_t lastConn = 0xFF, lastType = 0xFF;
    SrControl *sr = SR_CTL;
#if USE_LCD
    /* Auto-start: armed at boot and at every (re)connect, disarmed once a start is requested (so `x` stays stopped
     * until the camera is replugged or `s` is pressed). A failed attempt re-arms after ~3 s, up to 5 tries. */
    uint8_t  autoArm = 1, autoTries = 0;
    uint32_t idleTicks = 0, autoAt = 0;         /* idle main-loop iterations (about 3-5 ms each) */
#endif

    SystemAndCoreClockUpdate();
    Delay_Init();

    /* Completes the wake handshake V3F starts with NVIC_WakeUp_V5F() +
     * PWR_EnterSTOPMode(...WFE) - releasing this semaphore is what wakes
     * V3F from STOP. Without it (confirmed against a known-working
     * reference example, UVC-DVP), NVIC_WakeUp_V5F() alone may only arm
     * V5F's start without committing it in a real free-run boot - a
     * debugger can force V5F to execute anyway, which is why this was
     * easy to miss while stepping through code under MounRiver Studio.
     * (An earlier theory that USART1 is unusable until this handshake
     * completes was wrong - V5F silence was the DEBUG_UART8 default; see
     * the NOTE above.) */
    SR_Init();
    HSEM_FastTake(HSEM_ID0);
    HSEM_ReleaseOneSem(HSEM_ID0, 0);

    USART_Printf_Init(921600);
    printf("\r\nCH32H417 EVT3 decode foundation - V5F\r\n");
    printf("SystemClk:%d\r\n", SystemClock);
    printf("V5F SystemCoreClk:%d\r\n", SystemCoreClock);

    if (SR_CRASH[0] == SR_CRASH_MAGIC) {
        printf("[V3F] *** V3F HARD FAULT before this reset: mcause=%08lX mepc=%08lX mtval=%08lX ***\r\n",
               (unsigned long)SR_CRASH[1], (unsigned long)SR_CRASH[2], (unsigned long)SR_CRASH[3]);
        SR_CRASH[0] = 0;
    }
    UartRxInit();
#if USE_LCD
    Lcd_Init();                                 /* SPI2 + DMA + panel; the UART stays a plain console */
#elif APP_MODE == APP_MODE_FRAME
    View_Init();                                /* interrupt-driven TX for the live display */
#endif

    printf("[CAM] ready - waiting for SS link. Commands: s start, x stop, ? settings, b <on> <diff> <off> <refr>, on|diff|off|refr <n>, r <events per ms>\r\n");
    ShowSettings();

    while (1) {
        PollUartCommands();
        DrainV3fLog();
#if USE_LCD
        idleTicks++;
        LcdView_Tick(0);                        /* finish a send, redraw after a status change */
#endif

        if (sr->connect != lastConn || sr->usbType != lastType) {
            printf("[CAM] link state: connect=%u type=%u\r\n", (unsigned)sr->connect, (unsigned)sr->usbType);
            lastConn = sr->connect;
            lastType = sr->usbType;
#if USE_LCD
            if (sr->connect == USB_INT_CONNECT && sr->usbType == USB_U30_SPEED) {
                autoArm = 1; autoTries = 0; autoAt = 0;
                LcdView_SetStatus(LCD_ST_READY);
            } else {
                LcdView_SetStatus(LCD_ST_NO_CAMERA);
            }
#endif
        }

#if USE_LCD
        if (autoArm && !sStartReq && !sWaitStart && !sStreaming && sr->connect == USB_INT_CONNECT &&
            sr->usbType == USB_U30_SPEED && idleTicks >= autoAt) {
            printf("[CAM] camera connected: starting the stream automatically\r\n");
            sStartReq = 1;
            autoArm = 0;
        }
#endif

        /* `s`: ask V3F to enumerate, init and start the camera; it reports back through the control
         * block. Only while the SS link is up, as before. */
        if (sStartReq && !sWaitStart && sr->connect == USB_INT_CONNECT && sr->usbType == USB_U30_SPEED) {
            sStartReq = 0;
            sr->reqStart = 1;
            sWaitStart = 1;
#if USE_LCD
            LcdView_SetStatus(LCD_ST_READY);
#endif
        }
        if (sWaitStart && !sr->reqStart && !sr->starting && !sr->streaming) {
            sWaitStart = 0;
            printf("[CAM] start failed (V3F stage code %03lX: 1xx enumerate, 2xx init, 3xx start; xx = status)\r\n",
                   (unsigned long)sr->startStage);
#if USE_LCD
            LcdView_SetStatus(LCD_ST_ERROR);
            if (++autoTries < 5) { autoArm = 1; autoAt = idleTicks + 1000; }
#endif
        }

        if (sWaitStart && sr->streaming) {
            sWaitStart = 0;
            {
                uint64_t bytesTotal = 0, decCycles = 0, bytesPrev = 0, decPrev = 0, cpyCycles = 0, cpyPrev = 0, slotCyc = 0, slotPrev = 0;
                uint64_t accCycles = 0, accPrev = 0;
                Evt3Stats prev;
                AccStats aprev;
                uint32_t t0, lastRepMs;
                uint8_t stopSent = 0;
                uint32_t rd0Drop = sr->dropSlots, rd0To = sr->timeouts, rd0Reads = sr->reads, rd0Bytes = sr->bytes;
                uint32_t rdPrevBytes = sr->bytes, rdPrevReads = sr->reads;
                uint32_t lastLen = 0;
                uint8_t benchDone = 0;

                Evt3_Init(&sDec);
                sEvHead = 0;
                prev = sDec.st;
                sAccChecked = sAccCheckBad = 0;
                Acc_Init(gAccWindowUs, ACC_SLACK_US, OnFrame);
                aprev = gAcc;

#if USE_LCD
                printf("[CAM] streaming to the LCD, 'x' to stop\r\n");
#elif APP_MODE == APP_MODE_FRAME
                printf("[CAM] streaming - press 'f' for the live ASCII view (toggles), 'x' to stop\r\n");
#else
                printf("[CAM] streaming (send 'x' to stop, 'f' for a frame dump); [STAT]/[ACC] lines once per second; frame window %lu us, slack %u us\r\n",
                       (unsigned long)gAccWindowUs, (unsigned)ACC_SLACK_US);
#endif
                sStopReq = 0;
                sr->reqClrStats = 1;
                sStreaming = 1;
#if USE_LCD
                LcdView_SetStatus(LCD_ST_STREAMING);
#endif
                printf("[CAM] V3F reader at %lu MHz, ring %u x %u bytes\r\n", (unsigned long)(sr->v3fClock / 1000000),
                       (unsigned)SR_SLOTS, (unsigned)SR_SLOT_BYTES);
                sCycAcc = 0; { uint32_t c; __asm__ volatile ("csrr %0, cycle" : "=r"(c)); sCycLast = c; }
                t0 = lastRepMs = NowMs();
#if APP_MODE == APP_MODE_FRAME
                /* debug-only bookkeeping is compiled out in this mode */
                (void)lastLen; (void)benchDone; (void)prev; (void)aprev; (void)accPrev; (void)decPrev; (void)bytesPrev; (void)rdPrevBytes; (void)rdPrevReads; (void)cpyPrev; (void)cpyCycles; (void)t0; (void)slotCyc; (void)slotPrev; (void)accCycles;
#endif
                for (;;) {
                    uint32_t now, nSlots = 0, h, live;

                    if (sStopReq && !stopSent) { stopSent = 1; sr->reqStop = 1; }
                    live = sr->streaming;           /* read before head: head is final once V3F has cleared this */
                    h = sr->head;
                    while (sr->tail != h && nSlots < CONSUME_BATCH) {
                        uint32_t t = sr->tail, len = sr->lens[t & (SR_SLOTS - 1u)], off;
                        const uint8_t *slot = sLocal;
                        uint32_t k0 = Cycles();

                        CopySlot(sLocal, (const uint8_t *)SR_SLOT(t), len);
                        cpyCycles += (uint32_t)(Cycles() - k0);
                        SR_Fence();
                        sr->tail = t + 1;               /* slot handed back to V3F as soon as it is copied */
                        nSlots++;
#if APP_MODE == APP_MODE_DEBUG
                        CoverageNote(slot, len);
#if TEST_READ_ONLY == 0
                        PktDiag(slot, len);
#endif
                        sReads++;
                        if (len >= SR_SLOT_BYTES) sFullReads++;
                        if (!benchDone) { memcpy(sBenchBuf, slot, len); lastLen = len; }
#endif
#if TEST_READ_ONLY == 1
                        off = len;                                  /* level 1: skip all processing */
                        RoSample(slot, len);
#if TEST_DELAY_US
                        { uint32_t d0 = Cycles(); while ((uint32_t)(Cycles() - d0) < (uint32_t)TEST_DELAY_US * (SystemCoreClock / 1000000)) { } }
#endif
                        sLinkHist[(USBSSH->LINK_STATUS & LINK_STATE_MASK) >> 8 & 15]++;
#else
#if USE_FUSED
                        {
                            uint32_t c0 = Cycles();
                            (void)Acc_DecodeConsume(&sDec, slot, len & ~1u);
                            decCycles += (uint32_t)(Cycles() - c0);
                            off = len; (void)off;
                        }
#else
                        for (off = 0; off < len; off += DECODE_SLICE_BYTES) {
                            uint32_t sl = len - off < DECODE_SLICE_BYTES ? len - off : DECODE_SLICE_BYTES;
                            uint32_t head0 = sEvHead, n, c0 = Cycles(), c1;
                            n = Evt3_Decode(&sDec, slot + off, sl & ~1u, sEvRing, EV_RING_SIZE - 1, &sEvHead);
                            c1 = Cycles();
#if TEST_READ_ONLY == 0
                            Acc_Consume(sEvRing, EV_RING_SIZE - 1, head0, n);
#else
                            (void)head0; (void)n;                   /* level 2: decode only */
#endif
                            decCycles += (uint32_t)(c1 - c0);
                            accCycles += (uint32_t)(Cycles() - c1);
                        }
#endif
#endif
                        bytesTotal += len;
#if EVT3_CROSSCHECK
                        xcheckEvents += CountEvents(slot, len);
#endif
                        slotCyc += (uint32_t)(Cycles() - k0);
                    }

                    now = NowMs();
#if USE_LCD
                    LcdView_Tick(now);
#elif APP_MODE == APP_MODE_FRAME
                    View_Tick(now);
#endif
#if APP_MODE == APP_MODE_DEBUG
                    if (now - lastRepMs >= REPORT_MS) {
                        uint32_t dt = now - lastRepMs;                       /* ms */
                        const Evt3Stats *c = &sDec.st;
                        uint64_t dEv = c->events - prev.events;
                        uint64_t bps = (bytesTotal - bytesPrev) * 1000 / dt;
                        uint64_t cyc = (uint64_t)dt * (SystemCoreClock / 1000);
                        printf("[STAT] t=%lus rx=%lu.%02luMB/s ev=%luk/s on=%lu%% | dec=%lucyc/B load=%lu%% | "
                               "E0FF=%luk/s E014=%lu/s back=%lu/s(max %luus) | bad=%lu oth=%lu trig=%lu wraps=%lu\r\n",
                               (unsigned long)((now - t0) / 1000),
                               (unsigned long)(bps / 1000000), (unsigned long)((bps / 10000) % 100),
                               (unsigned long)(dEv / dt),
                               (unsigned long)(dEv ? (c->onEvents - prev.onEvents) * 100 / dEv : 0),
                               (unsigned long)(bytesTotal != bytesPrev ? (decCycles - decPrev) / (bytesTotal - bytesPrev) : 0),
                               (unsigned long)((decCycles - decPrev) * 100 / cyc),
                               (unsigned long)((c->markGroup - prev.markGroup) / dt),
                               (unsigned long)((c->markPairA - prev.markPairA) * 1000 / dt),
                               (unsigned long)((c->backSteps - prev.backSteps) * 1000 / dt),
                               (unsigned long)c->backMaxUs,
                               (unsigned long)c->badRange, (unsigned long)c->otherWords,
                               (unsigned long)c->triggers, (unsigned long)c->wraps);
                        {
                            /* Timestamp quality, comparable between decoder versions: TIME_LOW words whose
                             * timestamp is 3.5-4.7 ms behind the newest seen (the signature of a one-period
                             * error; true back-steps top out ~3 ms), per million TIME_LOW words. */
                            {
                                uint32_t b;
                                uint64_t chk = c->cntExact + c->cntNear + c->cntFar;
                                printf("[INTEG] sensor's E014 event count vs events decoded between markers: exact=%lu near(<=8)=%lu far=%lu of %lu | sensor total=%lu decoded total=%lu\r\n",
                                       (unsigned long)c->cntExact, (unsigned long)c->cntNear, (unsigned long)c->cntFar,
                                       (unsigned long)chk, (unsigned long)c->cntPayloadSum, (unsigned long)c->cntCountedSum);
                                {
                                    uint32_t q;
                                    printf("[INTEG]   first mismatching intervals (sensor payload / counted):");
                                    for (q = 0; q < c->cntFarN; q++) printf(" %lu/%lu", (unsigned long)c->cntFarPay[q], (unsigned long)c->cntFarCnt[q]);
                                    printf("\r\n");
                                }
                                printf("[PKT] boundaries=%lu backward(<-20us)=%lu | step histogram (<-1ms, <-300us, <-20us, <0, <20us, <300us, <1ms, >=1ms): %lu %lu %lu %lu %lu %lu %lu %lu\r\n",
                                       (unsigned long)sPktBounds, (unsigned long)sPktBack,
                                       (unsigned long)sPktHist[0], (unsigned long)sPktHist[1], (unsigned long)sPktHist[2], (unsigned long)sPktHist[3],
                                       (unsigned long)sPktHist[4], (unsigned long)sPktHist[5], (unsigned long)sPktHist[6], (unsigned long)sPktHist[7]);
                                printf("[PKT] READ boundaries=%lu backward(<-20us)=%lu | same histogram: %lu %lu %lu %lu %lu %lu %lu %lu\r\n",
                                       (unsigned long)sRdBounds, (unsigned long)sRdBack,
                                       (unsigned long)sRdHist[0], (unsigned long)sRdHist[1], (unsigned long)sRdHist[2], (unsigned long)sRdHist[3],
                                       (unsigned long)sRdHist[4], (unsigned long)sRdHist[5], (unsigned long)sRdHist[6], (unsigned long)sRdHist[7]);
                                printf("[BACK] scanner saw %lu non-small-forward TIME_LOW steps, captured %lu | decoder counted %lu back-steps\r\n",
                                       (unsigned long)sScanCount, (unsigned long)sScanCaptured, (unsigned long)c->backSteps);
                                printf("[POS] back-steps by position in a 1 KB packet (16-word buckets):");
                                for (b = 0; b < 32; b++) printf(" %lu", (unsigned long)c->backPos[b]);
                                printf("\r\n");
                            }
                            printf("[TIME] one-period errors: %lu per million TIME_LOW words (cumulative, %lu words)\r\n",
                                   (unsigned long)(c->tlWords ? c->lagBand * 1000000 / c->tlWords : 0),
                                   (unsigned long)c->tlWords);
                        }
                        {
                            uint64_t dFr = gAcc.frames - aprev.frames, dAe = gAcc.events - aprev.events;
                            uint64_t dAcc = accCycles - accPrev;
                            printf("[ACC] fps=%lu ev/frame=%lu active=%lu%% | late=%lu/s lag-max=%luus skipped=%lu | acc=%lucyc/ev load=%lu%% | total load=%lu%%\r\n",
                                   (unsigned long)(dFr * 1000 / dt),
                                   (unsigned long)(dFr ? dAe / dFr : 0),
                                   (unsigned long)(dFr ? (gAcc.activePxSum - aprev.activePxSum) * 100 / (dFr * ACC_W * ACC_H) : 0),
                                   (unsigned long)((gAcc.late - aprev.late) * 1000 / dt),
                                   (unsigned long)gAcc.lagMaxUs,
                                   (unsigned long)(gAcc.framesSkipped - aprev.framesSkipped),
                                   (unsigned long)(dAe ? dAcc / dAe : 0),
                                   (unsigned long)(dAcc * 100 / cyc),
                                   (unsigned long)(((decCycles - decPrev) + dAcc) * 100 / cyc));
#if TEST_READ_ONLY == 1
                            if (sRoSamples)
                                printf("[RO] sampled %lu buffers (fresh decoder each): %lu events per buffer, covering %lu us per buffer => true rate %lu.%02lu Mev/s (fastest buffer %lu.%02lu) | back-steps inside sampled buffers=%lu\r\n",
                                       (unsigned long)sRoSamples, (unsigned long)(sRoEvents / sRoSamples),
                                       (unsigned long)(sRoSpanUs / sRoSamples),
                                       (unsigned long)(sRoSpanUs ? sRoEvents / sRoSpanUs : 0),
                                       (unsigned long)(sRoSpanUs ? sRoEvents * 100 / sRoSpanUs % 100 : 0),
                                       (unsigned long)(sRoMaxRate / 1000), (unsigned long)(sRoMaxRate % 1000 / 10),
                                       (unsigned long)sRoBackSteps);
                            sRoSamples = 0; sRoEvents = 0; sRoSpanUs = 0; sRoBytes = 0; sRoBackSteps = 0; sRoMaxRate = 0;
#endif
                            {
                                uint32_t q;
                                printf("[LINK] LTSSM state sampled after each read (U0=0 U1=1 U2=2 U3=3 Recovery=8 ...):");
                                for (q = 0; q < 16; q++) if (sLinkHist[q]) printf(" state%lu=%lu", (unsigned long)q, (unsigned long)sLinkHist[q]);
                                printf("\r\n");
                                for (q = 0; q < 16; q++) sLinkHist[q] = 0;
                            }
                            printf("[COVER] sensor-time coverage %lu.%lu%% of the timeline reached processing (spans %lu us, gaps %lu us, longest gap %lu us, %lu reads)\r\n",
                                   (unsigned long)(sCovSpan + sCovGap ? sCovSpan * 100 / (sCovSpan + sCovGap) : 0),
                                   (unsigned long)(sCovSpan + sCovGap ? sCovSpan * 1000 / (sCovSpan + sCovGap) % 10 : 0),
                                   (unsigned long)sCovSpan, (unsigned long)sCovGap, (unsigned long)sCovMaxGap, (unsigned long)sCovReads);
                            sCovSpan = 0; sCovGap = 0; sCovMaxGap = 0; sCovReads = 0;
                            /* Burst view: averages hide short bursts. With a short window (`w 1000`) the peak events
                             * in one frame is a peak event rate. Full reads = backlog waiting in the camera. */
                            printf("[BURST] peak %lu events in one %lu us frame (= %lu Mev/s) | slots=%lu full(1 KB)=%lu (%lu%%)\r\n",
                                   (unsigned long)sFrameEvMax, (unsigned long)gAccWindowUs,
                                   (unsigned long)((uint64_t)sFrameEvMax / gAccWindowUs),
                                   (unsigned long)sReads, (unsigned long)sFullReads,
                                   (unsigned long)(sReads ? sFullReads * 100 / sReads : 0));
                            {   /* what the USB reader on V3F saw this interval */
                                uint64_t cpu = sr->v3fClock / 1000000, dRd = sr->reads - rdPrevReads;
                                uint64_t dB = (uint64_t)(uint32_t)(sr->bytes - rdPrevBytes) * 1000 / dt;
                                if (cpu == 0) cpu = 1;
                                printf("[RD] V3F reader: rx=%lu.%02luMB/s reads=%lu/s | read avg=%luns max=%luus | gap between reads avg=%luns max=%luus | ring max=%lu/%u drop=%lu pkts timeouts=%lu | V5F copy=%lucyc/B\r\n",
                                       (unsigned long)(dB / 1000000), (unsigned long)((dB / 10000) % 100),
                                       (unsigned long)(dRd * 1000 / dt),
                                       (unsigned long)((uint64_t)sr->readCycSum * 1000 / cpu / (dRd ? dRd : 1)),
                                       (unsigned long)(sr->readCycMax / cpu),
                                       (unsigned long)((uint64_t)sr->gapCycSum * 1000 / cpu / (dRd ? dRd : 1)),
                                       (unsigned long)(sr->gapCycMax / cpu),
                                       (unsigned long)sr->ringMax, (unsigned)(SR_SLOTS - 1u),
                                       (unsigned long)(sr->dropSlots - rd0Drop), (unsigned long)(sr->timeouts - rd0To),
                                       (unsigned long)(bytesTotal != bytesPrev ? (cpyCycles - cpyPrev) / (bytesTotal - bytesPrev) : 0));
                                printf("[LOAD] V5F time: slot handling %lu%% (copy %lu%%, decode+accumulate %lu%%), everything else in the loop %lu%%\r\n",
                                       (unsigned long)((slotCyc - slotPrev) * 100 / cyc), (unsigned long)((cpyCycles - cpyPrev) * 100 / cyc),
                                       (unsigned long)((decCycles - decPrev + accCycles - accPrev) * 100 / cyc),
                                       (unsigned long)(100 - (slotCyc - slotPrev) * 100 / cyc));
                                slotPrev = slotCyc;
                                cpyPrev = cpyCycles;
                                rdPrevBytes = sr->bytes; rdPrevReads = sr->reads;
                                sr->reqClrStats = 1;
                            }
                            sFrameEvMax = 0; sReads = 0; sFullReads = 0;
                        }
#if EVT3_CROSSCHECK
                        printf("[STAT] crosscheck: stateless=%lu decoded=%lu\r\n",
                               (unsigned long)xcheckEvents, (unsigned long)c->events);
#endif
                        if (!benchDone && lastLen >= 1024) {
                            benchDone = 1;
                            RunBench("live", sBenchBuf, lastLen);
                            {
                                static uint16_t synth[4096];
                                uint32_t nw = SynthFixture(synth, 4096);
                                RunBench("synthetic", (const uint8_t *)synth, nw * 2);
                            }
                            RunAccBench(sBenchBuf, lastLen);
                            RunFusedBench("live", sBenchBuf, lastLen);
                            {
                                static uint16_t synth2[4096];
                                uint32_t nw2 = SynthFixture(synth2, 4096);
                                RunFusedBench("synthetic", (const uint8_t *)synth2, nw2 * 2);
                            }
                            Acc_Init(gAccWindowUs, ACC_SLACK_US, OnFrame);      /* the bench reset it */
                            sAccChecked = sAccCheckBad = 0;
                            /* the bench used the CPU while the stream sat idle:
                             * don't let it pollute the interval's load figure */
                            decPrev = decCycles; bytesPrev = bytesTotal;
                            NowMs();
                        }
                        prev = *c; bytesPrev = bytesTotal; decPrev = decCycles;
                        aprev = gAcc; accPrev = accCycles;
                        gAcc.lateMaxUs = gAcc.lagMaxUs = 0;     /* per-interval maxima */
                        aprev.lateMaxUs = aprev.lagMaxUs = 0;
                        sDec.st.backMaxUs = 0;          /* per-interval maximum */
                        prev.backMaxUs = 0;
                        lastRepMs = now;
                    }
#endif

                    PollUartCommands();
                    DrainV3fLog();
                    if (!live && sr->tail == h) break;      /* V3F has stopped and everything it read is consumed */
                }
                sStopReq = 0;
                sStreaming = 0;
#if USE_LCD
                LcdView_PrintStats();
                LcdView_SetStatus(sr->connect == USB_INT_CONNECT ? LCD_ST_READY : LCD_ST_NO_CAMERA);
#elif APP_MODE == APP_MODE_FRAME
                if (View_Active()) View_Toggle();      /* restore the terminal */
#endif
                printf("[CAM] stopped - total: events=%lu bytes=%lu | backsteps=%lu bad=%lu oth=%lu wraps=%lu\r\n",
                       (unsigned long)sDec.st.events, (unsigned long)bytesTotal,
                       (unsigned long)sDec.st.backSteps,
                       (unsigned long)sDec.st.badRange,
                       (unsigned long)sDec.st.otherWords, (unsigned long)sDec.st.wraps);
                {
                    uint32_t rdN = sr->reads - rd0Reads, rdDrop = sr->dropSlots - rd0Drop;
                    printf("[CAM] reader (V3F): received %lu packets (%lu MB), dropped %lu (%lu.%lu%%, ring full), timeouts=%lu, ring max=%lu/%u\r\n",
                           (unsigned long)rdN, (unsigned long)((sr->bytes - rd0Bytes) / 1000000),
                           (unsigned long)rdDrop,
                           (unsigned long)(rdN ? (uint64_t)rdDrop * 100 / rdN : 0),
                           (unsigned long)(rdN ? (uint64_t)rdDrop * 1000 / rdN % 10 : 0),
                           (unsigned long)(sr->timeouts - rd0To),
                           (unsigned long)sr->ringMax, (unsigned)(SR_SLOTS - 1u));
                }
                DrainV3fLog();
                if (sRestartReq) { sRestartReq = 0; sStartReq = 1; }
            }
        }

        Delay_Ms(3);
    }
}
