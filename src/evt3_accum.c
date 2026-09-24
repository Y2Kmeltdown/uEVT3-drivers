#include "evt3_accum.h"

#define ACC_PIXELS (ACC_W * ACC_H)

AccStats gAcc;

static int8_t   sBuf[2][ACC_PIXELS] __attribute__((aligned(4)));
static uint32_t sA;                         /* index of frame A (current); B is sA ^ 1 */
static uint32_t sStart;                     /* 24-bit start time of frame A */
static uint32_t sWin, sSlack;
static uint32_t sEv[2];                     /* events in A / B */
static uint32_t sAct[2];                    /* non-zero pixels in A / B, maintained per event */
static uint8_t  sStarted;
static int32_t  sMaxR;                      /* newest event time seen, relative to sStart */
static AccFrameFn sCb;

void Acc_Init(uint32_t windowUs, uint32_t slackUs, AccFrameFn onFrame)
{
    uint32_t i;
    uint32_t *p = (uint32_t *)sBuf;
    for (i = 0; i < sizeof(sBuf) / 4; i++) p[i] = 0;
    sA = 0; sStart = 0; sStarted = 0; sEv[0] = sEv[1] = 0; sAct[0] = sAct[1] = 0; sMaxR = 0;
    sWin = windowUs ? windowUs : 1;
    sSlack = slackUs;
    sCb = onFrame;
    gAcc = (AccStats){0};
}

/* Emit frame A, then make B the new A and recycle A's (cleared) buffer as B. */
static void CloseA(void)
{
    AccFrame f;
    uint32_t i;
    uint32_t *p;

    f.px = sBuf[sA]; f.startT = sStart;
    f.events = sEv[0];                      /* sEv[0] is always frame A's count, sEv[1] B's */
    f.activePx = sAct[0];                   /* sAct[0] is always frame A's count */
    gAcc.frames++;
    gAcc.activePxSum += f.activePx;
    if (sCb) sCb(&f);

    p = (uint32_t *)sBuf[sA];
    for (i = 0; i < ACC_PIXELS / 4; i++) p[i] = 0;
    sA ^= 1;
    sEv[0] = sEv[1]; sEv[1] = 0;
    sAct[0] = sAct[1]; sAct[1] = 0;
    sStart = (sStart + sWin) & 0xFFFFFFu;
    sMaxR -= (int32_t)sWin;
}

/* V0: the original single-function implementation (CloseA() inside the loop).
 * Kept for the [BENCH] equivalence/timing comparison against the restructured
 * versions below. The hot loop keeps all state in locals: the int8 pixel store is a char
 * store, which the compiler must assume may alias any global, so globals
 * would be reloaded/stored around every event. State is written back to the
 * globals only around CloseA() (rare) and at the end. */
void Acc_ConsumeV0(const Evt3Event *ring, uint32_t mask, uint32_t head0, uint32_t n)
{
    uint32_t i;
    uint32_t start = sStart, win = sWin, slack = sSlack;
    int8_t  *bufA = sBuf[sA], *bufB = sBuf[sA ^ 1];
    uint32_t evA = sEv[0], evB = sEv[1], actA = sAct[0], actB = sAct[1];
    int32_t  maxr = sMaxR;
    uint32_t cnt = 0, late = 0, lateMax = gAcc.lateMaxUs, lagMax = gAcc.lagMaxUs;
    uint32_t started = sStarted;

    for (i = 0; i < n; i++) {
        const Evt3Event *e = &ring[(head0 + i) & mask];
        uint32_t t = e->t & 0xFFFFFFu;
        int32_t  r;

        if (!started) { start = t; started = 1; maxr = 0; }
        r = (int32_t)((t - start) << 8) >> 8;           /* signed 24-bit distance from frame start */

        while (r >= (int32_t)(win + slack)) {           /* past A's slack: A is complete */
            sStart = start; sEv[0] = evA; sEv[1] = evB; sAct[0] = actA; sAct[1] = actB; sMaxR = maxr; sStarted = 1;
            gAcc.events += cnt; cnt = 0;
            CloseA();                                   /* may call back into the application */
            start = sStart; evA = sEv[0]; evB = sEv[1]; actA = sAct[0]; actB = sAct[1]; maxr = sMaxR;
            bufA = sBuf[sA]; bufB = sBuf[sA ^ 1];
            r -= (int32_t)win;
            if (r >= (int32_t)(win + slack) && evA == 0) {          /* nothing buffered: skip the silence */
                uint32_t skip = (uint32_t)r / win;
                start = (start + skip * win) & 0xFFFFFFu;
                r    -= (int32_t)(skip * win);
                maxr -= (int32_t)(skip * win);
                gAcc.framesSkipped += skip;
            }
        }

        if (r > maxr) maxr = r;
        else { uint32_t lag = (uint32_t)(maxr - r); if (lag > lagMax) lagMax = lag; }

        if (r < 0) {                                    /* older than the open frame: too late */
            uint32_t lateBy = (uint32_t)-r;
            late++;
            if (lateBy > lateMax) lateMax = lateBy;
            continue;
        }
        {
            uint32_t inB = (r >= (int32_t)win);                 /* A, or B for the slack region */
            int8_t  *fb = inB ? bufB : bufA;
            uint32_t xy = e->xy;
            uint32_t x = xy & 0xFFFF, yp = xy >> 16, y = yp & 0x7FF;
            uint32_t idx = (y >> ACC_SHIFT) * ACC_W + (x >> ACC_SHIFT);
            int32_t  v = fb[idx];
            int32_t  nv = v + (int32_t)((yp >> 14) & 2) - 1;    /* polarity bit 15: +1 ON, -1 OFF, branch-free */

            if (nv > 127 || nv < -127) nv = v;                  /* saturate (rare) */
            fb[idx] = (int8_t)nv;
            {   /* active-pixel bookkeeping: 0 -> non-zero adds one, non-zero -> 0 removes one */
                uint32_t delta = (uint32_t)(v == 0) - (uint32_t)(nv == 0);
                if (inB) { evB++; actB += delta; } else { evA++; actA += delta; }
            }
            cnt++;
        }
    }

    sStart = start; sEv[0] = evA; sEv[1] = evB; sAct[0] = actA; sAct[1] = actB; sMaxR = maxr; sStarted = (uint8_t)started;
    gAcc.events += cnt; gAcc.late += late; gAcc.lateMaxUs = lateMax; gAcc.lagMaxUs = lagMax;
}

/* ---- Restructured hot path (see evt3_accum_impl.h) ------------------------ */

/* Close frames until an event with 24-bit time t fits the open frame A (plus
 * its slack), skipping silences in O(1). The slow path: uses the globals. */
static void AdvanceTo(uint32_t t)
{
    for (;;) {
        int32_t r = (int32_t)((t - sStart) << 8) >> 8;
        if (r < (int32_t)(sWin + sSlack)) break;
        CloseA();                                       /* may call back into the application */
        r = (int32_t)((t - sStart) << 8) >> 8;
        if (r >= (int32_t)(sWin + sSlack) && sEv[0] == 0) {     /* nothing buffered: skip the silence */
            uint32_t skip = (uint32_t)r / sWin;
            sStart = (sStart + skip * sWin) & 0xFFFFFFu;
            sMaxR -= (int32_t)(skip * sWin);
            gAcc.framesSkipped += skip;
        }
    }
}

#pragma GCC push_options
#pragma GCC optimize("Os")
#define ACC_NAME Acc_ConsumeV1_Os
#include "evt3_accum_impl.h"
#undef ACC_NAME
#pragma GCC pop_options

#pragma GCC push_options
#pragma GCC optimize("O2")
#define ACC_NAME Acc_ConsumeV1_O2
#include "evt3_accum_impl.h"
#undef ACC_NAME
#pragma GCC pop_options

/* Fused decode + accumulate (single pass over the raw words): see evt3_accum_fused_impl.h. */
#pragma GCC push_options
#pragma GCC optimize("O2")
#include "evt3_accum_fused_impl.h"
#pragma GCC pop_options

/* FNV-1a over both frame buffers and all state: two runs that produce the same
 * checksum produced the same frames and statistics. */
uint32_t Acc_Checksum(void)
{
    uint32_t h = 2166136261u, i;
    const uint32_t *p = (const uint32_t *)sBuf;
    const uint32_t scal[] = { sA, sStart, sEv[0], sEv[1], sAct[0], sAct[1], (uint32_t)sMaxR, sStarted,
                              (uint32_t)gAcc.frames, (uint32_t)gAcc.framesSkipped, (uint32_t)gAcc.events,
                              (uint32_t)gAcc.late, (uint32_t)gAcc.activePxSum, gAcc.lateMaxUs, gAcc.lagMaxUs };
    for (i = 0; i < sizeof(sBuf) / 4; i++) h = (h ^ p[i]) * 16777619u;
    for (i = 0; i < sizeof(scal) / 4; i++) h = (h ^ scal[i]) * 16777619u;
    return h;
}

/* The consumer the application calls. */
void Acc_Consume(const Evt3Event *ring, uint32_t mask, uint32_t head0, uint32_t n)
{
    Acc_ConsumeV1_O2(ring, mask, head0, n);
}
