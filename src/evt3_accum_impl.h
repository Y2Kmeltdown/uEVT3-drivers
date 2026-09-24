/* Accumulator hot path, included once per compiler-optimisation variant from
 * evt3_accum.c with ACC_NAME defined (Acc_Consume<suffix>).
 *
 * Structure: the per-event loop (ConsumeRun) contains NO calls. It runs until
 * an event needs a frame closed, then returns its index; the caller advances
 * the frames (slow path, uses globals, may call the application's callback)
 * and re-enters. Keeping the loop call-free lets the compiler hold all its
 * state in registers: the previous single-function version, with CloseA()
 * inside the loop, spilled the loop state to the stack and recomputed
 * win+slack for every event.
 *
 * State is loaded from the module globals on entry and written back on exit.
 * The pixel store is a char store, which the compiler must assume may alias
 * any global, so nothing global is touched inside the loop. */

#define ACC_CAT_(a, b) a##b
#define ACC_CAT(a, b)  ACC_CAT_(a, b)

static uint32_t ACC_CAT(ACC_NAME, _Run)(const Evt3Event *ring, uint32_t mask, uint32_t head0,
                                        uint32_t i, uint32_t n)
{
    const uint32_t start = sStart, win = sWin, lim = sWin + sSlack;
    int8_t *const bufA = sBuf[sA], *const bufB = sBuf[sA ^ 1];
    uint32_t cnt = 0, cntB = 0, actA = sAct[0], actB = sAct[1];
    uint32_t late = 0, lateMax = gAcc.lateMaxUs, lagMax = gAcc.lagMaxUs;
    int32_t  maxr = sMaxR;

    for (; i < n; i++) {
        const Evt3Event *e = &ring[(head0 + i) & mask];
        int32_t r = (int32_t)(((e->t & 0xFFFFFFu) - start) << 8) >> 8;   /* signed 24-bit distance from frame start */
        int32_t nm;
        uint32_t lag;

        if (r >= (int32_t)lim) break;                   /* past A's slack: caller must close A */

        nm  = maxr > r ? maxr : r;                      /* newest time seen (branch-free) */
        lag = (uint32_t)(nm - r);                       /* how far behind the newest this event is */
        maxr = nm;
        lagMax = lagMax > lag ? lagMax : lag;

        if (r < 0) {                                    /* older than the open frame: too late */
            late++;
            if ((uint32_t)-r > lateMax) lateMax = (uint32_t)-r;
            continue;
        }
        {
            uint32_t inB = (r >= (int32_t)win);         /* A, or B for the slack region */
            int8_t  *fb = inB ? bufB : bufA;
            uint32_t xy = e->xy;
            uint32_t x = xy & 0xFFFF, yp = xy >> 16, y = yp & 0x7FF;
            uint32_t idx = (y >> ACC_SHIFT) * ACC_W + (x >> ACC_SHIFT);
            int32_t  v = fb[idx];
            int32_t  nv = v + (int32_t)((yp >> 14) & 2) - 1;    /* polarity bit 15: +1 ON, -1 OFF, branch-free */
            uint32_t delta;

            if (nv > 127 || nv < -127) nv = v;                  /* saturate (rare) */
            fb[idx] = (int8_t)nv;
            delta = (uint32_t)(v == 0) - (uint32_t)(nv == 0);   /* 0 -> non-zero: +1, non-zero -> 0: -1 */
            cnt++;
            if (inB) { cntB++; actB += delta; } else { actA += delta; }
        }
    }

    sMaxR = maxr;
    sEv[0] += cnt - cntB; sEv[1] += cntB;
    sAct[0] = actA; sAct[1] = actB;
    gAcc.events += cnt; gAcc.late += late; gAcc.lateMaxUs = lateMax; gAcc.lagMaxUs = lagMax;
    return i;
}

void ACC_NAME(const Evt3Event *ring, uint32_t mask, uint32_t head0, uint32_t n)
{
    uint32_t i = 0;

    if (!sStarted && n) {                               /* first event of the stream sets frame A's start */
        sStart = ring[head0 & mask].t & 0xFFFFFFu;
        sStarted = 1;
        sMaxR = 0;
    }
    while (i < n) {
        i = ACC_CAT(ACC_NAME, _Run)(ring, mask, head0, i, n);
        if (i < n) AdvanceTo(ring[(head0 + i) & mask].t & 0xFFFFFFu);
    }
}
