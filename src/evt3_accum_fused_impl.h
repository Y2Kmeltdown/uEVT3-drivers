/* Fused decode + accumulate, included once by evt3_accum.c (needs its statics and AdvanceTo).
 *
 * Evt3_Decode() followed by Acc_Consume() writes every event to a ring (8 bytes) and reads it back, and
 * repeats the per-event time arithmetic (frame-close check, lateness, which buffer) for events that all
 * share one timestamp. This does the same job in a single pass over the raw words:
 *   - events go straight from the EVT3 words into the frame buffer, no event ring;
 *   - everything that depends only on the timestamp is done ONCE per timestamp group, at the first event
 *     after a TIME_LOW / TIME_HIGH word (lazily, so a time word with no events after it changes nothing,
 *     exactly as with the ring version, which never saw such words);
 *   - the row offset is computed once per ADDR_Y word.
 * The result (frames, statistics, decoder timeline state) is identical to the two-step path; [BENCH] in
 * the example app checks that on live and synthetic data.
 *
 * Not maintained here: the decoder's diagnostics (lagBand/tlWords, the E014 event-count check, backPos,
 * yOrig). Use Evt3_Decode() + Acc_Consume() when you want those. Basic counters (events, onEvents,
 * badRange, markGroup, triggers, backSteps/backMaxUs, wraps) are kept.
 *
 * Keeps the decoder's rule for E014/E016/other words: they are recognised only to be skipped. */

#define FZ_FLUSH() do {                                                                      \
        sEv[0] += cnt - cntB; sEv[1] += cntB; sAct[0] = actA; sAct[1] = actB; sMaxR = maxr;  \
        gAcc.events += cnt; gAcc.late += late; gAcc.lateMaxUs = lateMax; gAcc.lagMaxUs = lagMax; \
        cnt = 0; cntB = 0; late = 0;                                                         \
    } while (0)

#define FZ_RELOAD() do {                                                                     \
        start = sStart; bufA = sBuf[sA]; bufB = sBuf[sA ^ 1]; actA = sAct[0]; actB = sAct[1]; \
        maxr = sMaxR; lateMax = gAcc.lateMaxUs; lagMax = gAcc.lagMaxUs;                      \
    } while (0)

/* The timestamp-dependent part of accumulating an event, done at the first event of a timestamp group. */
#define FZ_GROUP_SETUP() do {                                                                \
        int32_t r_, nm_;                                                                     \
        uint32_t lag_;                                                                       \
        fresh = 0;                                                                           \
        if (!sStarted) { sStarted = 1; sStart = start = t; maxr = 0; }   /* first event sets frame A's start */ \
        r_ = Evt3_S24(t - start);                                                            \
        if (r_ >= (int32_t)lim) {                            /* past A's slack: close frames (slow path) */ \
            FZ_FLUSH(); AdvanceTo(t); FZ_RELOAD();                                           \
            r_ = Evt3_S24(t - start);                                                        \
        }                                                                                    \
        nm_ = maxr > r_ ? maxr : r_;                                                         \
        lag_ = (uint32_t)(nm_ - r_);                                                         \
        lagMax = lagMax > lag_ ? lagMax : lag_;                                              \
        maxr = nm_;                                                                          \
        if (r_ < 0) {                                        /* older than the open frame: too late */ \
            fb = 0;                                                                          \
            if ((uint32_t)-r_ > lateMax) lateMax = (uint32_t)-r_;                            \
        } else {                                                                             \
            inB = (uint32_t)(r_ >= (int32_t)win);                                            \
            fb = inB ? bufB : bufA;                                                          \
        }                                                                                    \
    } while (0)

/* One event at column XV with polarity PV (0/1), in the row given by rowOff. */
#define FZ_EVENT(XV, PV) do {                                                                \
        if (fb) {                                                                            \
            uint32_t idx_ = rowOff + ((XV) >> ACC_SHIFT);                                    \
            int32_t v_ = fb[idx_];                                                           \
            int32_t nv_ = v_ + (int32_t)((PV) << 1) - 1;                                     \
            uint32_t dl_;                                                                    \
            if (nv_ > 127 || nv_ < -127) nv_ = v_;                                           \
            fb[idx_] = (int8_t)nv_;                                                          \
            dl_ = (uint32_t)(v_ == 0) - (uint32_t)(nv_ == 0);                                \
            cnt++;                                                                           \
            if (inB) { cntB++; actB += dl_; } else { actA += dl_; }                          \
        } else {                                                                             \
            late++;                                                                          \
        }                                                                                    \
    } while (0)

uint32_t Acc_DecodeConsume(Evt3Decoder *d, const uint8_t *buf, uint32_t len)
{
    const uint16_t *w = (const uint16_t *)buf;
    const uint16_t *end = w + (len >> 1);
    Evt3Stats *s = &d->st;
    uint32_t y = d->y, bx = d->baseX, pol = d->basePol;
    uint32_t th = d->timeHigh, tl = d->timeLow, t = d->tRun, have = d->haveTime;
    uint32_t yOk = y < EVT3_HEIGHT, rowOff = (y >> ACC_SHIFT) * ACC_W;
    uint32_t n = 0, on = 0, bad = 0, mg = 0, trig = 0, oth = 0, ma = 0, mb = 0;
    uint32_t back = 0, wraps = 0, backMax = s->backMaxUs;
    /* accumulator state (see evt3_accum_impl.h for why it lives in locals) */
    const uint32_t win = sWin, lim = sWin + sSlack;
    uint32_t start = sStart;
    int8_t *bufA = sBuf[sA], *bufB = sBuf[sA ^ 1], *fb = 0;
    uint32_t cnt = 0, cntB = 0, actA = sAct[0], actB = sAct[1];
    uint32_t late = 0, lateMax = gAcc.lateMaxUs, lagMax = gAcc.lagMaxUs;
    uint32_t inB = 0, fresh = 1;                       /* fresh: the group setup has not run for the current time */
    int32_t maxr = sMaxR;

    while (w < end) {
        uint32_t v = *w++;

        if ((v >> 12) == 0) {                          /* ADDR_Y, then the ADDR_X run that follows it */
            y = v & 0x7FF;
            yOk = y < EVT3_HEIGHT;
            rowOff = (y >> ACC_SHIFT) * ACC_W;
            if (yOk) {
                while (w < end && (*w >> 12) == 2) {
                    uint32_t xw = *w++, x = xw & 0x7FF, p = (xw >> 11) & 1;
                    if (x >= EVT3_WIDTH) { bad++; continue; }
                    if (fresh) FZ_GROUP_SETUP();
                    FZ_EVENT(x, p);
                    n++; on += p;
                }
            } else {
                while (w < end && (*w >> 12) == 2) { w++; bad++; }
            }
            continue;
        }
        if (v == 0xE0FF) { mg++; continue; }
        if ((v >> 12) == 6) {                          /* TIME_LOW */
            uint32_t nt = (th << 12) | (v & 0xFFF);
            if (have) {
                int32_t dT = Evt3_S24(nt - t);
                if (dT < 0) { uint32_t b = (uint32_t)-dT; back++; if (b > backMax) backMax = b; }
            }
            t = nt;
            tl = v & 0xFFF;
            fresh = 1;
            continue;
        }
        /* The remaining types, most frequent first, as direct branches: the indirect jump of a switch
         * mispredicts badly on this core when the type changes word to word (about 70% of words on a
         * busy scene), a chain of conditional branches costs far less. */
        {
            uint32_t ty = v >> 12;

            if (ty == 2) {                                 /* ADDR_X on its own (no Y directly before it) */
                uint32_t x = v & 0x7FF, p = (v >> 11) & 1;
                if (x >= EVT3_WIDTH || !yOk) { bad++; continue; }
                if (fresh) FZ_GROUP_SETUP();
                FZ_EVENT(x, p);
                n++; on += p;
                continue;
            }
            if ((ty & 0xE) == 4) {                         /* VECT_12 (4) or VECT_8 (5) */
                uint32_t m = (ty & 1) ? (v & 0xFF) : (v & 0xFFF);
                uint32_t width = (ty & 1) ? 8 : 12;
                if (yOk && bx + width <= EVT3_WIDTH) {     /* common case: the whole word is in range */
                    if (m) {
                        uint32_t cntv = (uint32_t)__builtin_popcount(m);
                        if (fresh) FZ_GROUP_SETUP();
                        while (m) {
                            uint32_t b = (uint32_t)__builtin_ctz(m);
                            m &= m - 1;
                            FZ_EVENT(bx + b, pol);
                        }
                        n += cntv; on += pol ? cntv : 0;
                    }
                } else {                                   /* rare: per-event range check */
                    while (m) {
                        uint32_t b = (uint32_t)__builtin_ctz(m), x = bx + b;
                        m &= m - 1;
                        if (x >= EVT3_WIDTH || !yOk) { bad++; continue; }
                        if (fresh) FZ_GROUP_SETUP();
                        FZ_EVENT(x, pol);
                        n++; on += pol;
                    }
                }
                bx = (bx + width) & 0xFFFF;
                continue;
            }
            if (ty == 3) {                                 /* VECT_BASE_X */
                bx = v & 0x7FF;
                pol = (v >> 11) & 1;
                continue;
            }
            if (ty == 8) {                                 /* TIME_HIGH */
                uint32_t h = v & 0xFFF;
                if (have && h < th && (th - h) > 2048u) wraps++;
                if (h != th || !have) tl = 0;
                th = h;
                t = ((h << 12) | tl) & 0xFFFFFFu;
                have = 1;
                fresh = 1;
                continue;
            }
        }
        switch (v >> 12) {                                 /* rare types */
        case 0xA:
            trig++;
            break;
        case 0xE:                                      /* OTHERS: counted, payload words skipped */
            if (v == 0xE014) ma++;
            else if (v == 0xE016) mb++;
            else oth++;
            break;
        case 0x7:
        case 0xF:                                      /* CONTINUED payload */
            break;
        default:
            oth++;
            break;
        }
    }

    FZ_FLUSH();
    d->y = (uint16_t)y; d->baseX = (uint16_t)bx; d->basePol = (uint8_t)pol;
    d->timeHigh = (uint16_t)th; d->timeLow = (uint16_t)tl;
    d->tRun = t; d->haveTime = (uint8_t)have;
    s->events += n; s->onEvents += on; s->badRange += bad;
    s->markGroup += mg; s->markPairA += ma; s->markPairB += mb;
    s->otherWords += oth; s->triggers += trig;
    s->backSteps += back; s->wraps += wraps; s->backMaxUs = backMax;
    return n;
}

#undef FZ_FLUSH
#undef FZ_RELOAD
#undef FZ_GROUP_SETUP
#undef FZ_EVENT
