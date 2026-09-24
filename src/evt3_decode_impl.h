#ifndef AMB_LO
#define AMB_LO EVT3_AMBIG_LO_US
#endif
#ifndef AMB_HI
#define AMB_HI EVT3_AMBIG_HI_US
#endif

/* Fast decode body, included by evt3_decode.c (with DECODE_NAME defined, built
 * at -O2). All decoder state lives in locals for the loop
 * (the uint16_t ring stores may alias d->..., which would otherwise force a
 * reload/store of every field on every event). The y check is hoisted to
 * ADDR_Y, the x check to once per vector word, counts use cpop. Results
 * (events, stats, ring contents) are identical to Evt3_DecodeRef - verified
 * by the [BENCH] fixture check in main.c. */

uint32_t DECODE_NAME(Evt3Decoder *d, const uint8_t *buf, uint32_t len,
                     Evt3Event *ring, uint32_t mask, uint32_t *head)
{
    const uint16_t *w = (const uint16_t *)buf;
    const uint16_t *end = w + (len >> 1);
    Evt3Stats *s = &d->st;
    static Evt3Event sink;
    uint32_t hd = *head, y = d->y, bx = d->baseX, pol = d->basePol;
    uint32_t th = d->timeHigh, tl = d->timeLow, t = d->tRun, have = d->haveTime;
    int32_t  mm = d->mm;
    uint32_t yOk = y < EVT3_HEIGHT, polBit = pol << 15;
    uint32_t n = 0, on = 0, bad = 0, mg = 0, ma = 0, mb = 0, oth = 0, trig = 0;
    uint32_t back = 0, resync = 0, wraps = 0, backMax = s->backMaxUs;
    uint32_t ambig = 0, ambigBack = 0;

    if (!ring) { ring = &sink; mask = 0; }

    while (w < end) {
        uint32_t v = *w++;
        if ((v >> 12) == 0) {                       /* ADDR_Y, then the ADDR_X run that follows it */
            /* On a busy scene almost every event is a Y word then an X word,
             * so the type alternates 0,2,0,2... - a strictly alternating
             * indirect jump (the switch below) defeats the CPU's predictor
             * and cost ~19 cycles/word. Direct branches here predict well. */
            y = v & 0x7FF;
            yOk = y < EVT3_HEIGHT;
            if (yOk) {
                while (w < end && (*w >> 12) == 2) {
                    uint32_t xw = *w++, x = xw & 0x7FF, p = (xw >> 11) & 1;
                    if (x >= EVT3_WIDTH) { bad++; continue; }
                    {
                        Evt3Event *e = &ring[hd++ & mask];
                        e->t = t; e->xy = x | ((y | (p << 15)) << 16);
                    }
                    n++; on += p;
                }
            } else {                                /* row out of range: drop its whole X run */
                while (w < end && (*w >> 12) == 2) { w++; bad++; }
            }
            continue;
        }
        /* E0FF (per-timestamp-group marker) and TIME_LOW are frequent enough that
         * direct branches beat the indirect switch on real streams (measured:
         * 6.1 vs 6.5 cyc/B live; a random synthetic mix favours the switch by
         * ~9%, but real Y/X/E0FF/TIME_LOW ordering is regular). */
        if (v == 0xE0FF) { mg++; continue; }
        if ((v >> 12) == 6) {                       /* TIME_LOW: running timeline, see Evt3_DecodeRef */
            uint32_t lo = v & 0xFFF;
            if (have) {
                int32_t step = (int32_t)((lo - tl) & 0xFFF), nt;   /* signed 12-bit step */
                s->dlHist[((lo - tl) & 0xFFF) >> 7]++;
                if (DECODE_MODE == 0) {
                    if (step > 2048) step -= 4096;               /* plain signed 12-bit (A/B baseline) */
                } else if (step >= AMB_LO) {
                    if (step >= AMB_HI) {
                        step -= 4096;
                    } else if (DECODE_MODE == 2) {  /* ambiguous: pick the hypothesis nearer the TIME_HIGH-derived time */
                        int32_t sc = (int32_t)(((((uint32_t)th << 12) | lo) - t) << 8) >> 8;
                        int32_t da = sc - step, db = sc - (step - 4096);
                        ambig++;
                        if ((db < 0 ? -db : db) < (da < 0 ? -da : da)) { step -= 4096; ambigBack++; }
                    }
                }
                if (step < 0) {
                    uint32_t b = (uint32_t)-step;
                    back++;
                    if (b > backMax) backMax = b;
                }
                nt = (int32_t)t + step;
                if (step > 0 && nt >= 0x1000000) wraps++;
                t = (uint32_t)nt & 0xFFFFFFu;
            } else {
                t = lo;
            }
            tl = lo;
            continue;
        }
        switch (v >> 12) {
        case 0x2: {                                 /* ADDR_X: single event */
            uint32_t x = v & 0x7FF, p = (v >> 11) & 1;
            if (x >= EVT3_WIDTH || !yOk) { bad++; break; }
            {
                Evt3Event *e = &ring[hd++ & mask];
                e->t = t; e->xy = x | ((y | (p << 15)) << 16);
            }
            n++; on += p;
            break;
        }
        case 0x3:                                   /* VECT_BASE_X */
            bx = v & 0x7FF;
            pol = (v >> 11) & 1;
            polBit = pol << 15;
            break;
        case 0x4:                                   /* VECT_12 */
        case 0x5: {                                 /* VECT_8  */
            uint32_t m = (v & 0x1000) ? (v & 0xFF) : (v & 0xFFF);
            uint32_t width = (v & 0x1000) ? 8 : 12;
            uint32_t cnt = (uint32_t)__builtin_popcount(m);
            if (yOk && bx + width <= EVT3_WIDTH) {  /* common case: whole word in range */
                uint32_t ypHi = (y | polBit) << 16;
                while (m) {
                    uint32_t b = (uint32_t)__builtin_ctz(m);
                    Evt3Event *e = &ring[hd++ & mask];
                    m &= m - 1;
                    e->t = t; e->xy = (bx + b) | ypHi;
                }
                n += cnt; on += pol ? cnt : 0;
            } else {                                /* rare: per-event range check */
                while (m) {
                    uint32_t b = (uint32_t)__builtin_ctz(m), x = bx + b;
                    m &= m - 1;
                    if (x >= EVT3_WIDTH || !yOk) { bad++; continue; }
                    {
                        Evt3Event *e = &ring[hd++ & mask];
                        e->t = t; e->xy = x | ((y | polBit) << 16);
                    }
                    n++; on += pol;
                }
            }
            bx = (bx + width) & 0xFFFF;                /* same 16-bit wrap as the reference */
            break;
        }
        case 0x8: {                                 /* TIME_HIGH: sync / resync only */
            uint32_t h = v & 0xFFF, cand = (h << 12) | tl;
            th = h;
            if (!have) {
                t = cand;
                have = 1;
            } else {
                int32_t diff = (int32_t)((cand - t) << 8) >> 8, bk = (diff + 4352) >> 9;
                s->hDiff[bk < 0 ? 0 : bk > 16 ? 16 : bk]++;
                if (diff > EVT3_RESYNC_SOFT_US)       mm = mm > 0 ? mm + 1 : 1;
                else if (diff < -EVT3_RESYNC_SOFT_US) mm = mm < 0 ? mm - 1 : -1;
                else                                  mm = 0;
#if defined(DECODE_CAP) && defined(EVT3_AB_TEST)
                if (mm == 1 || mm == -1) {          /* a disagreement episode starts: snapshot the words before it */
                    uint32_t nb = (uint32_t)(w - (const uint16_t *)buf), k;   /* words so far in this call (w is past this word) */
                    const uint16_t *src = (const uint16_t *)buf + (nb > EVT3_CAP_WORDS ? nb - EVT3_CAP_WORDS : 0);
                    sCapPend.n = (uint16_t)(nb > EVT3_CAP_WORDS ? EVT3_CAP_WORDS : nb);
                    for (k = 0; k < sCapPend.n; k++) sCapPend.w[k] = src[k];
                    sCapPend.diff0 = diff; sCapPend.tRun0 = t; sCapPend.tl0 = tl; sCapPend.h0 = h;
                    sCapPendValid = 1;
                }
#endif
                if (diff > EVT3_RESYNC_US || diff < -EVT3_RESYNC_US ||
                    mm >= EVT3_RESYNC_RUN || mm <= -EVT3_RESYNC_RUN) {
#if defined(DECODE_CAP) && defined(EVT3_AB_TEST)
                    if (sCapPendValid && gEvt3CapN < EVT3_CAP_MAX) {
                        sCapPend.diff1 = diff;
                        gEvt3Cap[gEvt3CapN++] = sCapPend;
                    }
                    sCapPendValid = 0;
#endif
                    t = cand; mm = 0; resync++;
                }
            }
            break;
        }
        case 0xA:
            trig++;
            break;
        case 0xE:                                   /* OTHERS */
            if (v == 0xE0FF)      mg++;
            else if (v == 0xE014) ma++;
            else if (v == 0xE016) mb++;
            else                  oth++;
            break;
        case 0x7:
        case 0xF:
            break;
        default:
            oth++;
            break;
        }
    }

    d->y = (uint16_t)y; d->baseX = (uint16_t)bx; d->basePol = (uint8_t)pol;
    d->timeHigh = (uint16_t)th; d->timeLow = (uint16_t)tl;
    d->tRun = t; d->haveTime = (uint8_t)have; d->mm = (int16_t)mm;
    *head = hd;
    s->events += n; s->onEvents += on; s->badRange += bad;
    s->markGroup += mg; s->markPairA += ma; s->markPairB += mb;
    s->otherWords += oth; s->triggers += trig;
    s->backSteps += back; s->resyncs += resync; s->wraps += wraps;
    s->ambig += ambig; s->ambigBack += ambigBack;
    s->backMaxUs = backMax;
    return n;
}
