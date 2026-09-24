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
    uint32_t tmax = d->tMax, lagBand = 0, tlw = 0;      /* same plausibility measure as the new decoder */
    uint32_t mkState = d->mkState, mkHavePrev = d->mkHavePrev, mkPay = d->mkPay, mkCur = d->mkCur, mkPrev = d->mkPrev;
    uint32_t cExact = 0, cNear = 0, cFar = 0, cPaySum = 0, cCntSum = 0;
    uint32_t yOk = y < EVT3_HEIGHT, polBit = pol << 15;
    uint32_t n = 0, on = 0, bad = 0, mg = 0, ma = 0, mb = 0, oth = 0, trig = 0;
    uint32_t back = 0, wraps = 0, backMax = s->backMaxUs;

    if (!ring) { ring = &sink; mask = 0; }

    while (w < end) {
        uint32_t v = *w++;
        if ((v >> 12) == 0) {                       /* ADDR_Y, then the ADDR_X run that follows it */
            /* On a busy scene almost every event is a Y word then an X word,
             * so the type alternates 0,2,0,2... - a strictly alternating
             * indirect jump (the switch below) defeats the CPU's predictor
             * and cost ~19 cycles/word. Direct branches here predict well. */
            y = v & 0x7FF;
            s->yOrig[(v >> 11) & 1]++;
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
        if ((v >> 12) == 6) {                       /* TIME_LOW: last TIME_HIGH + TIME_LOW (EVT3 spec) */
            uint32_t lo = v & 0xFFF, nt = (th << 12) | lo;
            int32_t dm;
            if (have) {
                int32_t dT = Evt3_S24(nt - t);
                if (dT < 0) {
                    uint32_t b = (uint32_t)-dT;
                    back++;
                    s->backPos[(((uintptr_t)w >> 1) & 511) >> 4]++;
                    if (b > backMax) backMax = b;
                }
            }
            t = nt;
            tl = lo;
            tlw++;
            if (!have) tmax = nt;
            dm = Evt3_S24(t - tmax);
            if (dm > 0) tmax = t;
            else if (-dm >= 3500 && -dm <= 4700) lagBand++;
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
        case 0x8: {                                 /* TIME_HIGH */
            uint32_t h = v & 0xFFF;
            if (have && h < th && (th - h) > 2048u) wraps++;
            if (h != th || !have) tl = 0;           /* as in Prophesee's decoder: TIME_LOW follows a change */
            th = h;
            t = ((h << 12) | tl) & 0xFFFFFFu;
            if (!have) { tmax = t; have = 1; }
            break;
        }
        case 0xA:
            trig++;
            break;
        case 0xE:                                   /* OTHERS */
            if (v == 0xE0FF)      mg++;
            else if (v == 0xE014) { ma++; mkState = 1; mkCur = (uint32_t)(s->events + s->badRange + n + bad); }
            else if (v == 0xE016) mb++;
            else                  oth++;
            break;
        case 0x7:
        case 0xF:
            if (mkState == 1 && (v >> 12) == 0xF)      { mkPay = v & 0xFFF; mkState = 2; }
            else if (mkState == 2 && (v >> 12) == 0xF) { mkPay |= (v & 0xFFF) << 12; mkState = 3; }
            else if (mkState == 3 && (v >> 12) == 0x7) {
                mkPay |= (v & 0xF) << 24;
                mkState = 0;
                if (mkHavePrev) {
                    uint32_t counted = mkCur - mkPrev;
                    int32_t diff = (int32_t)(mkPay - counted);
                    if (diff == 0) cExact++; else if (diff >= -8 && diff <= 8) cNear++;
                    else {
                        cFar++;
                        if (s->cntFarN < 8) { s->cntFarPay[s->cntFarN] = mkPay; s->cntFarCnt[s->cntFarN] = counted; s->cntFarN++; }
                    }
                    cPaySum += mkPay; cCntSum += counted;
                }
                mkPrev = mkCur; mkHavePrev = 1;
            } else mkState = 0;
            break;
        default:
            oth++;
            break;
        }
    }

    d->y = (uint16_t)y; d->baseX = (uint16_t)bx; d->basePol = (uint8_t)pol;
    d->timeHigh = (uint16_t)th; d->timeLow = (uint16_t)tl;
    d->tRun = t; d->haveTime = (uint8_t)have; d->tMax = tmax;
    d->mkState = (uint8_t)mkState; d->mkHavePrev = (uint8_t)mkHavePrev; d->mkPay = mkPay; d->mkCur = mkCur; d->mkPrev = mkPrev;
    *head = hd;
    s->events += n; s->onEvents += on; s->badRange += bad;
    s->markGroup += mg; s->markPairA += ma; s->markPairB += mb;
    s->otherWords += oth; s->triggers += trig;
    s->backSteps += back; s->wraps += wraps;
    s->lagBand += lagBand; s->tlWords += tlw;
    s->cntExact += cExact; s->cntNear += cNear; s->cntFar += cFar; s->cntPayloadSum += cPaySum; s->cntCountedSum += cCntSum;
    s->backMaxUs = backMax;
    return n;
}
