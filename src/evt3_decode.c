#include "evt3_decode.h"

void Evt3_Init(Evt3Decoder *d)
{
    uint8_t *p = (uint8_t *)d;
    uint32_t i;
    for (i = 0; i < sizeof(*d); i++) p[i] = 0;
}

/* Emit one event; inlined into the decode loop. */
#define EMIT(XV, POL)                                                       \
    do {                                                                    \
        uint32_t xv_ = (XV);                                                \
        if (xv_ >= EVT3_WIDTH || d->y >= EVT3_HEIGHT) { s->badRange++; }    \
        else {                                                              \
            if (ring) {                                                     \
                Evt3Event *e_ = &ring[(*head)++ & mask];                    \
                e_->t = t; e_->x = (uint16_t)xv_;                           \
                e_->yp = (uint16_t)(d->y | ((POL) ? 0x8000u : 0));          \
            }                                                               \
            n++; on += (POL);                                               \
        }                                                                   \
    } while (0)

uint32_t Evt3_DecodeRef(Evt3Decoder *d, const uint8_t *buf, uint32_t len,
                     Evt3Event *ring, uint32_t mask, uint32_t *head)
{
    const uint16_t *w = (const uint16_t *)buf;
    Evt3Stats *s = &d->st;
    uint32_t nw = len >> 1, i, n = 0, on = 0;
    uint32_t t = d->tRun;

    for (i = 0; i < nw; i++) {
        uint32_t v = w[i];
        switch (v >> 12) {
        case 0x0:                                   /* ADDR_Y */
            d->y = (uint16_t)(v & 0x7FF);
            s->yOrig[(v >> 11) & 1]++;
            break;
        case 0x2: {                                 /* ADDR_X: single event */
            uint32_t pol = (v >> 11) & 1;
            EMIT(v & 0x7FF, pol);
            break;
        }
        case 0x3:                                   /* VECT_BASE_X */
            d->baseX = (uint16_t)(v & 0x7FF);
            d->basePol = (uint8_t)((v >> 11) & 1);
            break;
        case 0x4: {                                 /* VECT_12 */
            uint32_t m = v & 0xFFF, bx = d->baseX, pol = d->basePol;
            while (m) {
                uint32_t b = (uint32_t)__builtin_ctz(m);
                m &= m - 1;
                EMIT(bx + b, pol);
            }
            d->baseX = (uint16_t)(bx + 12);
            break;
        }
        case 0x5: {                                 /* VECT_8 */
            uint32_t m = v & 0xFF, bx = d->baseX, pol = d->basePol;
            while (m) {
                uint32_t b = (uint32_t)__builtin_ctz(m);
                m &= m - 1;
                EMIT(bx + b, pol);
            }
            d->baseX = (uint16_t)(bx + 8);
            break;
        }
        case 0x6: {                                 /* TIME_LOW */
            uint32_t lo = v & 0xFFF, nt = ((uint32_t)d->timeHigh << 12) | lo;
            if (d->haveTime) {
                int32_t dT = Evt3_S24(nt - d->tRun);
                if (dT < 0) {
                    s->backSteps++;
                    s->backPos[(((uintptr_t)&w[i + 1] >> 1) & 511) >> 4]++;
                    if ((uint32_t)-dT > s->backMaxUs) s->backMaxUs = (uint32_t)-dT;
                }
            }
            d->tRun = nt;
            d->timeLow = (uint16_t)lo;
            s->tlWords++;
            if (!d->haveTime) d->tMax = nt;
            {
                int32_t dm = Evt3_S24(d->tRun - d->tMax);
                if (dm > 0) d->tMax = d->tRun;
                else if (-dm >= 3500 && -dm <= 4700) s->lagBand++;
            }
            t = d->tRun;
            break;
        }
        case 0x8: {                                 /* TIME_HIGH */
            uint32_t h = v & 0xFFF;
            if (d->haveTime && h < d->timeHigh && (uint32_t)(d->timeHigh - h) > 2048u)
                s->wraps++;                         /* 24-bit rollover */
            if (h != d->timeHigh || !d->haveTime)
                d->timeLow = 0;                     /* as in Prophesee's decoder: TIME_LOW follows a change */
            d->timeHigh = (uint16_t)h;
            d->tRun = ((h << 12) | d->timeLow) & 0xFFFFFFu;
            if (!d->haveTime) { d->tMax = d->tRun; d->haveTime = 1; }
            t = d->tRun;
            break;
        }
        case 0xA:
            s->triggers++;
            break;
        case 0xE:                                   /* OTHERS */
            if (v == 0xE0FF)      s->markGroup++;
            else if (v == 0xE014) { s->markPairA++; d->mkState = 1; d->mkCur = (uint32_t)(s->events + s->badRange + n); }
            else if (v == 0xE016) s->markPairB++;
            else                  s->otherWords++;
            break;
        case 0x7:                                   /* CONTINUED_4 / _12: payload of a preceding OTHERS word */
        case 0xF:
            if (d->mkState == 1 && (v >> 12) == 0xF)      { d->mkPay = v & 0xFFF; d->mkState = 2; }
            else if (d->mkState == 2 && (v >> 12) == 0xF) { d->mkPay |= (v & 0xFFF) << 12; d->mkState = 3; }
            else if (d->mkState == 3 && (v >> 12) == 0x7) {
                d->mkPay |= (v & 0xF) << 24;
                d->mkState = 0;
                if (d->mkHavePrev) {
                    uint32_t counted = d->mkCur - d->mkPrev;
                    int32_t diff = (int32_t)(d->mkPay - counted);
                    if (diff == 0) s->cntExact++; else if (diff >= -8 && diff <= 8) s->cntNear++;
                    else {
                        s->cntFar++;
                        if (s->cntFarN < 8) { s->cntFarPay[s->cntFarN] = d->mkPay; s->cntFarCnt[s->cntFarN] = counted; s->cntFarN++; }
                    }
                    s->cntPayloadSum += d->mkPay; s->cntCountedSum += counted;
                }
                d->mkPrev = d->mkCur; d->mkHavePrev = 1;
            } else d->mkState = 0;
            break;
        default:                                    /* 0x1, 0x9, 0xB-0xD: not seen */
            s->otherWords++;
            break;
        }
    }
    s->events += n;
    s->onEvents += on;
    return n;
}

/* ---- Production decoder ---------------------------------------------------
 * Body in evt3_decode_impl.h, built at -O2 whatever the project's default
 * (-Os): measured 6.1 cyc/B vs 12.2 for Evt3_DecodeRef on live busy-scene
 * data (see [BENCH] in main.c), and -O3 was no better. */
#pragma GCC push_options
#pragma GCC optimize("O2")
#define DECODE_NAME Evt3_Decode
#include "evt3_decode_impl.h"
#undef DECODE_NAME
#pragma GCC pop_options
