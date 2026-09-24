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
            uint32_t lo = v & 0xFFF;
            if (d->haveTime) {
                /* signed 12-bit step from the previous TIME_LOW */
                int32_t step = (int32_t)((lo - d->timeLow) & 0xFFF), nt;
                s->dlHist[((lo - d->timeLow) & 0xFFF) >> 7]++;
                if (step >= EVT3_AMBIG_LO_US) {
                    if (step >= EVT3_AMBIG_HI_US) {
                        step -= 4096;
                    } else {        /* ambiguous: pick the hypothesis nearer the TIME_HIGH-derived time */
                        int32_t sc = (int32_t)(((((uint32_t)d->timeHigh << 12) | lo) - d->tRun) << 8) >> 8;
                        int32_t da = sc - step, db = sc - (step - 4096);
                        s->ambig++;
                        if ((db < 0 ? -db : db) < (da < 0 ? -da : da)) { step -= 4096; s->ambigBack++; }
                    }
                }
                if (step < 0) {
                    uint32_t back = (uint32_t)-step;
                    s->backSteps++;
                    if (back > s->backMaxUs) s->backMaxUs = back;
                }
                nt = (int32_t)d->tRun + step;
                if (step > 0 && nt >= 0x1000000) s->wraps++;        /* 24-bit rollover */
                d->tRun = (uint32_t)nt & 0xFFFFFFu;
            } else {
                d->tRun = lo;
            }
            d->timeLow = (uint16_t)lo;
            t = d->tRun;
            break;
        }
        case 0x8: {                                 /* TIME_HIGH */
            uint32_t h = v & 0xFFF, cand = (h << 12) | d->timeLow;
            d->timeHigh = (uint16_t)h;
            if (!d->haveTime) {
                d->tRun = cand;
                d->haveTime = 1;
            } else {
                int32_t diff = (int32_t)((cand - d->tRun) << 8) >> 8, bk = (diff + 4352) >> 9;
                s->hDiff[bk < 0 ? 0 : bk > 16 ? 16 : bk]++;
                if (diff > EVT3_RESYNC_SOFT_US)       d->mm = d->mm > 0 ? d->mm + 1 : 1;
                else if (diff < -EVT3_RESYNC_SOFT_US) d->mm = d->mm < 0 ? d->mm - 1 : -1;
                else                                  d->mm = 0;
                if (diff > EVT3_RESYNC_US || diff < -EVT3_RESYNC_US ||
                    d->mm >= EVT3_RESYNC_RUN || d->mm <= -EVT3_RESYNC_RUN) {
                    d->tRun = cand; d->mm = 0; s->resyncs++;
                }
            }
            t = d->tRun;
            break;
        }
        case 0xA:
            s->triggers++;
            break;
        case 0xE:                                   /* OTHERS */
            if (v == 0xE0FF)      s->markGroup++;
            else if (v == 0xE014) s->markPairA++;
            else if (v == 0xE016) s->markPairB++;
            else                  s->otherWords++;
            break;
        case 0x7:                                   /* CONTINUED_4 / _12: payload of a */
        case 0xF:                                   /* preceding OTHERS word, skipped  */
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
#ifdef EVT3_AB_TEST
Evt3Cap gEvt3Cap[EVT3_CAP_MAX];
uint8_t gEvt3CapN;
static Evt3Cap sCapPend;
static uint8_t sCapPendValid;
#endif

#pragma GCC push_options
#pragma GCC optimize("O2")
#define DECODE_MODE 2
#define DECODE_CAP 1
#define DECODE_NAME Evt3_Decode
#include "evt3_decode_impl.h"
#undef DECODE_NAME
#undef DECODE_MODE
#undef DECODE_CAP
#ifdef EVT3_AB_TEST
#define DECODE_MODE 2
#define AMB_LO 512
#define AMB_HI 3584
#define DECODE_NAME Evt3_Decode_M0
#include "evt3_decode_impl.h"
#undef DECODE_NAME
#undef DECODE_MODE
#undef AMB_LO
#undef AMB_HI
#define DECODE_MODE 2
#define AMB_LO 256
#define AMB_HI 3840
#define DECODE_NAME Evt3_Decode_M1
#include "evt3_decode_impl.h"
#undef DECODE_NAME
#undef DECODE_MODE
#undef AMB_LO
#undef AMB_HI
#endif
#pragma GCC pop_options
