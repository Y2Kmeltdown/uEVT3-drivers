/* Stateful EVT3 decoder (Prophesee EVT 3.0, 16-bit words, little-endian).
 *
 * Word type = top nibble:
 *   0x0 ADDR_Y   y[10:0]
 *   0x2 ADDR_X   x[10:0], pol[11]         -> emits 1 event at (x, y)
 *   0x3 VECT_BASE_X  base x[10:0], pol[11]
 *   0x4 VECT_12  12-bit mask, bit i -> event at base+i; base += 12
 *   0x5 VECT_8   8-bit mask (same, base += 8)
 *   0x6 TIME_LOW  t[11:0]
 *   0x8 TIME_HIGH t[11:0] -> t = (high << 12) | low, microseconds, 24-bit
 *   0xA EXT_TRIGGER
 *   0xE OTHERS: 12-bit subtype in the low bits. Seen on this camera:
 *         E0FF          per-timestamp-group marker (very frequent)
 *         E014 / E016   a pair; each is followed by F<payload> F000 7000
 *                       (CONTINUED words). The TIME_LOW step BACKWARDS by
 *                       ~150-1100 us occurs at these markers - see below.
 *   0x7/0xF CONTINUED payload words (skipped)
 *
 * TIMESTAMPS. Event time is a running 24-bit microsecond timeline advanced by
 * the step between consecutive TIME_LOW words, which is only known modulo 4096
 * us. TIME_HIGH is NOT used to build each timestamp: measured on this camera it
 * repeats constantly and its increments arrive up to ~0.5 ms BEFORE TIME_LOW
 * wraps, so (TIME_HIGH<<12)|TIME_LOW is up to 4096 us off around every
 * boundary. TIME_HIGH only syncs the timeline at the first word and resyncs
 * it when it disagrees (EVT3_RESYNC_*).
 *
 * Resolving the modular step (EVT3_AMBIG_*): small forward steps are taken as
 * they are, large ones are read as small backward steps, and the zone in
 * between is decided by which hypothesis lies nearer the TIME_HIGH-derived
 * time. Measured side by side on identical live data, this beat both a plain
 * signed-12-bit rule and a forward-biased one, but only by about 10%.
 *
 * The timeline is not monotonic: TIME_LOW steps back roughly every 4 ms (at
 * the E014/E016 markers), mostly 0.25-0.65 ms with a tail to ~3 ms, so a
 * time-windowed consumer needs a reorder allowance of a few ms (see
 * Evt3Stats.backMaxUs, and evt3_accum.h in the HOST_SS_EVT3_DECODE app).
 * Gaps of whole 4096 us periods (data missing from the stream, seen as
 * TIME_HIGH jumping by N while TIME_LOW carries on) are only visible through
 * TIME_HIGH and are caught by the immediate resync.
 *
 * KNOWN LIMITATION, NOT FIXED: the timeline can end up one 4096 us period
 * ahead of or behind TIME_HIGH around a boundary and stay wrong until the
 * persistence rule resyncs it (about 12 consecutive TIME_HIGH words). Observed
 * as roughly 10-15 resyncs per second and as events in the wrong 4 ms slot in
 * the worst seconds (order of 0-1% of events on a busy scene). I traced the
 * cause for large gaps but not for the boundary case. Windows much shorter
 * than ~4 ms will see it. Evt3Stats.hDiff / .resyncs / .ambig measure it.
 *
 * Decode state persists across calls, so a stream can be fed in arbitrary
 * word-aligned chunks. */
#ifndef EVT3_DECODE_H
#define EVT3_DECODE_H


#include <stdint.h>

#define EVT3_AB_TEST 1   /* TEMPORARY: A/B build against the previous decoder, remove after the drift work */

#define EVT3_AMBIG_LO_US    512    /* modular TIME_LOW steps below this: forward, taken as is         */
#define EVT3_AMBIG_HI_US    3584   /* ...at or above this: a backward step of (4096 - step) <= 512 us */
                                   /* in between: forward silence OR a bigger backward step; decided by
                                    * whichever hypothesis lies nearer the TIME_HIGH-derived time     */
#define EVT3_RESYNC_US      6144   /* |TIME_HIGH-derived - running timeline| beyond this: resync at once */
#define EVT3_RESYNC_SOFT_US 3072   /* beyond this, in the same direction for...        */
#define EVT3_RESYNC_RUN     12     /* ...this many consecutive TIME_HIGH words: resync (a real drift
                                    * persists; TIME_HIGH's own ~0.5 ms boundary lead is ~8 words) */
/* TIME_HIGH-anchored timestamps: T = (TIME_HIGH << 12) | TIME_LOW, except that
 * where TIME_HIGH is known to lead or lag TIME_LOW the period is chosen as the
 * candidate nearest the previous timestamp (see Evt3_PickTime). */
#define EVT3_LEAD_LO_US     2560   /* TIME_LOW at/above this: TIME_HIGH may already have advanced (T - 4096 possible) */
#define EVT3_LAG_HI_US      1024   /* TIME_LOW below this: TIME_HIGH may not have advanced yet (T + 4096 possible)     */
#define EVT3_PLAUS_US       3000   /* the alternative is only taken if it is within this of the previous timestamp     */

static inline int32_t Evt3_S24(uint32_t d) { return (int32_t)(d << 8) >> 8; }

/* Choose the 24-bit time for (th, lo) given the previous timestamp tPrev.
 * *k reports the choice: 0 = T-4096, 1 = T, 2 = T+4096. */
static inline uint32_t Evt3_PickTime(uint32_t th, uint32_t lo, uint32_t tPrev, uint32_t *k)
{
    uint32_t base = ((th << 12) | lo) & 0xFFFFFFu, alt;
    int32_t db = Evt3_S24(base - tPrev), da;

    *k = 1;
    if (lo >= EVT3_LEAD_LO_US)      alt = (base - 4096) & 0xFFFFFFu;
    else if (lo < EVT3_LAG_HI_US)   alt = (base + 4096) & 0xFFFFFFu;
    else                            return base;
    da = Evt3_S24(alt - tPrev);
    if (da < 0) da = -da;
    if (db < 0) db = -db;
    if (da < db && da < EVT3_PLAUS_US) { *k = (lo >= EVT3_LEAD_LO_US) ? 0u : 2u; return alt; }
    return base;
}

#define EVT3_WIDTH   1280
#define EVT3_HEIGHT  720

typedef struct {
    uint32_t t;        /* 24-bit sensor time, us */
    union {
        struct {
            uint16_t x;
            uint16_t yp;   /* y in bits 10:0, polarity in bit 15 */
        };
        uint32_t xy;       /* x | (yp << 16): the fast decoder writes both in one store */
    };
} Evt3Event;

/* Monotonic counters (never reset by the decoder). Rates are derived by the
 * caller diffing two snapshots. backMaxUs is the exception: it is a running
 * maximum the caller may reset to get a per-interval maximum. */
typedef struct {
    uint64_t events, onEvents;
    uint64_t badRange;          /* x/y outside the sensor: dropped, not emitted   */
    uint64_t markGroup;         /* E0FF words                                     */
    uint64_t markPairA, markPairB; /* E014 / E016 words (should stay ~equal)      */
    uint64_t otherWords;        /* unrecognised types (incl. E with other subtype) */
    uint64_t triggers;
    uint64_t backSteps;         /* TIME_LOW steps backwards (signed mod-4096)     */
    uint64_t resyncs;           /* timeline resynced to TIME_HIGH (large disagreement) */
    uint64_t ambig, ambigBack;  /* steps in the ambiguous zone / how many were resolved as backward */
    uint32_t backMaxUs;         /* largest backward step seen (resettable)        */
    uint32_t wraps;             /* 24-bit timestamp rollovers                     */
    /* Diagnostic: TIME_HIGH-derived time minus the running timeline, in 512 us
     * buckets: index = (diff + 4352) >> 9 clamped to 0..16, so bucket 8 is
     * "agrees" (|diff| < 256) and 16 is "TIME_HIGH one period ahead". */
    uint32_t hDiff[17];
    /* Timeline plausibility (identical measure for any decoder): for each TIME_LOW word,
     * lagBand counts those where the timestamp is 3.5-4.7 ms BEHIND the newest seen so
     * far - the signature of a one-period timestamp error (true back-steps top out ~3 ms).
     * tlWords is the denominator. gaps: |timestamp jump| > 5.2 ms. */
    uint64_t lagBand, tlWords, gaps;
    /* Modular TIME_LOW step (lo - previous lo) & 0xFFF in 256 us buckets: the first
     * TIME_LOW after an E014/E016 marker (dlM) versus every other one (dlN). */
    uint32_t dlM[16], dlN[16];
    uint32_t kChoice[3][8];     /* PickTime choices (T-4096 / T / T+4096) by TIME_LOW>>9 */
    /* Diagnostic: raw modular TIME_LOW step, (lo - previous lo) & 0xFFF, in
     * 128 us buckets (index step>>7, 0..31). Small = forward; near 4095 = small
     * backward step; mass around 2048 is the ambiguous zone. */
    uint32_t dlHist[32];
} Evt3Stats;

typedef struct {
    Evt3Stats st;
    uint16_t y, baseX, timeHigh, timeLow;
    uint8_t  basePol, haveTime;
    int16_t  mm;                /* signed run length of TIME_HIGH disagreement (see EVT3_RESYNC_RUN) */
    uint32_t tRun;              /* running 24-bit timeline (us): the timestamp of new events */
    uint32_t tMax;              /* newest timestamp seen (for the lagBand measure) */
    uint8_t  afterMark;         /* a marker word was seen since the last TIME_LOW */
} Evt3Decoder;

void Evt3_Init(Evt3Decoder *d);

/* Decode `len` bytes. Events are written to ring[(head++) & mask] (overwriting
 * the oldest: a stand-in for a real consumer, so the store cost is measured).
 * ring may be NULL to decode without storing. Returns events decoded.
 *
 * backSteps / backMaxUs count steps resolved as backward; on sparse scenes a
 * long forward silence can be mistaken for one, so treat them with care there. */
uint32_t Evt3_Decode(Evt3Decoder *d, const uint8_t *buf, uint32_t len,
                     Evt3Event *ring, uint32_t mask, uint32_t *head);

/* Straightforward reference implementation (state via the struct, per-event
 * range checks). Kept as the ground truth the fast decoders are verified
 * against; also the baseline for [BENCH]. */
uint32_t Evt3_DecodeRef(Evt3Decoder *d, const uint8_t *buf, uint32_t len,
                        Evt3Event *ring, uint32_t mask, uint32_t *head);

#ifdef EVT3_AB_TEST
uint32_t Evt3_DecodeLegacy(Evt3Decoder *d, const uint8_t *buf, uint32_t len,
                           Evt3Event *ring, uint32_t mask, uint32_t *head);
#endif

#endif
