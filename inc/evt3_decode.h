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
 * the signed 12-bit step between consecutive TIME_LOW words (assumes the true
 * step is < 2048 us). TIME_HIGH is NOT used to build each timestamp: measured
 * on this camera it repeats constantly and its increments arrive up to ~0.5 ms
 * BEFORE TIME_LOW wraps, so (TIME_HIGH<<12)|TIME_LOW is up to 4096 us off
 * around every boundary. TIME_HIGH only syncs the timeline at the first word
 * and resyncs it when it disagrees persistently (EVT3_RESYNC_*).
 *
 * The timeline is not monotonic: TIME_LOW steps back roughly every 4 ms (at
 * the E014/E016 markers), typically 0.15-1.5 ms, so a time-windowed consumer
 * needs a reorder allowance of ~2.5 ms (see Evt3Stats.backMaxUs, and
 * evt3_accum.h in the HOST_SS_EVT3_DECODE app for one way to do it).
 *
 * KNOWN LIMITATION: backward steps near or beyond 2048 us are ambiguous with
 * a forward wrap, so the timeline can occasionally drift by whole 4096 us
 * periods until TIME_HIGH resyncs it. Measured on a very busy scene: about
 * 0-1% of events land in the wrong 4 ms slot in the worst seconds, none in
 * most. Not fixed; a consumer with a window much shorter than ~4 ms will see
 * it. Tune EVT3_RESYNC_RUN / EVT3_RESYNC_SOFT_US for your scene.
 *
 * Decode state persists across calls, so a stream can be fed in arbitrary
 * word-aligned chunks. */
#ifndef EVT3_DECODE_H
#define EVT3_DECODE_H

#define EVT3_AB_TEST 1   /* TEMPORARY: A/B build, remove after the drift investigation */

#include <stdint.h>

#define EVT3_AMBIG_LO_US    1024   /* modular TIME_LOW steps below this: forward, taken as is        */
#define EVT3_AMBIG_HI_US    3072   /* ...at or above this: a backward step of (4096 - step) <= 1023  */
                                   /* in between: forward silence OR a big backward step; decided by
                                    * whichever hypothesis lies nearer the TIME_HIGH-derived time    */
#define EVT3_RESYNC_US      6144   /* |TIME_HIGH-derived - running timeline| beyond this: resync at once */
#define EVT3_RESYNC_SOFT_US 3072   /* beyond this, in the same direction for...        */
#define EVT3_RESYNC_RUN     12     /* ...this many consecutive TIME_HIGH words: resync (a real drift
                                    * persists; TIME_HIGH's own ~0.5 ms boundary lead is ~8 words) */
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
} Evt3Decoder;

void Evt3_Init(Evt3Decoder *d);

/* Decode `len` bytes. Events are written to ring[(head++) & mask] (overwriting
 * the oldest: a stand-in for a real consumer, so the store cost is measured).
 * ring may be NULL to decode without storing. Returns events decoded.
 *
 * Backward-step detection reads each TIME_LOW as a signed 12-bit step from
 * the previous one, so it is only meaningful for |step| < 2048 us: a forward
 * silence longer than that between TIME_LOW words would read as a backward
 * step. Fine for busy scenes; treat backSteps with care on sparse ones. */
uint32_t Evt3_Decode(Evt3Decoder *d, const uint8_t *buf, uint32_t len,
                     Evt3Event *ring, uint32_t mask, uint32_t *head);

/* Straightforward reference implementation (state via the struct, per-event
 * range checks). Kept as the ground truth the fast decoders are verified
 * against; also the baseline for [BENCH]. */
uint32_t Evt3_DecodeRef(Evt3Decoder *d, const uint8_t *buf, uint32_t len,
                        Evt3Event *ring, uint32_t mask, uint32_t *head);

#ifdef EVT3_AB_TEST     /* temporary: raw-word context of TIME_HIGH disagreement episodes that ended in a resync */
#define EVT3_CAP_MAX   6
#define EVT3_CAP_WORDS 256
typedef struct {
    int32_t  diff0;                 /* TIME_HIGH-derived minus timeline at the episode's first disagreeing word */
    int32_t  diff1;                 /* ...and at the resync */
    uint32_t tRun0, tl0, h0;        /* timeline / TIME_LOW / TIME_HIGH at the episode start */
    uint16_t n;                     /* words captured (the ones immediately BEFORE that first disagreeing TIME_HIGH) */
    uint16_t w[EVT3_CAP_WORDS];
} Evt3Cap;
extern Evt3Cap gEvt3Cap[EVT3_CAP_MAX];
extern uint8_t gEvt3CapN;
#endif

#ifdef EVT3_AB_TEST     /* temporary: alternative step-resolution rules, for side-by-side runs */
uint32_t Evt3_Decode_M0(Evt3Decoder *d, const uint8_t *buf, uint32_t len,
                        Evt3Event *ring, uint32_t mask, uint32_t *head);   /* plain signed 12-bit */
uint32_t Evt3_Decode_M1(Evt3Decoder *d, const uint8_t *buf, uint32_t len,
                        Evt3Event *ring, uint32_t mask, uint32_t *head);   /* ambiguous zone read as forward */
#endif

#endif
