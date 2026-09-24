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
 *   0xE OTHERS: 12-bit subtype in the low bits; may be followed by CONTINUED words
 *         carrying a payload. Prophesee's OpenEB (evt3_event_types.h) defines:
 *           E014  MASTER_IN_CD_EVENT_COUNT            payload = CD events the sensor produced
 *           E016  MASTER_RATE_CONTROL_CD_EVENT_COUNT  payload = CD events after the rate controller
 *         each followed by F<lo12> F<mid12> 7<hi4> (28-bit count). The two are equal with
 *         ERC off. This decoder checks E014 against the events it decoded (Evt3Stats.cnt*).
 *         E0FF is very frequent (about one per timestamp group) and undocumented.
 *   0x7/0xF CONTINUED payload words
 *
 * TIMESTAMPS. Exactly as the EVT3 spec (docs.prophesee.ai) and Prophesee's own decoder
 * (OpenEB): an event's time is the last TIME_HIGH received joined with the TIME_LOW word,
 * in microseconds, 24 bits (wraps every 16.7 s; Evt3Stats.wraps counts the wraps).
 * TIME_HIGH repeats every 16 us, so silences between events are handled for free. As in
 * OpenEB, TIME_LOW is reset to 0 when TIME_HIGH changes (the new TIME_LOW follows). No
 * step accumulation, no resync, no reorder logic.
 *
 * *** IMPORTANT, MEASURED: this only works on a CLEAN stream. On this project's hardware
 * the driver's multi-packet EvtCam_StreamRead/ReadEx is NOT clean: a short packet in the
 * middle of a submission leaves stale bytes from an earlier buffer fill in the returned
 * data (see the KNOWN BUG in evt3_camera.c). Those valid-looking old words look like
 * TIME_LOW stepping back or jumping by ms, TIME_HIGH going backwards, whole-period gaps
 * and event-count mismatches, and I once spent a long time building a step-accumulating
 * timeline with ambiguity and resync rules to repair them (it also misread real silences
 * as backward steps). Read with EvtCam_StreamReadSafe() (back-to-back single-packet
 * transfers) and the plain spec rule gives monotonic time: 0 back-steps and 0
 * one-period errors in 600k+ TIME_LOW words on a bursty scene, and 0 in 6M on quiet ones. ***
 *
 * If a stream read some other way shows Evt3Stats.backSteps > 0 or lagBand > 0, suspect
 * the transport (dropped, repeated or stale data) before the sensor.
 *
 * Quality measures in Evt3Stats, all ~0 on a clean stream:
 *   backSteps / backMaxUs : timestamp decreased (the spec says it should not)
 *   lagBand / tlWords     : TIME_LOW words whose time is 3.5-4.7 ms behind the newest seen
 *   cntExact/cntNear/cntFar : the sensor's E014 event count vs events decoded between
 *     markers. Exact on the earlier runs where markers came every ~200 us (99.999%);
 *     NOT reliable on a bursty scene where E014 came only ~100 times a second and its
 *     count was consistently SMALLER than my count (e.g. 430 vs 8356) - the marker's
 *     window is then shorter than the gap between markers; cause not investigated.
 *
 * Decode state persists across calls, so a stream can be fed in arbitrary
 * word-aligned chunks. */
#ifndef EVT3_DECODE_H
#define EVT3_DECODE_H


#include <stdint.h>


static inline int32_t Evt3_S24(uint32_t d) { return (int32_t)(d << 8) >> 8; }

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
    uint32_t backMaxUs;         /* largest backward step seen (resettable)        */
    uint32_t wraps;             /* 24-bit timestamp rollovers                     */
    /* Timeline plausibility (identical measure for any decoder): for each TIME_LOW word,
     * lagBand counts those where the timestamp is 3.5-4.7 ms BEHIND the newest seen so
     * far - the signature of a one-period timestamp error (true back-steps top out ~3 ms).
     * tlWords is the denominator. Use it to compare any timestamp scheme on the
     * same data: a scheme that scores worse here is worse. (Caveat: it counts
     * every TIME_LOW word while a one-period error persists, so it weights
     * error DURATION, and a timeline that jumps AHEAD by a period also makes
     * the following correct words look late.) */
    uint64_t lagBand, tlWords;
    /* Integrity check against the sensor's own count. E014 = MASTER_IN_CD_EVENT_COUNT (Prophesee
     * OpenEB): its 28-bit payload (in the F,F,7 words that follow) is the number of CD events the
     * sensor produced since the previous report. cntDiff* compare that with the events decoded
     * (plus dropped out-of-range ones) between consecutive E014 markers: a mismatch means events
     * were lost or duplicated somewhere between the sensor and the decoder. */
    uint64_t cntExact, cntNear, cntFar;      /* payload - counted: == 0, |diff| <= 8, larger */
    uint64_t cntPayloadSum, cntCountedSum;
    uint32_t cntFarPay[8], cntFarCnt[8]; uint8_t cntFarN;   /* first few mismatching (payload, counted) pairs */   /* totals over the checked intervals */
    /* Where TIME_LOW back-steps fall inside a 1024-byte USB packet (512 words): 32 buckets of 16
     * words, by absolute buffer address (so the buffer start is a fixed offset). */
    uint32_t backPos[32];
    uint64_t yOrig[2];          /* ADDR_Y words by the 'system type / event source' bit (bit 11) */
} Evt3Stats;

typedef struct {
    Evt3Stats st;
    uint16_t y, baseX, timeHigh, timeLow;
    uint8_t  basePol, haveTime;
    uint32_t tRun;              /* running 24-bit timeline (us): the timestamp of new events */
    uint8_t  mkState;           /* E014 payload parser: 0 idle, 1..3 = expecting the F, F, 7 words */
    uint8_t  mkHavePrev;
    uint32_t mkPay;             /* payload being assembled */
    uint32_t mkCur, mkPrev;     /* events counted at this / the previous E014 (modular 32-bit) */
    uint32_t tMax;              /* newest timestamp seen (for the lagBand measure) */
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

#endif
