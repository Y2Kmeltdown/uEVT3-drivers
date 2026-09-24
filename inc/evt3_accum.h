/* Event-frame accumulator: the first real consumer of the decoder's event ring.
 *
 * Events are binned into time windows. Each window is a (1280>>ACC_SHIFT) x
 * (720>>ACC_SHIFT) frame of signed int8 counts: +1 per ON event, -1 per OFF
 * event, saturating at +-127. Full-resolution 1280x720 does not fit in DTCM
 * (256 KB), hence the spatial binning.
 *
 * Time handling (the stream's timestamps are 24-bit, wrap every 16.7 s, and
 * are NOT monotonic - they step back up to ~1.5 ms; see evt3_decode.h):
 *   - frame boundaries use the signed 24-bit distance from the frame start,
 *     so wraparound needs no unwrap logic;
 *   - two frame buffers ping-pong: frame A (current) and B (next). Frame A is
 *     only closed once an event arrives >= window + slack past its start, so
 *     events that are late by up to `slack` still land in the right frame;
 *   - events older than the current frame start (later than slack) are
 *     dropped and counted in gAcc.late.
 * Silence longer than a window+slack is skipped in O(1) (framesSkipped)
 * instead of emitting a run of empty frames. */
#ifndef EVT3_ACCUM_H
#define EVT3_ACCUM_H

#include <stdint.h>
#include "evt3_decode.h"

#define ACC_SHIFT   2                       /* 4x4 spatial binning -> 320x180 */
#define ACC_W       (EVT3_WIDTH  >> ACC_SHIFT)
#define ACC_H       (EVT3_HEIGHT >> ACC_SHIFT)

typedef struct {
    const int8_t *px;                       /* ACC_H rows of ACC_W, row-major; valid only inside the callback */
    uint32_t      startT;                   /* frame start, 24-bit sensor us */
    uint32_t      events;                   /* events accumulated into this frame */
    uint32_t      activePx;                 /* non-zero pixels */
} AccFrame;

typedef void (*AccFrameFn)(const AccFrame *f);

/* Monotonic counters; callers diff snapshots for rates. */
typedef struct {
    uint64_t frames;                        /* frames emitted */
    uint64_t framesSkipped;                 /* empty windows skipped over silence */
    uint64_t events;                        /* events accumulated */
    uint64_t late;                          /* events older than the open frame: dropped */
    uint64_t activePxSum;                   /* sum of activePx over emitted frames */
    uint32_t lateMaxUs;                     /* largest lateness seen (resettable by caller) */
    uint32_t lagMaxUs;                      /* largest (newest timestamp seen - event timestamp): the
                                             * reorder slack this stream actually needs (resettable) */
} AccStats;

extern AccStats gAcc;

/* windowUs: frame length; slackUs: reorder allowance (>= ~1.5 ms for this camera).
 * onFrame is called synchronously from Acc_Consume as each frame closes. */
void Acc_Init(uint32_t windowUs, uint32_t slackUs, AccFrameFn onFrame);

/* Consume n events from the decoder ring, starting at ring index head0. */
void Acc_Consume(const Evt3Event *ring, uint32_t mask, uint32_t head0, uint32_t n);

/* Decode `len` bytes of EVT3 (whole 16-bit words) and accumulate the events in ONE pass, with no event
 * ring: the fast path (see evt3_accum_fused_impl.h). Same frames and statistics as
 * Evt3_Decode() + Acc_Consume(), but it does not maintain the decoder's diagnostics (timestamp-quality
 * counters, E014 event-count check). Uses `d` for the decoder state, so do not mix it with Evt3_Decode()
 * on the same stream if you care about those diagnostics. Returns the events decoded. */
uint32_t Acc_DecodeConsume(Evt3Decoder *d, const uint8_t *buf, uint32_t len);

/* Benchmark / equivalence support: the original single-function consumer, the
 * restructured one at -Os and at -O2, and a checksum of all accumulator state. */
void Acc_ConsumeV0(const Evt3Event *ring, uint32_t mask, uint32_t head0, uint32_t n);
void Acc_ConsumeV1_Os(const Evt3Event *ring, uint32_t mask, uint32_t head0, uint32_t n);
void Acc_ConsumeV1_O2(const Evt3Event *ring, uint32_t mask, uint32_t head0, uint32_t n);
uint32_t Acc_Checksum(void);

#endif
