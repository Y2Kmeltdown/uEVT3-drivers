/* Shared memory between the two cores: V3F reads the camera, V5F decodes.
 *
 *   camera --USB3--> [V3F: reader] --> slot ring (RAM) --> [V5F: decode, accumulate, display, UART]
 *
 * V3F does nothing but service the USB endpoint and write each 1 KB packet into the next free slot,
 * so the gap between USB reads stays tiny (the camera collapses if reads pause for more than
 * ~30-50 us at high event rates, see the driver README). V5F consumes at its own pace. If V5F
 * falls behind and the ring fills, V3F keeps reading and DROPS whole packets (counted in
 * dropSlots), it never stalls.
 *
 * Memory: 0x200C0000-0x20180000 is the chip's inter-core shared RAM (zero wait for both cores).
 * V3F's linker script (V3F/Ld/Link_v3f.ld) stops its own RAM at SR_BASE, so nothing else lands here:
 *
 *   SR_BASE          control block (SrControl, one page)
 *   SR_BASE + 4 KB   slot data, SR_SLOTS x SR_SLOT_BYTES
 *
 * Ownership: every field has exactly one writer (noted below), except where stated. */
#ifndef SHARED_RING_H
#define SHARED_RING_H

#include <stdint.h>

#define SR_BASE        0x2013F000UL
#define SR_SLOTS       256u                 /* power of two */
#define SR_SLOT_BYTES  1024u                /* one SuperSpeed bulk packet */
#define SR_LOG_BYTES   1024u                /* V3F -> V5F text log (power of two) */

typedef struct {
    /* ---- ring: V3F writes head and lens, V5F writes tail ------------------------------------
     * Slot i (i & (SR_SLOTS-1)) is full when tail <= i < head. V3F fills slot `head` and only
     * then increments head; V5F releases a slot by incrementing tail after it is done with it.
     * One slot is always kept free, so at most SR_SLOTS-1 are ever full. */
    volatile uint32_t head;
    volatile uint32_t tail;
    volatile uint16_t lens[SR_SLOTS];       /* bytes valid in each slot (even, 2..1024) */

    /* ---- V3F -> V5F status ---------------------------------------------------------------- */
    volatile uint8_t  connect;              /* gDeviceConnectstatus */
    volatile uint8_t  usbType;              /* gDeviceUsbType */
    volatile uint8_t  streaming;            /* 1 from a successful stream start until the stop is finished */
    volatile uint8_t  enumerated;
    volatile uint8_t  starting;             /* 1 while V3F is inside a start attempt (includes the whole stream) */
    volatile uint8_t  pad1[3];
    volatile uint32_t v3fClock;             /* Hz */
    volatile uint32_t reads;                /* successful packet reads, free-running */
    volatile uint32_t fullReads;            /* ... that were a full 1024 bytes */
    volatile uint32_t bytes;                /* bytes received, free-running (wraps at 4 GB) */
    volatile uint32_t timeouts;             /* reads that timed out */
    volatile uint32_t dropSlots;            /* packets dropped because the ring was full */
    volatile uint32_t dropBytes;
    volatile uint32_t readErrors;           /* reads that failed with something other than a timeout */
    volatile uint32_t stalls;               /* endpoint resyncs done */
    volatile uint32_t ringMax;              /* deepest the ring got (slots); the max/sum fields below are zeroed by V3F on reqClrStats */
    volatile uint32_t readCycMax;           /* longest single read seen (V3F cycles) */
    volatile uint32_t readCycSum;           /* sum of read durations (V3F cycles), for the average */
    volatile uint32_t gapCycMax;            /* longest time between the end of one read and the start of the next */
    volatile uint32_t gapCycSum;
    volatile uint32_t startStage;           /* last stage/status codes of a start attempt (info only) */

    /* ---- V5F -> V3F commands (V5F sets, V3F clears) ---------------------------------------- */
    volatile uint8_t  reqStart;
    volatile uint8_t  reqStop;
    volatile uint8_t  reqClrStats;          /* V3F zeroes the maximum/sum fields above */
    volatile uint8_t  pad0;
    volatile uint32_t biasSeq;              /* V5F increments after writing bias[]: V3F applies it (live if enumerated) */
    volatile uint32_t biasAck;              /* V3F sets equal to biasSeq once applied */
    volatile uint8_t  bias[4];              /* on, diff, off, refr */
    volatile uint32_t ercMax;               /* gCamErcMaxEvents, read at the next stream start */

    /* ---- V3F -> V5F text log (bytes; V3F writes logHead, V5F writes logTail) ------------------ */
    volatile uint32_t logHead, logTail;
    volatile uint32_t logLost;
    volatile char     log[SR_LOG_BYTES];
} SrControl;

_Static_assert(sizeof(SrControl) <= 0xFC0, "SrControl overlaps the crash-record area");

#define SR_CTL    ((SrControl *)SR_BASE)
#define SR_DATA   ((volatile uint8_t *)(SR_BASE + 4096u))
#define SR_SLOT(i) (SR_DATA + ((uint32_t)((i) & (SR_SLOTS - 1u)) * SR_SLOT_BYTES))

#define SR_END    (SR_BASE + 4096u + SR_SLOTS * SR_SLOT_BYTES)
#if SR_END > 0x20180000UL
#error "shared ring does not fit in the shared RAM"
#endif

/* V3F's HardFault handler leaves its fault registers here before it resets the chip (this area is not
 * cleared at boot; V5F prints and clears it): [0] = SR_CRASH_MAGIC, [1] mcause, [2] mepc, [3] mtval. */
#define SR_CRASH        ((volatile uint32_t *)(SR_BASE + 0xFC0u))
#define SR_CRASH_MAGIC  0xC0FFEE01UL

static inline void SR_Fence(void) { __asm__ volatile ("fence" ::: "memory"); }

#endif
