#include <stdio.h>
#include <string.h>
#include "debug.h"
#include "frame_view.h"

#define CELL_W (ACC_W / VIEW_COLS)
#define CELL_H (ACC_H / VIEW_ROWS)
#define CELL_BINS (CELL_W * CELL_H)

/* ---- interrupt-driven UART TX ring --------------------------------------- */
#define TXQ_SIZE 4096                       /* power of two; holds one frame plus control codes */
#define TXQ_MASK (TXQ_SIZE - 1)
static inline uint32_t Cyc(void)
{
    uint32_t c;
    __asm__ volatile ("csrr %0, cycle" : "=r"(c));
    return c;
}
static uint8_t           sTx[TXQ_SIZE];
static volatile uint16_t sTxH, sTxT;        /* producer (main) / consumer (ISR) indices */
/* TX-path diagnostics (printed when the display is switched off) */
static volatile uint32_t sBurstStart, sBurstBytes, sLastBurstCyc, sLastBurstBytes, sMaxBurstCyc;
static uint32_t sSent, sDropBusy;

/* ---- interrupt-driven UART RX ring ----------------------------------------
 * The USART has a one-byte receive buffer. Polling it from the main loop lost characters whenever the loop
 * was busy for more than one character time (10.8 us at 921600 baud): during a blocking printf (a debug
 * [STAT] block takes ~30 ms) or an 8 KB decode batch, the next byte overwrote the last. The ISR moves each
 * byte into this ring as it arrives. */
#define RXQ_SIZE 128                        /* power of two */
static uint8_t           sRx[RXQ_SIZE];
static volatile uint8_t  sRxH, sRxT;        /* producer (ISR) / consumer (main) */
static volatile uint32_t sRxOverruns, sRxFull;

void Uart_RxInit(void)
{
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    NVIC_EnableIRQ(USART1_IRQn);
}

int Uart_RxGet(void)
{
    uint8_t t = sRxT, c;
    if (t == sRxH) return -1;
    c = sRx[t & (RXQ_SIZE - 1)];
    sRxT = (uint8_t)(t + 1);
    return c;
}

uint32_t Uart_RxLost(void) { return sRxOverruns + sRxFull; }

void USART1_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void USART1_IRQHandler(void)
{
    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET) {         /* overrun: reading the data register clears it */
        (void)USART_ReceiveData(USART1);
        sRxOverruns++;
    }
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET) {
        uint8_t h = sRxH, c = (uint8_t)USART_ReceiveData(USART1);
        if ((uint8_t)(h - sRxT) < RXQ_SIZE) { sRx[h & (RXQ_SIZE - 1)] = c; sRxH = (uint8_t)(h + 1); }
        else sRxFull++;
    }
    if (USART_GetITStatus(USART1, USART_IT_TXE) != RESET) {
        if (sTxT != sTxH) {
            USART_SendData(USART1, sTx[sTxT]);
            sTxT = (uint16_t)((sTxT + 1) & TXQ_MASK);
        } else {
            uint32_t d = Cyc() - sBurstStart;                   /* the queue just drained: how long did the burst take? */
            sLastBurstCyc = d; sLastBurstBytes = sBurstBytes;
            if (d > sMaxBurstCyc) sMaxBurstCyc = d;
            USART_ITConfig(USART1, USART_IT_TXE, DISABLE);      /* queue empty: stop interrupting */
        }
    }
}

static uint32_t TxQueued(void) { return (uint32_t)((sTxH - sTxT) & TXQ_MASK); }

/* Queue bytes for transmission. Returns 0 (and queues nothing) if they do not fit. */
static int TxPut(const char *p, uint32_t n)
{
    uint32_t i, h;
    if (n > TXQ_SIZE - 1 - TxQueued()) return 0;
    if (TxQueued() == 0) { sBurstStart = Cyc(); sBurstBytes = 0; }
    sBurstBytes += n;
    h = sTxH;
    for (i = 0; i < n; i++) { sTx[h] = (uint8_t)p[i]; h = (h + 1) & TXQ_MASK; }
    sTxH = (uint16_t)h;                                         /* publish after the data is in place */
    USART_ITConfig(USART1, USART_IT_TXE, ENABLE);
    return 1;
}

void View_Init(void)
{
    NVIC_EnableIRQ(USART1_IRQn);            /* TXE interrupt itself is enabled only while data is queued */
}

void View_Drain(void)
{
    while (sTxT != sTxH) { }                                    /* queue empty... */
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET) { }   /* ...and the last byte fully sent */
}

/* ---- rendering ----------------------------------------------------------- */
uint32_t View_Render(const AccFrame *f, char *out)
{
    static const char shade[] = " .:-=+*#%@";
    static uint8_t cell[VIEW_COLS * VIEW_ROWS];
    uint32_t x, y, c, o = 0;

    memset(cell, 0, sizeof(cell));
    for (y = 0; y < ACC_H; y++) {
        const int8_t *row = &f->px[y * ACC_W];
        uint8_t *cr = &cell[(y / CELL_H) * VIEW_COLS];
        for (x = 0; x < ACC_W; x++) cr[x / CELL_W] += row[x] != 0;
    }
    for (y = 0; y < VIEW_ROWS; y++) {
        for (c = 0; c < VIEW_COLS; c++)
            out[o++] = shade[cell[y * VIEW_COLS + c] * (sizeof(shade) - 2) / CELL_BINS];
        out[o++] = '\r'; out[o++] = '\n';
    }
    out[o] = 0;
    return o;
}

/* ---- display control ----------------------------------------------------- */
static volatile uint8_t sActive;
static uint32_t sNextDue;                   /* when the next frame may be sent (0 = immediately) */
static uint32_t sLastFrameMs;               /* when the last frame ARRIVED (sent or not) */
static uint8_t  sBlank;                     /* the screen currently shows the blank 'no events' frame */

int View_Active(void) { return sActive; }

void View_Toggle(void)
{
    if (!sActive) {
        static const char on[] = "\x1b[2J\x1b[?25l";            /* clear screen, hide cursor */
        View_Drain();
        TxPut(on, sizeof(on) - 1);
        sNextDue = 0; sLastFrameMs = 0; sBlank = 0;
        sActive = 1;
    } else {
        static const char off[] = "\x1b[0m\x1b[?25h\x1b[2J\x1b[H"; /* restore cursor, clear */
        sActive = 0;
        View_Drain();
        TxPut(off, sizeof(off) - 1);
        View_Drain();
        printf("[VIEW] frames sent=%lu, dropped because the UART was still busy=%lu; last burst %lu bytes in %lu us (%lu B/s), longest burst %lu us\r\n",
               (unsigned long)sSent, (unsigned long)sDropBusy, (unsigned long)sLastBurstBytes,
               (unsigned long)(sLastBurstCyc / (SystemCoreClock / 1000000)),
               (unsigned long)(sLastBurstCyc ? (uint64_t)sLastBurstBytes * SystemCoreClock / sLastBurstCyc : 0),
               (unsigned long)(sMaxBurstCyc / (SystemCoreClock / 1000000)));
    }
}

void View_OnFrame(const AccFrame *f, uint32_t nowMs)
{
    static char text[3 + VIEW_TEXT_MAX + 96];
    uint32_t n = 0;

    if (!sActive) return;
    sLastFrameMs = nowMs ? nowMs : 1;
    /* Schedule-based rate limit: the next frame is due one period after the
     * previous DUE time, not after the previous send, so arrival jitter cannot
     * accumulate (a fixed "66 ms since the last send" rule turned a ~33 ms
     * source into 10 fps whenever two arrivals were 65.9 ms apart). */
    if (sNextDue != 0 && (int32_t)(nowMs - sNextDue) < 0) return;      /* not due yet */
    if (TxQueued() > 64) { sDropBusy++; return; }                       /* previous frame still going out: drop this one */

    memcpy(text, "\x1b[H", 3); n = 3;                                   /* cursor home: redraw in place */
    n += View_Render(f, text + n);
    n += (uint32_t)snprintf(text + n, sizeof(text) - n,
                            "events/frame %lu   active %lu%%   [f] hide  [x] stop\x1b[K",
                            (unsigned long)f->events,
                            (unsigned long)(f->activePx * 100 / (ACC_W * ACC_H)));
    if (TxPut(text, n)) {
        uint32_t period = 1000 / VIEW_FPS;
        sBlank = 0; sSent++;
        sNextDue = (sNextDue == 0 || (int32_t)(nowMs - sNextDue) > (int32_t)period) ? nowMs + period : sNextDue + period;
        if (sNextDue == 0) sNextDue = 1;
    }
}

void View_Tick(uint32_t nowMs)
{
    static char text[3 + VIEW_TEXT_MAX + 64];
    uint32_t n = 3, r;

    if (!sActive || sBlank) return;
    if (sLastFrameMs == 0) { sLastFrameMs = nowMs ? nowMs : 1; return; }    /* start the idle timer */
    if (nowMs - sLastFrameMs < 200) return;
    if (TxQueued() > 64) return;

    memcpy(text, "\x1b[H", 3);
    for (r = 0; r < VIEW_ROWS; r++) {
        memset(text + n, ' ', VIEW_COLS); n += VIEW_COLS;
        text[n++] = '\r'; text[n++] = '\n';
    }
    n += (uint32_t)snprintf(text + n, sizeof(text) - n, "no events   [f] hide  [x] stop\x1b[K");
    if (TxPut(text, n)) sBlank = 1;
}
