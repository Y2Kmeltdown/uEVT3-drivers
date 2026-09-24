/* Live ASCII frame display over the debug UART (USART1).
 *
 * Renders an accumulator frame as VIEW_COLS x VIEW_ROWS characters (each
 * character covers a block of accumulator bins; its shade is the fraction of
 * those bins that saw an event) and sends it at VIEW_FPS, redrawing in place
 * with ANSI escape codes - use a terminal that interprets them (PuTTY does).
 *
 * The UART transmit path is interrupt-driven through a ring buffer, so
 * sending a frame never blocks the USB read loop (a blocking printf of a frame
 * would stall it for ~18 ms and overflow the camera's FIFO). If the previous
 * frame has not finished leaving the UART when the next is due, the new one is
 * dropped, so a slow link lowers the frame rate instead of backing up.
 *
 * Anything that prints with the blocking printf while the display is active
 * must call View_Drain() first (main.c wraps printf to do so): debug.c's
 * _write polls the UART directly and would otherwise interleave with the queue. */
#ifndef FRAME_VIEW_H
#define FRAME_VIEW_H

#include <stdint.h>
#include "evt3_accum.h"

#define VIEW_COLS 80                /* 320 bins / 80 = 4 bins per character horizontally */
#define VIEW_ROWS 20                /* 180 bins / 20 = 9 bins per character vertically (fits an 80x24 terminal) */
#define VIEW_FPS  15

#if (ACC_W % VIEW_COLS) || (ACC_H % VIEW_ROWS)
#error "VIEW_COLS / VIEW_ROWS must divide the accumulator size"
#endif

void Uart_RxInit(void);             /* USART1 RX interrupt + ring: call once after the RX pin is set up */
int  Uart_RxGet(void);              /* next received byte, or -1 if none */
uint32_t Uart_RxLost(void);         /* bytes lost to overrun / a full ring (should stay 0) */

void View_Init(void);               /* enable the TX interrupt path; call once after USART init */
void View_Drain(void);              /* block until every queued byte has left the UART */
void View_Toggle(void);             /* start / stop the live display (clears / restores the screen) */
int  View_Active(void);
/* Called for each completed accumulator frame; sends one if the display is on,
 * VIEW_FPS allows it and the UART queue is idle. nowMs: monotonic milliseconds. */
void View_OnFrame(const AccFrame *f, uint32_t nowMs);

/* Call regularly (every loop iteration is fine). Frames only close when events
 * arrive, so in a silent scene no frame ever comes; after ~200 ms without one
 * this sends a single blank frame so the display shows "no events" instead of
 * freezing on stale content. */
void View_Tick(uint32_t nowMs);

/* Render a frame into out (VIEW_ROWS lines of VIEW_COLS chars, each ended by
 * "\r\n", then NUL). out must hold at least VIEW_ROWS * (VIEW_COLS + 2) + 1
 * bytes. Returns the length without the NUL. Used by the debug-mode dump too. */
uint32_t View_Render(const AccFrame *f, char *out);
#define VIEW_TEXT_MAX (VIEW_ROWS * (VIEW_COLS + 2) + 1)

#endif
