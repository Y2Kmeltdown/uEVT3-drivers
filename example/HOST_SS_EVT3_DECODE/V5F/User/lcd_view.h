/* Live event-frame display on a 240x240 ST7789 LCD over SPI2 (DMA).
 *
 * The accumulator's 320x180 frames are scaled to 240x135 (each 4x4 block of bins becomes 3x3 pixels, keeping the
 * strongest bin so sparse events survive), centred vertically, with a status bar above and an activity bar below.
 * ON events are drawn yellow-white, OFF events blue, on black. The image + bars are one 240x147 window that is
 * sent by DMA in one transfer, so drawing costs the CPU about half a millisecond per frame, and the SPI runs on its
 * own. The ST7789 init sequence and the RGB565 / SPI mode 3 settings come from the CH32V305 LCD example
 * (github.com/wuxx/CH32V305-makefile-example, app/lcd.c, BSD-2-Clause, 1.54" ST7789 240x240).
 *
 * Wiring (edit the LCD_* pin macros in lcd_view.c to match your board): SPI2_SCK PB13, SPI2_MOSI PB15,
 * CS PB12 (GPIO), DC PD9, RESET PD8. No backlight pin is driven: tie it on or define LCD_BL_PIN. */
#ifndef LCD_VIEW_H
#define LCD_VIEW_H

#include <stdint.h>
#include "evt3_accum.h"

#define LCD_W   240
#define LCD_H   240
#define LCD_FPS 30                  /* frames are sent at most this often */

typedef enum {
    LCD_ST_NO_CAMERA = 0,           /* grey:   no SuperSpeed camera on the link */
    LCD_ST_READY,                   /* yellow: camera present, stream not running (starting or stopped) */
    LCD_ST_STREAMING,               /* green:  streaming */
    LCD_ST_ERROR                    /* red:    the last start attempt failed */
} LcdStatus;

void Lcd_Init(void);                /* pins, SPI2, DMA1 ch3, panel init, black screen. Blocks ~0.5 s. */
void LcdView_SetStatus(LcdStatus s);
/* Called for each completed accumulator frame (px is valid only inside this call): draws and sends it if the
 * previous send has finished and LCD_FPS allows. nowMs: monotonic milliseconds. */
void LcdView_OnFrame(const AccFrame *f, uint32_t nowMs);
/* Call from the main loop (every iteration is fine): finishes a send, redraws after a status change, and after
 * ~200 ms without a frame shows an empty image so the screen does not freeze on stale content. */
void LcdView_Tick(uint32_t nowMs);
void LcdView_PrintStats(void);      /* frames sent / dropped and the measured SPI speed */

#endif
