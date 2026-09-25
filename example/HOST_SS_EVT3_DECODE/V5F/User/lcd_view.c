#include <stdio.h>
#include <string.h>
#include "debug.h"
#include "lcd_view.h"

/* ---- board wiring (edit here) ---------------------------------------------- */
#define LCD_SPI            SPI2                 /* SCK PB13 (AF5), MOSI PB15 (AF5) */
#define LCD_CS_PORT        GPIOB
#define LCD_CS_PIN         GPIO_Pin_12
#define LCD_DC_PORT        GPIOD
#define LCD_DC_PIN         GPIO_Pin_9
#define LCD_RST_PORT       GPIOD
#define LCD_RST_PIN        GPIO_Pin_8
/* #define LCD_BL_PORT     GPIOx  and  #define LCD_BL_PIN GPIO_Pin_x   to switch a backlight pin on */

/* PB12-PB15 and PD9 are in the VIO18 power domain, whose voltage after power-up is set by the strap on the XO pin:
 * floating gives 1.8 V, which a 3.3 V panel may not read as logic high. 1 = switch VIO18 to 3.3 V in software (needs
 * VDDIO and VDD33 at 3.3 V, as on the dev board). Set 0 if the board already ties VIO18 to VDDIO or uses 1.8 V logic. */
#define LCD_FORCE_VIO18_3V3 1

/* 1 = at start-up flash the whole panel red, green, blue, then black (0.3 s each): shows straight away whether the
 * panel is receiving anything. */
#define LCD_BOOT_TEST      1

/* SPI clock = SPI2's bus clock / 4 (Mode1). The ST7789 takes up to ~60 MHz: use SPI_BaudRatePrescaler_Mode0 (/2) if
 * the measured frame time printed at stream stop is too long for 30 fps, and go back to Mode2 (/8) on flying wires
 * if the image shows noise. */
#define LCD_SPI_PRESCALER  SPI_BaudRatePrescaler_Mode1

/* Panel orientation (ST7789 MADCTL, register 0x36): 0x00 normal; 0x60/0xA0/0xC0 rotate; add 0x40 / 0x80 to mirror. */
#define LCD_MADCTL         0x00

/* ---- layout ------------------------------------------------------------------ */
#if (ACC_W % 4) || (ACC_H % 4)
#error "the LCD scaler needs the accumulator size to be a multiple of 4"
#endif
#define IMG_W   (ACC_W / 4 * 3)                 /* 4 bins -> 3 pixels */
#define IMG_H   (ACC_H / 4 * 3)
#if IMG_W != LCD_W
#error "the scaled image must be exactly as wide as the LCD (320 bins -> 240 pixels)"
#endif
#define BAR_H   6                               /* status bar above, activity bar below */
#define REG_H   (IMG_H + 2 * BAR_H)             /* rows sent per frame */
#define REG_Y0  ((LCD_H - REG_H) / 2)
#if REG_H > LCD_H
#error "image plus bars do not fit the LCD"
#endif

static uint16_t sBuf[LCD_W * REG_H] __attribute__((aligned(4)));   /* RGB565, what the DMA sends */
static uint16_t sLut[256];                      /* accumulator bin (int8) -> colour */

static volatile uint8_t sBusy;                  /* a DMA send is in flight */
static LcdStatus sStatus = LCD_ST_NO_CAMERA;
static uint8_t  sDirty = 1;                     /* status changed: redraw at the next Tick */
static uint8_t  sBlank;                         /* the image area currently shows the empty frame */
static uint32_t sNextDue, sLastFrameMs;
static uint32_t sSent, sDropBusy, sDropRate;
static uint64_t sSendCyc;
static uint32_t sSendT0, sSendMax;
static uint64_t sRenderCyc;                    /* time spent drawing (inside the accumulator callback) */
static uint32_t sRenderMax, sFirstMs, sLastMs;

static inline uint32_t Cyc(void)
{
    uint32_t c;
    __asm__ volatile ("csrr %0, cycle" : "=r"(c));
    return c;
}

/* ---- low level SPI ------------------------------------------------------------ */
static inline void CsLow(void)  { GPIO_ResetBits(LCD_CS_PORT, LCD_CS_PIN); }
static inline void CsHigh(void) { GPIO_SetBits(LCD_CS_PORT, LCD_CS_PIN); }
static inline void DcLow(void)  { GPIO_ResetBits(LCD_DC_PORT, LCD_DC_PIN); }
static inline void DcHigh(void) { GPIO_SetBits(LCD_DC_PORT, LCD_DC_PIN); }

static void Tx8(uint8_t b)
{
    while (SPI_I2S_GetFlagStatus(LCD_SPI, SPI_I2S_FLAG_TXE) == RESET) { }
    SPI_I2S_SendData(LCD_SPI, b);
}

static void WaitIdle(void)
{
    while (SPI_I2S_GetFlagStatus(LCD_SPI, SPI_I2S_FLAG_TXE) == RESET) { }
    while (SPI_I2S_GetFlagStatus(LCD_SPI, SPI_I2S_FLAG_BSY) != RESET) { }
}

/* The frame size can only change while the SPI is disabled. Commands go as 8-bit frames, pixels as 16-bit ones
 * (one RGB565 pixel per frame, MSB first, which is the byte order the ST7789 wants). */
static void SpiWidth(uint16_t size)
{
    SPI_Cmd(LCD_SPI, DISABLE);
    SPI_DataSizeConfig(LCD_SPI, size);
    SPI_Cmd(LCD_SPI, ENABLE);
}

static void Cmd(uint8_t c)
{
    CsLow(); DcLow(); Tx8(c); WaitIdle(); DcHigh(); CsHigh();
}

static void Dat8(uint8_t d)
{
    CsLow(); Tx8(d); WaitIdle(); CsHigh();
}

static void Dat16(uint16_t d)
{
    Dat8((uint8_t)(d >> 8)); Dat8((uint8_t)d);
}

static void SetWindow(uint16_t y0, uint16_t y1)
{
    Cmd(0x2A); Dat16(0); Dat16(LCD_W - 1);
    Cmd(0x2B); Dat16(y0); Dat16(y1);
}

static void FillScreen(uint16_t c)
{
    uint32_t i;
    SetWindow(0, LCD_H - 1);
    Cmd(0x2C);
    CsLow(); DcHigh();
    SpiWidth(SPI_DataSize_16b);
    for (i = 0; i < (uint32_t)LCD_W * LCD_H; i++) {
        while (SPI_I2S_GetFlagStatus(LCD_SPI, SPI_I2S_FLAG_TXE) == RESET) { }
        SPI_I2S_SendData(LCD_SPI, c);
    }
    WaitIdle();
    CsHigh();
    SpiWidth(SPI_DataSize_8b);
}

/* ---- panel bring-up (sequence from the CH32V305 example) ---------------------------- */
static void PanelInit(void)
{
    static const uint8_t gamma1[14] = { 0xD0, 0x08, 0x0E, 0x09, 0x09, 0x05, 0x31, 0x33, 0x48, 0x17, 0x14, 0x15, 0x31, 0x34 };
    static const uint8_t gamma2[14] = { 0xD0, 0x08, 0x0E, 0x09, 0x09, 0x15, 0x31, 0x33, 0x48, 0x17, 0x14, 0x15, 0x31, 0x34 };
    uint32_t i;

    GPIO_ResetBits(LCD_RST_PORT, LCD_RST_PIN); Delay_Ms(20);
    GPIO_SetBits(LCD_RST_PORT, LCD_RST_PIN);   Delay_Ms(120);
#ifdef LCD_BL_PIN
    GPIO_SetBits(LCD_BL_PORT, LCD_BL_PIN);
#endif
    Cmd(0x11); Delay_Ms(120);                   /* sleep out */
    Cmd(0x36); Dat8(LCD_MADCTL);
    Cmd(0x3A); Dat8(0x05);                      /* 16 bit / pixel (RGB565) */
    Cmd(0xB2); Dat8(0x0C); Dat8(0x0C); Dat8(0x00); Dat8(0x33); Dat8(0x33);
    Cmd(0xB7); Dat8(0x35);
    Cmd(0xBB); Dat8(0x32);                      /* Vcom 1.35 V */
    Cmd(0xC2); Dat8(0x01);
    Cmd(0xC3); Dat8(0x15);                      /* GVDD 4.8 V */
    Cmd(0xC4); Dat8(0x20);
    Cmd(0xC6); Dat8(0x0F);                      /* 60 Hz */
    Cmd(0xD0); Dat8(0xA4); Dat8(0xA1);
    Cmd(0xE0); for (i = 0; i < 14; i++) Dat8(gamma1[i]);
    Cmd(0xE1); for (i = 0; i < 14; i++) Dat8(gamma2[i]);
    Cmd(0x21);                                  /* display inversion on (this panel needs it) */
    Cmd(0x29);                                  /* display on */
    Delay_Ms(100);

#if LCD_BOOT_TEST
    FillScreen(0xF800); Delay_Ms(300);          /* red   */
    FillScreen(0x07E0); Delay_Ms(300);          /* green */
    FillScreen(0x001F); Delay_Ms(300);          /* blue  */
#endif
    FillScreen(0x0000);                         /* black */

    SetWindow(REG_Y0, REG_Y0 + REG_H - 1);      /* from now on only this band is redrawn */
}

static uint16_t Rgb565(uint32_t r, uint32_t g, uint32_t b)
{
    return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

static void LutInit(void)
{
    uint32_t i;
    for (i = 0; i < 256; i++) {
        int32_t v = (int8_t)i;
        uint32_t m = (uint32_t)(v < 0 ? -v : v), lvl = 110 + m * 48;
        if (v == 0) { sLut[i] = 0; continue; }
        if (lvl > 255) lvl = 255;
        sLut[i] = (v > 0) ? Rgb565(lvl, lvl * 9 / 10, lvl * 3 / 10)     /* ON: yellow-white */
                          : Rgb565(0, lvl * 3 / 10, lvl);              /* OFF: blue */
    }
}

void Lcd_Init(void)
{
    GPIO_InitTypeDef gp = {0};
    SPI_InitTypeDef  sp = {0};

    RCC_HB1PeriphClockCmd(RCC_HB1Periph_PWR, ENABLE);
    printf("[LCD] VIO18 power-up state code %d (0 = 1.2 V, 1 = 2.5 V, 2/3 = 1.8 V)\r\n", (int)PWR_GetVIO18InitialStatus());
#if LCD_FORCE_VIO18_3V3
    PWR_VIO18ModeCfg(PWR_VIO18CFGMODE_SW);
    PWR_VIO18LevelCfg(PWR_VIO18Level_MODE3);    /* VSEL_VIO18 = 011: 3.3 V */
    Delay_Ms(10);
    printf("[LCD] VIO18 set to 3.3 V in software\r\n");
#endif
    RCC_HB2PeriphClockCmd(RCC_HB2Periph_AFIO | RCC_HB2Periph_GPIOB | RCC_HB2Periph_GPIOD, ENABLE);
    RCC_HB1PeriphClockCmd(RCC_HB1Periph_SPI2, ENABLE);
    RCC_HBPeriphClockCmd(RCC_HBPeriph_DMA1, ENABLE);

    gp.GPIO_Speed = GPIO_Speed_Very_High;
    gp.GPIO_Mode  = GPIO_Mode_Out_PP;
    gp.GPIO_Pin = LCD_CS_PIN;  GPIO_Init(LCD_CS_PORT, &gp);
    gp.GPIO_Pin = LCD_DC_PIN;  GPIO_Init(LCD_DC_PORT, &gp);
    gp.GPIO_Pin = LCD_RST_PIN; GPIO_Init(LCD_RST_PORT, &gp);
#ifdef LCD_BL_PIN
    gp.GPIO_Pin = LCD_BL_PIN;  GPIO_Init(LCD_BL_PORT, &gp);
#endif
    CsHigh(); DcHigh();

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource13, GPIO_AF5);        /* SPI2_SCK  */
    gp.GPIO_Pin = GPIO_Pin_13; gp.GPIO_Mode = GPIO_Mode_AF_PP; GPIO_Init(GPIOB, &gp);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource15, GPIO_AF5);        /* SPI2_MOSI */
    gp.GPIO_Pin = GPIO_Pin_15; gp.GPIO_Mode = GPIO_Mode_AF_PP; GPIO_Init(GPIOB, &gp);

    sp.SPI_Direction         = SPI_Direction_1Line_Tx;
    sp.SPI_Mode              = SPI_Mode_Master;
    sp.SPI_DataSize          = SPI_DataSize_8b;
    sp.SPI_CPOL              = SPI_CPOL_High;                   /* mode 3, as in the V305 example */
    sp.SPI_CPHA              = SPI_CPHA_2Edge;
    sp.SPI_NSS               = SPI_NSS_Soft;
    sp.SPI_BaudRatePrescaler = LCD_SPI_PRESCALER;
    sp.SPI_FirstBit          = SPI_FirstBit_MSB;
    sp.SPI_CRCPolynomial     = 7;
    SPI_Init(LCD_SPI, &sp);
    SPI_Cmd(LCD_SPI, ENABLE);

    LutInit();
    memset(sBuf, 0, sizeof(sBuf));
    PanelInit();
    sDirty = 1;
    printf("[LCD] ST7789 %ux%u ready, image band rows %u..%u, %u fps cap\r\n", (unsigned)LCD_W, (unsigned)LCD_H,
           (unsigned)REG_Y0, (unsigned)(REG_Y0 + REG_H - 1), (unsigned)LCD_FPS);
}

/* ---- drawing -------------------------------------------------------------------- */
static void FillRows(uint32_t row0, uint32_t rows, uint16_t c)
{
    uint16_t *p = sBuf + row0 * LCD_W;
    uint32_t n = rows * LCD_W;
    while (n--) *p++ = c;
}

static void DrawStatusBar(void)
{
    static const uint16_t col[4] = { 0x7BEF, 0xFFE0, 0x07E0, 0xF800 };  /* grey, yellow, green, red */
    FillRows(0, BAR_H, col[sStatus]);
}

/* Bar length ~ log2(events in the frame): 20 doublings (about a million events) fill the row. */
static void DrawActivityBar(uint32_t events)
{
    uint32_t bits = 0, px, y, x;
    uint16_t *row = sBuf + (BAR_H + IMG_H) * LCD_W;

    while ((events >> bits) && bits < 20) bits++;
    px = bits * (LCD_W / 20);
    for (y = 0; y < BAR_H; y++, row += LCD_W)
        for (x = 0; x < LCD_W; x++) row[x] = x < px ? 0x07FF : 0x2104;
}

static inline int8_t MaxAbs(int8_t a, int8_t b)
{
    int32_t aa = a < 0 ? -a : a, bb = b < 0 ? -b : b;
    return bb > aa ? b : a;
}

/* 4x4 bins -> 3x3 pixels: each axis maps bins {0,1,2,3} to pixels {0, max(1,2), 3}. */
static void RenderImage(const AccFrame *f)
{
    static int8_t hr[4][IMG_W];                 /* the four source rows of a block, reduced horizontally */
    uint16_t *out = sBuf + BAR_H * LCD_W;
    uint32_t by, r, bx, x;

    for (by = 0; by < ACC_H / 4; by++) {
        for (r = 0; r < 4; r++) {
            const int8_t *s = f->px + (by * 4 + r) * ACC_W;
            int8_t *h = hr[r];
            for (bx = 0; bx < ACC_W / 4; bx++, s += 4, h += 3) {
                h[0] = s[0];
                h[1] = MaxAbs(s[1], s[2]);
                h[2] = s[3];
            }
        }
        for (x = 0; x < IMG_W; x++) {
            out[x]             = sLut[(uint8_t)hr[0][x]];
            out[LCD_W + x]     = sLut[(uint8_t)MaxAbs(hr[1][x], hr[2][x])];
            out[2 * LCD_W + x] = sLut[(uint8_t)hr[3][x]];
        }
        out += 3 * LCD_W;
    }
}

/* ---- sending ---------------------------------------------------------------------- */
static void StartSend(void)
{
    DMA_InitTypeDef d = {0};

    CsLow(); DcLow(); Tx8(0x2C); WaitIdle(); DcHigh();          /* RAMWR: pixels follow, CS stays low */
    SpiWidth(SPI_DataSize_16b);

    DMA_DeInit(DMA1_Channel3);
    d.DMA_PeripheralBaseAddr = (uint32_t)&LCD_SPI->DATAR;
    d.DMA_Memory0BaseAddr    = (uint32_t)sBuf;
    d.DMA_DIR                = DMA_DIR_PeripheralDST;
    d.DMA_BufferSize         = LCD_W * REG_H;                   /* halfwords: 35,280 */
    d.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    d.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    d.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    d.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    d.DMA_Mode               = DMA_Mode_Normal;
    d.DMA_Priority           = DMA_Priority_High;
    d.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel3, &d);
    DMA_MuxChannelConfig(DMA_MuxChannel3, 65);                  /* SPI2 TX request, as in the vendor SPI_DMA example */
    SPI_I2S_DMACmd(LCD_SPI, SPI_I2S_DMAReq_Tx, ENABLE);
    __asm__ volatile ("fence" ::: "memory");
    sSendT0 = Cyc();
    sBusy = 1;
    DMA_Cmd(DMA1_Channel3, ENABLE);
}

/* Finish a send once the DMA has queued the last pixel AND the SPI has shifted it out. */
static void Poll(void)
{
    if (!sBusy) return;
    if (DMA_GetFlagStatus(DMA1, DMA1_FLAG_TC3) == RESET) return;
    if (SPI_I2S_GetFlagStatus(LCD_SPI, SPI_I2S_FLAG_TXE) == RESET ||
        SPI_I2S_GetFlagStatus(LCD_SPI, SPI_I2S_FLAG_BSY) != RESET) return;
    {
        uint32_t d = Cyc() - sSendT0;
        sSendCyc += d; if (d > sSendMax) sSendMax = d;
    }
    DMA_Cmd(DMA1_Channel3, DISABLE);
    DMA_ClearFlag(DMA1, DMA1_FLAG_GL3);
    CsHigh();
    SpiWidth(SPI_DataSize_8b);
    sSent++;
    sBusy = 0;
}

void LcdView_SetStatus(LcdStatus s)
{
    if (s != sStatus) { sStatus = s; sDirty = 1; }
}

void LcdView_OnFrame(const AccFrame *f, uint32_t nowMs)
{
    Poll();
    sLastFrameMs = nowMs ? nowMs : 1;
    /* Schedule-based limit (next due = previous due + period, so arrival jitter cannot accumulate), with a few ms of
     * tolerance so a frame arriving slightly early is not thrown away. */
    if (sNextDue != 0 && (int32_t)(nowMs + 4 - sNextDue) < 0) { sDropRate++; return; }
    if (sBusy) { sDropBusy++; return; }

    {
        uint32_t r0 = Cyc(), d;
        RenderImage(f);
        DrawStatusBar();
        DrawActivityBar(f->events);
        d = Cyc() - r0;
        sRenderCyc += d; if (d > sRenderMax) sRenderMax = d;
    }
    StartSend();
    if (sFirstMs == 0) sFirstMs = nowMs ? nowMs : 1;
    sLastMs = nowMs;
    sBlank = 0; sDirty = 0;
    {
        uint32_t period = 1000 / LCD_FPS;
        sNextDue = (sNextDue == 0 || (int32_t)(nowMs - sNextDue) > (int32_t)period) ? nowMs + period : sNextDue + period;
        if (sNextDue == 0) sNextDue = 1;
    }
}

void LcdView_Tick(uint32_t nowMs)
{
    Poll();
    if (sBusy) return;

    if (sDirty) {                               /* status changed (or first draw): redraw the band */
        DrawStatusBar();
        if (sStatus != LCD_ST_STREAMING) { FillRows(BAR_H, IMG_H, 0); DrawActivityBar(0); sBlank = 1; }
        StartSend();
        sDirty = 0;
        sLastFrameMs = 0; sNextDue = 0;
        return;
    }
    if (sStatus != LCD_ST_STREAMING || sBlank || nowMs == 0) return;
    if (sLastFrameMs == 0) { sLastFrameMs = nowMs; return; }            /* start the idle timer */
    if (nowMs - sLastFrameMs < 200) return;
    FillRows(BAR_H, IMG_H, 0);
    DrawActivityBar(0);
    StartSend();
    sBlank = 1;
}

void LcdView_PrintStats(void)
{
    uint32_t mhz = SystemCoreClock / 1000000;
    uint32_t avgUs = sSent ? (uint32_t)(sSendCyc / sSent / mhz) : 0;
    uint32_t span = sLastMs - sFirstMs;
    printf("[LCD] frames sent=%lu in %lu ms (%lu.%lu fps), dropped (send still running)=%lu, dropped (over %u fps)=%lu\r\n",
           (unsigned long)sSent, (unsigned long)span,
           (unsigned long)(span ? (uint64_t)(sSent - 1) * 1000 / span : 0),
           (unsigned long)(span ? (uint64_t)(sSent - 1) * 10000 / span % 10 : 0),
           (unsigned long)sDropBusy, (unsigned)LCD_FPS, (unsigned long)sDropRate);
    printf("[LCD] SPI send avg %lu us, max %lu us (about %lu Mbit/s); drawing avg %lu us, max %lu us per frame\r\n",
           (unsigned long)avgUs, (unsigned long)(sSendMax / mhz),
           (unsigned long)(avgUs ? (uint64_t)LCD_W * REG_H * 16 / avgUs : 0),
           (unsigned long)(sSent ? (uint32_t)(sRenderCyc / sSent / mhz) : 0), (unsigned long)(sRenderMax / mhz));
    sSent = sDropBusy = sDropRate = 0; sSendCyc = 0; sSendMax = 0; sRenderCyc = 0; sRenderMax = 0; sFirstMs = 0; sLastMs = 0;
}
