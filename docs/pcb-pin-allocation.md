# CH32H417 pin allocation for the event-camera recorder PCB

Package **CH32H417QEU6 (QFN128)**. Every pin number, alternate function and voltage domain below comes from the
CH32H417 datasheet V1.8 (Table 2-1-1 pin definitions, notes 5-8) and reference manual V1.7 (GPIO chapter, SDMMC
remap register `SDMMC_RM`), extracted by script from the PDFs and then checked with a small assignment solver.
**Not tested on hardware. Verify each row against the PDFs before committing to a layout.**

## What the pin muxing forces

1. **Every SDMMC pin is in the `VIO18` domain** (the software-switchable 1.2/1.8/2.5/3.3 V rail). UHS-I needs that.
   So anything else you want at 1.8 V has to fit in the same domain, and everything else in the domain follows the
   voltage when it switches.
2. **A 16-bit or 32-bit SDRAM cannot share the chip with UHS-I SD.** In the 1.8 V domain the SDRAM address and
   data lines have very few pin choices (`A5`, `A6`, `A8`, `D13` each have exactly one 1.8 V pin, and they collide
   with the SDMMC pins in every remap). Only the default SDMMC remap works at all, and then only with 8 data
   bits, because the unused SD data pins PA14/PA15/PC6/PC7 may not carry multiplexed output (DS Note 8).
3. **A 16-bit PSRAM on the FSMC does not fit either** (`D13` is only on PC8, `A16`/`A17` only on PD11/PD12, and
   those are SDMMC pins in the relevant remaps).
4. So the real choice is between **A: UHS-I SD + an 8-bit 1.8 V SDRAM (or none)** and **B: 3.3 V SD (High Speed,
   50 MHz) + a 16- or 32-bit 3.3 V SDRAM**. Config A is what the recorder wants; config B is the fallback if you
   need a big fast buffer more than UHS-I speed.

## Config A: UHS-I SD (SDMMC 4-bit, default remap) + 8-bit 1.8 V SDRAM

`VIO18` boots at 3.3 V (XO strap), the SD card is initialised at 3.3 V, CMD11 switches it to 1.8 V, `VIO18` is then
switched to 1.8 V, **and only then** is the SDRAM initialised. Use a **1.8 V mobile LPSDR SDRAM**. A x16 part works
on 8 data lines if its upper-byte data pins are left open and DQMH is tied to VDDQ (half the capacity is usable).
With only 8 lines wired there is no byte-lane masking to connect: tie DQML low (or wire it to a spare pin).

### SD card (SDMMC, 4-bit)

| Signal | MCU pin | QFN128 pin | Domain | Notes |
|---|---|---|---|---|
| SD_CMD | PD2 | 101 | VIO18 | default remap (SDMMC_RM = 00) |
| SD_CLK | PC12 | 98 | VIO18 | default remap (SDMMC_RM = 00) |
| SD_D0 | PC8 | 85 | VIO18 | default remap (SDMMC_RM = 00) |
| SD_D1 | PC9 | 86 | VIO18 | default remap (SDMMC_RM = 00) |
| SD_D2 | PC10 | 96 | VIO18 | default remap (SDMMC_RM = 00) |
| SD_D3 | PC11 | 97 | VIO18 | default remap (SDMMC_RM = 00) |
| (SDMMC D4) | PA14 | 94 | VIO18 | unused in 4-bit mode: no multiplexed OUTPUT on this pin (DS Note 8) |
| (SDMMC D5) | PA15 | 95 | VIO18 | unused in 4-bit mode: no multiplexed OUTPUT on this pin (DS Note 8) |
| (SDMMC D6) | PC6 | 83 | VIO18 | unused in 4-bit mode: no multiplexed OUTPUT on this pin (DS Note 8) |
| (SDMMC D7) | PC7 | 84 | VIO18 | unused in 4-bit mode: no multiplexed OUTPUT on this pin (DS Note 8) |

Other card pins: VDD from the gated 3.3 V rail; CLK gets a 22-33 ohm series resistor near the MCU; pull CMD and
D0-D3 up to `VIO18` (not to the card's 3.3 V); ESD array at the socket. Route CLK, CMD and D0-D3 as one length-matched
group over an unbroken ground plane.

### SDRAM, 8-bit data (FMC)

| Signal | MCU pin | QFN128 pin | Domain | AF |
|---|---|---|---|---|
| D0 | PD13 | 74 | VIO18 | AF0 |
| D1 | PD14 | 75 | VIO18 | AF0 |
| D2 | PD15 | 76 | VIO18 | AF0 |
| D3 | PF0 | 77 | VIO18 | AF2 |
| D4 | PE7 | 52 | VIO18 | AF12 |
| D5 | PE8 | 53 | VIO18 | AF12 |
| D6 | PE9 | 54 | VIO18 | AF12 |
| D7 | PE10 | 55 | VIO18 | AF12 |
| A0 | PE11 | 56 | VIO18 | AF15 |
| A1 | PE12 | 57 | VIO18 | AF15 |
| A2 | PE13 | 58 | VIO18 | AF15 |
| A3 | PE14 | 59 | VIO18 | AF14 |
| A4 | PE15 | 60 | VIO18 | AF15 |
| A5 | PB10 | 61 | VIO18 | AF0 |
| A6 | PB11 | 62 | VIO18 | AF0 |
| A7 | PB12 | 65 | VIO18 | AF0 |
| A8 | PB13 | 66 | VIO18 | AF0 |
| A9 | PB14 | 67 | VIO18 | AF0 |
| A10 | PD10 | 71 | VIO18 | AF0 |
| A11 | PD11 | 72 | VIO18 | AF0 |
| A12 | PD12 | 73 | VIO18 | AF0 |
| BA0 | PB1 | 46 | VIO18 | AF7 |
| BA1 | PA13 | 92 | VIO18 | AF3 |
| CAS_N | PC0 | 26 | VIO18 | AF15 |
| CKE0 | PF3 | 108 | VIO18 | AF4 |
| CLK | PF2 | 79 | VIO18 | AF12 |
| CS_N0 | PD6 | 106 | VIO18 | AF3 |
| RAS_N | PF11 | 48 | VIO18 | AF12 |
| WE_N | PC1 | 27 | VIO18 | AF15 |

Address lines A0-A12 and BA0/BA1 cover up to a 512 Mbit part; unused upper address lines on a smaller part are
simply left unconnected. DQM: not wired (see above). Bandwidth: 8 bits at about 100 MHz is about 100 MB/s peak,
shared between writing in and reading out, so roughly 50 MB/s of pass-through, in line with SDR50 speeds.

## Config B (fallback): 3.3 V SD + 16-bit 3.3 V SDRAM

Set `VIO18` to 3.3 V permanently (or tie it to `VDDIO`). The SD card then runs in High Speed mode (50 MHz, about
25 MB/s peak, so about half of what UHS-I SDR50 offers). SDRAM may use any pin that the other functions leave free. The 16-bit assignment the solver found (with both DQM
lines wired, and with the console, SWD, LCD, buttons and control pins all kept clear) is below. **32-bit was not re-checked
with all of those pins reserved**: it needs 16 more pins, and SDRAM D16 sits on PC14, the LSE crystal pin, so treat
16-bit as the practical maximum. This config also **uses the pins listed as spare** (PB6, PD8, PB3, PB4, PE3, PE5), so
the camera port's CC lines must be handled without the MCU (see the camera table):

| Signal | MCU pin | QFN128 pin | Domain | AF |
|---|---|---|---|---|
| D0 | PD13 | 74 | VIO18 | AF0 |
| D1 | PD14 | 75 | VIO18 | AF0 |
| D2 | PD15 | 76 | VIO18 | AF0 |
| D3 | PF0 | 77 | VIO18 | AF2 |
| D4 | PE7 | 52 | VIO18 | AF12 |
| D5 | PE8 | 53 | VIO18 | AF12 |
| D6 | PE9 | 54 | VIO18 | AF12 |
| D7 | PE10 | 55 | VIO18 | AF12 |
| D8 | PE11 | 56 | VIO18 | AF12 |
| D9 | PE12 | 57 | VIO18 | AF12 |
| D10 | PE13 | 58 | VIO18 | AF12 |
| D11 | PE14 | 59 | VIO18 | AF12 |
| D12 | PE15 | 60 | VIO18 | AF12 |
| D13 | PD8 | 69 | VDDIO | AF12 |
| D14 | PD9 | 70 | VIO18 | AF12 |
| D15 | PD10 | 71 | VIO18 | AF12 |
| A0 | PF5 | 110 | VIO18 | AF12 |
| A1 | PB3 | 115 | VDDIO | AF12 |
| A2 | PB4 | 116 | VDDIO | AF12 |
| A3 | PE0 | 111 | VIO18 | AF0 |
| A4 | PE1 | 112 | VIO18 | AF0 |
| A5 | PB6 | 118 | VDDIO | AF11 |
| A6 | PB11 | 62 | VIO18 | AF0 |
| A7 | PB12 | 65 | VIO18 | AF0 |
| A8 | PB13 | 66 | VIO18 | AF0 |
| A9 | PB14 | 67 | VIO18 | AF0 |
| A10 | PB10 | 61 | VIO18 | AF12 |
| A11 | PD11 | 72 | VIO18 | AF0 |
| A12 | PD12 | 73 | VIO18 | AF0 |
| BA0 | PB1 | 46 | VIO18 | AF7 |
| BA1 | PA13 | 92 | VIO18 | AF3 |
| DQM0 | PC2 | 28 | VIO18 | AF15 |
| DQM1 | PE3 | 2 | VDDIO | AF1 |
| CAS_N | PC0 | 26 | VIO18 | AF15 |
| CKE0 | PE5 | 4 | VDDIO | AF9 |
| CLK | PF2 | 79 | VIO18 | AF12 |
| CS_N0 | PD6 | 106 | VIO18 | AF3 |
| RAS_N | PF11 | 48 | VIO18 | AF12 |
| WE_N | PC1 | 27 | VIO18 | AF15 |

## Camera side (USB 3.0)

| Function | MCU pin | QFN128 pin | Notes |
|---|---|---|---|
| SSTXA / SSTXB | dedicated | 124 / 123 | AC-couple; 90 ohm differential; polarity may be swapped (DS Note 7) |
| SSRXA / SSRXB | dedicated | 127 / 126 | same; do not pass through vias if avoidable |
| VDD12A | dedicated | 125 | 0.1 uF + 2.2 uF; optionally fed from an external 1.2 V DC-DC (a little above the internal LDO's 1.2 V) |
| Type-C CC1 / CC2 | (not used) | | **Use a Type-A host receptacle, or fixed Rp resistors on a Type-C receptacle, instead of the MCU's CC pins (PB3/PB4).** Config B needs PB3 for SDRAM A1; in config A you may use them (`CC1` = PB3, `CC2` = PB4) |
| Camera 5 V | (load switch) | (GPIO PA0/PA1) | current-limited; see the control-signals table |

## Debug and console

| Function | MCU pin | QFN128 pin | Domain | Notes |
|---|---|---|---|---|
| SWCLK | PB8 | 120 | VDDIO | shared with USB 2.0 D+ (`USBHS_DP`): **do not use USB 2.0 on this board** |
| SWDIO | PB9 | 121 | VDDIO | shared with USB 2.0 D- (`USBHS_DM`) |
| NRST | NRST | 25 | | reset button + debug header |
| USART1 TX / RX | PA9 / PA10 | 88 / 89 | VDD33 | the console used by the example; PA9 is also `OTG_VBUS` and PA11/PA12 `OTG_DM/DP`, leave the OTG-FS function unused |

## Control signals (all VDDIO 3.3 V pins, not in the switching domain)

| Signal | MCU pin | QFN128 pin | Domain | Direction | Notes |
|---|---|---|---|---|---|
| CAM_5V_EN | PA0 | 34 | VDDIO | output | load switch enable for the camera's 5 V (power-cycle to re-enumerate) |
| CAM_5V_FAULT | PA1 | 35 | VDDIO | input | load-switch fault / over-current flag (open drain, pull-up) |
| SD_PWR_EN | PA2 | 36 | VDDIO | output | load switch enable for the card's 3.3 V (power-cycle to leave UHS-I mode) |
| SD_DETECT | PA3 | 37 | VDDIO | input | socket card-detect switch, pull-up |
| LED_STATUS | PA4 | 39 | VDDIO | output |  |
| LED_ERROR | PA5 | 40 | VDDIO | output |  |
| SPARE | PB6, PB7, PD8 | 118, 119, 69 | VDDIO |  | free VDDIO pins (PB6/PB7 are also the alternate USART1 pins) |

The spare pins PB6 and PD8 are used by config B's SDRAM (see above); PB7 stays free in both configs.

## LCD (SPI1) and buttons

All of these are on VDDIO (3.3 V) pins, outside the switching `VIO18` domain, so they are unaffected when the SD
card goes to 1.8 V. SPI1 on PF6-PF9 is one contiguous group on AF3 (datasheet SPI master clock up to about 75 MHz,
which is plenty for a small TFT; the SPI has DMA for frame transfers).

| Signal | MCU pin | QFN128 pin | Domain | Function |
|---|---|---|---|---|
| LCD_SCK | PF7 | 18 | VDDIO | SPI1_SCK, AF3 |
| LCD_MOSI | PF8 | 19 | VDDIO | SPI1_MOSI, AF3 |
| LCD_MISO | PF9 | 20 | VDDIO | SPI1_MISO, AF3 (most small LCDs are write-only: keep the pin free) |
| LCD_CS | PF6 | 17 | VDDIO | SPI1_NSS, AF3 (or drive it as a GPIO) |
| LCD_DC | PF10 | 21 | VDDIO | GPIO output (data / command) |
| LCD_RST | PE2 | 1 | VDDIO | GPIO output |
| LCD_BL | PB5 | 117 | VDDIO | TIM3_CH2 (AF2): PWM backlight dimming |

Buttons: each has its own EXTI line number (0-15 lines are shared by pin index across ports, so buttons on
different pin numbers can all interrupt independently). Add an RC or firmware debounce.

| Signal | MCU pin | QFN128 pin | Domain | Wiring | Use |
|---|---|---|---|---|---|
| BTN_START_STOP | PA6 | 41 | VDDIO | input, pull-up, to GND; EXTI6 | start / stop the stream |
| BTN_UP | PA7 | 42 | VDDIO | input, pull-up, to GND; EXTI7 | menu up / increase |
| BTN_DOWN | PA8 | 87 | VDDIO | input, pull-up, to GND; EXTI8 | menu down / decrease |
| BTN_LEFT | PB2 | 47 | VDDIO | input, pull-up, to GND; EXTI2 | previous setting |
| BTN_RIGHT | PC4 | 43 | VDDIO | input, pull-up, to GND; EXTI4 | next setting |
| BTN_OK | PC5 | 44 | VDDIO | input, pull-up, to GND; EXTI5 | select / apply |
| BTN_BACK | PB15 | 68 | VDDIO | input, pull-up, to GND; EXTI15 | cancel / leave menu |

The LEDs on PA4/PA5 use pin numbers 4 and 5, which share EXTI lines with PC4/PC5, but they are outputs so it
does not matter. The list leaves PB6, PB7 and PD8 free for a rotary encoder, a touch interrupt or a UART.

## Power, clock and strap pins

| Pin(s) | QFN128 | Requirement |
|---|---|---|
| VDD33 | 16, 93, 128 | 2.4-3.6 V; **at least 2.7 V while VIO18 switches low to high**; 0.1 uF each and 10 uF on the main pin |
| VDDIO | 6, 30, 38, 51, 64, 82, 114 | 1.65-3.6 V, never above VDD33/VDD33A; 0.1 uF each, 10 uF next to VIO18, and **much larger than the total VIO18 capacitance** |
| VIO18 | 63, 81, 105 | output of the internal I/O LDO (1.1-3.6 V, software-switchable); 0.1 uF each and 2.2 uF on the main pin |
| VDDK | 11, 80 | core, 0.1 uF each, 2.2 uF on the main pin |
| XI / XO | 23 / 24 | crystal. **XO also carries the strap resistor that sets the VIO18 power-up voltage** (datasheet Table 3-2, values ambiguous in the text extraction): follow WCH's reference schematic for how the two share the pin |
| NRST | 25 | |

## Open checks before layout

- **Note 8 wording.** I read "cannot be used for multiplexed output" as excluding alternate-function outputs on the
  unused SDMMC data pins (PA14, PA15, PC6, PC7). GPIO output and alternate input are allowed. If a test shows
  otherwise, the constraints loosen.
- **`VIO18` XO strap values** (Table 3-2) and how the pull-down coexists with the crystal.
- **8-bit SDRAM on a x16 part.** Confirm the FMC SDRAM controller's 8-bit mode against your chosen device
  (row/column count, refresh, DQM handling) and that the SDMMC DMA can read from the external SDRAM range at all
  (otherwise the data goes through internal SRAM).
- **Which SDMMC remap register bits apply to your chosen pins:** default mapping is `SDMMC_RM = 00`.
- **The 3.3 V SDRAM in config B and the LPSDR in config A are different parts**; the pin assignments above are for
  the controller only.
