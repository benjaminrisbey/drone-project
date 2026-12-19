# TBS Lucid H7 (STM32H743): research notes

What this folder's files and the wiki's plan (`docs/firmware/5-lucid-h7.md`) are built on: every
pin, clock setting and DMA request number, each with where it came from, and the places where the
sources disagree. Researched 8 December 2026 for bare-metal board support (CMSIS headers, no
HAL). Written before anything had been tried on the board; where the board has since answered,
the note says so with its date. These notes assumed ours had two MPU6000s. **It has two
ICM-42688-Ps** (SPI1 and SPI4): the self-test read both chips' identity registers as `0x47` on
16 December 2026. What is said below about the MPU6000 applies to other Lucids.

## Sources

Short names used in the tables:

| Tag | Source |
|---|---|
| **BF** | Betaflight unified target `configs/TEBS/TBS_LUCID_H7/config.h` (note: the folder is `TEBS`, not `TBS`): <https://github.com/betaflight/config/blob/master/configs/TEBS/TBS_LUCID_H7/config.h> |
| BF-V3 | `configs/TEBS/TBS_LUCID_H7_V3/config.h` and `TBS_LUCID_H7_OEM/config.h` (newer hardware, **different motor pins**; not ours, see [motors](#4-motors)) |
| **AP** | ArduPilot `libraries/AP_HAL_ChibiOS/hwdef/TBS_LUCID_H7/hwdef.dat`: <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_HAL_ChibiOS/hwdef/TBS_LUCID_H7/hwdef.dat> |
| AP-BL | same folder, `hwdef-bl.dat` (ArduPilot bootloader) |
| AP-README | same folder, `README.md` |
| BF-TIM | Betaflight H7 timer table: <https://github.com/betaflight/betaflight/blob/master/src/platform/STM32/timer_stm32h7xx.c>; `TIMER_PIN_MAP(i, pin, occurrence, dmaopt)` semantics in `src/main/pg/timerio.c` ("o = hardware pin occurrence (1-based) within timerHardware") |
| BF-CLK | Betaflight H7 clock set-up: <https://github.com/betaflight/betaflight/blob/master/src/platform/STM32/startup/system_stm32h7xx.c> |
| AP-CLK | ArduPilot H7 clock tree: <https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_HAL_ChibiOS/hwdef/common/stm32h7_mcuconf.h> |
| ChibiOS | <https://github.com/ChibiOS/ChibiOS/blob/master/os/hal/ports/STM32/STM32H7xx/hal_lld_type1.h> and `hal_lld.c` (what ArduPilot runs on) |
| **RM** | RM0433 Rev 9 (October 2026), STM32H742/743/753/750 reference manual: <https://www.st.com/resource/en/reference_manual/rm0433-stm32h742-stm32h743753-and-stm32h750-value-line-advanced-armbased-32bit-mcus-stmicroelectronics.pdf> |
| **DS** | DS12110 Rev 11 (January 2026), STM32H743xI/G datasheet: <https://www.st.com/resource/en/datasheet/stm32h743vi.pdf> (alternate functions: Table 10) |
| ST-HAL | <https://github.com/STMicroelectronics/stm32h7xx-hal-driver> `Inc/stm32h7xx_hal_dma.h` (DMAMUX request IDs), `Src/stm32h7xx_hal_pwr_ex.c` (supply / VOS sequence) |
| CMSIS-H7 | <https://github.com/STMicroelectronics/cmsis-device-h7/tree/v1.10.8> |
| Old wiki | The old repository's wiki (drone-project-old, `docs/`): `hardware/overview.md#our-lucid`, `hardware/wiring.md#drone-wiring`, `hardware/build-guide.md`, `design/protocols.md` |

Alternate-function (AF) numbers below were read from DS Table 10 for every pin listed; all match
what BF/AP imply.

---

## 1. Clock source, LEDs, beeper, power switches

| Item | Value | BF | AP | Notes |
|---|---|---|---|---|
| HSE | **8 MHz**, crystal (HSEON, no HSEBYP) | no `SYSTEM_HSE_MHZ`, so the build default `HSE_VALUE ?= 8000000` (Betaflight `Makefile`); BF-CLK uses `RCC_HSE_ON` | `OSCILLATOR_HZ 8000000` | Agree. Crystal-vs-oscillator not confirmed from a schematic; both firmwares run it as a crystal (no bypass). |
| LED0 (blue, "ACT") | **PE3**, **active-low** | `LED0_PIN PE3`, no inversion; Betaflight `light_led.c` writes `on ? inverted : !inverted`, so on = low | `PE3 LED0 OUTPUT LOW`, AP-BL `HAL_LED_ON 0` | Agree. |
| LED1 (green, "B/E") | **PE4**, active-low | `LED1_PIN PE4` | `PE4 LED1 OUTPUT LOW` | Agree. |
| Beeper | **PA15**, **active-high** (pin high = sound) | `BEEPER_PIN PA15`, `BEEPER_INVERTED`, `BEEPER_PWM_HZ 2500` (`sound_beeper.c`: inverted means on = high) | `PA15 BUZZER OUTPUT LOW` (idle low) | Agree on polarity. BF drives it as 2.5 kHz PWM (PA15 = TIM2_CH1, AF1) for passive buzzers; a plain GPIO works for an active buzzer. |
| 9 V BEC enable ("VPWR", "DVTX SW", "VTX PWR") | **PC13**, high = 9 V on | `PINIO3_PIN PC13`, `PINIO3_CONFIG 129` (out, inverted, so high by default) | `PC13 VPWR OUTPUT LOW GPIO(83)`, `RELAY4_DEFAULT 1` (defaults.parm) | **Our Walksnail VTX runs from the 9 V pad: our firmware must drive PC13 high or the VTX gets no power.** AP-README: "Setting this GPIO low removes voltage supply". (AP-BL comment says "on" but sets it LOW.) |
| VSW (VBAT/5 V pad switch) | **PD10** (AP) | BF labels PD10 "CAM SW" | `PD10 VSW`, `RELAY2_DEFAULT 1` | **Label disagreement**: original BF target swaps the names of PD10/PD11; BF-V3/OEM and AP agree PD10 = VSW, PD11 = CAMSW. All default high. |
| CAM switch (CAM1/CAM2) | **PD11** (AP) | BF labels PD11 "VSW" | `PD11 CAMSW`, `RELAY3_DEFAULT 1` | High = CAM1 (AP-README). |
| CAN silent | PD3 | `CAN1_SILENT_PIN PD3` | `PD3 GPIO_CAN1_SILENT OUTPUT LOW` | Not needed. |

PC13 and PC15 are backup-domain pins with weaker outputs (DS has a separate output table for
PC13/PC14/PC15); fine for an enable line or a chip-select, keep them at low speed.

## 2. IMU SPI buses (two IMUs: ICM-42688-Ps on ours, MPU6000s on some)

| | IMU 1 | IMU 2 | Source |
|---|---|---|---|
| Bus | **SPI1** | **SPI4** | BF, AP agree |
| SCK | **PA5**, AF5 | **PE12**, AF5 | BF, AP, DS |
| MISO | **PA6**, AF5 | **PE13**, AF5 | BF (`SDI`), AP, DS |
| MOSI | **PD7**, AF5 | **PE14**, AF5 | BF (`SDO`), AP, DS |
| CS (active low, GPIO) | **PC15** | **PE11** | BF, AP agree |
| Data-ready (EXTI) | **PB2** (EXTI line 2, `EXTI2_IRQn`, SYSCFG_EXTICR1 port B) | **PE15** (EXTI line 15, `EXTI15_10_IRQn`, SYSCFG_EXTICR4 port E) | **BF only** (`GYRO_1_EXTI_PIN PB2`, `GYRO_2_EXTI_PIN PE15`). AP doesn't list DRDY pins (it polls the FIFO), so **not cross-checked**. BF also sets `ENSURE_MPU_DATA_READY_IS_LOW` (it skips the EXTI if the pin reads high at init). |
| SPI mode | Mode 3 | Mode 3 | AP `SPIDEV mpu6000_1 SPI1 ... MODE3 1*MHZ 4*MHZ` |
| SPI clock used | AP: 1 MHz init / 4 MHz run | same | AP. Old wiki: MPU6000 allows 1 MHz for all registers, 20 MHz for sensor/interrupt reads. |
| Board rotation (MPU6000) | AP: `ROTATION_ROLL_180`; BF: `CW90_DEG_FLIP` | AP: `ROTATION_ROLL_180_YAW_270`; BF: `CW0_DEG_FLIP` | **Disagree, see below** |

Other buses on the board (keep their chip-selects high so they stay off the bus; AP-BL drives all
of these high at boot): SPI2 PB13/PB14/PB15 (AF5) for the AT7456E analog OSD, CS **PB12**; SPI3
PB3 (AF6) / PB4 (AF6) / PB5 (AF7) external, CS **PD4** and **PE2**. Barometer DPS310/DPS368 or
BMP390 at 0x76 on **I2C2** PB10/PB11 (AF4); I2C1 PB6/PB7 (AF4) for an external compass.

**Rotation disagreement.** BF has one alignment per gyro slot for every supported chip
(`CW90_DEG_FLIP` for SPI1, `CW0_DEG_FLIP` for SPI4; in Betaflight a `_FLIP` is a 180-degree pitch
then the yaw). AP has separate entries per chip: ICM-42688 `YAW_270` (SPI1) / `YAW_180` (SPI4),
MPU6000 `ROLL_180` (SPI1) / `ROLL_180_YAW_270` (SPI4). Both agree the MPU6000s are mounted
upside-down (a flip), but the yaw parts don't line up. The two projects also apply their rotation
after different raw-axis conventions (ArduPilot's Invensense drivers swap X/Y and negate Z first),
so the numbers can't be compared directly. **Don't trust either; measure the axes on the bench**
(the planned bench check: tilt nose-down, roll right, yaw clockwise, and check each sign).

## 3. UARTs

All TX/RX AFs confirmed against DS Table 10.

| UART | TX | RX | AF | BF | AP use (`SERIAL_ORDER`) | Notes |
|---|---|---|---|---|---|---|
| USART1 | PA9 | PA10 | 7 | yes | SERIAL1; RX1 = SBUS pin of the HD VTX connector | AP: NODMA |
| USART2 | PD5 | PD6 | 7 | yes | SERIAL2, GPS | |
| **USART3** | **PD8** | **PD9** | 7 | yes | SERIAL3, **MSP DisplayPort on the HD VTX connector** | **Our VTX**: the old wiki's `design/protocols.md` says "Flight controller → Walksnail VTX: UART3 at 115 200 baud" |
| UART4 | PB9 | PB8 | 8 | yes | SERIAL4, MAVLink (Telem1) | |
| UART5 | (PB13) | (PB12) | | only in BF-V3/OEM | | Not on our board's original target (PB12/PB13 are the OSD's SPI2 there) |
| **USART6** | **PC6** | **PC7** | 7 | yes; **`SERIALRX_UART SERIAL_PORT_USART6`, `SERIALRX_PROVIDER SERIALRX_CRSF`** | SERIAL6, **RC input** | **Probably our RP3** (default RX port in both firmwares), **but the old wiki doesn't record it**: its build guide's step 7 says "solder the RP3 to one of the free UARTs ... write down the UART number". Check the pads or Betaflight's Ports tab / `diff all`. |
| UART7 | PE8 | PE7 | 7 | yes | SERIAL7, Telem2 with RTS PE9 / CTS PE10 | |
| UART8 | PE1 | PE0 | 8 | yes | SERIAL8, ESC telemetry; "RX8 on ESC connector" (AP-README) | |

USB: **PA11 = OTG_FS_DM, PA12 = OTG_FS_DP, AF10** (BF/AP/DS). On the H743 this is the
`USB2_OTG_FS` peripheral (CMSIS `USB2_OTG_FS`, `RCC_AHB1ENR_USB2OTGFSEN`). SWD: PA13 SWDIO, PA14 SWCLK.

## 4. Motors

**Our board is the original** (item 10 below: it came with Betaflight built for
`TBS_LUCID_H7`), so that target applies. **BF-V3/OEM put M1-M4 on PA0-PA3 instead**; don't use those
targets. M1-M4 are on both the ESC connector and separate pads (AP-README).

| Motor | Pin | BF timer (TIMER_PIN_MAP occurrence into BF-TIM) | AP timer | AF | Channel DMAMUX1 request | UP request |
|---|---|---|---|---|---|---|
| **M1** | **PB0** | occ. 2 = **TIM3_CH3** | TIM3_CH3 (BIDIR) | **2** | TIM3_CH3 = **25** | TIM3_UP = **27** |
| **M2** | **PB1** | occ. 2 = **TIM3_CH4** | TIM3_CH4 | **2** | TIM3_CH4 = **26** | TIM3_UP = 27 |
| **M3** | **PA0** | occ. 2 = **TIM5_CH1** | **TIM2_CH1** (BIDIR) | TIM5: **2**; TIM2: 1 | TIM5_CH1 = **55** (TIM2_CH1 = 18) | TIM5_UP = **59** (TIM2_UP = 22) |
| **M4** | **PA1** | occ. 2 = **TIM5_CH2** | **TIM2_CH2** | TIM5: **2**; TIM2: 1 | TIM5_CH2 = **56** (TIM2_CH2 = 19) | TIM5_UP = 59 (TIM2_UP = 22) |
| M5 | PA2 | TIM5_CH3 | TIM5_CH3 | 2 | 57 | 59 |
| M6 | PA3 | TIM5_CH4 | TIM5_CH4 | 2 | 58 | 59 |
| M7 | PD12 | occ. 1 = TIM4_CH1 | TIM4_CH1 | 2 | 29 | TIM4_UP = 32 |
| M8 | PD13 | TIM4_CH2 | TIM4_CH2 | 2 | 30 | 32 |
| (M9, M10) | PD14, PD15 | not in BF original | TIM4_CH3/CH4 (AP PWM 9-10) | 2 | 31 / none (there is no TIM4_CH4 DMA request) | 32 |
| Servo / PWM 11-12 | PE5, PE6 | TIM15_CH1/CH2 | TIM15_CH1/CH2 (NODMA) | 4 | TIM15_CH1 = 105 | TIM15_UP = 106 |
| LED strip | PA8 | TIM1_CH1 | TIM1_CH1 | 1 | 11 | TIM1_UP = 15 |

DMAMUX request IDs from ST-HAL `stm32h7xx_hal_dma.h`, spot-checked against RM's DMAMUX1 input
table (`tim3_up_dma` = req_in27, `tim5_up_dma` = 59, `tim2_up_dma` = 22, `spi1_rx_dma` = 37,
`spi4_rx_dma` = 83, `usart6_rx_dma` = 71, `tim15_ch1_dma` = 105).

- **Disagreement (harmless):** PA0/PA1 can be TIM2 (AF1) or TIM5 (AF2). BF picks TIM5, AP picks
  TIM2. Both are 32-bit APB1 timers clocked the same; either works. TIM5 matches BF, whose DMA
  options name `TIMUP3`, `TIMUP4` and `TIMUP5`.
- **The four motors do not share one timer.** M1/M2 are TIM3 CH3/CH4, M3/M4 are TIM5 (or TIM2)
  CH1/CH2. A DShot burst needs **two** burst DMAs:
  - TIM3: TIM3_UP (req 27) → `TIM3->DMAR`, `TIM3->DCR` DBA = offset of CCR3 (0x3C / 4 = 15),
    DBL = 1 (2 transfers: CCR3, CCR4).
  - TIM5: TIM5_UP (req 59) → `TIM5->DMAR`, DBA = CCR1 (0x34 / 4 = 13), DBL = 1 (CCR1, CCR2).
    TIM5's CCRs are 32-bit, so use 32-bit DMA transfers (or 16-bit with care).
  Alternatively one DMA per channel (requests 25, 26, 55, 56). AP groups PWM 1-2 / 3-4 as
  separate rate groups for exactly this reason (AP-README).
- Buffers for these DMAs must be in `.dma_buffers` (DTCM is unreachable by DMA1/DMA2).
- **Run on the board 17 December 2026** (`motors.cpp`, the self-test's DShot checks): the two
  bursts as above, on DMA1's streams 0 and 1 with requests 27 and 59, send every frame right.
  The self-test measures them with two more timers in gated mode, which shows two of the chip's
  internal trigger connections: TIM3's trigger output is TIM1's internal trigger 2, and TIM5's
  is TIM8's internal trigger 3.

## 5. Battery voltage and current

| Signal | Pin | ADC channel (DS) | Scale | BF | AP |
|---|---|---|---|---|---|
| **Battery voltage** | **PC0** | ADC1/2/3 INP10 | **x11** (divider, e.g. 10k:1k) | `ADC_VBAT_PIN PC0`, voltage scale default 110 (= x11; BF-V3 sets `DEFAULT_VOLTAGE_METER_SCALE 110` explicitly) | `HAL_BATT_VOLT_PIN 10`, `HAL_BATT_VOLT_SCALE 11.0` |
| **Current** | **PC1** | ADC1/2/3 INP11 | **40 A/V** = 25 mV/A, offset 0 | `ADC_CURR_PIN PC1`, `DEFAULT_CURRENT_METER_SCALE 250` (0.1 mV/A units → 25 mV/A) | `HAL_BATT_CURR_PIN 11`, `HAL_BATT_CURR_SCALE 40.0` |
| RSSI (analog) | PC5 | ADC1/2 INP8 | | `ADC_RSSI_PIN PC5` | pin 8 |
| Airspeed | PC4 | ADC1/2 INP4 | | ext1 | pin 4 |
| Battery 2 V / I | PA4 / PA7 | INP18 / INP7 | x11 / ? | ext2 / ext3 | pins 18 / 7 |

Agree. Current comes from the ESC through the 8-pin cable (AP-README: up to 130 A). The 40 A/V
figure is the board default; calibrate against a known load with our 60 A ESC. ADC on the H743 is
16-bit by default; scale accordingly (Vref = 3.3 V assumed).

**Written, 17 December 2026** (`firmware/chip/stm32h7/adc.cpp`, `battery.cpp` beside this file;
the wiki's step 7 has what the board showed). What the sources said, where they disagreed, and
which the board bore out:

- **Which ADC.** The internal inputs are on ADC3 only: 17 is VBAT/4, 18 the temperature sensor,
  19 VREFINT (RM0433 Table 209; the HAL's `ADC_CHANNEL_VREFINT` and friends agree). PC0 and PC1
  are `ADC123_INP10` and `INP11` (DS12110 Table 9), both "slow" channels. AP's
  `STM32H743xx.py` leaves them out of its `ADC3_map`; ST's documents and BF's tag map have
  them, and **on the board ADC3 reads both.** BF and AP read the pins with ADC1 and use ADC3
  for the internal inputs. We use ADC3 for all of it.
- **Clock.** `CKMODE = 11`, adc_sclk / 4, with adc_sclk = HCLK = 200 MHz. **Revision V divides
  by 2 again** in front of the analog block whatever CKMODE is (RM0433 25.4.3, Fig. 136), so
  fADC = 25 MHz and `BOOST[1:0] = 10` (00 to 6.25 MHz, 01 to 12.5, 10 to 25, 11 to 50; the
  HAL's `ADC_ConfigureBoostMode` has the same steps and the same halving). BF's comment on
  its `ADC_CLOCK_SYNC_PCLK_DIV4` line says 50 MHz at a 200 MHz bus; upstream ChibiOS's BOOST
  macro ignores the halving too. Revision Y has one BOOST bit, no halving and a 36 MHz limit:
  not written, refused. AP clocks its ADCs from PLL3 instead (32 MHz, asynchronous).
- **`ADCSEL`.** Reset value 00 is pll2_p_ck, and PLL2 is off. BF sets it to per_ck (HSI,
  64 MHz) with the comment "(Only) ADC3 (sometimes) fails to self calibrate without these?
  Need to verify". We set it too. **The board showed no difference:** 400 starts with it, 150
  without, none failed.
- **Calibration.** Offset and linearity together (`ADCAL | ADCALLIN`), single-ended: 165 010
  / fADC (DS12110 Table 174), 6.6 ms, and a start measures 6.9 ms on the board. The LL
  header's own notes give other figures (16 384 and 131 072 cycles). AN5354 2.5 says the
  offset calibration must be run after power-up, and that the factory's linearity codes
  (`0x1FF1EC00`, six words for each ADC; the HAL's `HAL_ADCEx_LinearCalibration_FactorLoad`)
  must be loaded before use, or a linearity calibration run, "preferably" at fADC = 10 MHz
  and VREF of 2 V or less. Ours runs at 25 MHz and 3.3 V. BF and ChibiOS run the offset only
  and load nothing. **On the board the linearity part made no difference** to VREFINT
  (24 129 to 24 132 without it) or to PC0 at 0.233 V; a start without it takes 0.3 ms.
  `CALFACT_S` comes out at 976 to 978 either way.
- **Enabling.** RM0433: clear `ADRDY` by writing 1, set `ADEN`, wait for `ADRDY`. The HAL
  adds that an `ADEN` set within four ADC clock cycles of `ADCAL` clearing is dropped, and
  keeps setting it until `ADRDY`. That rule isn't in RM0433 Rev 9. We wait 10 us and do the
  same.
- **`ADC_CR`'s rs bits** (`ADCAL`, `JADSTP`, `ADSTP`, `JADSTART`, `ADSTART`, `ADDIS`, `ADEN`):
  the LL masks them out of every read-modify-write (`ADC_CR_BITS_PROPERTY_RS`); ChibiOS uses
  plain `|=`. We mask.
- **`PCSEL`** must be set for a pin's channel (RM0433 25.4.12). For 17 to 19 the RM is silent,
  the HAL sets nothing and AP sets them all. We follow the HAL, and **the internal inputs
  read right without it.**
- **`CFGR`** resets to `0x80000000`: `JQDIS`. Kept set. Every ADC erratum listed for revision
  V (ES0392 Rev 16, 2.9.1 to 2.9.6, 2.9.12, 2.9.13) is about the injected queue, dual mode or
  the watchdog output, none about one ADC converting a regular channel on a software trigger.
- **Resolution.** 16 bits is `RES = 000` on both revisions. The other codes differ between Y
  and V (12-bit is 010 or 110), and the HAL and ChibiOS write different ones.
- **Sampling.** 810.5 cycles, 32.4 us at 25 MHz, for every input. VREFINT needs 4.3 us and
  the temperature sensor 9 us (DS12110 Tables 117, 180); a slow channel at 680 ohms needs
  0.35 us (Table 175). BF uses 810.5 for the internal inputs and 387.5 for pins.
- **Factory values** (16-bit, VDDA = 3.3 V): `VREFINT_CAL` at `0x1FF1E860`, 30 C; `TS_CAL1`
  at `0x1FF1E820`, 30 C; `TS_CAL2` at `0x1FF1E840`, **130 C on revision V**, 110 C on Y
  (DS12110 Tables 118, 181; the LL's `TEMPSENSOR_CAL2_TEMP` picks by `IDCODE`). AP's
  `AnalogIn.cpp` has 110 for every revision. On the board: VREFINT reads 24 114 to 24 145,
  VDDA 3.305 V, the chip 33 to 34 C.
- **The analog switches' booster** (`SYSCFG_PMCR.BOOSTEN`) is for a supply under 2.7 V
  (RM0433, AN5354; DS12110 says 2.4 V). Ours is 3.3 V: left off.
- **PC0 reads 0.233 V with no battery,** 2.56 V at the battery's wires, with the board powered
  over USB. Not traced. PC1 reads 0.
- **The divider (x11) agrees with a multimeter at 2.56 V** (17 December 2026: an XL830L on
  the battery's plug read 2.56 to 2.57 V, the firmware 2.54 to 2.56 V), and at a 6S pack's
  voltage (the settings page 23.85 V with the pack plugged in and no fuse, the meter 23.9 V
  on the pack once unplugged).
- **Not checked against anything outside the chip:** the current sensor's 40 A/V is still
  BF's and AP's figure alone.

## 6. microSD and USB

| Signal | Pin | AF |
|---|---|---|
| SDMMC1_D0 | PC8 | 12 |
| SDMMC1_D1 | PC9 | 12 |
| SDMMC1_D2 | PC10 | 12 |
| SDMMC1_D3 | PC11 | 12 |
| SDMMC1_CK | PC12 | 12 |
| SDMMC1_CMD | PD2 | 12 |
| Card detect | none | |

BF (`SDIO_DEVICE SDIODEV_1`, `SDIO_USE_4BIT 1`, `SDCARD_DETECT_PIN NONE`) and AP agree. SDMMC1 is
4-bit SDMMC, not SPI. **SDMMC1's internal DMA can reach AXI SRAM (and flash) but not DTCM or
SRAM1-3** (RM Table 3), which is one reason `.dma_buffers` is in AXI SRAM. Kernel clock default
`pll1_q_ck` (RCC_D1CCIPR.SDMMCSEL = 0).

USB: OTG_FS on PA11/PA12 (AF10), see [UARTs](#3-uarts). Kernel clock: `RCC_D2CCIP2R.USBSEL`
(00 = off at reset, 01 = pll1_q, 10 = pll3_q, 11 = HSI48). Simplest: HSI48 on (`RCC_CR.HSI48ON`),
USBSEL = 11, CRS synchronised to USB SOF (BF uses `RCC_CRS_SYNC_SOURCE_USB2`). Also set
`PWR_CR3.USB33DEN` and wait for `USB33RDY` (AP sets `PWR_CR3_LDOEN | PWR_CR3_USB33DEN`).

**Written, 17 December 2026** (`firmware/chip/stm32h7/usb.cpp`; the wiki's step 9 has what the
board showed). What the sources said, where they disagreed, and which the board bore out:

- **CRS source for this bus's SOF.** RM0433 Table 87: `SYNCSRC` 00 is "USB2 SOF", 11 is
  reserved. ST's HAL (`stm32h7xx_hal_rcc_ex.c`, `HAL_RCCEx_CRSConfig`): 00 on revision Y only,
  11 (`RCC_CRS_SYNC_SOURCE_USB2`) on later ones. **On ours, revision V, 11 is right:** the CRS
  flags a SYNC every millisecond and trims by them. The reset value, 10, is the other core's.
  RELOAD and FELIM are right at reset for a 1 kHz SOF (RM 9.4.6). On revision Y CRS-by-SOF
  doesn't work at all (ES0392 2.2.3). AP avoids the CRS: PLL3 (M 2, N 72, Q 6) gives 48 MHz
  from the 8 MHz crystal. ST's own H743 CDC example uses PLL3 too.
- **Core version.** `GSNPSID` reads `0x4F54330A`, 3.30a, so ST's driver's special case for
  3.10a (a "transfer complete" for every SETUP) doesn't apply. `GHWCFG3` gives 952 words of
  FIFO RAM; RM 57.14.12 says 1024.
- **TRDT.** RM Table 528 has one row, 0x9, for AHB above 30 MHz (the high-speed case); the HAL
  uses 6 for full speed at HCLK of 32 MHz or more, TinyUSB the same, ChibiOS 5. We use 6.
- **No VBUS sensing:** PA9 and PA10 are USART1 on this board in both BF and AP. Clear
  `GCCFG.VBDEN`, set `GOTGCTL.BVALOEN | BVALOVAL`. The H7 has no `NOVBUSSENS` bit.
- **ES0392 on revision V:** 2.25.7, a zero-length IN packet can go out as something else unless
  it is enabled in steps (SNAK, wait 20 AHB cycles, EPENA, wait 15, CNAK). Neither the HAL nor
  TinyUSB does this; we do. 2.25.5 and 2.25.6 concern an interrupt we never unmask (CIDSCHG).
- **A wait nobody writes down:** a core soft reset (`GRSTCTL.CSRST`) asked for within about
  100 ns of enabling the core's clock in `RCC_AHB1ENR` never completes. Found by the release
  build on the board.
- **`PWR_CR3`** is reset only by power-on (RM 6.8.4), so a missing `USB33DEN` could hide behind
  whatever ran before. It doesn't here: the bit reads 0 when our program starts, after the
  loader as well.
- **The ROM loader** uses HSI48 and the CRS for its own DFU (AN2606, section 63).
- **The HSE isn't as exact as a crystal's.** The flight firmware's millisecond count gains
  0.10 % on the computer's clock (39 ms in 40 s). So
  HSI48 with the CRS is the better USB clock here than PLL3 from the HSE, which would start
  0.10 % out of the 0.25 % USB allows.
- **IDs.** BF uses ST's `0483:5740`; AP uses pid.codes' `1209:5740`, registered to ArduPilot.
  `1209:0001` to `0010` are pid.codes' test IDs, not for anything given to others.

## 7. Memory map (H743xI, RM Table 7, Section 2.4)

| Region | Address | Size | Who can reach it (RM Table 3) | Use |
|---|---|---|---|---|
| ITCM | 0x0000 0000 | 64 KB | CPU, MDMA | fast code (optional) |
| Flash bank 1 | 0x0800 0000 - 0x080F FFFF | 1 MB, 8 x 128 KB sectors | CPU, all DMAs except BDMA | code |
| Flash bank 2 | 0x0810 0000 - 0x081F FFFF | 1 MB, 8 x 128 KB sectors | same | code overflow; **last sector 0x081E 0000 - 0x081F FFFF = settings** |
| DTCM | 0x2000 0000 | 128 KB | **CPU and MDMA only** (not DMA1/DMA2/BDMA/SDMMC1) | .data, .bss, stack |
| AXI SRAM (D1) | 0x2400 0000 | 512 KB | everything except BDMA (incl. SDMMC1) | **.dma_buffers**, big buffers |
| SRAM1 (D2) | 0x3000 0000 | 128 KB | everything except BDMA and SDMMC1 | spare; clock off at reset (`RCC_AHB2ENR.SRAM1EN`) |
| SRAM2 (D2) | 0x3002 0000 | 128 KB | same | clock off at reset (`SRAM2EN`) |
| SRAM3 (D2) | 0x3004 0000 | 32 KB | same | clock off at reset (`SRAM3EN`) |
| SRAM4 (D3) | 0x3800 0000 | 64 KB | CPU, MDMA, DMA1/2, SDMMC2, **BDMA** | BDMA buffers only |
| Backup SRAM | 0x3880 0000 | 4 KB | | |

Flash: 2 MB as two 1 MB banks, each 8 x 128 KB sectors; 256-bit (32-byte) flash words with ECC,
so writes are 32 bytes at a time and erase is a whole 128 KB sector (RM Section 4). The settings
sector is in bank 2, so it can be written while code runs from bank 1 (as long as the firmware is
under 1 MB). ArduPilot uses sectors 14-15 for its storage (`STORAGE_FLASH_PAGE 14`); ArduPilot's
bootloader is in sector 0 (`FLASH_RESERVE_START_KB 128`), which our SWD flashing overwrites.
Betaflight can always be restored over USB DFU (ROM bootloader, BOOT button).

**Saving to the settings' sector** (step 6). From RM0433 Rev 9, chapter 4, unless another source
is named; read 17 December 2026.

- **Three locks.** Each bank has a key register, a control register and a status register of its
  own (`KEYR1`/`CR1`/`SR1`, `KEYR2`/`CR2`/`SR2`), and the option bytes a third key and lock
  (`OPTKEYR`, `OPTCR`): table 22. The driver writes only `KEYR2`, `CR2`, `CCR2` and addresses
  in bank 2, so it can't erase or write bank 1, where the program is, or change the option
  bytes. ST's own driver and ArduPilot unlock both banks; ours doesn't.
- **Unlocking** (4.5.1): `0x45670123` then `0xCDEF89AB` to `KEYR2`, and only if `CR2`'s LOCK is
  set. A wrong key, a key to a bank already unlocked, or a write to another of the bank's
  registers between the two is a bus error and leaves the bank locked until the next reset.
- **Erase** (4.3.10): clear old flags through `CCR2` (`SR2` is read-only), set SER and the
  sector number, set START, wait for QW. On revision V wait on QW, not BSY, which can come and
  go during a write (ST's AN5312, 1.1.1). BER in the same register erases the whole bank.
- **Write** (4.3.9): set PG, write one 32-byte flash word at a 32-byte address, wait for QW.
  ST's driver and ArduPilot both do it as eight 32-bit writes. A word that is only part written
  is put in flash only by FW, the "force write" bit: never set it.
- **One write to a flash word after an erase** (4.3.9): writing one that isn't blank "may lead
  to an inconsistent ECC code that will be systematically reported". ArduPilot checks a word
  is all ones before it writes it; so do we, for the whole sector, after the erase.
- **A word whose error-correcting code doesn't match is a bus error to read** (4.7.7, table 27),
  with the DBECCERR flag and the word's address in `FLASH_ECC_FA2R`. On the H7 it is not an
  NMI, as it is on some newer families (ST's AN5342, 4.2.1). With no handling that is a hard
  fault.
- **A reset or power cut during an erase or a write can leave such words** (4.3.14: the
  contents "are not guaranteed"; AN5342, table 6, lists it as a way to make one on purpose).
  A board that reads its settings at start-up then faults at every start. ArduPilot's
  bootloader looks for them at start-up by reading the flash through DMA, and erases the
  sector (`Tools/AP_Bootloader/support.cpp`, `check_ecc_errors`). Betaflight has no handling
  for it. A third-party account of exactly this failure in the field: ARK Electronics, "How
  to Brick Your Flight Controller", <https://arkelectron.com/?p=14484>. Erasing the sector is
  the cure (4.3.10).
- **Bank 2 can be erased and written while the CPU runs from bank 1** (4.3.7). A read of bank
  2 meanwhile waits.
- **How long, how often** (the data sheet, DS12110 Rev 11, tables 140 and 141, at 32 bits of
  parallelism): a sector erase 1.1 s, 2.2 s at most; a flash word 130 us, 260 at most; 10 000
  erases at least; 20 years' retention after those.
- **The parallelism, PSIZE:** 32 bits, as ST's driver (`FLASH_VOLTAGE_RANGE_3`), ArduPilot and
  Betaflight all set it. Nothing ST publishes says revision V ignores it.
- **Errata** (ES0392 Rev 16): none for the flash on revision V. Revision Y has two about the
  fault address and the failing-address register after a double error.
- **The data cache**, if it is ever turned on, must be invalidated over the sector after an
  erase or a write (4.3.10's note; ArduPilot does).
- **Run on the board 17 December 2026** (`chip/stm32h7/system.cpp`, the self-test's settings
  checks). A save takes 0.98 s, and the millisecond count keeps time through it. Of eight flash
  words written twice on purpose, five were refused: CFSR `0x00008200` (a precise bus fault with
  a valid address), the fault address the word's own, the flash's status `0x04010000`
  (DBECCERR) and its failing-address register the same word. Three were handed over as "one bit
  corrected", with wrong bits: with that much wrong the code can't tell. Read with the fault
  ignored (FAULTMASK set, and CCR's BFHFNMIGN), none of them faulted. In one run of the release
  build the flash's status, read straight after a refused read, didn't have the flag up yet,
  though the CPU's record did: go by the CPU's.

**The ROM loader** (system memory, what the BOOT button starts) begins with its vector table at
`0x1FF0 9800` on the H743: Betaflight's `SYSMEMBOOT_VECTOR_TABLE` for `STM32H743xx`, in its
`src/platform/STM32/system_stm32h7xx.c`, which is how its "reboot to DFU" gets there: it marks a
request, resets, and early in start-up loads the stack pointer from the table's first word and
jumps to its second. `board::restart_into_loader()` does the same. After a program the loader has
started, Betaflight resets once more ("boot loader activity magically prevents SysTick from
interrupting"); `board::init()` does too, when it finds the USB clock already on. Measured on
our board, 16 December 2026: the table's two words are `0x240044A8` (the loader's stack, in the
AXI SRAM) and `0x1FF09AC1`; the loader reads RAM back over DFU as well as flash
(`dfu-util -a 0 -s 0x2001F000:4096:force -U file`); it leaves the top 4 KB of DTCM, the
report's page, untouched; and `dfu-util`'s "leave" starts the program at `0x08000000`. On
18 December 2026 the page grew to the top 8 KB, from `0x2001E000`, and the loader left all of
that untouched too: a self-test report of over 4 KB, which starts in the new half, came back
whole.

**Writes of less than a word, and restarts.** Every RAM on this chip has an error-correcting
code per word (32 bits; 64 in the AXI SRAM), and a write of less than a word is held inside the
chip until later writes push it through. ST's community FAQ
["STM32 SRAM / Backup SRAM content is not preserved after reset"](https://community.st.com/t5/stm32-mcus/faq-stm32-sram-backup-sram-content-is-not-preserved-after-reset/ta-p/861433)
describes it: whole-word writes go straight to the RAM, the others wait in a one-word cache,
and only a reset (or leaving standby) shows the difference. Its two cures are another
less-than-a-word write to a different word, or reading the last word and writing it back whole;
a whole-word write somewhere else does not flush it. An ST moderator, in the forum thread
["Last-written byte of ITCM apparently getting modified by NVIC_SystemReset()"](https://community.st.com/t5/stm32-mcus-products/last-written-byte-of-itcm-apparently-getting-modified-by-nvic/m-p/731848),
points to application note AN5342 for it (not read here). Seen on our board: a report written a
byte at a time lost its last **two** bytes, which were in two different words, across
`NVIC_SystemReset()`, though whole-word writes made after them arrived. That is one more than
a one-word cache explains, so don't count on a single dummy write. What must outlive a restart
is written through `volatile std::uint32_t`, a whole word at a time.

**Recommended placement** (what this folder's `stm32h743.ld` does): vectors/code/rodata in flash
from 0x0800 0000 (1920 KB region); .data/.bss/stack in DTCM, with the top 4 KB kept apart as
`.report`; `.dma_buffers (NOLOAD)` at the start of AXI SRAM, 32-byte aligned; the last sector kept out of the FLASH region with
`__settings_start = 0x081E0000`, `__settings_end = 0x08200000`. Default memory attributes make
AXI SRAM and SRAM1-3 write-back cacheable, so if the D-cache is enabled later, add an MPU region
marking `.dma_buffers` non-cacheable (or clean/invalidate around each transfer). With the cache off
(reset state) nothing extra is needed. The script was test-linked with arm-none-eabi-gcc 15.3, ST's
`startup_stm32h743xx.s`/`system_stm32h7xx.c` (v1.10.8): it links, the .bin contains only flash
contents, and the RAM sections land where expected.

## 8. Clock bring-up without HAL

**Power supply: LDO.** The STM32H743 has no SMPS (only H7x5/H7x7/H7A3Q/H725/H735 do); BF-CLK
calls `HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY)` for the H743; AP sets `PWR_CR3_LDOEN`.

RM Section 6.4.1: after power-on the CPU runs in "Run*" mode, and **until the supply configuration
is written to PWR_CR3 and `PWR_CSR1.ACTVOSRDY` is set, writes to RAM are not allowed and VOS must
not be changed.** `PWR_CR3.SCUEN` allows a single write per power-on. ST's startup
(`startup_stm32h743xx.s`, v1.10.8) calls `ExitRun0Mode()` **before** copying .data; with
`-DUSE_PWR_LDO_SUPPLY` it does `PWR->CR3 |= PWR_CR3_LDOEN; while (!(PWR->CSR1 & PWR_CSR1_ACTVOSRDY));`.
Without that define it does nothing, so **define `USE_PWR_LDO_SUPPLY`** (this folder's
`board.cmake` sets it as `BOARD_DEFINES`, which `firmware/CMakeLists.txt` passes on).

Then, in our clock code (values for 400 MHz; 480 MHz in brackets):

1. **Voltage scale 1:** `PWR->D3CR` VOS = 0b11 (VOS1); wait for `PWR->D3CR & PWR_D3CR_VOSRDY`
   (current ST-HAL waits for `PWR_CSR1.ACTVOSRDY`; waiting for both is fine). Reset value is VOS3.
2. **[480 MHz only, rev V silicon]** RM "VOS0 activation sequence": VOS1 set, then
   `RCC->APB4ENR |= RCC_APB4ENR_SYSCFGEN`, `SYSCFG->PWRCR |= SYSCFG_PWRCR_ODEN`, wait `VOSRDY`.
   Read the revision first: `DBGMCU->IDCODE >> 16` = **0x1003 rev Y (max 400 MHz)**, **0x2003 rev V
   (480 MHz allowed)** (RM DBGMCU_IDCODE). BF-CLK picks 480 on rev V and 400 otherwise. AP runs
   this board at 480 (`MCU_CLOCKRATE_MHZ 480`) without a revision check. **Our chip's revision is
   unknown; read it over SWD.** Start at 400 MHz: it works on both.
3. **HSE:** `RCC->CR |= RCC_CR_HSEON`; wait `HSERDY` (with a timeout: BF-CLK has workarounds for
   HSERDY taking a long time or never setting on some H7s, and resets if it times out).
4. **PLL1** (RM RCC_PLLCKSELR / PLLCFGR / PLL1DIVR; register fields hold value - 1 for N/P/Q/R):
   - `RCC->PLLCKSELR`: PLLSRC = 0b10 (HSE), **DIVM1 = 4** → ref1 = 2 MHz.
   - `RCC->PLLCFGR`: **PLL1RGE = 0b01 (2-4 MHz)**, PLL1VCOSEL = 0 (wide, 192-960 MHz),
     PLL1FRACEN = 0, DIVP1EN = 1, DIVQ1EN = 1 (DIVR1EN optional). CMSIS gotcha: in
     `stm32h743xx.h`, `RCC_PLLCFGR_PLL1RGE_0/_1/_2/_3` are the field *values* 0-3 (`_0` is 0x0,
     `_1` is 0x4), not single bits; `RCC_PLLCFGR_PLL1RGE_1` is the 2-4 MHz setting.
   - `RCC->PLL1DIVR`: **DIVN1 = 400 [480]** → VCO 800 [960] MHz; **DIVP1 = 2** → **400 [480] MHz**
     (odd P not allowed); **DIVQ1 = 8** → 100 [120] MHz (SPI1/2/3 and SDMMC kernel clock; keep
     ≤ 200 MHz); DIVR1 = 2.
   - `RCC->CR |= RCC_CR_PLL1ON`; wait `PLL1RDY`.
   - Cross-check: BF uses M = 4, N = 400 [480], P = 2, Q = 8, R = 5 with an 8 MHz HSE (but sets
     the range field to 4-8 MHz, which doesn't match its 2 MHz reference). AP uses M = 1 (8 MHz ref),
     N = 100 [120], P = 2, Q = 10 [12]. Any of these is in spec.
5. **Bus prescalers** (set before switching; same as BF-CLK and AP-CLK):
   - `RCC->D1CFGR`: **D1CPRE = /1** (CPU 400 [480]), **HPRE = /2** (AXI/AHB 200 [240] MHz),
     **D1PPRE = /2** (APB3 100 [120]).
   - `RCC->D2CFGR`: **D2PPRE1 = /2** (APB1 100 [120]), **D2PPRE2 = /2** (APB2 100 [120]).
   - `RCC->D3CFGR`: **D3PPRE = /2** (APB4 100 [120]).
6. **Flash wait states** (RM Table 17, AXI clock = HCLK): VOS1, 200 MHz: **LATENCY = 2,
   WRHIGHFREQ = 0b10** (2 WS covers 185-210 MHz). VOS0, 240 MHz: **LATENCY = 4, WRHIGHFREQ = 0b10**.
   Write `FLASH->ACR`, read it back, then raise the clock (RM "Adjusting system frequency").
   **Disagreement:** BF-CLK uses `FLASH_LATENCY_2` for both 400 and 480 MHz (with an "XXX check
   Rev.V" comment): 2 WS at 240 MHz is outside RM Table 17. ChibiOS (AP) uses the RM thresholds
   (4 WS at 240 MHz) and always writes WRHIGHFREQ = 0b11. Follow the RM.
7. **Switch:** `RCC->CFGR` SW = 0b011 (PLL1); wait `SWS == 0b011`. Then `SystemCoreClock =
   400000000` (or call `SystemCoreClockUpdate()`).
8. Optional, as BF does: enable CSI and the I/O compensation cell (`SYSCFG->CCCSR` EN, wait READY),
   recommended by ST for fast I/O at VDD > 2.5 V.

**Resulting kernel clocks** (reset-default kernel clock selections, RM RCC_D2CCIP1R/2R):

| Peripheral | Kernel clock source (default) | 400 MHz config | 480 MHz config | Notes |
|---|---|---|---|---|
| SPI1 (IMU 1) | SPI123SEL = 000: pll1_q_ck | 100 MHz | 120 MHz | MBR divider: /128 = 781 kHz [938 kHz] for MPU6000 set-up (≤ 1 MHz); /8 = 12.5 [15] MHz for sensor reads (≤ 20 MHz). /4 would be too fast. |
| SPI4 (IMU 2) | SPI45SEL = 000: APB2 (rcc_pclk2) | 100 MHz | 120 MHz | Same dividers. (AP uses PLL2Q = 100 MHz; its hwdef comment "Clock is 100Mhz" refers to that.) |
| USART1, USART6 | USART16SEL = 000: rcc_pclk2 | 100 MHz | 120 MHz | CRSF 420000 baud: BRR = 238 (0.04 % error) [286]. 115200: BRR = 868 [1042]. |
| USART2/3, UART4/5/7/8 | USART234578SEL = 000: rcc_pclk1 | 100 MHz | 120 MHz | |
| TIM2/3/4/5 (APB1), TIM1/8/15 (APB2) | TIMPRE = 0, APB /2 → timer clock = rcc_hclk1 | **200 MHz** | **240 MHz** | RM: with D2PPREx = /1 or /2 the timers run at HCLK. DShot600 bit = 1.667 µs → ARR ≈ 333 [400] ticks. |
| SDMMC1 | SDMMCSEL = 0: pll1_q_ck | 100 MHz | 120 MHz | |
| ADC1/2 | ADCSEL = 00: pll2_p_ck (**PLL2 off → no clock**) | | | Pick per_ck (ADCSEL = 10; CKPERSEL default = HSI 64 MHz) with an ADC prescaler, or the synchronous HCLK mode (ADC_CCR.CKMODE). Check the ADC max clock for the silicon revision in RM/DS. |
| USB OTG_FS | USBSEL = 00: off | | | HSI48 + CRS (see section 6). |

## 9. CMSIS device package

- Repo: <https://github.com/STMicroelectronics/cmsis-device-h7>, latest tag **v1.10.8**
  (commit dated 13 November 2026; tags v1.10.0 to v1.10.8 exist).
- Device define: **`STM32H743xx`** (`Include/stm32h743xx.h`, pulled in by `stm32h7xx.h`).
- Startup: **`Source/Templates/gcc/startup_stm32h743xx.s`** (exists; uses `_estack`, `_sidata`,
  `_sdata`, `_edata`, `_sbss`, `_ebss`; calls `ExitRun0Mode`, `SystemInit`, `__libc_init_array`,
  `main`).
- System file: **`Source/Templates/system_stm32h7xx.c`** (also present: `system_stm32h7xx_singlecore.c`
  and three dual-core variants; the plain one is right for the single-core H743). Needs
  `HSE_VALUE` (defaults to 25 MHz otherwise; our CMake passes 8000000U) and `USE_PWR_LDO_SUPPLY`.
  `SystemInit` sets CP10/CP11 (FPU), resets RCC to HSI, applies a rev Y AXI SRAM errata fix, and
  doesn't touch VTOR unless `USER_VECT_TAB_ADDRESS` is defined (flash at 0x08000000 is the default
  boot address anyway).
- Core headers: the existing `cmsis-core` v5.9.0 has `core_cm7.h`.
- CPU flags: `-mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard` (double-precision FPU; BF
  uses the same).

`cmake/Dependencies.cmake` declares it:

```cmake
FetchContent_Declare(
  cmsis_device_h7
  GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis-device-h7.git
  GIT_TAG v1.10.8
  GIT_SHALLOW TRUE
  SOURCE_SUBDIR _no_cmake_
)
```

The presets in `CMakePresets.json`, `firmware-lucid-debug` and `firmware-lucid-release`, set
`"DRONE_BOARD": "lucid_h7"`, this folder's name.

## 10. OpenOCD

- `interface/stlink.cfg` (hla driver; covers the ST-Link V2, V2-1 and V3) plus
  **`target/stm32h7x_dual_bank.cfg`**. Plain `target/stm32h7x.cfg` sets `DUAL_BANK 0` and only
  declares flash bank 1 (0x08000000), so OpenOCD couldn't erase or write the settings sector in
  bank 2. `stm32h7x_dual_bank.cfg` is just `set DUAL_BANK 1` + `source [find target/stm32h7x.cfg]`.
  (Checked in OpenOCD 0.12.0's scripts, the version in the nix store.)
- NRST isn't wired (the old wiki's `wiring.md#swd`): `stm32h7x.cfg` falls back to SYSRESETREQ when there is no
  SRST. Its default adapter speed is 1800 kHz; lower it with `adapter speed` if the long thin SWD
  wires are flaky.
- `firmware/CMakeLists.txt` passes `BOARD_OPENOCD_CONFIG` to a single `-f`, so two files don't fit
  in one variable. So this folder has a small `openocd.cfg` that sources both, and `board.cmake`
  gives its absolute path. Equivalent command line:
  `openocd -f interface/stlink.cfg -f target/stm32h7x_dual_bank.cfg -c "program drone_firmware.elf verify reset exit"`.

---

## Disagreements and open questions

1. **Which UART the RP3 is on: not recorded in the old wiki.** BF and AP both default the receiver to
   **USART6 (TX PC6 / RX PC7)**, so it's probably that. Check the pads or Betaflight's Ports tab.
   The VTX is on **UART3** (the old wiki's protocols.md; also the HD VTX connector's DisplayPort UART in AP).
2. **IMU rotations:** BF (`CW90_DEG_FLIP` / `CW0_DEG_FLIP`) and AP's MPU6000 entries (`ROLL_180` /
   `ROLL_180_YAW_270`) can't both be right in the same frame; measure. For the chip ours has, AP
   says `ROTATION_YAW_270` (SPI1) and `ROTATION_YAW_180` (SPI4). **Measured 16 December 2026**
   from gravity in three poses, as the board is mounted in our drone: IMU 1's Y points forward,
   its X left, its Z down; IMU 2's X points back, its Y left, its Z down (`kImuAxes`,
   `kImu2Axes`). A quarter-turn apart, as both files have them.
3. **Data-ready pins PB2 / PE15** come from BF only; AP doesn't list them. ~~Check PB2.~~ PB2
   checked 16 December 2026: with IMU 1's data-ready interrupt on, the self-test counts 199
   rising edges in 200 ms. PE15, the second IMU's, is not checked.
4. **M3/M4 timer:** BF TIM5 (AF2) vs AP TIM2 (AF1). Both valid; it doesn't matter for us.
5. **Flash wait states at 480 MHz:** BF uses 2 WS (out of spec per RM Table 17); use 4 WS.
6. ~~**Silicon revision** (decides 400 vs 480 MHz).~~ Read by the self-test's `chip` line,
   16 December 2026: `DBGMCU_IDCODE` is `0x2003` in the top half, **revision V**: 480 MHz is
   allowed.
7. **PD10/PD11 names** swapped in the original BF target vs AP and BF-V3. Low impact (all default
   high).
8. **PC13 polarity:** AP-README and BF say high = 9 V on (default on); AP's bootloader drives it
   low with an "on" comment. Trust README/BF, but check that the VTX powers up on the bench.
9. **Current scale** 40 A/V (25 mV/A) is the board default, not measured with our ESC.
10. **Which Lucid ours is.** Checked 16 December 2026: ArduPilot's `TBS_LUCID_H7V3` and
    `TBS_LUCID_H7_OEM` hwdefs include this board's and change three things. The OSD: PB12 and
    PB13 become UART5, to an on-board STM32G431 that draws the analogue OSD, and SPI2 and the
    MAX7456 go. The motors: M1 to M4 are PA0 to PA3 (Betaflight's V3 and OEM targets agree), with
    PB0 and PB1 moved to outputs 9 and 10. And on the V3, the receiver's default port: UART4
    (PB8, PB9). The LEDs, beeper, both IMUs' chip-selects, PD4, PE2, PC13 and the 8 MHz crystal
    are the same on all three. Both IMU populations (MPU6000 or ICM-42688) appear on old and new
    boards, so the IMUs don't tell them apart; the stock firmware's target name does.
    `board::init()` therefore only pulls PB12 high, never drives it.
    **Ours is the original board:** the firmware read off it before the first flash
    (16 December 2026) was Betaflight built for the target `TBS_LUCID_H7`, not ArduPilot as these
    notes first assumed.
