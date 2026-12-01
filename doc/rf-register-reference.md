# BGT60UTR11AIP register reference

## 1. Scope and references

This document describes the common 40-address register layout and the
`lab-low` and `lab-low-fast` reference profiles field by field against the
published BGT60UTR11AIP register specification. The fixed-field policy is
specified in [RF profile generation](rf-profile-generation.md). The exact
word lists for all named profiles are in `src/profiles/` and
`config/generated/`; those files are authoritative for a selected image.
None is RF qualified.

Primary references (page numbers refer to the printed PDF pages):

- [DS] Infineon, *BGT60UTR11AIP Datasheet*, V1.4, 2026-11-11, 131 pages,
  file `infineon-bgt60utr11aip-datasheet-en.pdf`.
- [SENSE] `src/bgt60_sense_common.c`, `src/bgt60_sense_common.h`,
  `src/bgt60_sense.c`, generated headers and manifests.
- [LL] XENSIV BGT60TRxx driver, `src/xensiv_bgt60trxx.c` and
  `src/xensiv_bgt60trxx_regs.h`.

Reference identities:

```text
DS file SHA-256:   3919724667ad748ae668fa0a9158208adbe6948fff5c1b3e171829d2780f51c7
lab-low register words SHA-256 (160 bytes, big-endian): 4f7d68f7946962f98930372c96f170fcb585bb71c9c9a2002a66dadc8754ff20
lab-low-fast register words SHA-256 (160 bytes, big-endian): 302262011e2631c58ce4c067dfbe53e1d93d514749c81b678fbb71c44fed4c30
```

Terminology: **programmed** means decoded from the requested SPI word, not read from silicon; **derived** means calculated at nominal 80 MHz with ideal register timers; **observed** means measured or logged on hardware. No claim is made that reserved bits are writable, that the PLL is locked, or that a nominal RF endpoint is the actual radiated endpoint. A valid register encoding is not sufficient proof of RF performance.

## 2. Register inventory

A normal list word is `(address << 25) | (1 << 24) | data24` (DS 5.3.5; LL config decoder). All 80 words have the write bit set. Both lists have 40 unique addresses in the same order: 36 common values and 4 differences. There are 38 documented addresses and two undocumented addresses in each list. The reset value is that printed in DS, not a measured reset readback. A dash denotes an address with no public definition in V1.4.

| # | Addr | Register | Reset | lab-low SPI word | lab-low-fast SPI word | Difference |
| ---: | --- | --- | --- | --- | --- | --- |
| 1 | `0x00` | MAIN | `0x1C0B00` | `0x011C0A20` | `0x011C0A20` | - |
| 2 | `0x01` | ADC0 | `0x0A0240` | `0x03140250` | `0x030A0250` | Yes |
| 3 | `0x04` | PACR1 | `0x196524` | `0x09E967FD` | `0x09E967FD` | - |
| 4 | `0x05` | PACR2 | `0x040014` | `0x0B4805B4` | `0x0B4805B4` | - |
| 5 | `0x06` | SFCTL | `0x796000` | `0x0D70A3FF` | `0x0D70A3FF` | - |
| 6 | `0x08` | CSI_0 | `0x000000` | `0x11000000` | `0x11000000` | - |
| 7 | `0x09` | CSI_1 | `0x000000` | `0x13000000` | `0x13000000` | - |
| 8 | `0x0A` | CSI_2 | `0x000000` | `0x15000000` | `0x15000000` | - |
| 9 | `0x0B` | CSCI | `0x240960` | `0x17D0D9E0` | `0x17D0D9E0` | - |
| 10 | `0x0C` | CSDS_0 | `0x000000` | `0x19000000` | `0x19000000` | - |
| 11 | `0x0D` | CSDS_1 | `0x000000` | `0x1B000000` | `0x1B000000` | - |
| 12 | `0x0E` | CSDS_2 | `0x000000` | `0x1D000000` | `0x1D000000` | - |
| 13 | `0x0F` | CSCDS | `0x000960` | `0x1F000960` | `0x1F000960` | - |
| 14 | `0x10` | CSU1_0 | `0x000000` | `0x21003C51` | `0x21003C51` | - |
| 15 | `0x11` | CSU1_1 | `0x000000` | `0x23140400` | `0x23140400` | - |
| 16 | `0x12` | CSU1_2 | `0x000000` | `0x25000000` | `0x25000000` | - |
| 17 | `0x16` | CSC1 | `0x000960` | `0x2D000490` | `0x2D000490` | - |
| 18 | `0x1D` | CSC2 | `0x000960` | `0x3B000480` | `0x3B000480` | - |
| 19 | `0x24` | CSC3 | `0x000960` | `0x49000480` | `0x49000480` | - |
| 20 | `0x2B` | CSC4 | `0x000960` | `0x57000480` | `0x57000480` | - |
| 21 | `0x2C` | CCR0 | `0x000000` | `0x59323E1E` | `0x59323E1E` | - |
| 22 | `0x2D` | CCR1 | `0x000000` | `0x5B650C1D` | `0x5B650C1D` | - |
| 23 | `0x2E` | CCR2 | `0x000000` | `0x5D003000` | `0x5D003000` | - |
| 24 | `0x2F` | CCR3 | `0x000000` | `0x5FF2645B` | `0x5FF2645B` | - |
| 25 | `0x30` | PLL1_0 | `0x000000` | `0x619D9267` | `0x619D9267` | - |
| 26 | `0x31` | PLL1_1 | `0x000000` | `0x630000C1` | `0x63000181` | Yes |
| 27 | `0x32` | PLL1_2 | `0x000000` | `0x650014A1` | `0x65000AA1` | Yes |
| 28 | `0x33` | PLL1_3 | `0x000000` | `0x67000200` | `0x67000200` | - |
| 29 | `0x34` | PLL1_4 | `0x000000` | `0x69000000` | `0x69000000` | - |
| 30 | `0x35` | PLL1_5 | `0x000000` | `0x6B000000` | `0x6B000000` | - |
| 31 | `0x36` | PLL1_6 | `0x000000` | `0x6D000000` | `0x6D000000` | - |
| 32 | `0x37` | PLL1_7 | `0x000000` | `0x6F3E0D10` | `0x6F3EAD10` | Yes |
| 33 | `0x3F` | PLL2_7 | `0x000000` | `0x7F000000` | `0x7F000000` | - |
| 34 | `0x47` | PLL3_7 | `0x000000` | `0x8F000000` | `0x8F000000` | - |
| 35 | `0x4F` | PLL4_7 | `0x000000` | `0x9F000000` | `0x9F000000` | - |
| 36 | `0x50` | ADC1 | `0x000000` | `0xA10A0000` | `0xA10A0000` | - |
| 37 | `0x56` | Undocumented | - | `0xAD000000` | `0xAD000000` | - |
| 38 | `0x5B` | Undocumented | - | `0xB7000000` | `0xB7000000` | - |
| 39 | `0x5F` | CLK_IN | `0x000400` | `0xBF000400` | `0xBF000400` | - |
| 40 | `0x60` | WU | `0x000000` | `0xC10006AD` | `0xC10006AD` | - |

### 2.1 Effective configuration versus list data

[LL] `xensiv_bgt60trxx_config()` performs a software reset, writes the list in the supplied order and overrides `SFCTL.FIFO_CREF` and `MISO_HS_READ` (standard-speed MISO at the reference 16 MHz SPI setting). The LL verifies chip type and documented RW masks of MAIN and SFCTL; GSR0 errors are checked during programming. The common acquisition STM also implements a default-enabled masked comparison of 30 documented addresses before acquisition, and a separate post-start SFCTL/GSR0 check (see [diagnostics](diagnostics.md)). Neither check establishes the state of all 40 registers or actual RF operation.

[SENSE] `state_config()` calls `xensiv_bgt60trxx_set_fifo_limit()` with the number of frame samples; the LL sets `FIFO_CREF = samples/2 - 1`. Consequently, with standard MISO and LFSR disabled the intended SFCTL values are shown below, assuming reserved bits read back as written. The final FIFO limit is a read-modify-write operation; the actual reserved-bit readback may differ:

| Profile | List data | During list write | After FIFO limit |
| --- | --- | --- | --- |
| lab-low, lab-low-fast | `0x70A3FF` | `0x70A000` | `0x70A3FF` |

The list selects FIFO_PD_MODE=2 (FIFO RAM may power down in deep sleep and
idle when empty). Both reference profiles occupy 1024 of 2048 FIFO words.

## 3. Field-by-field decode

Field tables show raw decimal encodings, even when a value has a physical interpretation. Equal values are repeated in both profile columns. For repeated register layouts, identical addresses/values are combined only where the complete field layout and reset value match. Every documented bit of each written register is accounted for. The stated allowed encodings are not independent permissions to change a field during live acquisition. Boolean enables take 0 or 1. Reserved bits are compared with the printed reset value, per DS 4.1.

### 3.1 MAIN (`0x00`)

DS 4.3, pp. 38-40. Reset `0x1C0B00`; lab-low `0x1C0A20`; lab-low-fast `0x1C0A20`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 0 | `FRAME_START` | 0 | 0 | 0 | Write-one command: start acquisition; 0 no command. |
| 1 | `SW_RESET` | 0 | 0 | 0 | Write-one chip reset; 0 no command. |
| 2 | `FSM_RESET` | 0 | 0 | 0 | Write-one state machine reset; 0 no command. |
| 3 | `FIFO_RESET` | 0 | 0 | 0 | Write-one FIFO reset; 0 no command. |
| 4 | `SPI_BC_MODE` | 0 | 0 | 0 | 0 normal SPI; 1 broadcast (MISO disabled). |
| 5 | `PU_IRQ_EN` | 0 | 1 | 1 | IRQ pull-up, 0 off / 1 on. |
| 6 | `PU_CSN_EN` | 0 | 0 | 0 | CSN pull-up, 0 off / 1 on. |
| 7 | `PU_CLK_EN` | 0 | 0 | 0 | CLK pull-up, 0 off / 1 on. |
| 8 | `PU_DI_EN` | 1 | 0 | 0 | DI pull-up, 0 off / 1 on. |
| 9 | `PU_DO_EN` | 1 | 1 | 1 | DO pull-up, 0 off / 1 on. |
| 10 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 11 | `PU_RST_EN` | 1 | 1 | 1 | RST pull-up, 0 off / 1 on. |
| 15:12 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 16 | `CW_MODE` | 0 | 0 | 0 | 0 FMCW shapes; 1 CW test mode. |
| 18:17 | `RSVD` | 2 | 2 | 2 | Keep reset state. |
| 20:19 | `MADC_BG_CLK_DIV` | 3 | 3 | 3 | 0 off; 1 /1; 2 /2; 3 /4. |
| 22:21 | `LOAD_STRENGTH` | 0 | 0 | 0 | 0/1/2/3: off/100/200/400 uA LDO dummy load. |
| 23 | `LDO_MODE` | 0 | 0 | 0 | 0 low-power slow settling; 1 higher-current fast settling. |

Normal FMCW, no broadcast or embedded reset/start command. Pull-up choices depend on board circuitry. Reserved bit 10 matches the documented reset.

### 3.2 ADC0 (`0x01`)

DS 4.4, pp. 40-42; 8.3-8.5. Reset `0x0A0240`; lab-low `0x140250`; lab-low-fast `0x0A0250`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 1:0 | `ADC_OVERS_CFG` | 0 | 0 | 0 | 0 no oversampling; 1-3 reserved (field text says standard 11-bit conversion; tracked output is 12-bit per chapter 8). |
| 4:2 | `BG_TC_TRIM` | 0 | 4 | 4 | 0-7 static temperature trim; no calibration justification in source. |
| 5 | `BG_CHOP_EN` | 0 | 0 | 0 | 0 off / 1 on, bandgap chopping. |
| 7:6 | `STC` | 1 | 1 | 1 | 0/1/2/3: 4/8/16/32 SYS_CLK cycles (50/100/200/400 ns at 80 MHz). |
| 8 | `DSCAL` | 0 | 0 | 0 | 0 startup calibration enabled; 1 disabled. |
| 10:9 | `TRACK_CFG` | 1 | 1 | 1 | 0/1/2/3: 0/1/3/7 tracking conversions. |
| 11 | `MSB_CTRL` | 0 | 0 | 0 | 0 single, 1 double MSB decision. |
| 12 | `TRIG_MADC` | 0 | 0 | 0 | Write-one manual conversion; 0 no command. |
| 13 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 23:14 | `ADC_DIV` | 40 | 80 | 40 | 20-1023 valid; 0-19 reserved; fs = SYS_CLK / ADC_DIV, subject to conversion time. |

1 or 2 MS/s; tracking enabled. Conversion needs 32 clock cycles versus an 80- or 40-cycle sample period. Calibration and wake-up must be budgeted separately.

### 3.3 PACR1 (`0x04`)

DS 4.7, pp. 43-45; 3.3; 6.2. Reset `0x196524`; lab-low `0xE967FD`; lab-low-fast `0xE967FD`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 0 | `ANAPON` | 0 | 1 | 1 | Analog regulator enable. |
| 2:1 | `VANAREG` | 2 | 2 | 2 | 0/1/2/3: 1.44/1.50/1.55/1.60 V nominal. |
| 3 | `DIGPON` | 0 | 1 | 1 | Digital regulator enable. |
| 5:4 | `VDIGREG` | 2 | 3 | 3 | 0/1/2/3: 1.44/1.50/1.55/1.60 V nominal. |
| 6 | `BGAPEN` | 0 | 1 | 1 | PLL bandgap enable. |
| 7 | `U2IEN` | 0 | 1 | 1 | Voltage-to-current converter enable. |
| 9:8 | `VREFSEL` | 1 | 3 | 3 | 0/1/2/3: 433/506/578/650 mV loop filter reference. |
| 10 | `RFILTSEL` | 1 | 1 | 1 | 0: 100 kohm; 1: 1 Mohm. Coordinate with CPEN; FSM switches during initialization. |
| 11 | `RLFSEL` | 0 | 0 | 0 | 0: 5 kohm; 1: 7 kohm. |
| 12 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 15:13 | `LOCKSEL` | 3 | 3 | 3 | 0-7: 0.265/0.5/1/1.5/2/2.8/3.8/4.6 ns detection window. |
| 16 | `LOCKFORC` | 1 | 1 | 1 | 0 normal lock signal; 1 force lock high. |
| 19:17 | `ICPSEL` | 4 | 4 | 4 | 0-7: 40/80/120/160/200/240/280/280 uA charge pump current. |
| 20 | `BIASFORC` | 1 | 0 | 0 | 0 bias regulation active; 1 fixed bias. |
| 21 | `CPEN` | 0 | 1 | 1 | Charge pump enable. |
| 22 | `LFEN` | 0 | 1 | 1 | Loop filter enable. |
| 23 | `OSCCLKEN` | 0 | 1 | 1 | SYS_CLK enable; controlled by FSM during operation; enable before FRAME_START. |

PLL active settings include LOCKFORC=1. This is not a measurement of PLL lock. Do not remove forced lock or change loop components independently without a PLL-specific review (see section 6).

### 3.4 PACR2 (`0x05`)

DS 4.8, pp. 45-47; 3.3.4; 3.4.2. Reset `0x040014`; lab-low `0x4805B4`; lab-low-fast `0x4805B4`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 4:0 | `DIVSET` | 20 | 20 | 20 | 20 for 80 MHz; 21 for 76.8/38.4 MHz as listed in register table; other values reserved. See clock and PLL equations. |
| 5 | `DIVEN` | 0 | 1 | 1 | Divider enable. |
| 7:6 | `FSTDNEN` | 0 | 2 | 2 | 0 disabled; 2 enabled; 1/3 reserved. |
| 16:8 | `FSDNTMR` | 0 | 5 | 5 | 5 is documented valid fast-down discharge setting; 75 ns at 80 MHz. Other encodings reserved (description also mentions an internal default at zero). |
| 17 | `TRIVREG` | 0 | 0 | 0 | 0 regulator off at 0 V; 1 tristate. |
| 19:18 | `DTSEL` | 1 | 2 | 2 | 0/1/2/3: PFD dead-time ranges 180-350/270-510/360-680/450-840 ps. |
| 20 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 23:21 | `TR_DIVEN` | 0 | 2 | 2 | 0-7; (32*n+1) clock cycles; overlaps T_INIT1. |

Fast sawtooth return enabled. DIVSET=20 establishes the 80 MHz assumption, but board oscillator and frequency still need verification.

### 3.5 SFCTL (`0x06`)

DS 4.9, pp. 47-48; 5.2; 5.3. Reset `0x796000`; lab-low `0x70A3FF`; lab-low-fast `0x70A3FF`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 12:0 | `FIFO_CREF` | 0 | 1023 | 1023 | Documented valid 0-2047 FIFO words; interrupt when fill > threshold. LL overrides this field. |
| 13 | `RSVD` | 1 | 1 | 1 | Keep reset state (reset value is 1). |
| 15:14 | `FIFO_PD_MODE` | 1 | 2 | 2 | 0 always powered; 1 power down in DS; 2 DS+idle; 3 reserved. Only when empty. |
| 16 | `MISO_HS_READ` | 1 | 0 | 0 | 0 falling edge (<25 MHz); 1 rising edge for high-speed transfer. LL controls. |
| 17 | `LFSR_EN` | 0 | 0 | 0 | 0 measured ADC; 1 LFSR test stream; reset FIFO first. |
| 18 | `PREFIX_EN` | 0 | 0 | 0 | 0 no chirp headers; 1 prefix headers. |
| 19 | `PAD_MODE` | 1 | 0 | 0 | 0 normal; 1 stronger SPI output slew. |
| 23:20 | `RSVD` | 7 | 7 | 7 | Keep reset state (reset nibble 7). |

FIFO power mode 2 allows RAM power-down in DS and idle only when empty. The list threshold is 1023, and LL sets it from frame size. Reserved fields match reset.

### 3.6 CSI_0 (`0x08`), CSDS_0 (`0x0C`)

DS 4.10, pp. 48-49; 4.14, pp. 52-54. Reset `0x000000`; lab-low `0x000000`; lab-low-fast `0x000000`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 0 | `TX1_EN` | 0 | 0 | 0 | TX DAC/PA enable. |
| 1 | `PD1_EN` | 0 | 0 | 0 | TX power detector enable. |
| 3:2 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 4 | `VCO_EN` | 0 | 0 | 0 | VCO enable. |
| 5 | `TEMP_MEAS_EN` | 0 | 0 | 0 | Temperature measurement enable. |
| 6 | `FDIV_EN` | 0 | 0 | 0 | VCO frequency divider enable. |
| 9:7 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 10 | `LO_DIST2_EN` | 0 | 0 | 0 | LO distribution to RX enable. |
| 11 | `LO_DIST1_EN` | 0 | 0 | 0 | LO distribution to TX enable. |
| 12 | `RX1LOBUF_EN` | 0 | 0 | 0 | RX mixer LO buffer enable. |
| 13 | `RX1MIX_EN` | 0 | 0 | 0 | RX mixer enable. |
| 19:14 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 20 | `ABB1_AAF_CTRL` | 0 | 0 | 0 | 0 nominal 600 kHz selection (typ. 500 kHz -3 dB); 1 nominal 1 MHz. |
| 23:21 | `RSVD` | 0 | 0 | 0 | Keep reset state. |

RF/ABB disabled in this power mode; numeric zero gain encodings do not imply active amplification.

### 3.7 CSI_1 (`0x09`), CSDS_1 (`0x0D`)

DS 4.11, pp. 49-50; 4.15, pp. 54-55. Reset `0x000000`; lab-low `0x000000`; lab-low-fast `0x000000`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 4:0 | `TX1_DAC` | 0 | 0 | 0 | 0-31; min to max TX power (not a linear dB scale, 0 is not off). |
| 9:5 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 10 | `HP1_GAIN` | 0 | 0 | 0 | 0: 30 dB; 1: 18 dB first stage. |
| 13:11 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 19:14 | `BB_RSTCNT` | 0 | 0 | 0 | 0 no reset; 1-63: reset duration 8*n cycles, starting at PAON. |
| 20 | `MADC_BBCH1_EN` | 0 | 0 | 0 | Analog baseband and channel ADC enable. |
| 23:21 | `RSVD` | 0 | 0 | 0 | Keep reset state. |

RF/ABB disabled in this power mode; numeric zero gain encodings do not imply active amplification.

### 3.8 CSI_2 (`0x0A`), CSDS_2 (`0x0E`)

DS 4.12, pp. 50-51; 4.16, p. 55. Reset `0x000000`; lab-low `0x000000`; lab-low-fast `0x000000`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 2:0 | `HPF_SEL1` | 0 | 0 | 0 | 0/1/2/3/4: 20/40/80/140/160 kHz; 5-7 reserved. |
| 5:3 | `VGA_GAIN1` | 0 | 0 | 0 | 0-6: 0-30 dB in 5 dB nominal steps; 7 reserved. |
| 23:6 | `RSVD` | 0 | 0 | 0 | Keep reset state. |

RF/ABB disabled in this power mode; numeric zero gain encodings do not imply active amplification.

### 3.9 CSCI (`0x0B`)

DS 4.13, pp. 51-52; 3.3.2-3.3.3. Reset `0x240960`; lab-low `0xD0D9E0`; lab-low-fast `0xD0D9E0`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 4:0 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 5 | `ABB_ISOPD` | 1 | 1 | 1 | 1 isolate baseband control, 0 pass control. |
| 6 | `RF_ISOPD` | 1 | 1 | 1 | 1 isolate RF control, 0 pass control. |
| 7 | `MADC_BG_EN` | 0 | 1 | 1 | MADC bandgap enable. |
| 8 | `MADC_ISOPD` | 1 | 1 | 1 | 1 isolate MADC control, 0 pass control. |
| 9 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 10 | `BG_TMRF_EN` | 0 | 0 | 0 | Temperature-sensor block enable. |
| 11 | `PLL_ISOPD` | 1 | 1 | 1 | 1 isolate PLL control, 0 pass control. |
| 17:12 | `TR_PLL_ISOPD` | 0 | 13 | 13 | 0: 1 cycle; 1-63: 64*n+2 cycles; require PLL_ISOPD=1 and T_INIT0 longer. |
| 20:18 | `TR_MADCEN` | 1 | 4 | 4 | 0 no delay; 1-7: 64*n+1 cycles; T_INIT0 must exceed delay. |
| 23:21 | `TR_BGEN` | 1 | 6 | 6 | 0: 1 cycle; 1-7: 64*n+2 cycles; T_WU must exceed delay. |

Bandgap on during idle, RF/ABB/MADC/PLL isolated. Derived delays below.

### 3.10 CSCDS (`0x0F`)

DS 4.17, p. 56. Reset `0x000960`; lab-low `0x000960`; lab-low-fast `0x000960`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 4:0 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 5 | `ABB_ISOPD` | 1 | 1 | 1 | 1 isolate baseband control, 0 pass control. |
| 6 | `RF_ISOPD` | 1 | 1 | 1 | 1 isolate RF control, 0 pass control. |
| 7 | `MADC_BG_EN` | 0 | 0 | 0 | MADC bandgap enable. |
| 8 | `MADC_ISOPD` | 1 | 1 | 1 | 1 isolate MADC control, 0 pass control. |
| 9 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 10 | `BG_TMRF_EN` | 0 | 0 | 0 | Temperature-sensor block enable. |
| 11 | `PLL_ISOPD` | 1 | 1 | 1 | 1 isolate PLL control, 0 pass control. |
| 23:12 | `RSVD` | 0 | 0 | 0 | Keep reset state. |

RF, ABB, ADC and PLL isolated; MADC bandgap off in DS.

### 3.11 CSU1_0 (`0x10`)

DS 4.18, pp. 57-58. Reset `0x000000`; lab-low `0x003C51`; lab-low-fast `0x003C51`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 0 | `TX1_EN` | 0 | 1 | 1 | TX DAC/PA enable. |
| 1 | `PD1_EN` | 0 | 0 | 0 | TX power detector enable. |
| 3:2 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 4 | `VCO_EN` | 0 | 1 | 1 | VCO enable. |
| 5 | `TEMP_MEAS_EN` | 0 | 0 | 0 | Temperature measurement enable. |
| 6 | `FDIV_EN` | 0 | 1 | 1 | VCO frequency divider enable. |
| 9:7 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 10 | `LO_DIST2_EN` | 0 | 1 | 1 | LO distribution to RX enable. |
| 11 | `LO_DIST1_EN` | 0 | 1 | 1 | LO distribution to TX enable. |
| 12 | `RX1LOBUF_EN` | 0 | 1 | 1 | RX mixer LO buffer enable. |
| 13 | `RX1MIX_EN` | 0 | 1 | 1 | RX mixer enable. |
| 19:14 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 20 | `ABB1_AAF_CTRL` | 0 | 0 | 0 | 0 nominal 600 kHz selection (typ. 500 kHz -3 dB); 1 nominal 1 MHz. |
| 23:21 | `RSVD` | 0 | 0 | 0 | Keep reset state. |

Active TX/RX LO, VCO and mixer enabled; power detector and RF temperature output disabled.

### 3.12 CSU1_1 (`0x11`)

DS 4.19, pp. 58-59. Reset `0x000000`; lab-low `0x140400`; lab-low-fast `0x140400`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 4:0 | `TX1_DAC` | 0 | 0 | 0 | 0-31; min to max TX power (not a linear dB scale, 0 is not off). |
| 9:5 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 10 | `HP1_GAIN` | 0 | 1 | 1 | 0: 30 dB; 1: 18 dB first stage. |
| 13:11 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 19:14 | `BB_RSTCNT` | 0 | 16 | 16 | 0 no reset; 1-63: reset duration 8*n cycles, starting at PAON. |
| 20 | `MADC_BBCH1_EN` | 0 | 1 | 1 | Analog baseband and channel ADC enable. |
| 23:21 | `RSVD` | 0 | 0 | 0 | Keep reset state. |

Minimum TX DAC setting (not TX off), 18 dB first stage, 1.6 us reset and active MADC channel.

### 3.13 CSU1_2 (`0x12`)

DS 4.20, pp. 59-60. Reset `0x000000`; lab-low `0x000000`; lab-low-fast `0x000000`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 2:0 | `HPF_SEL1` | 0 | 0 | 0 | 0/1/2/3/4: 20/40/80/140/160 kHz; 5-7 reserved. |
| 5:3 | `VGA_GAIN1` | 0 | 0 | 0 | 0-6: 0-30 dB in 5 dB nominal steps; 7 reserved. |
| 23:6 | `RSVD` | 0 | 0 | 0 | Keep reset state. |

20 kHz HPF, 0 dB VGA; combined nominal IF gain 18 dB.

### 3.14 CSC1 (`0x16`)

DS 4.24, pp. 63-64. Reset `0x000960`; lab-low `0x000490`; lab-low-fast `0x000490`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 3:0 | `REPCS` | 0 | 0 | 0 | 0-15; channel set repetition factor RC = 2^n. |
| 4 | `CS_EN` | 0 | 1 | 1 | 0 disabled; 1 enabled. CS1 must be enabled; no gaps among enabled sets. |
| 5 | `ABB_ISOPD` | 1 | 0 | 0 | 1 isolate baseband control, 0 pass control. |
| 6 | `RF_ISOPD` | 1 | 0 | 0 | 1 isolate RF control, 0 pass control. |
| 7 | `MADC_BG_EN` | 0 | 1 | 1 | MADC bandgap enable. |
| 8 | `MADC_ISOPD` | 1 | 0 | 0 | 1 isolate MADC control, 0 pass control. |
| 9 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 10 | `BG_TMRF_EN` | 0 | 1 | 1 | Temperature-sensor block enable. |
| 11 | `PLL_ISOPD` | 1 | 0 | 0 | 1 isolate PLL control, 0 pass control. |
| 23:12 | `RSVD` | 0 | 0 | 0 | Keep reset state. |

Only CSC1 enabled. All four request bandgap and temperature-sensor block; only enabled set is used for active chirps. CSC2-4 differ from reset; preserve reference until inactive-state behavior is characterized.

### 3.15 CSC2 (`0x1D`), CSC3 (`0x24`), CSC4 (`0x2B`)

DS 4.24, pp. 63-64; 4.24, pp. 63-64; 4.24, pp. 63-64. Reset `0x000960`; lab-low `0x000480`; lab-low-fast `0x000480`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 3:0 | `REPCS` | 0 | 0 | 0 | 0-15; channel set repetition factor RC = 2^n. |
| 4 | `CS_EN` | 0 | 0 | 0 | 0 disabled; 1 enabled. CS1 must be enabled; no gaps among enabled sets. |
| 5 | `ABB_ISOPD` | 1 | 0 | 0 | 1 isolate baseband control, 0 pass control. |
| 6 | `RF_ISOPD` | 1 | 0 | 0 | 1 isolate RF control, 0 pass control. |
| 7 | `MADC_BG_EN` | 0 | 1 | 1 | MADC bandgap enable. |
| 8 | `MADC_ISOPD` | 1 | 0 | 0 | 1 isolate MADC control, 0 pass control. |
| 9 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 10 | `BG_TMRF_EN` | 0 | 1 | 1 | Temperature-sensor block enable. |
| 11 | `PLL_ISOPD` | 1 | 0 | 0 | 1 isolate PLL control, 0 pass control. |
| 23:12 | `RSVD` | 0 | 0 | 0 | Keep reset state. |

Only CSC1 enabled. All four request bandgap and temperature-sensor block; only enabled set is used for active chirps. CSC2-4 differ from reset; preserve reference until inactive-state behavior is characterized.

### 3.16 CCR0 (`0x2C`)

DS 4.25, pp. 64-65. Reset `0x000000`; lab-low `0x323E1E`; lab-low-fast `0x323E1E`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 8:0 | `TR_END` | 0 | 30 | 30 | 0-511: (8*n+5) cycles. |
| 9 | `CONT_MODE` | 0 | 1 | 1 | 0 stop; 1 automatic next frame/set after T_FED. |
| 13:10 | `REPT` | 0 | 15 | 15 | 0-15; RT=2^n; 15 recommended default, frame length bounds actual count. |
| 21:14 | `TR_INIT1` | 0 | 200 | 200 | 0 one cycle; otherwise (8*n*2^m+m+3) cycles. |
| 23:22 | `TR_INIT1_MUL` | 0 | 0 | 0 | 0-3 exponent m. |

Continuous frame generation; INIT1 is 20.0375 us at nominal clock.

### 3.17 CCR1 (`0x2D`)

DS 4.26, pp. 65-66. Reset `0x000000`; lab-low `0x650C1D`; lab-low-fast `0x650C1D`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 8:0 | `TR_START` | 0 | 29 | 29 | 0-511: (8*n+10) cycles before frequency ramp starts. |
| 10:9 | `PD_MODE` | 0 | 2 | 2 | 0 maintain channel state; 1 idle; 2 deep sleep; 3 reserved. |
| 18:11 | `TR_FED` | 0 | 161 | 161 | 0 one cycle; 1-255: (8*n*2^m+m+3) cycles. |
| 23:19 | `TR_FED_MUL` | 0 | 12 | 12 | 0-31 exponent m. |

DS continuous between frames; T_FED replaces T_SED after the last group.

### 3.18 CCR2 (`0x2E`)

DS 4.27, pp. 66-67. Reset `0x000000`; lab-low `0x003000`; lab-low-fast `0x003000`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 11:0 | `MAX_FRAME_CNT` | 0 | 0 | 0 | 0 endless; 1-4095 finite frame count. |
| 23:12 | `FRAME_LEN` | 0 | 3 | 3 | 0-4095 encoding for 1-4096 groups (n+1). |

Four groups in both examples. One sawtooth per group; one RX channel. Chapter 3.1 shorthand min(FRAME_LEN,...) omits the field encoding offset; use section 4.27 and actual frame geometry.

### 3.19 CCR3 (`0x2F`)

DS 4.28, pp. 67-68. Reset `0x000000`; lab-low `0xF2645B`; lab-low-fast `0xF2645B`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 8:0 | `TR_PAEN` | 0 | 91 | 91 | 1-511: 8*n cycles from ramp_start trigger to PAON; zero reserved. |
| 14:9 | `TR_SSTART` | 0 | 50 | 50 | 0-63: 8*n+1 cycles from PAON to ADC trigger. |
| 21:15 | `TR_INIT0` | 0 | 100 | 100 | 0 one cycle; otherwise 8*n*2^m+m+3 cycles. 7-bit field allows 0-127; text gives 1-255 (inconsistent). |
| 23:22 | `TR_INIT0_MUL` | 0 | 3 | 3 | 0-3 exponent m. |

PAON 9.1 us after trigger; ADC 5.0125 us after PAON. INIT0 is 80.075 us at nominal clock.

### 3.20 PLL1_0 (`0x30`)

DS 4.29, p. 68; 3.4.2, pp. 33-36. Reset `0x000000`; lab-low `0x9D9267`; lab-low-fast `0x9D9267`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 23:0 | `FSU` | 0 | 10326631 | 10326631 | Signed 24-bit SDM start frequency offset; use PLL frequency equation. |

Nominal ramp starts at 57.502875366 GHz; PAON occurs later (section 4).

### 3.21 PLL1_1 (`0x31`)

DS 4.30, pp. 68-69; 3.4.2. Reset `0x000000`; lab-low `0x0000C1`; lab-low-fast `0x000181`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 23:0 | `RSU` | 0 | 193 | 385 | Signed 24-bit frequency increment per SYS_CLK; zero is constant frequency. |

Positive slope; engineering limits are much narrower than register encoding.

### 3.22 PLL1_2 (`0x32`)

DS 4.31, p. 69. Reset `0x000000`; lab-low `0x0014A1`; lab-low-fast `0x000AA1`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 13:0 | `RTU` | 0 | 5281 | 2721 | 0 disabled; 1-16383: ramp duration = 8*n cycles. |
| 15:14 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 23:16 | `TR_EDU` | 0 | 0 | 0 | 0: 2 cycles; 1-255: 8*n+5 cycles. |

Check ADC stop relative to PLL end; both examples have a nominal 401-clock end margin.

### 3.23 PLL1_3 (`0x33`)

DS 4.32, p. 70. Reset `0x000000`; lab-low `0x000200`; lab-low-fast `0x000200`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 11:0 | `APU` | 0 | 512 | 512 | 0-4095 up-segment samples per ADC. |
| 23:12 | `APD` | 0 | 0 | 0 | 0-4095 down-segment samples per ADC. |

512 up samples in both examples; no down-segment samples.

### 3.24 PLL1_4 (`0x34`)

DS 4.33, p. 70. Reset `0x000000`; lab-low `0x000000`; lab-low-fast `0x000000`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 23:0 | `FSD` | 0 | 0 | 0 | Signed 24-bit down-segment start word; FSD=RSD=RTD=0 selects fast sawtooth with FSTDNEN. |

Zero; no separate down chirp.

### 3.25 PLL1_5 (`0x35`)

DS 4.34, p. 71. Reset `0x000000`; lab-low `0x000000`; lab-low-fast `0x000000`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 23:0 | `RSD` | 0 | 0 | 0 | Signed 24-bit down-segment increment per clock. |

Zero; no separate down chirp.

### 3.26 PLL1_6 (`0x36`)

DS 4.35, pp. 71-72. Reset `0x000000`; lab-low `0x000000`; lab-low-fast `0x000000`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 13:0 | `RTD` | 0 | 0 | 0 | 0 disabled (fast down); 1-16383: 8*n cycles. |
| 15:14 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 23:16 | `TR_EDD` | 0 | 0 | 0 | 0: 2 cycles; 1-255: 8*n+5 cycles. |

No programmed down ramp; EDD encoding zero, two-cycle default.

### 3.27 PLL1_7 (`0x37`)

DS 4.36, pp. 72-73. Reset `0x000000`; lab-low `0x3E0D10`; lab-low-fast `0x3EAD10`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 3:0 | `REPS` | 0 | 0 | 0 | 0-15; RS=2^n repetitions per shape group. |
| 4 | `SH_EN` | 0 | 1 | 1 | 0 disabled; 1 enabled. Shape 1 must be enabled; unused shape fields should be reset. |
| 7:5 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 8 | `CONT_MODE` | 0 | 1 | 1 | 0 stop; 1 continue after T_SED. |
| 10:9 | `PD_MODE` | 0 | 2 | 2 | 0 same channel set, 1 idle, 2 deep sleep, 3 reserved. |
| 18:11 | `TR_SED` | 0 | 193 | 213 | 0 one cycle; 1-255: 8*n*2^m+m+3 cycles. |
| 23:19 | `TR_SED_MUL` | 0 | 7 | 7 | 0-31 exponent m. |

PLL1_7 selects a single active shape per group, with continuous operation and deep sleep between groups.

### 3.28 PLL2_7 (`0x3F`), PLL3_7 (`0x47`), PLL4_7 (`0x4F`)

DS 4.36, pp. 72-73. Reset `0x000000`; lab-low `0x000000`; lab-low-fast `0x000000`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 3:0 | `REPS` | 0 | 0 | 0 | 0-15; RS=2^n repetitions per shape group. |
| 4 | `SH_EN` | 0 | 0 | 0 | 0 disabled; 1 enabled. Shape 1 must be enabled; unused shape fields should be reset. |
| 7:5 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 8 | `CONT_MODE` | 0 | 0 | 0 | 0 stop; 1 continue after T_SED. |
| 10:9 | `PD_MODE` | 0 | 0 | 0 | 0 same channel set, 1 idle, 2 deep sleep, 3 reserved. |
| 18:11 | `TR_SED` | 0 | 0 | 0 | 0 one cycle; 1-255: 8*n*2^m+m+3 cycles. |
| 23:19 | `TR_SED_MUL` | 0 | 0 | 0 | 0-31 exponent m. |

PLL2-4 are disabled, with all fields at documented reset.

### 3.29 ADC1 (`0x50`)

DS 4.37, p. 73. Reset `0x000000`; lab-low `0x0A0000`; lab-low-fast `0x0A0000`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 15:0 | `RSVD` | 0 | 0 | 0 | Keep reset state. |
| 21:16 | `TR_PSSTART` | 0 | 10 | 10 | 0-50: 8*n cycles; 51-63 reserved. Must not exceed T_SSTART - 1.3 us. |
| 23:22 | `SENSOR_SEL` | 0 | 0 | 0 | 0 RX ADC; 1 TX power sensor (PD1_EN); 2 temperature sensor (TEMP_MEAS_EN); 3 IFx. |

RX ADC selected. Power-sense timing is 1 us, but PD1_EN=0; not measuring TX power in the current acquisition.

### 3.30 Undocumented address `0x56`

Both profiles write `0x000000`. DS Table 21 does not define this address.
The LL calls it RFT1; its UTR11AIP bit semantics and reset value are not
specified. The generator preserves this opaque fixed constant (see section 6).

### 3.31 Undocumented address `0x5B`

Both profiles write `0x000000`. DS Table 21 does not define this address.
The external configurator references use SADC_DFT0 or SDFT0; its UTR11AIP
function, access mode, reset value and safe write mask are unspecified.
The generator preserves this opaque fixed constant (see section 6).

#### 3.31.1 Fixed-field policy and reference limits

A UTR11AIP configurator export ([E1]) identifies these addresses and
zero values; a configurator discussion ([E2]) identifies the same
addresses. The TR13C specification ([E3]) is not a UTR11AIP register
contract. The two addresses are fixed opaque zero writes, not
configurable fields; neither is included in masked readback. A zero
configurator write does not establish a zero reset value, writable bits
or safe omission. No public bit-level semantics are assumed.

- [E1] <https://community.infineon.com/t5/Radar-sensors/BGT60UTR11AIP-Range-application/td-p/1018637>
- [E2] <https://community.infineon.com/t5/Radar-sensors/How-does-the-configurator-generate-a-register-list-and-how-can-we-optimise-the/td-p/1018820>
- [E3] <https://www.infineon.com/assets/row/public/documents/24/49/infineon-bgt60tr13c-datasheet-en.pdf?fileId=8ac78c8c7d718a49017d94bac88e5d43>

The module does not provide arbitrary register probing, CW acquisition,
internal RF/IF test-tone acquisition or sensor ADC measurements.

### 3.32 CLK_IN (`0x5F`)

DS 4.44, pp. 77-78; 6.1. Reset `0x000400`; lab-low `0x000400`; lab-low-fast `0x000400`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 1:0 | `CLK_SEL` | 0 | 0 | 0 | 0 bypass doubler; 1 doubler no DC_IN; 2 doubler with input correction; 3 separate correction for system clock. |
| 6:2 | `DC_IN_ADJ` | 0 | 0 | 0 | 0-15 positive delay; 16-31 negative; 125 ps steps, correction relevant in appropriate doubled-clock modes. |
| 10:7 | `DC_OUT_ADJ` | 8 | 8 | 8 | 0-15 output duty correction; 4 preferred 80 MHz, 5 preferred 76.8 MHz if doubler used. |
| 11 | `IRQ_FD_SEL` | 0 | 0 | 0 | 0 normal IRQ; 1 export doubler clock at IRQ pin. |
| 23:12 | `RSVD` | 0 | 0 | 0 | Keep reset state. |

CLK_SEL=0: direct external 80 MHz nominal, not 40 MHz doubled. DC_OUT_ADJ=8 is reset encoding and inactive with bypass. Clock is configured after PACR1 enables OSCCLKEN (see section 6).

### 3.33 WU (`0x60`)

DS 4.45, pp. 78-79; 3.3.2. Reset `0x000000`; lab-low `0x0006AD`; lab-low-fast `0x0006AD`.

| Bits | Field | Reset | lab-low | lab-low-fast | Meaning / legal encoding |
| --- | --- | ---: | ---: | ---: | --- |
| 7:0 | `TR_TWKUP` | 0 | 173 | 173 | 0 one cycle; 1-255: 8*n*2^m+m+3 cycles. |
| 11:8 | `TR_TWKUP_MUL` | 0 | 6 | 6 | 0-15 exponent m. |
| 23:12 | `RSVD` | 0 | 0 | 0 | Keep reset state. |

Wake delay 1107.3125 us nominal, before T_INIT0/T_INIT1. Verify worst-case bandgap and ADC wake-up (see section 6).

### 3.34 Additional register dependencies (not in the 40-word lists)

- `CHIP_Version` (0x02), `STAT1` (0x03), `STAT0` (0x61), `FSTAT` (0x63), GSR0: status/readback, not general profile-write targets. STAT0 fields update asynchronously; do not treat a mixed snapshot as one synchronous state (DS 4.46).
- CSD1-4 and CSU2-4 data registers and PLL2-4_0..6 are omitted; the SW reset is relied on for defaults. Only sawtooth shape 1 and channel set 1 are active. Omission is intentional for the supported one-shape mode, not a general rule for other modes.
- `RFT0` (0x55, reset `0x001F40`) and `PDFT0` (0x59, reset zero) are omitted; RF test generators/bypasses are inactive at documented reset. The supplied profiles do not program CW test controls (DS 4.38, 4.41, 10.3.2).
- EFUSE registers (0x57/0x58) and chip identifiers (0x5D/0x5E) are not profile parameters.

## 4. Nominal clock and timer calculations

All arithmetic below assumes external OSC_CLK=80 MHz, bypassed doubler (`CLK_SEL=0`), and `DIVSET=20`. The actual oscillator frequency, jitter, duty cycle and VDDLF rail are board facts still to be checked. DS 2.2 and 6.2 specify 57.4-63.0 GHz, maximum 5.6 GHz chirp bandwidth (VDDLF at least 3.3 V for full bandwidth), up to 400 MHz/us slope and typical fast-chirp settling time 5 us. None are guaranteed by a successful SPI transaction.

For timer fields with multiplier `m`, use `T(n,m) = (8*n*2^m + m + 3)*tclk` for nonzero `n` and one clock for zero. Use the individual register formulas for other timers (DS 4.13, 4.25-4.28, 4.31, 4.35-4.37, 4.45). `tclk = 12.5 ns`.

| Timer | Register fields (n,m if applicable) | lab-low (us) | lab-low-fast (us) |
| --- | --- | ---: | ---: |
| T_WU | WU 173,6 | 1107.3125 | 1107.3125 |
| T_BGEN | CSCI 6 | 4.8250 | 4.8250 |
| T_PLL_ISOPD | CSCI 13 | 10.4250 | 10.4250 |
| T_MADCEN | CSCI 4 | 3.2125 | 3.2125 |
| T_INIT0 | CCR3 100,3 | 80.0750 | 80.0750 |
| T_DIVEN | PACR2 2 | 0.8125 | 0.8125 |
| T_INIT1 | CCR0 200,0 | 20.0375 | 20.0375 |
| T_START | CCR1 29 | 3.0250 | 3.0250 |
| T_PAEN | CCR3 91 | 9.1000 | 9.1000 |
| T_SSTART | CCR3 50 | 5.0125 | 5.0125 |
| T_BBRST | CSU1_1 16 | 1.6000 | 1.6000 |
| T_PSSTART | ADC1 10 | 1.0000 | 1.0000 |
| T_END | CCR0 30 | 3.0625 | 3.0625 |
| T_EDU / T_EDD | PLL1_2 / PLL1_6 0 | 0.0250 | 0.0250 |
| T_FSTDN | PACR2 5 | 0.0750 | 0.0750 |
| T_RAMP | RTU 5281 / 2721 | 528.1000 | 272.1000 |
| T_ACQU | APU / fs | 512.0000 | 256.0000 |
| T_SED | PLL1_7 193,7 / 213,7 | 2470.5250 | 2726.5250 |
| T_FED | CCR1 161,12 | 65945.7875 | 65945.7875 |

### 4.1 ADC throughput and settling

DS 8.5.1-8.5.5: STC=1 gives 8 sample clocks; MSB_CTRL=0 gives 16
conversion clocks, and TRACK_CFG=1 adds 8 tracking clocks. Total 32 clocks
(0.400 us). DS 8.5.2 prints `13+2+MSB_CTRL` but states 16/17 cycles; use
the conservative stated counts, consistent with Table 38 and Figure 47.
ADC_DIV=80 or 40 gives 48 or 8 clocks of throughput margin, not an analog
settling guarantee. The low AAF has typical 500 kHz cutoff, not a brick-wall
response; alias rejection must be characterized.

The Table 38 startup formula `TSUCAL=(1792*2^STC + 896*MSB_CTRL + 1569)*tclk`
gives 64.4125 us, plus 8.25 us ADC wake-up = 72.6625 us. INIT0+INIT1 minus
MADC enable delay is 96.9 us. The arithmetic surplus is 24.2375 us before
common-mode allowance. INIT0 and INIT1 exceed the 70/15 us recommendations.
T_WU minus T_BGEN is 1102.4875 us. The baseband reset ends 3.4125 us before
sampling. These are nominal timer budgets; actual settling and calibration
must be established independently. The module does not test ADC
calibration readiness or PLL lock.

### 4.2 Chirp timing and RF endpoints

From DS 3.4.1, the ramp starts at T_START, PAON at T_PAEN, ADC trigger at T_PAEN+T_SSTART, and nominal acquisition ends T_ACQU later. Define T_PA_margin = T_PAEN-T_START; T_SCM = T_PAEN+T_SSTART-T_START; T_ECM = T_RAMP-T_SCM-T_ACQU.

| Quantity | lab-low | lab-low-fast |
| --- | ---: | ---: |
| PAON after ramp start | 6.0750 us | 6.0750 us |
| First ADC trigger after ramp start | 11.0875 us | 11.0875 us |
| ADC completion after ramp start | 523.0875 us | 267.0875 us |
| Remaining ramp time T_ECM | 5.0125 us | 5.0125 us |

DS Table 16 p.25 prints `>` for the condition that completion should precede
ramp end, inconsistent with the text and DS 3.4.1; use the latter (`<`). PLL
fast-chirp settling is typically 5 us (DS Table 32), not a hard bound.

For the nominal RF calculation, sign-extend FSU and RSU from 24 bits. DS 3.4.2 equations (1)-(4):

```text
f0 = 8*fSYS * (4*(DIVSET+2) + 8 + signed24(FSU)/2^20)
df = 8*fSYS * signed24(RSU)/2^20          # Hz per SYS_CLK
S  = df * fSYS                           # Hz/s
Tr = 8*RTU/fSYS
f(t) = f0 + S*t
B_ADC = S * APU/fs
```

| Quantity | lab-low | lab-low-fast |
| --- | ---: | ---: |
| Signed FSU | -6450585 | -6450585 |
| RSU | 193 | 385 |
| Slope (MHz/us) | 9.423828125 | 18.798828125 |
| Programmed ramp start (GHz) | 57.502875366 | 57.502875366 |
| Nominal PAON frequency (GHz) | 57.560125122 | 57.617078247 |
| First ADC trigger frequency (GHz) | 57.607362061 | 57.711307373 |
| Nominal ADC completion / PAOFF frequency (GHz) | 62.432362061 | 62.523807373 |
| Programmed ramp end (GHz) | 62.479598999 | 62.618036499 |
| Effective sampled bandwidth (GHz) | 4.825000000 | 4.812500000 |
| Nominal bin spacing (cm) | 3.106657596 | 3.114726836 |
| Nyquist range (m) | 7.953043 | 7.973701 |

Use the exact endpoints decoded in the current generated manifests. The
nominal PAON point is not the programmed ramp start. The model constrains
the full ramp and the clock-tolerance bounds. Actual RF output and
compliance require independent verification.

`B_ADC = S*N/fs` is the nominal FFT aperture bandwidth (using N samples for the DFT grid, not N-1 inter-sample intervals); `DeltaR=c/(2*B_ADC)` and `R_Nyq=N/2*DeltaR` (static target, nominal slope). Nyquist is not a demonstrated detection distance. Real input, positive bins 0..N/2-1 in the Q31 DSP, DC rejected for ROI. Hamming broadens the main lobe; bin spacing is not target-separation resolution. The application ROI is independent of the RF profile; 0.30-1.70 m is an illustrative selection.

### 4.3 Frame timing and sample flow

Only channel set 1 and shape 1 enabled; REPCS=REPS=0, one sawtooth per group. FRAME_LEN=3 means four groups in both reference profiles. CCR0.CONT_MODE=1, MAX_FRAME_CNT=0, PLL1_7.PD_MODE=CCR1.PD_MODE=2: continuous acquisition with deep sleep between chirps and frames. DS 3.1 specifies replacement of the final T_SED with T_FED, not addition. DS 3.3.4 Figure 14 includes T_EDD+T_EDU after fast down. An ideal timer-accounting model is:

```text
T_base = T_WU + T_INIT0 + T_INIT1 + T_START + T_RAMP
         + T_END + T_FSTDN + T_EDU + T_EDD
T_chirp = T_base + T_SED
T_frame = M*T_base + (M-1)*T_SED + T_FED
```

T_PAEN/T_SSTART/T_BBRST are parallel to ramp timing; PLL isolation/MADC enable/divider timers overlap initialization, so they are not added again. This model accounts for nominal timing, not measured PLL/FSM latencies.

| Parameter | lab-low | lab-low-fast |
| --- | ---: | ---: |
| T_base (us) | 1741.7375 | 1485.7375 |
| T_chirp (ms) | 4.2122625 | 4.2122625 |
| T_frame (ms) | 80.3243125 | 80.0683125 |
| Chirps/frame | 4 | 4 |
| Samples/frame | 2048 | 2048 |
| FIFO 24-bit words/frame | 1024 | 1024 |
| FIFO raw payload (bytes) | 3072 | 3072 |
| FIFO capacity used | 50% | 50% |
| Minimum payload wire time at 16 MHz | 1.536 ms | 1.536 ms |

Actual cadence, interrupt latency, SPI framing and DSP budget must be
measured. FIFO capacity reserve and the nominal service allowance do not
establish lossless acquisition.

## 5. Analog signal path and range implications

DS 7.1.2 and 7.2 (Tables 33-36): one TX and one RX, RF conversion gain typical 14 dB at die pad, TX DAC 31 at maximum (typical TX conducted power 5 dBm and 15 dB control range). AC coupling/HPF and first gain stage, VGA, four-pole AAF and unity-gain ADC driver follow the mixer. Do not treat RF gain as identical to IF gain, or TX code as dBm.

Both reference profiles use the same analog configuration:

| Control | Programmed | Available settings |
| --- | --- | --- |
| TX1_DAC | 0 (min, not off) | 0-31; TX1_EN separately disables TX |
| HP1_GAIN | 1 = 18 dB | 30 or 18 dB |
| VGA_GAIN1 | 0 = 0 dB | 0,5,10,15,20,25,30 dB nominal |
| Total IF gain | 18 dB nominal | 14 discrete combinations of the two stages |
| HPF_SEL1 | 0 = 20 kHz | 20,40,80,140,160 kHz (-3 dB nominal) |
| ABB1_AAF_CTRL | 0 | nominal 600 kHz setting (actual typ. 500 kHz, 450-650 kHz) or 1 MHz |
| ADC | 1 or 2 MS/s, 12-bit output with tracking | divider and conversion-cycle limits in section 4 |

The equivalent static-target range of a high-pass cutoff is `R_HPF=c*f_HPF/(2*S)`.
This is a nominal -3 dB point, not a minimum measurable range. HPF code 0
selects 20 kHz (DS 4.20 and Table 34).

| HPF code | Cutoff (kHz) | lab-low equivalent (cm) | lab-low-fast equivalent (cm) |
| ---: | ---: | ---: | ---: |
| 0 | 20 | 31.812 | 15.947 |
| 1 | 40 | 63.624 | 31.895 |
| 2 | 80 | 127.249 | 63.790 |
| 3 | 140 | 222.685 | 111.632 |
| 4 | 160 | 254.497 | 127.579 |

Strong near-range energy can compress an earlier stage or overload the ADC
despite high-pass filtering. A lower VGA may relieve later-stage overload
without curing first-stage compression. HPF transfer, receiver compression,
leakage, TX power and ADC headroom require controlled experiments.

## 6. Configuration limitations

The following limitations apply to the generated configurations and their
qualification. None of the supplied profiles is RF qualified.

| Reference | Configuration limitation | Integration and verification requirement |
| --- | --- | --- |
| Reserved fields | Documented reset values are preserved. | Do not assume changing read-only bits is safe or effective. |
| Inactive shapes | PLL2/3/4 at documented reset; inactive CSC2/3/4 use fixed non-reset power controls. | Inspect inactive sets and reset dependencies before removing writes. |
| Opaque registers | Undocumented zero writes to 0x56 and 0x5B. | Preserve the fixed writes; access, reset and omission semantics are unspecified. |
| RF envelope | Calculated full-ramp bounds and end guards. | Verify clock, VDDLF and RF output/compliance independently. |
| Settling | Nominal initialization, bandgap and calibration budgets. | Measure actual settling across temperature/supply conditions. |
| PLL lock | PACR1.LOCKFORC=1; no independent lock proof. | Verify PLL lock and linearity; no speculative loop changes. |
| Clock setup | CLK_IN follows PACR1.OSCCLKEN; direct 80 MHz assumed. | DS 4.44 recommends clock path setup first; confirm oscillator, supplies and reset sequencing. |
| Analog headroom | TX/gain/HPF settings are unqualified. | Establish headroom and target SNR under defined scenes. |
| FIFO capacity | Nominal geometry and service constraints. | Measure actual service latency and frame period. |
| Readback | LL MAIN/SFCTL/chip checks; 30 masked configuration register checks. | Use readback before acquisition and across recovery; it does not verify RF performance. |

## 7. Related specifications

The reference inventories all 40 entries of each reference image and decodes
all bits of the 38 documented addresses. Undocumented register semantics,
actual clock, PLL lock, settling and analog performance are not established
by this reference. See the [RF configuration model](rf-configuration-model.md)
for the nominal equations and [RF profile generation](rf-profile-generation.md)
for encoded fields and the fixed-field policy. Use [RF characterization](rf-characterization.md)
for board prerequisites and controlled measurements, and [diagnostics](diagnostics.md)
for the supported firmware checks and capture interface.
