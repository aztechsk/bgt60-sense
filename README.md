# bgt60_sense

Sensing module for the Infineon XENSIV BGT60UTR11AIP 60 GHz FMCW radar.

The project implements radar acquisition over SPI and processes 12-bit ADC frames using a Q15 CMSIS-DSP FFT pipeline. DC removal, a Hamming window and non-coherent integration across chirps produce a range-magnitude profile used by several compile-time selectable sensing algorithms.

## Sensing modes

- **Sense** (`bgt60_sense.c`) — base radar acquisition and FFT range-profile processing.
- **Distance** (`bgt60_sense_distance.c`) — strongest-target distance estimation inside a configurable range of interest.
- **Energy** (`bgt60_sense_energy.c`) — scene energy metrics computed from the integrated range profile.
- **Space** (`bgt60_sense_space.c`) — peak/background and target-width metrics (`R` and `F`) for scene characterization.
- **Parking** (`bgt60_sense_parking.c`) — parking-space classification with `EMPTY`, `PRESENCE` and `FULL` states and temporal hysteresis.

## Implementation

`bgt60_sense_common.c` and its internal header contain the shared XENSIV
platform port, generated radar profiles, SPI buffer, GPIO/SPI initialization,
IRQ setup, LL/SPI/STM diagnostics and Q15 DSP pipeline. The selected algorithm
owns its acquisition STM, sensor descriptor, ADC buffer and radar DSP context.
Only one task owns the sensor; platform transfers are synchronous and serialized.

**Migration status (SENSE-01A):** only the base Sense STM uses the new common
implementation and the SA04 XENSIV LL. The other four algorithms retain
their legacy implementation apart from the mode-selection guards; they are
not yet supported with the current LL. Do not select them until migrated.

## Base Sense integration

In the parent `sysconf.h`, select `BGT60_SENSE_ALGO == BGT60_SENSE_SENSE`
using the application's existing distinct algorithm identifiers. Disable the
base and XENSIV test modes (for example, select `BGT60UTR_TEST_MODE_OFF` if
that is the application's test-disabled setting). When either test mode is
selected, no sensing algorithm or common platform implementation is compiled.
The XENSIV test's two mode macros must still be defined as required by its
own source. Do not initialize an inactive STM or run a second LL client on
this sensor.

Required configuration for Sense:

- `BGT60_SENSE_TASK_STACK_SIZE`, `BGT60_SENSE_TASK_PRIO`: acquisition task
  settings. Verify stack high-water mark and scheduling latency on the target.
- `BGT60_SENSE_MIN_RANGE_M`, `BGT60_SENSE_MAX_RANGE_M`: nominal ROI in meters.
  Supply finite, nonnegative values within the range of the selected profile.
- `BGT60UTR_SPI_BUS_ID`, `BGT60UTR_SPI_CSEL_NUM`, `BGT60UTR_SPI_SCK_HZ`,
  `BGT60UTR_SPI_DLY_BCT_NS`, `BGT60UTR_SPI_DLY_BCS_NS`: use the board's
  XENSIV test settings (mode 0, 8-bit transfers, standard MISO, SCK below
  25 MHz, CS-to-clock delay at least 9 ns).
- `BGT60_SENSE_RESET_STM_TMO_MS`: required positive delay in ms before
  sensor recovery, independent of the XENSIV test configuration. Use 1000U
  to retain the SENSE-01 recovery delay on the reference firmware.
- `BGT60_SENSE_FIFO_INTR_TMO_MS`: optional, positive wait timeout in ms,
  defaults to 200 ms (independent of the LFSR test timeout).
- `BGT60_SENSE_PROFILE_512`: optional, 1 (default) for 512 samples/chirp and
  8 chirps/frame, 0 for the existing alternative 256-sample, 4-chirp profile.
  The matching metadata and register list are selected together. The default
  profile passed an initial SENSE-01 acquisition test on ATSAM4S8B with
  4085 successful FIFO reads and no reported errors or recoveries. The
  alternative profile has not been tested on hardware. Neither profile
  has been fully qualified; DSP accuracy and execution time remain open.

The board provides `BGT60UTR_{CS,RST,IRQ}_CONT_ID` and matching `_PIN_ID`
bitmasks, SPI pinmux, idle-high CSN and a configured RST output. The STM
configures an unfiltered, pull-down, Schmitt-trigger, high-level IRQ. The
PIO interrupt priority must permit the FreeRTOS FromISR API. The platform
`ms_to_os_ticks()` must implement the minimum-delay contract of the LL.

Call `init_bgt60_sense()` once at startup after board, HAL and system-service
initialization. All buffers, the SPI device, the binary semaphore and the
single acquisition task have system lifetime. No allocation occurs during
normal acquisition or sensor recovery. The task resets and initializes the
UTR11 with standard MISO, configures it, sets the FIFO limit, explicitly
clears LFSR test mode and starts frame acquisition. It reads one full FIFO
block per iteration, processes it and rearms the level-high IRQ. A timeout
or LL error discards the failed block, masks the IRQ, drains the semaphore
and recovers through a hardware reset after the configured delay.

The default configuration uses one TX/RX channel, 512 samples per chirp,
8 chirps per frame, 1 MHz ADC rate and approximately 57.4–63.0 GHz. Its
4096 samples fill the UTR11 FIFO, with a 6144-byte SPI payload. The nominal
frame period is 79.9223 ms. FIFO service time, DSP execution time and the
absence of overflow must be verified on hardware.

## DSP and diagnostics

For each chirp, the common DSP code subtracts the integer ADC mean, scales
by eight into Q15, applies a Q15 Hamming window, calls `arm_rfft_q15()` and
`arm_cmplx_mag_q15()`, and accumulates magnitudes. It averages the accumulated
magnitudes over the chirps, excluding the Nyquist bin. The resulting
`radar_q15.integrated` array has `FFT_SAMPLES / 2` entries. ROI and nominal
bin spacing are retained from the original code; effective FMCW bandwidth,
ROI conversion bounds and CMSIS-DSP scaling are subject to a separate DSP
review. The base algorithm does not currently export its range profile.

The `bgts` command snapshots cumulative diagnostics since MCU boot, including
accepted FIFO blocks, STM recovery/timeout counts, LL and SPI failures,
last native SPI error and GSR0 counters. These are not independent counts of
unique physical errors. The output follows the XENSIV test format without
LFSR mismatch fields; `test_mode` counts failures to disable LFSR. The
terminal task's priority is raised for the multi-line output, then restored.

## Dependencies

The sources depend on the surrounding embedded firmware platform, including:

- FreeRTOS
- CMSIS-DSP
- XENSIV BGT60TRxx driver (SA04)
- project SPI/GPIO HAL and board/system configuration headers
- project logging, error handling, command-line and timing services

The module is therefore intended to be integrated into the target firmware rather than built as a standalone application.

## Author

Jan Rusnak  
Copyright (c) 2025 AZTech
