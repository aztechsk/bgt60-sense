# bgt60_sense

Embedded FreeRTOS sensing module for the Infineon XENSIV BGT60UTR11AIP 60 GHz FMCW radar.

The project implements radar acquisition over SPI and processes 12-bit ADC frames using a Q15 CMSIS-DSP FFT pipeline. A Hamming window, DC removal and non-coherent integration across chirps produce a range-magnitude profile used by several compile-time selectable sensing algorithms.

## Sensing modes

- **Sense** (`bgt60_sense.c`) — base radar acquisition and FFT range-profile processing.
- **Distance** (`bgt60_sense_distance.c`) — strongest-target distance estimation inside a configurable range of interest.
- **Energy** (`bgt60_sense_energy.c`) — scene energy metrics computed from the integrated range profile.
- **Space** (`bgt60_sense_space.c`) — peak/background and target-width metrics (`R` and `F`) for scene characterization.
- **Parking** (`bgt60_sense_parking.c`) — parking-space classification with `EMPTY`, `PRESENCE` and `FULL` states and temporal hysteresis.

## Implementation

The module runs in a dedicated FreeRTOS task. Radar frame completion is signalled by the BGT60 interrupt, samples are read from the device FIFO over SPI, and each frame is processed with CMSIS-DSP fixed-point FFT routines.

The active radar configuration uses one TX/RX channel, 512 samples per chirp, 8 chirps per frame and a 1 MHz ADC sample rate over approximately 57.4–63.0 GHz.

Algorithm selection and application parameters are supplied by the surrounding firmware configuration, primarily through `BGT60_SENSE_ALGO`, `BGT60_SENSE_MIN_RANGE_M`, `BGT60_SENSE_MAX_RANGE_M`, task settings and optional reporting settings.

## Dependencies

The sources depend on the surrounding embedded firmware platform, including:

- FreeRTOS
- CMSIS-DSP
- Infineon XENSIV BGT60TRxx driver
- project SPI/GPIO/pinmux HAL
- board and system configuration headers

The module is therefore intended to be integrated into the target firmware rather than built as a standalone application.

## Author

Jan Rusnak  
Copyright (c) 2025 AZTech
