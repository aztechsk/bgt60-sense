# bgt60-sense

Embedded sensing module for the Infineon XENSIV BGT60UTR11AIP 60 GHz
FMCW radar. It acquires chirp-major 12-bit ADC frames over SPI in a
FreeRTOS task and computes Q31 range spectra using CMSIS-DSP.
The supplied sensing algorithms provide range and scene features, not object classification,
tracking, occupancy decisions or calibrated RF measurements.

## Purpose and scope

`bgt60-sense` provides reusable embedded radar acquisition and processing
infrastructure and a laboratory environment for developing, evaluating and
integrating application-specific sensing algorithms. The same common STM
and Q31 DSP used for experiments can be retained in the target application.
The algorithm owns the interpretation of radar data; it does not need to
manage the sensor or duplicate acquisition and recovery logic.

DISTANCE, ENERGY and SPACE are both functional sensing implementations and
reference implementations for further algorithm development. SENSE is the
baseline for ADC acquisition, DSP verification and RF characterization,
without algorithm-specific processing. Generated RF profiles, diagnostic
captures, host analysis and independent numerical tests support reproducible
experiments and validation. They do not constitute RF qualification or an
application-level detection guarantee.

See [Algorithm development](doc/algorithm-development.md) for a complete
example and the procedure for integrating a new build-selected algorithm.

## Architecture

![Common acquisition, DSP, algorithm hooks, reporting and diagnostics](doc/images/sense-architecture.svg)

One acquisition STM owns the sensor. One sensing mode is selected at build
time; every active mode uses the same acquisition, DSP and recovery path.
RF profile selection is independent of the sensing mode. The optional
complex moments preserve the complex mean and within-frame variance in
addition to the mean-power spectrum.

## Sensing modes

| ID | Mode | Output | Complex moments |
| --- | --- | --- | --- |
| 0 | OFF | No sensing STM | Not applicable |
| 1 | SENSE | Common acquisition, DSP and diagnostics; no algorithm reports | Optional |
| 2 | [DISTANCE](doc/distance.md) | Ranked spectral peak candidates, nominal sub-bin range and local contrast | Optional |
| 3 | [ENERGY](doc/energy.md) | Integrated power, variance, reference-relative change and residual | Required |
| 4 | [SPACE](doc/space.md) | ENERGY powers per ROI and zone, RAW/RESIDUAL spectrum shape | Required |

DISTANCE, ENERGY and SPACE support optional independent text and typed
native binary callbacks. In SENSE, both report switches must be 0; enabling
either is a compile-time error. ENERGY and SPACE use an explicit frozen reference;
without one they still report raw power and variance. SPACE also provides
RAW shape without a reference. None of the modes identifies physical targets.

## Integration

The surrounding firmware provides FreeRTOS, CMSIS-DSP, the XENSIV
BGT60TRxx driver, SPI/GPIO HAL, and board, logging, command-line,
error-handling and timing services. This is not a standalone application.

Define the fixed selector IDs and choose a mode and RF profile in the parent
`sysconf.h`. The following selection leaves sensing disabled:

```c
#define BGT60_SENSE_OFF 0
#define BGT60_SENSE_SENSE 1
#define BGT60_SENSE_DISTANCE 2
#define BGT60_SENSE_ENERGY 3
#define BGT60_SENSE_SPACE 4
#define BGT60_SENSE_ALGO BGT60_SENSE_OFF
#define BGT60_SENSE_PROFILE "profiles/lab-low.h"
#define BGT60_SENSE_RF_READBACK 1
#define BGT60_SENSE_DSP_MOMENTS 0
#define BGT60_SENSE_REPORT_TEXT_FN 0
#define BGT60_SENSE_REPORT_BIN_FN 0
#define BGT60_SENSE_LOG 0
#define BGT60_SENSE_DIAG 0
```

This is a selection example, not the complete parent configuration. See
[firmware integration](doc/integration.md#2-parent-firmware-configuration)
for activation settings for each mode and required task, board, ROI, SPI
and timing settings. ENERGY and SPACE
require `BGT60_SENSE_DSP_MOMENTS=1`. For an active mode, disable both sensor
test modes and call `init_bgt60_sense()` once at startup after board, HAL
and system-service initialization. Register any external report callbacks
before initialization. The optional logger occupies the text callback slot.

No supplied profile is RF qualified. Confirm board clock, power supplies,
RF constraints and target resource/service margins before operating the
sensor. `lab-low` is an illustrative low-gain profile, not an operating
recommendation.

## Diagnostics

| Command | Availability | Function |
| --- | --- | --- |
| `bgts` | All active modes | Cumulative acquisition, error and report counters |
| `bgtt` | DIAG | Elapsed frame service timing |
| `bgtd` | DIAG | One-shot ADC, power and RF snapshot (BGTD v2; v3 with moments) |
| `bgtp` | DISTANCE + DIAG | Ranked candidates of the last BGTD frame |
| `bgter`, `bgtec`, `bgte` | ENERGY + DIAG | Queue capture (8 frames), queue clear, dump last BGTD result/reference |
| `bgtspr`, `bgtspc`, `bgtsp` | SPACE + DIAG | Queue capture (8 frames), queue clear, dump last BGTD result/reference |

DIAG means `BGT60_SENSE_DIAG=1`. BGTD deliberately interrupts acquisition;
wait for `BGTD RESUME` before requesting the paired algorithm diagnostic.
Reference request acceptance does not imply completion. Snapshot results are
historical, not live status. See [diagnostics](doc/diagnostics.md) and the
algorithm-specific documents for the complete protocol and limitations.

## Host tools

The executable tools use 64-bit Perl with core modules only. The optional
native numerical test runner also requires a host C compiler and, for DSP,
the CMSIS-DSP source tree. No scripting runtime is required by the firmware.

```sh
./tools/bgt60-model --self-test
./tools/bgt60-config --self-test
./tools/bgt60-config --check-generated
./tools/bgt60-test
./tools/bgt60-analyze terminal.log --out-dir /tmp/capture --characterize
./sharepo
```

Use `--check-peaks`, `--check-energy` or `--check-space` for paired
algorithm diagnostics. The profile catalog is `config/profiles.json`;
versioned headers and manifests are in `src/profiles/` and `config/generated/`.
See [host tools](doc/host-tools.md) for command options and regression scope.

## Documentation

| Document | Content |
| --- | --- |
| [Firmware integration](doc/integration.md) | Configuration, dependencies, startup, acquisition, recovery, resource lifetime and reporting |
| [Algorithm development](doc/algorithm-development.md) | Custom algorithm lifecycle, data contracts, implementation, reporting and verification workflow |
| [Signal processing](doc/signal-processing.md) | ADC and FFT geometry, Q31 numerical contract, complex moments, units, ROI and memory |
| [DISTANCE](doc/distance.md) | Peak extraction, interpolation, contrast, native and diagnostic results |
| [ENERGY](doc/energy.md) | Integrated powers, frozen reference, client API and BGTE |
| [SPACE](doc/space.md) | Zone geometry, interval reductions, spectrum shape, client API and BGSP |
| [Diagnostics](doc/diagnostics.md) | Readback, timing, capture protocol, integrity and host export |
| [Host tools](doc/host-tools.md) | CLI, numerical tests, generated files and repository digest |
| [RF configuration model](doc/rf-configuration-model.md) | Nominal clock, PLL, ADC, timing, FMCW and FIFO constraints |
| [RF profile generation](doc/rf-profile-generation.md) | Input schema, encoding policy, design workflow and generated metadata |
| [RF register reference](doc/rf-register-reference.md) | Reference register images, bit fields, fixed settings and limitations |
| [RF characterization](doc/rf-characterization.md) | Profile families, controlled measurement methodology and host metrics |

## Author and license

Jan Rusnak  
Copyright (c) 2026 AZTech

See [LICENSE](LICENSE).
