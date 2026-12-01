# Firmware integration

## 1. Module and dependencies

`bgt60-sense` integrates the Infineon BGT60UTR11AIP radar into a surrounding
embedded firmware. The common acquisition STM provides Q31 range-power processing. SENSE
implements no-op hooks; DISTANCE implements ranked peak extraction and
optional client reporting; ENERGY implements integrated scene features and a
frozen complex reference over the same lifecycle; SPACE adds radial zones
and spectrum shape.
Algorithm and RF profile selection are independent.

Dependencies: FreeRTOS, CMSIS-DSP, XENSIV BGT60TRxx driver, project SPI/GPIO
HAL and board/system headers, logging, error handling, command-line and
timing services. The module is not a standalone application.

| Source | Responsibility |
| --- | --- |
| `src/bgt60_sense.h` | Public startup API and board/build configuration contract |
| `src/bgt60_sense.c` | Exclusive sensor owner, task, IRQ semaphore, acquisition STM, recovery and diagnostic commands |
| `src/bgt60_sense_config.h` | Internal mode selection, generated RF profile and geometry checks |
| `src/bgt60_sense_common.c`, `.h` | Internal shared platform port, register image, SPI buffer and GPIO/SPI setup |
| `src/bgt60_sense_dsp.c`, `.h` | Internal Q31 DSP, ROI and power buffer; no LL/HAL dependency |
| `src/bgt60_sense_algo.h` | Algorithm-facing geometry, frame view and lifecycle contracts |
| `src/bgt60_sense_algo.c` | SENSE no-op lifecycle implementation |
| `src/bgt60_sense_peaks.c`, `.h` | Reusable strict local maxima and sub-bin interpolation (built for DISTANCE) |
| `src/bgt60_sense_distance.c`, `.h` | DISTANCE lifecycle, native result, typed binary callback, text formatter and snapshot peak diagnostics |
| `src/bgt60_sense_energy.c`, `.h` | ENERGY lifecycle, explicit reference capture, native results and snapshot diagnostics |
| `src/bgt60_sense_space.c`, `.h` | SPACE lifecycle, zonal powers, spectrum shape, native results and snapshot diagnostics |
| `src/bgt60_sense_space_math.c`, `.h` | Zone layout and exact interval reductions, centroid, concentration and percentiles |
| `src/bgt60_sense_power.c`, `.h` | Shared exact integer reference accumulation and power reduction |
| `src/bgt60_sense_reference.c`, `.h` | Shared frozen reference ownership, requests and lifecycle |
| `src/bgt60_sense_report.c`, `.h` | Common callback rate gates, text callback, report counters and optional logger |
| `src/profiles/*.h` | Generated RF register image and matching nominal geometry/metadata |
| `config/profiles.json` | Authoritative profile parameter sets and design requests |
| `config/generated/*.json` | Matching generated manifests |

### 1.1 Build contract

The supplied GNU Make `Makefile` includes the parent `mk/common.mk`, uses
its toolchain, build-root, CPU and compiler settings, and creates
`$(BUILD_ROOT)/bgt60-sense/bgt60-sense.a`. The CrossWorks library project
is `bgt60-sense.hzp`. Both build descriptions compile the module's C
translation units with preprocessor selection of the active implementation
and use `-Werror=undef`. Supply consistent configuration macros to all
translation units; do not combine libraries built for different modes or
RF profiles.

The firmware compiler must support C11 constructs such as `_Static_assert`
(or equivalent compiler extensions), the fixed-width integer types and
arithmetic requirements in [signal processing](signal-processing.md).
Provide CMSIS Core headers and CMSIS-DSP's Q31 RFFT initialization and
transform functions for the selected FFT length. Link the C runtime and
math functions used by the selected implementation (`cosf()` for every
active sensing mode, `logf()` and `log1pf()` for DISTANCE). SPACE requires
binary32 arithmetic without reassociation (no fast math for the SPACE kernel).

The parent supplies the FreeRTOS headers and implementation (`FreeRTOS.h`,
`task.h`, `semphr.h`), including task and semaphore services, critical
sections and the interrupt-safe API. The optional logger uses task
notifications. It also supplies the following interfaces for active sensing:

| Header(s) | Service |
| --- | --- |
| `sysconf.h`, `board.h` | System and board configuration |
| `gentyp.h` | Project types and Boolean conventions |
| `spi_hal.h`, `gpio_hal.h` | Synchronous SPI and GPIO/IRQ services |
| `xensiv_bgt60trxx.h`, `xensiv_bgt60trxx_platform.h` | Radar driver and platform interface |
| `fmalloc.h` | Startup allocation interface (`pvPortMalloc()`) |
| `msgconf.h`, `criterr.h` | Message logging and fatal error handling |
| `cmdln.h` | Terminal command registration |
| `tools.h` | Delay conversion and other common helper functions |

The supplied build descriptions assume sibling `freertos`, `ucdrv`, `sys`,
`hal`, `cmdln`, `cmsis-dsp` and `xensiv-bgt60trxx` trees and the parent's
`inc` directory; CMSIS Core include paths come from the parent build or
CrossWorks package configuration. The final firmware links the required
platform and library implementations. Even disabled builds compile the
module's translation units and require the headers included outside the
mode guards. No standalone executable or board support package is supplied.
The parent must serialize terminal command execution (see
[diagnostics](diagnostics.md#3-terminal-commands-and-timing)); diagnostic
commands may use shared command buffers outside critical sections.

## 2. Parent firmware configuration

In the parent `sysconf.h`, select `BGT60_SENSE_SENSE`, `BGT60_SENSE_DISTANCE`,
`BGT60_SENSE_ENERGY` or `BGT60_SENSE_SPACE` as `BGT60_SENSE_ALGO`
using the fixed algorithm identifiers shown below. Set
`BGT60_SENSE_ALGO` to `BGT60_SENSE_OFF` to disable sensing. Disable the
base and XENSIV test modes (for example, select `BGT60UTR_TEST_MODE_OFF` if
that is the application's test-disabled setting). When either test mode is
selected, no sensing algorithm or common platform implementation is compiled.
The XENSIV test's two mode macros must still be defined as required by its
own source. Do not initialize an inactive STM or run a second LL client on
this sensor. OFF, SENSE, DISTANCE, ENERGY and SPACE are the supported selectors.
Other IDs are rejected when sensor test modes are disabled.

Configuration for the shared STM:

- `BGT60_SENSE_TASK_STACK_SIZE`, `BGT60_SENSE_TASK_PRIO`: acquisition task
  settings. The stack depth is in `StackType_t` units. Task priorities
  must be within the FreeRTOS priority range; the optional logger must
  have a lower priority than acquisition. Both stack depths must be
  positive and representable by `configSTACK_DEPTH_TYPE` (the type used
  by `xTaskCreate()`). Verify stack high-water mark and scheduling latency
  on the target.
- `BGT60_SENSE_MIN_RANGE_M`, `BGT60_SENSE_MAX_RANGE_M`: nominal ROI in meters.
  Supply finite values with `0 <= min < max <= nominal Nyquist range`.
  ROI includes both bounds, excludes DC and Nyquist, and must contain at
  least three bin centers. Invalid settings are fatal; no silent expansion.
- `BGT60UTR_SPI_SCK_HZ`,
  `BGT60UTR_SPI_DLY_BCT_NS`, `BGT60UTR_SPI_DLY_BCS_NS`: use the board's
  settings (mode 0, 8-bit transfers, standard MISO, requested SCK at least
  16 MHz and below 25 MHz, CS-to-clock delay at least 9 ns).
- `BGT60_SENSE_RESET_STM_TMO_MS`: required positive delay in ms after the
  hardware reset during recovery, independent of the XENSIV test configuration.
  1000 ms is an illustrative recovery backoff.
- `BGT60_SENSE_FIFO_INTR_TMO_MS`: optional wait timeout in ms, at least 200 ms
  and at least the generated `BGT60_RF_IRQ_TIMEOUT_MS` (default 200 ms,
  independent of the LFSR test timeout).
- `BGT60_SENSE_PROFILE`: required quoted generated firmware header path, e.g.
  `"profiles/lab-low.h"` or `"profiles/lab-a.h"`. The register list and
  its metadata are selected together at compile time. No default or runtime
  selection is provided. All profiles use the same interface;
  none is RF qualified. All sensing algorithms use these headers. See
  [RF characterization](rf-characterization.md) for RF test prerequisites.
- `BGT60_SENSE_RF_READBACK`: optional 0/1 (default 1) masked configuration
  verification before frame start after each full configuration. Independent
  of the selected profile and BGTD diagnostics.

The following is an illustrative parent `sysconf.h` section. The stored
configuration is disabled; enable a sensing mode only when the board
and RF prerequisites have been met. When `BGT60_SENSE_ALGO` is defined,
all five selector IDs must have the fixed values shown below (0 through 4).
Do not renumber them; the module checks these values at compile time.
Stack size and priority are examples, not qualified limits.

```c
#define BGT60_SENSE_TASK_PRIO (tskIDLE_PRIORITY + 3)
#define BGT60_SENSE_TASK_STACK_SIZE (configMINIMAL_STACK_SIZE + 50)
#define BGT60_SENSE_OFF 0
#define BGT60_SENSE_SENSE 1
#define BGT60_SENSE_DISTANCE 2
#define BGT60_SENSE_ENERGY 3
#define BGT60_SENSE_SPACE 4
#define BGT60_SENSE_ALGO BGT60_SENSE_OFF
#define BGT60_SENSE_PROFILE "profiles/lab-low.h"
#define BGT60_SENSE_MIN_RANGE_M 0.30F
#define BGT60_SENSE_MAX_RANGE_M 1.70F
#define BGT60_SENSE_RESET_STM_TMO_MS 1000U
#define BGT60_SENSE_FIFO_INTR_TMO_MS 200U
#define BGT60_SENSE_RF_READBACK 1
#define BGT60_SENSE_DSP_MOMENTS 0
#define BGT60_SENSE_REPORT_TEXT_FN 0
#define BGT60_SENSE_REPORT_TEXT_EVERY_MS 1000U
#define BGT60_SENSE_REPORT_BIN_FN 0
#define BGT60_SENSE_REPORT_BIN_EVERY_MS 0U
#define BGT60_SENSE_LOG 0
#define BGT60_SENSE_LOG_TASK_PRIO (tskIDLE_PRIORITY + 2)
#define BGT60_SENSE_LOG_TASK_STACK_SIZE (configMINIMAL_STACK_SIZE + 50)
#define BGT60_SENSE_DIAG 0
#define BGT60_SENSE_DIAG_ROW_DELAY_MS 10U
```

To activate one mode, replace only the required definitions in the example
above. The table gives a minimal illustrative configuration for each mode;
DISTANCE, ENERGY and SPACE use the built-in TXT client. BIN and DIAG remain
disabled, and the text interval remains 1000 ms. No second STM is needed.

| `BGT60_SENSE_ALGO` | `BGT60_SENSE_DSP_MOMENTS` | `BGT60_SENSE_REPORT_TEXT_FN` | `BGT60_SENSE_LOG` | `BGT60_SENSE_TASK_STACK_SIZE` |
| --- | ---: | ---: | ---: | --- |
| `BGT60_SENSE_SENSE` | 0 | 0 | 0 | `configMINIMAL_STACK_SIZE + 50` |
| `BGT60_SENSE_DISTANCE` | 0 | 1 | 1 | `configMINIMAL_STACK_SIZE + 50` |
| `BGT60_SENSE_ENERGY` | 1 | 1 | 1 | `configMINIMAL_STACK_SIZE + 50` |
| `BGT60_SENSE_SPACE` | 1 | 1 | 1 | `configMINIMAL_STACK_SIZE + 100` |

Stack depths are illustrative in StackType_t units; validate them with the
selected compiler, profile and parent firmware. In DISTANCE, ENERGY or
SPACE, enable BIN and register its typed callback for native client results.
In SENSE, keep TXT, BIN and the logger disabled. For SENSE diagnostics, set
`BGT60_SENSE_DIAG=1`; the same switch enables paired diagnostics in the
other modes. All modes require the board and RF preconditions described
above, including exclusive ownership and disabled sensor test modes.

Set `BGT60_SENSE_DSP_MOMENTS=1` for the
optional complex moments (default 0); the selected algorithm must handle
NULL if it does not require the array. ENERGY and SPACE require moments explicitly
enabled. When diagnostics are enabled, this
switch selects BGTD v3 rather than v2. The optional diagnostic settings are
`BGT60_SENSE_DIAG` (0 by default)
and `BGT60_SENSE_DIAG_ROW_DELAY_MS` (positive, default 10 ms). Readback and
BGTD are independent of each other and of the RF profile. `bgts` is always
available in all sensing modes; see [diagnostics](diagnostics.md) for command behavior.
See [common reporting](#7-common-reporting) for callback registration,
intervals, client data ownership and the optional text logging task.
For SPACE, `BGT60_SENSE_SPACE_ZONES` defaults to 3 (range 1..8); optionally
define `BGT60_SENSE_SPACE_ZONE_CUTS_M` as an initializer of internal boundaries,
for example `{0.60F, 1.00F}` for three zones. All zones must be nonempty.
Omit `BGT60_SENSE_SPACE_ZONE_CUTS_M` when selecting one zone.
See [Distance](distance.md), [Energy](energy.md) and [Space](space.md) for algorithm-specific
results and commands. The 16 MHz and 200 ms lower bounds are common conservative configuration
constraints, not measured service guarantees. Verify the selected profile
and actual SPI clock, delays, FIFO service and interrupt timing on target.

## 3. Board and platform contract

The board provides `BGT60UTR_SPI_BUS_ID`, `BGT60UTR_SPI_CSEL_NUM`,
`BGT60UTR_{CS,RST,IRQ}_CONT_ID` and matching `_PIN_ID`
bitmasks, SPI pinmux, idle-high CSN and a configured RST output. The common STM
configures an unfiltered, pull-down, Schmitt-trigger, high-level IRQ. The
PIO interrupt priority must permit the FreeRTOS FromISR API. The platform
`ms_to_os_ticks()` must implement the minimum-delay contract of the LL.
For positive milliseconds the supported parent conversion is
`ceil(ms * configTICK_RATE_HZ / 1000) + 1`, using a 64-bit intermediate and
returning `unsigned int`; zero converts to zero. The extra tick accounts
for the phase of the RTOS tick. The shared STM checks at compile time that
its FIFO timeout, reset delay and (when enabled) diagnostic row delay
fit the converter's unsigned integer input and output, and that each
converted count is strictly below `portMAX_DELAY` (to exclude the special
indefinite semaphore wait value). This supports both 16- and 32-bit
FreeRTOS ticks with representable finite waits. The RF model remains
independent of the RTOS tick rate and width. At 500 Hz,
200 ms converts to 101 ticks; a 131070 ms wait would require 65536 ticks
and is not representable with 16-bit ticks.

The interface uses held CS, polling register access and DMA FIFO bursts,
with synchronous, serialized SPI transfers. The board controls physical
power/clock/pinmux initialization. Confirm the radar reference clock and
supply rails before allowing acquisition; see [RF characterization](rf-characterization.md).

## 4. Initialization and acquisition STM

![Common module architecture: startup, IRQ, acquisition task, algorithm hooks, reporting and diagnostics](images/sense-architecture.svg)

The diagram shows execution contexts and data/control paths, not a second
STM or a runtime algorithm dispatcher. SENSE, DISTANCE, ENERGY and SPACE
implement the shared lifecycle. The selected algorithm owns its result
policy; the common STM owns acquisition, IRQ and recovery. SENSE
produces no client reports. The optional logging task is a TXT client;
external TXT and BIN callbacks execute within the acquisition task.

Call `init_bgt60_sense()` once at startup after board, HAL and system-service
initialization. All buffers, the SPI device, the binary semaphore and the
acquisition task and optional logger task have system lifetime. Algorithm
initialization runs after DSP initialization and before task creation. No allocation occurs during
normal acquisition or sensor recovery. The task resets and initializes the
UTR11 with standard MISO, configures it, sets the FIFO limit, explicitly
clears LFSR test mode and starts frame acquisition. It reads one full FIFO
block per iteration, computes DSP, calls the algorithm and rearms the
level-high IRQ (or services a diagnostic snapshot). A timeout
or LL error discards the failed block, masks the IRQ, drains the semaphore
and performs a hardware reset before the configured recovery delay, then
reinitializes without a second hardware reset. After every FRAME_START, a
read of SFCTL checks GSR0 from the preceding transaction, standard MISO and
the final FIFO threshold before enabling IRQ. This check is independent of
full configuration readback and does not prove the FSM has started.

The start state waits 100 ms before disabling LFSR and issuing FRAME_START.
The initializer must be called outside ISR context; it does not wait for
sensor startup or the first frame.
Allocation and DSP initialization failures are fatal. The normal state flow is:

```text
state_hw_reset -> state_init -> state_config -> state_config_intr
    -> state_start_frame -> state_wait_intr (loop)
state_wait_intr -> state_snapshot -> state_start_frame (diagnostic request)
error -> state_error (IRQ mask, semaphore drain, HW reset, algorithm gap, delay) -> state_init
```

`state_snapshot` is compiled only with diagnostics enabled and intentionally
interrupts acquisition. All successful data processing occurs in the task;
the high-level IRQ callback masks the source and signals the binary semaphore.
The task does not process a failed FIFO block. Readback and the post-start
check are documented in [diagnostics](diagnostics.md).

### Algorithm interface

The build-selected algorithm implements three functions declared in
`src/bgt60_sense_algo.h`. The STM calls them directly; there is no dynamic
registration or extra task. SENSE provides no-op implementations in
`src/bgt60_sense_algo.c`.

| Hook | Context and contract |
| --- | --- |
| `bgt60_sense_algo_init(geometry)` | Once during startup, after DSP/ROI initialization, before task creation. The read-only geometry pointer has system lifetime. |
| `bgt60_sense_algo_process(frame)` | Once per successful FIFO read, after DSP, before snapshot handling or IRQ rearm. Read-only ADC and full N/2-bin power and optional moments arrays; valid only until return. |
| `bgt60_sense_algo_gap(reason)` | In the acquisition task, after successful snapshot stop/FIFO reset (`DIAG`) or after hardware reset on error (`ERROR`). May occur before the first frame or repeatedly. |

Geometry provides N, M, N/2, the inclusive ROI bin bounds, sample rate, radar
clock, nominal chirp/frame intervals in radar clock ticks and nominal bin
spacing in meters. The accepted-frame counter wraps modulo 2^32 and is not
an on-chip frame counter. The IRQ callback timestamp is recorded even with
BGTT/BGTD disabled and wraps at the RTOS tick width; it is not an ADC sample
or physical interrupt assertion timestamp. `gap_id` counts preceding
DIAG/ERROR notifications since boot modulo 2^32 (initial hardware reset
is not a gap). None of these fields measures lost hardware frames.

The STM owns the buffers, and algorithms must not change them or retain
frame/data pointers. An algorithm may retain the geometry pointer or copy
needed data into its own startup-allocated storage. Process and gap hooks
must execute in bounded time, without blocking or runtime allocation; the
algorithm must not access the sensor or interfere with the IRQ/semaphore.
BGTT DSP timing excludes algorithm processing; service timing includes it
and any due reporters and synchronous client callbacks.
A diagnostic frame is delivered exactly once before the DIAG gap. If stop
or FIFO reset fails, ERROR is reported instead; a failed restart after DIAG
also reports ERROR. The algorithm owns its state and reference policy.

When adding an algorithm, implement these same hooks in the
selected source, extend the mode gate in `bgt60_sense_config.h`, and guard
its implementation so exactly one set of hooks is linked. Update the parent
startup selection to call only `init_bgt60_sense()`; the compatibility wrappers
`init_bgt60_sense_distance()`, `init_bgt60_sense_energy()` and `init_bgt60_sense_space()` delegate to that same startup and must
not be called in addition. Both GNU Make and the
CrossWorks library project must include the new source. Do not copy the
acquisition STM or platform port into the algorithm. Reuse the common reporting
helpers.

## 5. Profile selection and generated metadata

All generated profiles use the same compile-time selector. The selected
header supplies the register initializer and all geometry, timing, buffer and
range constants. The initializer defines a single external register array in
COMMON, not a separate array in each translation unit. CrossWorks resolves
it through the quoted include; generated headers need not be added as project
sources. GNU Make's dependency generation handles the includes. Neither
firmware build invokes Perl or a generator. No runtime profile switch exists.

Use the profile names in [`config/profiles.json`](../config/profiles.json),
the authoritative parameter sets and design requests. Each name has a
corresponding firmware header in [`src/profiles/`](../src/profiles/) and
manifest in [`config/generated/`](../config/generated/). For example,
select `"profiles/lab-low.h"` or `"profiles/lab-b.h"` in `sysconf.h`.
The manifest supplies the exact nominal geometry, timings, register
values and buffer sizes for that profile. Use
[RF characterization](rf-characterization.md#3-controlled-profile-family)
for the technical differences between the laboratory profile families.
New profiles within the supported generator and firmware contracts can be
added by generation, without changing production source. None of the
supplied profiles is RF qualified.

Static checks tie sample counts, supported FFT length, power-of-two chirps,
FIFO words and threshold, ADC/SPI buffer sizes, power bins and chirp shift
to the consumer. The SPI list threshold equals the full-frame threshold; the LL
reapplies it during configuration. The profile's
nominal range is derived from the exact integer bin fraction with double
precision division then float32 conversion. Application ROI is independent.
See [RF profile generation](rf-profile-generation.md), [RF configuration model](rf-configuration-model.md)
and [signal processing](signal-processing.md).

## 6. Resource lifetime and target acceptance

The ADC and SPI buffers are static. Four DSP buffers (five with moments), the acquisition task,
SPI device and semaphore have system lifetime. DISTANCE adds one result
buffer plus two snapshot/command copies when diagnostics are compiled.
ENERGY adds an ROI reference buffer and two reference copies with diagnostics.
SPACE shares the reference mechanism (including two diagnostic reference
copies) and adds a result, residual workspace and two result copies with
diagnostics. See [Space](space.md#5-memory-and-execution),
[Energy](energy.md#5-memory-and-execution) and [Distance](distance.md#5-memory-and-execution) for payload
calculations and [common reporting](#7-common-reporting) for shared
reporting and logger storage. No per-frame or recovery buffer allocation
is required. `pvPortMalloc()` must return storage aligned
for `uint64_t` and `q31_t`. Command registration may allocate startup memory
through the parent command-line module. See [signal processing](signal-processing.md)
for the numerical buffer sizes.

For example, N=512, M=4, J=45 ROI bins and three SPACE zones, with a
32-bit ARM ABI, 32-bit RTOS ticks, binary32 float and 8-byte uint64 alignment:

| Mode | Base DSP payload (B) | Moments payload (B) | Algorithm payload, no DIAG (B) | Algorithm payload, DIAG (B) |
| --- | ---: | ---: | ---: | ---: |
| SENSE | 10240 | Optional 8192 | 0 | 0 |
| DISTANCE | 10240 | Optional 8192 | 568 | 1704 |
| ENERGY | 10240 | Required 8192 | 720 | 2160 |
| SPACE | 10240 | Required 8192 | 1792 | 3648 |

All rows also use 4096 B static ADC and 3072 B static SPI storage. The
payloads exclude static metadata, report/log storage, task stacks, TCBs,
semaphores, HAL resources, command registration and allocator overhead.
The reference allocation model used in generated RF metadata assumes a
four-byte allocation header and block size rounded up to 16 B. Under
that model the base DSP occupies 10304 B (four allocations); moments add
8208 B (one allocation). This models the CrossWorks runtime free-list
allocator with the corresponding linker alignment and FreeRTOS malloc
integration, not an allocator requirement for every port. Use the actual
parent allocator and ABI to determine occupied heap.

Verify actual flash/RAM placement, allocator
alignment and available heap, task stack high-water marks (acquisition, terminal,
MSP), logger behavior and service timing for the selected profile with the
complete parent firmware. Host and mock tests do not establish hardware
qualification. No profile is presently RF qualified.

## 7. Common reporting

The common implementation in `bgt60_sense_report.c/.h` provides the TXT
callback, independent TXT/BIN attempt gates and counters, and the optional
text logging client. The algorithm supplies formatting, typed native
results and the decision to use these helpers. SENSE produces no
algorithm results or reports: both report switches must be 0, and the
logger must be disabled. Unsupported reporting configurations in active
SENSE builds are rejected at compile time. Common diagnostics are
independent of these switches. See [Distance](distance.md) for an example
of a report-producing algorithm.

| Setting | Meaning |
| --- | --- |
| `BGT60_SENSE_REPORT_TEXT_FN` | Compile the common TXT callback path (0 by default, or 1). |
| `BGT60_SENSE_REPORT_TEXT_EVERY_MS` | TXT minimum attempt interval in ms (default 1000); 0 means every processed frame with a report. |
| `BGT60_SENSE_REPORT_BIN_FN` | Compile the selected algorithm's typed BIN callback path and common gate (0 by default, or 1). |
| `BGT60_SENSE_REPORT_BIN_EVERY_MS` | BIN minimum attempt interval in ms (default 0); 0 means every processed frame with a report. |
| `BGT60_SENSE_LOG` | Enable the built-in TXT client instead of an external TXT client (0 by default, or 1); requires TXT enabled. |

### 7.1 Callbacks and ownership

The public TXT setter is `bgt60_sense_set_report_text_fn()` in
`bgt60_sense.h` when TXT is enabled. The selected algorithm declares its
own typed BIN setter in its public header when BIN is enabled. Register
callbacks before calling `init_bgt60_sense()`; NULL clears registration.
Registration is not synchronized with running acquisition. There is only
one TXT callback; the internal logger and an external TXT client are
alternatives. BIN registration is independent.

Both callbacks run synchronously in the acquisition task while the radar
IRQ is masked. TRUE accepts a report; FALSE records a client rejection
without retry, sensor error or reset. Return promptly, using preallocated
client storage and nonblocking handoffs, not slow serial/SD I/O or runtime
allocation. There is no internal reporting queue. BGTT service includes
algorithm processing, callback execution and any preemption.

The algorithm owns the newline-terminated, NUL-terminated TXT line,
which fits `BGT60_SENSE_REPORT_TEXT_SIZE` (100 bytes including the NUL).
Formatting is skipped if the callback is not registered or not due.
The typed BIN result is also owned by the algorithm. Both callback arguments are
read-only views valid only until the respective callback returns. Copy any
required data before return; the native BIN layout is not a portable wire
format. The external client owns any subsequent worker, buffering and
serialization policy.

### 7.2 Report cadence and counters

The channels have independent rate gates. Zero milliseconds means every
processed frame with a result and a registered callback; a positive interval
is converted as `ceil(ms * configTICK_RATE_HZ / 1000) + 1` ticks, within
half the tick range. The first result after boot or any DIAG/ERROR gap is
immediately eligible regardless of the previous interval. Subsequent
attempts occur on the first eligible result, measured from the start tick
of the last attempt (including FALSE), not from IRQ time. Tick subtraction
handles wraparound for elapsed intervals shorter than one counter cycle;
no catch-up attempts or historical report queue exist. Actual cadence
depends on frame arrival, tick phase, callback execution and gaps.

`bgts` shows callback attempt and failure counts (`text`, `text_err`,
`bin`, `bin_err`) when either path is compiled. Counters are boot-local
uint32 values, incremented after callbacks return, not on skipped or
disabled reports. A gap resets attempt eligibility, not counters. See the
[Distance cadence example](distance.md#31-report-cadence) for illustration.

### 7.3 Optional text logging client

```c
#define BGT60_SENSE_LOG 1
#define BGT60_SENSE_LOG_TASK_PRIO (tskIDLE_PRIORITY + 2)
#define BGT60_SENSE_LOG_TASK_STACK_SIZE (configMINIMAL_STACK_SIZE + 50)
#define BGT60_SENSE_REPORT_TEXT_FN 1
#define BGT60_SENSE_REPORT_TEXT_EVERY_MS 1000U
```

For the built-in TXT client (with or without BIN reporting), use the
configuration above. Logging defaults to disabled. When enabled,
`init_bgt60_sense()` creates one system-lifetime `BGT60LOG` task before
starting acquisition and uses
`bgt60_sense_set_report_text_fn()` to register its internal client. Do not
register another text client: a non-NULL external callback at startup is
fatal (BAD_PARAMETER). Binary registration remains independent. SENSE
produces no results. FreeRTOS task notifications must be enabled and the
logger priority must be lower than acquisition. For the example priority
above, set `BGT60_SENSE_TASK_PRIO` to at least `tskIDLE_PRIORITY + 3` and
ensure both priorities are within the configured FreeRTOS range. Size the
logger stack for the actual parent logging service and RTOS port.

The callback copies the complete NUL-terminated line into one 100-byte
static buffer and signals the logger by direct-to-task notification.
The logger waits in `ulTaskNotifyTake()` and calls `msg(INF, "%s", line)`.
There is no FreeRTOS queue or extra allocation per event. The buffer remains
owned by the logger from reservation until `msg()` returns. If busy, or if
the line does not fit including NUL, the callback returns FALSE without
waiting or overwriting data. Existing `text_err` counts these rejections;
TRUE means the line was accepted into the slot, not delivered to terminal.
Logging uses the existing text interval and gap semantics. No independent
rate gate or reporter is introduced. Logging never accesses the radar.
Diagnostic BGTD/BGTP/BGTE/BGSP records remain independent; ordinary log lines can
interleave with terminal commands. The parent logging service must safely
accept concurrent callers and consume or copy string data before returning.

The shared reporting implementation adds only small static state for enabled
rate gates, counters and the TXT callback pointer. The logger adds a
100-byte static slot, its busy flag and task handle, plus the startup-created
FreeRTOS task (TCB and configured stack). No queue is allocated. The
algorithm owns its result storage, typed BIN callback pointer and any text
formatting buffer. See the selected algorithm document for those costs.
