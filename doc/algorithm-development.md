# Algorithm development

## 1. Purpose and architecture

`bgt60-sense` is a common embedded radar processing infrastructure and a
laboratory for developing application-specific algorithms. The module
provides the radar acquisition STM, RF configuration, Q31 range DSP,
recovery, diagnostic capture and optional callback delivery. A custom
algorithm implements the interpretation of the resulting data, including
any temporal state, feature extraction or application decision policy.
It can be developed on the host from captured data and deployed behind
exactly the same algorithm-facing interface on the MCU.

![Common acquisition and algorithm architecture](images/sense-architecture.svg)

| Common infrastructure | Algorithm responsibility |
| --- | --- |
| Exclusive sensor ownership, IRQ, FIFO and recovery | Interpret one accepted frame at a time; no sensor or IRQ access |
| RF profile, nominal geometry and ROI | Choose features consistent with the geometry and RF limits |
| ADC unpacking, Q31 FFT, mean power, optional complex moments | Further spatial or temporal processing and result validity |
| System-lifetime acquisition buffers | Allocate and own additional state at startup |
| Optional TXT/BIN gates, logger and report counters | Result format, typed BIN registration, text formatting and delivery |
| BGTD capture and gap notifications | Optional paired algorithm snapshot and independent verification |

Only one sensing algorithm is selected at build time. There is no runtime
plugin registry, dispatcher, algorithm switch or parallel algorithm task.
An algorithm can contain its own state machine for interpretation of the
data, but it does not implement a second radar acquisition STM.

Use [firmware integration](integration.md) for the parent platform,
configuration and startup contract. The three supplied algorithms are
reference implementations: [DISTANCE](distance.md) for stateless spectral
features, [ENERGY](energy.md) for temporal reference state and
[SPACE](space.md) for richer features, interval reduction and workspace
management. SENSE provides the no-op baseline for RF and DSP experiments.

## 2. Data available to an algorithm

The authoritative C interface is
[`src/bgt60_sense_algo.h`](../src/bgt60_sense_algo.h). Use the supplied
geometry rather than hardcoding the sample count, chirp count or range scale.

| Field | Meaning |
| --- | --- |
| `geometry->samples_per_chirp` | N, 256 or 512 unsigned ADC samples per chirp |
| `geometry->chirps_per_frame` | M, a positive power of two, N*M <= 4096 |
| `geometry->power_bins` | N/2, includes DC, excludes Nyquist |
| `geometry->first_roi_bin`, `last_roi_bin` | Inclusive non-DC ROI, at least three bins; J = last - first + 1 |
| `geometry->sample_rate_hz` | Nominal ADC sample rate |
| `geometry->radar_clk_hz` | Nominal radar reference clock in Hz |
| `geometry->chirp_ticks` | Minimum nominal chirp-start interval, including the frame boundary, in radar clock ticks |
| `geometry->frame_ticks` | Nominal frame repetition interval in radar clock ticks |
| `geometry->bin_len_m` | Nominal range-bin spacing in meters |
| `frame->adc` | N*M unsigned 12-bit samples; index j*N+i for chirp j and sample i |
| `frame->power` | N/2 uint64 values, DSP contract 1, in ADC LSB^2 * 2^36 |
| `frame->moments` | N/2 complex moment structures if enabled, otherwise NULL |

The power array is the noncoherently integrated mean power after per-chirp
mean removal, Hamming window and FFT/N. Each chirp's power is truncated
before accumulation. It is not magnitude, dBm, calibrated energy or a
per-chirp complex spectrum. The optional moments contain exact signed
complex sums `sum_re`, `sum_im` and independently floored `coherent_power`,
`variance`. Divide the sums by M*2^18 for the complex mean in ADC LSB and
powers by 2^36 for ADC LSB^2. Do not reconstruct variance as power minus
coherent power. For M=1, within-frame variance is zero.

The full arrays include bins outside the ROI. Use the actual ROI indices
when matching firmware and host results. Nominal range of bin k is
`k * geometry->bin_len_m`; no calibration or physical target detection
is implied. The host meter-based gate uses exact rational centers, while
firmware ROI uses float32 centers. See [signal processing](signal-processing.md)
for the complete numerical, range and memory contracts.

The common interface does not expose a matrix of per-chirp complex FFT
outputs or a Doppler/angle spectrum. Moments are summaries, not a way to
recover the discarded chirp sequence. Algorithms requiring further FFTs
or other signal products must explicitly implement and budget that work
(e.g. from the ADC view). New RF geometries or channels outside the shared
contract require corresponding changes to the common pipeline and model;
they are not supported just by adding an algorithm.

Frame metadata:

- `frame_id`: boot-local accepted FIFO block counter, modulo 2^32. It is not
  the sensor's hardware frame sequence or a loss counter.
- `irq_tick`: software tick at the accepted IRQ callback, wrapping at the
  configured RTOS tick width. It is not an ADC timestamp.
- `gap_id`: count of preceding DIAG/ERROR notifications, modulo 2^32.
  The initial startup hardware reset is not a gap.

Convert timing differences with the actual RTOS tick width and rate;
nominal frame timing is not proof of continuous hardware sampling.

## 3. Algorithm lifecycle

Implement all three hooks exactly once for the selected mode. Do not call
the hooks yourself from firmware startup, another task or an ISR.

### 3.1 Initialization

`bgt60_sense_algo_init(geometry)` runs once inside `init_bgt60_sense()`,
after the platform, DSP and ROI setup and before creation of the acquisition
task and optional logger task. The scheduler need not be running. Initialize
algorithm state, validate algorithm-specific configuration, allocate any
required persistent result/work/reference buffers and register optional
terminal commands here. Use the parent's fatal-error policy for invalid
initialization or failed allocation. The immutable geometry pointer can
be retained for system lifetime.

### 3.2 Frame processing

`bgt60_sense_algo_process(frame)` runs in the acquisition task, after a
successful FIFO read and common DSP and before IRQ rearm or a diagnostic
snapshot. The callback receives every accepted block once, including the
frame chosen for BGTD. Failed reads are not delivered. The descriptor and
its ADC, power and moments pointers are valid only until the hook returns.
Do not modify or retain them; copy any needed values to owned storage.

The hook must be bounded and nonblocking. Do not perform runtime allocation,
slow terminal/SD output, waits or sensor access. Hardware continues sampling
until it is stopped. Time spent in the hook and synchronous client callbacks
uses the same FIFO/service budget as the common processing.

### 3.3 Acquisition gaps

`bgt60_sense_algo_gap(reason)` runs in the acquisition task with IRQ masked:

| Reason | Notification point | Algorithm action |
| --- | --- | --- |
| `BGT60_SENSE_GAP_DIAG` | After successful snapshot stop and FIFO clear, following the processed frame | Handle deliberate loss of continuity; optionally publish that frame's historical result |
| `BGT60_SENSE_GAP_ERROR` | After sensor hardware reset during error recovery | Invalidate state that depends on uninterrupted sampling or the former sensor configuration |

A notification can occur before any processed frame or repeatedly without
an intervening frame. A failed snapshot stop or FIFO clear produces ERROR
instead of DIAG. A failed restart after DIAG produces a subsequent ERROR.
The hooks must tolerate all these cases without allocating or blocking.
Initialization is not repeated on recovery.

The algorithm determines which state can be retained. For example, ENERGY
and SPACE retain a completed frozen reference across DIAG but cancel
unfinished training; ERROR invalidates their live reference. This policy
is not automatically supplied to other algorithms. For a temporal estimator,
decide explicitly how gaps affect history, phase assumptions, training,
validity and the next output. Common reporting eligibility resets on both
kinds of gap without resetting report counters.

## 4. Adding a build-selected algorithm

The following procedure extends the supplied source tree. CUSTOM (ID 5)
is an illustrative new mode, **not an existing selector** in the module.
The code in Section 5 requires these integration changes; the unmodified
module rejects CUSTOM. Retain the supplied selectors OFF=0, SENSE=1,
DISTANCE=2, ENERGY=3 and SPACE=4.

### 4.1 Configuration and mode selection

Add `#define BGT60_SENSE_CUSTOM 5` to the parent selector definitions and
select `#define BGT60_SENSE_ALGO BGT60_SENSE_CUSTOM` instead of the previous
selection. Update every parent configuration using the extended selector
contract, including OFF and the existing modes, and the host test
`tools/tests/common/sysconf.h` if the new ID is made mandatory as below.
Do not define the new ID only in a single translation unit.

Edit [`src/bgt60_sense_config.h`](../src/bgt60_sense_config.h):

1. Extend the fixed-ID validation (`Invalid BGT60_SENSE algorithm identifiers`)
   by changing its last condition to the following two lines:

   ```c
   	BGT60_SENSE_SPACE != 4 || \
   	BGT60_SENSE_CUSTOM != 5
   ```
2. Add the CUSTOM alternative to the unsupported-selector rejection. Its
   final condition becomes the following (keep the preceding OFF, SENSE,
   DISTANCE and ENERGY tests):

   ```c
   	!(defined(BGT60_SENSE_SPACE) && BGT60_SENSE_ALGO == BGT60_SENSE_SPACE) && \
   	!(defined(BGT60_SENSE_CUSTOM) && BGT60_SENSE_ALGO == BGT60_SENSE_CUSTOM)
   #error "Unsupported BGT60_SENSE_ALGO: select OFF, SENSE, DISTANCE, ENERGY, SPACE or CUSTOM"
   ```

3. Include CUSTOM among the modes that set `BGT60_SENSE_COMMON` to 1.
   Extend the final two alternatives as follows:

   ```c
   	(defined(BGT60_SENSE_SPACE) && BGT60_SENSE_ALGO == BGT60_SENSE_SPACE) || \
   	(defined(BGT60_SENSE_CUSTOM) && BGT60_SENSE_ALGO == BGT60_SENSE_CUSTOM))
   #define BGT60_SENSE_COMMON 1
   ```

4. Add algorithm-specific compile-time checks within the common-mode guard,
   after the common defaults and report-switch checks. For the BIN-only
   example below, require BIN=1 and TXT=0:

   ```c
   #if BGT60_SENSE_ALGO == BGT60_SENSE_CUSTOM
   #if BGT60_SENSE_REPORT_BIN_FN != 1 || BGT60_SENSE_REPORT_TEXT_FN != 0
   #error "CUSTOM requires BIN reporting enabled and TXT reporting disabled"
   #endif
   #endif
   ```

Keep the existing sensor test-mode exclusion and common geometry checks.
If a different algorithm needs complex moments, require
`BGT60_SENSE_DSP_MOMENTS=1` in its mode-specific validation. Otherwise do
not require their additional memory and processing cost.

### 4.2 Source and build integration

- Add `src/bgt60_sense_custom.c` and, for the example's typed result and
  callback registration, `src/bgt60_sense_custom.h`. Guard the implementation
  with the common-mode and CUSTOM selection conditions as in Section 5.
  Do not alter the other implementations' lifecycle hooks.
- In `state_config()` in `src/bgt60_sense.c`, extend the existing startup
  mode-message selection with `#elif BGT60_SENSE_ALGO == BGT60_SENSE_CUSTOM`
  and `msg(INF, "BGT60UTR: Config done (CUSTOM_MODE)\n");` before its `#endif`.
- Add `src/bgt60_sense_custom.c` to `SRCS` in `Makefile`; add the source and
  header to the `src` folder in `bgt60-sense.hzp` for CrossWorks. Keep all
  existing source files. Preprocessor guards select the implementations,
  not exclusion of source files from different build descriptions.
- Extend the public configuration/startup/report documentation in
  `src/bgt60_sense.h` and the mode tables in README and integration docs
  for the new mode. Document the new API and any diagnostics and tests.

Reusable helper implementations can also have mode-specific guards.
`bgt60_sense_peaks.c` is built only for DISTANCE;
`bgt60_sense_power.c` and `bgt60_sense_reference.c` for ENERGY/SPACE;
`bgt60_sense_space_math.c` for SPACE. If a new mode calls one of these,
explicitly extend its build guard and satisfy its input, configuration
and lifecycle contracts. Do not link a second set of algorithm hooks or
assume that declaring a helper in a header makes it available.

### 4.3 Parent startup

Use the full parent configuration in
[firmware integration](integration.md#2-parent-firmware-configuration),
with the existing board, SPI, RTOS and timing services. For the illustrative
CUSTOM mode, replace/add the following settings (not a complete `sysconf.h`):

```c
#define BGT60_SENSE_CUSTOM 5
#define BGT60_SENSE_ALGO BGT60_SENSE_CUSTOM
#define BGT60_SENSE_DSP_MOMENTS 0
#define BGT60_SENSE_REPORT_TEXT_FN 0
#define BGT60_SENSE_REPORT_BIN_FN 1
#define BGT60_SENSE_REPORT_BIN_EVERY_MS 0U
#define BGT60_SENSE_LOG 0
#define BGT60_SENSE_DIAG 1
```

Keep the existing IDs and disable both sensor test modes. Choose a valid
profile and ROI independently of the algorithm; select stack and task
settings appropriate to the target. DIAG is optional, enabled here for
verification. The example uses only power, not moments. It can also run
with moments enabled for an experiment, without using that array.

Register the new algorithm's typed callback at startup, then call only
`init_bgt60_sense()` after board, HAL and system-service initialization.
Do not call any of the DISTANCE, ENERGY or SPACE compatibility wrappers
or a second LL client. Rebuild the parent and library with identical
configuration. Verify both GNU Make and CrossWorks builds as applicable,
including inactive and sensor-test configurations and the existing modes.

## 5. Minimal example: strongest ROI bin

This example calculates the maximum of the stored power array over the
inclusive ROI on every accepted frame. Ties select the lowest bin because
only a strict increase replaces the current maximum. All-zero input is
valid and selects the first bin. It is a simple feature, not a strict local
maximum, presence decision, calibrated range or a DISTANCE replacement.
It uses a short-lived native result on the acquisition task stack and has
no history, heap allocation, hardware access or additional task. All three
hooks are supplied even when initialization and gap processing are no-ops.

### 5.1 Public header: `src/bgt60_sense_custom.h`

```c
#ifndef BGT60_SENSE_CUSTOM_H
#define BGT60_SENSE_CUSTOM_H

#include <FreeRTOS.h>
#include <stdint.h>
#include "bgt60_sense.h"

/** @brief Strongest ROI bin of one accepted frame (native layout). */
struct bgt60_sense_custom_result {
	uint32_t frame_id; /**< Boot-local accepted block counter. */
	TickType_t irq_tick; /**< Accepted IRQ callback tick. */
	uint32_t gap_id; /**< Count of preceding gap notifications. */
	uint16_t bin; /**< Lowest bin index attaining the maximum ROI power. */
	uint64_t power; /**< DSP contract-1 power, ADC LSB^2 * 2^36. */
};

#if BGT60_SENSE_REPORT_BIN_FN == 1
/**
 * @brief Register or clear the native CUSTOM result callback.
 *
 * Called synchronously in the acquisition task at the configured BIN cadence.
 * TRUE accepts; FALSE counts a failed delivery without retry or reset.
 * NULL disables delivery. The immutable result is valid only until return;
 * copy it to retain it. Native layout is not a wire format.
 * @param report_fn Callback pointer or NULL.
 * @pre Register at startup before init_bgt60_sense(); not during acquisition.
 * @note Bounded, nonblocking execution only. Implemented in active CUSTOM builds.
 */
void bgt60_sense_custom_set_report_bin_fn(boolean_t (*report_fn)(const struct bgt60_sense_custom_result *));
#endif

#endif
```

### 5.2 Implementation: `src/bgt60_sense_custom.c`

```c
#include <FreeRTOS.h>
#include "bgt60_sense_config.h"

#if BGT60_SENSE_COMMON == 1 && defined(BGT60_SENSE_CUSTOM) && BGT60_SENSE_ALGO == BGT60_SENSE_CUSTOM

#include "bgt60_sense_algo.h"
#include "bgt60_sense_custom.h"
#include "bgt60_sense_report.h"

static boolean_t (*bin_fn)(const struct bgt60_sense_custom_result *);

/**
 * bgt60_sense_custom_set_report_bin_fn
 */
void bgt60_sense_custom_set_report_bin_fn(boolean_t (*report_fn)(const struct bgt60_sense_custom_result *))
{
	bin_fn = report_fn;
}

/**
 * bgt60_sense_algo_init
 */
void bgt60_sense_algo_init(const struct bgt60_sense_geometry *geometry)
{
	(void) geometry;
}

/**
 * bgt60_sense_algo_process
 */
void bgt60_sense_algo_process(const struct bgt60_sense_frame *frame)
{
	const struct bgt60_sense_geometry *g = frame->geometry;
	struct bgt60_sense_custom_result result = {
		.frame_id = frame->frame_id,
		.irq_tick = frame->irq_tick,
		.gap_id = frame->gap_id,
		.bin = g->first_roi_bin,
		.power = frame->power[g->first_roi_bin]
	};

	for (unsigned int k = g->first_roi_bin + 1U; k <= g->last_roi_bin; k++) {
		if (frame->power[k] > result.power) {
			result.bin = (uint16_t) k;
			result.power = frame->power[k];
		}
	}
	if (bin_fn != NULL && bgt60_sense_report_bin_due()) {
		bgt60_sense_report_bin_done(bin_fn(&result));
	}
}

/**
 * bgt60_sense_algo_gap
 */
void bgt60_sense_algo_gap(enum bgt60_sense_gap_reason reason)
{
	(void) reason;
}

#endif
```

The implementation relies on the common validation of the geometry and
read-only arrays. The mode-specific checks in Section 4.1 ensure the BIN
helpers and callback are compiled. No algorithm result is kept by the STM.
The BIN gate controls delivery, not acquisition or feature calculation.

### 5.3 Minimal parent client

The following fragment belongs in the parent firmware, not the sensing
library. The retained result is private to the callback for this example;
a reader in another task requires a synchronized copy or a nonblocking
handoff with an explicit ownership policy.

```c
#include "bgt60_sense_custom.h"

static struct bgt60_sense_custom_result last_result;

/**
 * receive_custom_result
 */
static boolean_t receive_custom_result(const struct bgt60_sense_custom_result *result)
{
	last_result = *result;
	return (TRUE);
}

/**
 * start_custom_radar
 */
void start_custom_radar(void)
{
	bgt60_sense_custom_set_report_bin_fn(receive_custom_result);
	init_bgt60_sense();
}
```

Declare `start_custom_radar()` in the appropriate parent header if it is
called from another translation unit. Call it once from parent startup after the required
platform setup. This example does not stream to the terminal or make a
detection decision. Integrate the result into the application's own
consumer. For a real client, use a bounded preallocated handoff and return
FALSE if the consumer cannot accept the result. Do not retain `result`.

## 6. State, memory and concurrency

The common STM and DSP already own the ADC, power and optional moment
buffers. Retain only the immutable geometry pointer, not a frame view or
one of its data pointers. If the algorithm needs history, allocate storage
at startup and copy only the required fields. Use `pvPortMalloc()` with
checked sizes and alignment or static storage, following the constrained
MCU allocation policy. For example, one ROI power copy costs 8*J bytes;
one full moment copy costs 32*(N/2) bytes. Multiply by the history length
and include working/result/diagnostic copies and allocator overhead.
Do not allocate or free storage per frame or gap.

Separate live algorithm state from data published to other tasks. An
asynchronous control request (e.g. reference capture) should be recorded
under appropriate synchronization, then consumed at a defined frame
boundary in the acquisition task. Use the reference mechanism in ENERGY
and SPACE as an example. Protect shared result publication and command
copies, not the entire expensive algorithm calculation. Keep critical
sections short and define whether a request supersedes an earlier request.
Do not require the acquisition task to wait for a consumer or a terminal
command.

State the numerical representation, units, rounding, saturation or overflow
bounds, validity conditions and gap policy of any new feature. Test worst
case inputs, not just plausible measurements. For the example the maximum
operation preserves the exact uint64 input; no summation or float conversion
is needed. A valid zero power is not an error. Add explicit result validity
fields when a different algorithm needs them.

## 7. Reporting

The sample implements only BIN. A more complex algorithm can support TXT,
BIN, both or neither, as permitted by its mode-specific configuration.
Use [`src/bgt60_sense_report.h`](../src/bgt60_sense_report.h) rather than
introducing a new common rate gate or logger.

- BIN: declare a typed result and a startup setter in the algorithm's
  public header. If registered, call `bgt60_sense_report_bin_due()` and,
  on true, call the client and `bgt60_sense_report_bin_done()` exactly once.
  Do not start an attempt without a client. Native layout is not a wire
  format; copy/serialize explicitly for external transport.
- TXT: test `bgt60_sense_report_text_due()` before formatting. Use a bounded
  buffer of `BGT60_SENSE_REPORT_TEXT_SIZE` (100 bytes including newline and
  NUL); call `bgt60_sense_report_text()` once after a successful due check.
  Follow the bounded formatting patterns in DISTANCE, ENERGY and SPACE.
  If both are due, deliver BIN before TXT.
- The common cadence measures the start of the last attempt, including
  rejection. Zero interval means every eligible result. A positive interval
  uses the shared minimum-delay tick conversion. The first result after
  boot or a gap is immediately eligible. The STM resets eligibility on
  gaps; do not reset the shared gates yourself in the algorithm hook.
- TRUE means accepted, FALSE means rejected; no retry or acquisition reset.
  Both callbacks execute synchronously with IRQ masked. Register or clear
  at startup only, before `init_bgt60_sense()`; copy immutable results to
  retain them. The built-in logger reserves the TXT slot when enabled and
  uses one 100-byte static buffer and a lower-priority startup task.

See [common reporting](integration.md#7-common-reporting) for exact cadence,
counter, logger, stack and ownership contracts. BGTT service includes due
callback execution and preemption, not merely the algorithm calculation.

## 8. Diagnostics

With DIAG enabled, the existing `bgtd` capture already provides the ADC and
complete stored power array for the accepted frame; MOMENTS=1 adds the
complex moments in BGTD v3. This works independently of the algorithm's
callback support. Use `bgts` for error and report counts and `bgtt` for
normal-frame timing. BGTD intentionally interrupts acquisition; wait for
`BGTD RESUME` and verify continuing accepted frames.

The sample adds no diagnostic command. Its maximum can be verified from a
validated BGTD power array and the captured ROI. To compare the exact
firmware result for the captured frame, retain the result with matching
frame metadata, independently of whether a client callback was due or
accepted. For a custom terminal protocol, follow the paired diagnostic
pattern in DISTANCE, ENERGY and SPACE:

1. Save a live result on every processed frame, independently of reporting.
2. In the DIAG gap hook, publish the result belonging to the frame just
   processed before resetting temporal state. A failed stop or FIFO reset
   does not publish a new DIAG result. Preserve the historical snapshot
   across an ERROR if that is the declared diagnostic policy.
3. Register a command at startup, use a protected snapshot and a separate
   command copy when needed, then print from the terminal task outside the
   critical section. Include the frame identity, relevant geometry, result
   validity and any reference data used by the calculation. Define the
   format/version, ordering, numeric encoding and integrity requirements.
4. Extend the host parser and independent validator to associate the new
   diagnostic with the corresponding BGTD frame and check its result.
   The existing `--check-peaks`, `--check-energy` and `--check-space` options
   validate only the respective supplied protocols; no generic CUSTOM
   validator exists.

Do not put slow diagnostic formatting into the process or gap hook. Do
not use a later live result as the result of a historical BGTD capture.
See [diagnostics](diagnostics.md) for common capture and integrity semantics.

## 9. Development and verification workflow

1. Establish a controlled RF and geometry baseline in SENSE or the new
   algorithm mode. Select a generated profile, document the board/clock,
   test scene, ROI, build configuration and repository digest (`./sharepo`).
   Use [RF characterization](rf-characterization.md) for profile experiments
   and RF prerequisites. No profile is supplied as RF qualified.
2. Enable DIAG and, if required, MOMENTS. Capture representative ADC/power
   data with `bgtd`; save the complete terminal log including restart
   evidence. Capture empty scenes and relevant stimuli; repeat under
   controlled conditions. BGTD is a one-shot interruption, not a continuous
   time-series recorder. For temporal algorithms obtain suitable continuous
   data by a separate bounded application capture/handoff, with explicit gap
   metadata and known losses; do not treat independent BGTD captures as a
   gap-free sequence.
3. Validate and export captured data on the host before experimenting:

   ```sh
   ./tools/bgt60-analyze terminal.log --out-dir /tmp/custom-capture --characterize
   ```

   The analyzer checks BGTD integrity and numerical agreement with the
   independent Float64 FFT reference. Exports include `*_adc.csv`,
   `*_power.csv`, `*_meta.json` and, for v3, `*_moments.csv`. Use exact stored
   integers when the algorithm consumes those fields. Preserve unsigned
   64-bit values and signed sums without conversion through binary64.
   Match the captured ROI indices rather than rounding meter bounds again.
4. Specify the feature mathematics, units, quantization and state policy.
   Develop an independent host reference and a native C test driver for the
   new kernel; compare exact integers exactly and define justified tolerances
   for floats. Use synthetic edge cases and captured inputs. For the example,
   test ROI endpoints, ties, zeros, nonzero values outside the ROI and large
   unsigned powers. For stateful algorithms also test first frame, reset,
   repeated gaps, interrupted training and reference validity.
5. Integrate the algorithm using Sections 4-5. Extend the host regression
   runner or add an explicit new test suite as appropriate. The supplied
   suites in `tools/tests/` are patterns for testing production kernels
   against independent references; they do not automatically test CUSTOM.
   Keep the existing RF and numerical checks passing:

   ```sh
   ./tools/bgt60-model --self-test
   ./tools/bgt60-config --self-test
   ./tools/bgt60-config --check-generated
   ./tools/bgt60-test --cmsis-dsp /path/to/cmsis-dsp --cc clang
   ```

6. Build and link the actual parent target, confirm the selected startup
   mode and compare the firmware result against the independent reference
   for matching inputs. Check report acceptance/rejection, cadence, gap
   handling and continuing acquisition after diagnostics. Record the
   software identity, configuration, commands and results. Keep experimental
   logs and temporary build outputs outside the library source tree.

See [host tools](host-tools.md) for command options, validation limits and
test dependencies. Host agreement verifies the specified numerical
contract, not the analog RF performance or the application's detection
quality.

## 10. Target acceptance

Check the new algorithm within the actual parent firmware, RF profile and
system load. A native test or a successful target link is not a substitute
for hardware verification.

| Area | Acceptance evidence |
| --- | --- |
| Build selection | Correct mode log, exactly one linked hook set, OFF/test-mode exclusion, both build descriptions consistent |
| Memory | Link map, startup heap including overhead, algorithm history/workspace/result buffers, diagnostic copies and task stack high-water marks |
| Timing | BGTT normal-frame service distribution with representative/worst supported inputs and due callbacks; compare with nominal frame interval and FIFO/service requirements |
| Continuity | No unexpected error-counter increases, correct handling of DIAG and ERROR, expected result validity after restart |
| Reporting | Correct channel configuration, cadence and bounded callback behavior; rejection counters match the client contract |
| Numerics | Independent verification of exact/approximate results, ROI boundaries, reference/state transitions and valid zero values |
| Application/RF | Controlled target and scene experiments; separately established RF and application acceptance limits |

Nominal frame interval in seconds is `(double) geometry->frame_ticks / geometry->radar_clk_hz`.
Use the selected manifest and actual board timing, not an assumed frame
rate. BGTT DSP excludes algorithm work, while service includes the hook,
callbacks, FIFO and IRQ/task timing. BGTT is elapsed RTOS ticks for
completed non-snapshot frames, with quantization and preemption; it is
not a cycle-accurate benchmark or proof of WCET. Maintain service margin
for the target's worst operating conditions and verify the actual error
and recovery behavior. Do not infer the available budget from the FIFO
interrupt timeout (which is a wait timeout).

See [resource lifetime and target acceptance](integration.md#6-resource-lifetime-and-target-acceptance)
and [RF configuration model](rf-configuration-model.md) for the common
memory, timing and FIFO constraints. A new algorithm is ready for its
application only after its own numerical, integration and RF/application
acceptance criteria are met.
