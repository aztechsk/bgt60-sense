# DISTANCE: range peak candidates and client reporting

## 1. Scope

DISTANCE is a build-selected range candidate extraction algorithm on the
common acquisition state machine (STM). It consumes the contract-1 mean
power spectrum P produced by the shared Q31 DSP. It processes every accepted
frame, independently of client reporting. Moments are optional and are not
used by this algorithm.

The output is a ranked list of spectral maxima with interpolated nominal
range and adjacent-bin contrast. It is not a list of confirmed physical
objects. No automatic target presence decision, background subtraction,
tracking, calibrated range, SNR or confidence is provided. The client owns
any application-specific filtering, thresholds and target selection.

### 1.1 Architecture

![DISTANCE architecture: acquisition, peak extraction, public callbacks, optional logger and snapshot diagnostics](images/distance-architecture.svg)

The shared STM obtains ADC samples through the LL/HAL and passes each frame
through the Q31 DSP. DISTANCE uses the full mean-power spectrum and nominal
range geometry; it does not read the sensor or run another FFT. See
[Signal processing](signal-processing.md) for the numerical and range
contracts and [Firmware integration](integration.md) for platform requirements.

DISTANCE reports through the common rate gates and public TXT callback,
plus its own typed BIN callback. TXT may be consumed by an external client
or by the optional module logger, never both. See the
[common reporting contract](integration.md#7-common-reporting) for
callback context, client ownership and logging. Diagnostics preserve a
separate copy of the captured result.

### 1.2 Data units

| Quantity | Representation / units |
| --- | --- |
| `power` | Exact uint64 center-bin power in DSP contract 1; divide by 2^36 for ADC LSB squared. |
| `bin` | Integer FFT bin index. |
| `bin_offset` | Fractional displacement from the center, in bins. |
| `range_m` | Nominal interpolated range in meters. |
| `contrast` | Dimensionless adjacent-bin power drop. |

Power has no window-gain correction and is not dBm, calibrated RCS or
physical energy. Range follows the selected RF profile's nominal range grid.
Bin spacing is not a guarantee of absolute range accuracy or two-target
resolution.

The spectrum, interpolation and contrast figures below use synthetic power
values; the report examples are illustrative, not captured measurements.

## 2. Peak extraction

`bgt60_sense_find_peaks()` in `bgt60_sense_peaks.c/.h` scans the inclusive
ROI intersected with 2..N/2-2. Bin 0 (DC) and Nyquist are not interpolation
neighbors. A center is a candidate only if its original uint64 power is
strictly larger than both adjacent powers. A neighbor can lie outside the
ROI. Plateaus are not candidates. No other threshold is applied. Returned
interpolated ranges can lie up to half a bin beyond the included center
range; no clipping or change of ROI membership is performed.

![Illustrative spectrum with four ranked local maxima in the ROI](images/distance-peaks.svg)

For example, the synthetic spectrum above contains four strict local maxima.
The algorithm ranks them by power, even though a lower-power maximum may be
better separated from its neighbors. The ROI determines eligible center
bins, not a power threshold. All four candidates are retained by DISTANCE.

Candidates are sorted by descending exact integer power, then ascending
bin on ties. The function returns the total count and writes the strongest
`min(count, capacity)` candidates, with zero capacity permitting a count-only
query. DISTANCE allocates room for all possible strict maxima, at most
ceil(ROI bins/2); its binary report never truncates the result.

### 2.1 Fractional-bin range estimate

For center power p and positive neighbor powers l and r:

```
L = ln(p/l)
R = ln(p/r)
offset = (L-R)/(2*(L+R))
range_m = (bin + offset) * bin_len_m
contrast = (p-max(l,r))/p
```

![Three-point log-power parabola and its interpolated vertex](images/distance-interpolation.svg)

A positive offset moves the estimate toward the right-hand bin, and a
negative offset toward the left. With a symmetric peak the offset is zero.
For the illustrative strongest peak (l=70, p=100, r=85), the offset is
approximately +0.187 bin; with an example spacing of 3 cm/bin the nominal
range is 48.56 cm. This is a calculation example, not a calibration result.

`method=1` is log-power interpolation. When either neighbor is zero,
`method=2` uses `L=p-l`, `R=p-r` instead. Integer differences are formed
before float conversion. For near-equal positive powers `log1pf` avoids
subtraction cancellation. For larger differences `logf(side/p)` avoids
rounding the argument of `log1pf` to -1. The offset is within +/-0.5 bin.
The interpolation is a three-point approximation for isolated spectral
peaks; multipath, overlapping lobes, interference and RF scale errors can
dominate real distance error.

### 2.2 Local contrast

![Comparison of normalized adjacent-bin power and local contrast for three ranked candidates](images/distance-contrast.svg)

Contrast measures how far the stronger neighboring bin lies below the
center power. It is in [0,1]: 0 corresponds to a flat limit (a true tie is
not a strict maximum); 0.5 means the stronger neighbor has half of the
center power; 1 means both neighboring powers are zero. A valid strict
maximum can have a very small positive contrast, and the formatted result
can round to 0.000.

Contrast does not measure absolute signal strength, SNR, probability of
presence or physical target quality. It is not used to filter or rank
candidates. In particular, a high-power peak close to a bin boundary may
have very low contrast. A weaker narrow peak can have much higher contrast.
The client may use contrast together with power, range and other application
criteria; there is no universal contrast threshold.

## 3. Configuration and client API

Select DISTANCE and a valid generated profile in the parent `sysconf.h`.
Follow the complete [integration configuration](integration.md)
and disable the separate sensor test STMs. The following settings select
the algorithm and its two external report paths; the rest of the parent
configuration is unchanged:

```c
#define BGT60_SENSE_ALGO BGT60_SENSE_DISTANCE
#define BGT60_SENSE_REPORT_TEXT_FN 1
#define BGT60_SENSE_REPORT_TEXT_EVERY_MS 1000U
#define BGT60_SENSE_REPORT_BIN_FN 1
#define BGT60_SENSE_REPORT_BIN_EVERY_MS 0U
#define BGT60_SENSE_LOG 0
```

See [common reporting](integration.md#7-common-reporting) for the shared
settings, defaults and registration contract. `BGT60_SENSE_DIAG` also
compiles the DISTANCE `bgtp` command; `BGT60_SENSE_DSP_MOMENTS` is not
required for DISTANCE.

The common text setter is declared in `bgt60_sense.h`; the typed binary
setter and native result are declared in `bgt60_sense_distance.h`. For
example, with both external paths enabled and the logger disabled:

```c
#include "bgt60_sense_distance.h"

static boolean_t text_report(const char *line)
{
	/* Replace with a bounded nonblocking handoff to the client. */
	(void) line;
	return (TRUE);
}

static boolean_t binary_report(const struct bgt60_sense_distance_result *result)
{
	/* Inspect or copy bgt60_sense_distance_result_size(result) bytes. */
	(void) result;
	return (TRUE);
}

void start_radar(void)
{
	bgt60_sense_set_report_text_fn(text_report);
	bgt60_sense_distance_set_report_bin_fn(binary_report);
	init_bgt60_sense();
}
```

Every successful FIFO block is processed regardless of registration,
including the frame claimed for BGTD. Binary precedes text when both are
due. Both callbacks follow the synchronous, bounded execution contract in
[common reporting](integration.md#7-common-reporting).

### 3.1 Report cadence

![Independent binary and text reporting intervals and immediate eligibility after an acquisition gap](images/distance-report-cadence.svg)

The diagram illustrates the independent common rate gates. With a nominal
80 ms frame period and 500 Hz RTOS tick rate, the binary interval of 0
allows approximately 12.5 reports/s; the 1000 ms TXT interval yields a
report approximately every 13 frames (1.04 s). Each DISTANCE report
represents one current frame, not an average of the frames since the
previous report. See the [common cadence rules](integration.md#72-report-cadence-and-counters)
for tick conversion, gaps and attempt counters.

## 4. Result formats and ownership

### 4.1 TXT: human-readable report

The text report follows the [common TXT contract](integration.md#71-callbacks-and-ownership).
It carries the frame ID, total number of candidates and at most the three
strongest candidates, as
nominal cm / contrast rounded to two / three decimals. The no-candidate line contains
only the frame ID and count. `ovf` indicates a range outside the text
fixed-decimal representation; native binary range remains unchanged.
Example (illustrative):

```
BGT60 DIST f=101 n=4 cm/q=48.56/0.150,72.50/0.500,99.24/0.833
BGT60 DIST f=102 n=0
```

| Field | Meaning |
| --- | --- |
| `BGT60 DIST` | DISTANCE report identifier. |
| `f=101` | Boot-local accepted FIFO block counter (frame ID). |
| `n=4` | Total number of strict local maxima, including candidates not printed. |
| `cm/q=` | Comma-separated pairs of nominal range in cm and local contrast, in descending center-bin power order. |

The example corresponds to the synthetic spectrum in section 2. The fourth
candidate is not printed; it remains available to the BIN client and BGTP.
The report contains no absolute power field. Decimal display precision is
not physical measurement accuracy. `n=0` means no strict local maxima,
not a confirmed empty scene.

Formatting is skipped if the text callback is not registered or not due.
No floating-point printf or malloc is used for text generation.

### 4.2 BIN: typed native result

The binary result uses a flexible array of `struct bgt60_sense_peak`:
`frame_id`, `irq_tick`, `gap_id`, `num_peaks`, `peaks[]`. The first two
fields identify the accepted FIFO block and its IRQ callback tick, not an
on-chip sequence or ADC timestamp. `gap_id` is the preceding count of
DIAG/ERROR notifications, wrapping modulo 2^32; it starts at zero (normal
initial reset not counted). Empty results are valid and reported on schedule.
Every candidate contains exact center power, bin, offset, nominal range,
contrast and interpolation method.

The public declarations in `bgt60_sense_distance.h` and
`bgt60_sense_peaks.h` define the native layout:

```c
struct bgt60_sense_peak {
	uint64_t power;
	float bin_offset;
	float range_m;
	float contrast;
	uint16_t bin;
	uint8_t method;
};

struct bgt60_sense_distance_result {
	uint32_t frame_id;
	TickType_t irq_tick;
	uint32_t gap_id;
	uint16_t num_peaks;
	struct bgt60_sense_peak peaks[];
};
```

The array contains exactly `num_peaks` valid entries in ranked order. The
method field is `BGT60_SENSE_PEAK_LOG_POWER` (1) or
`BGT60_SENSE_PEAK_LINEAR_POWER` (2). The caller can detect acquisition gaps
by comparing consecutive `gap_id` values; skipped frame IDs at a positive
report interval are expected and do not imply sensor errors.

The client can calculate copy length with
`bgt60_sense_distance_result_size()` and copy into aligned, suitably sized
storage before returning. Do not retain either callback pointer; data are
reused. The native structure, including alignment/padding and TickType_t,
is not a portable wire format. Serialize explicitly if needed.

## 5. Memory and execution

DISTANCE uses one startup heap allocation for a complete result, sized
`sizeof(struct bgt60_sense_distance_result) + ceil(ROI bins/2) * sizeof(struct bgt60_sense_peak)`.
With diagnostics enabled, two more same-sized allocations store the latest
captured result and a terminal-command copy. There is no runtime allocation,
ADC/power copy or additional FFT. The text buffer is 100 static bytes
when compiled. The typed BIN callback pointer and result pointers are small
static state. See [common reporting](integration.md#7-common-reporting)
for shared reporting and optional logger resources. For an illustrative ROI
of 45 bins, with a native 16-byte result header and 24-byte peak structure,
the capacity is 23 peaks and one
result payload is 568 B. The total result payload with diagnostics
is 1704 B, excluding allocator metadata, alignment and parent command
registration. The actual native layout is determined by the compiler ABI.
Verify actual ABI, heap, stack, linked math library and service time on target. `logf` and `log1pf` must link in the target libm.

## 6. Snapshot peak diagnostics

With DISTANCE and `BGT60_SENSE_DIAG=1`, request `bgtd`, wait for `BGTD RESUME`,
then invoke `bgtp` before another `bgtd`. It prints the saved peak result
for that frame, or `BGTP EMPTY` before the first capture. See the common
[paired snapshot lifecycle](diagnostics.md#paired-algorithm-snapshots) for
publication, replacement, repeated dumps and error behavior.

The snapshot and command copies are synchronized by bounded critical-section
copies (only the valid result bytes); the serialized terminal command prints
outside the critical section with the configured diagnostic row delay. The
parent must provide serialized command execution and sufficient terminal
throughput. Records are separate from BGTD and do not change its checksum
or format:

```
BGTP BEGIN 1 frame_id gap_id irq_tick num_peaks
BGTP P rank bin method power_hex bin_offset range_m contrast
BGTP END frame_id
```

All metadata and rank fields are unsigned decimal; rank starts at zero.
Power is exactly 16 hexadecimal digits, and the three floating-point fields
use eight decimal places. A BEGIN/END pair with no P rows is valid for an
empty result. There is no separate BGTP checksum; validate against the
already checksummed BGTD power and geometry. The standalone command shows
locally captured data, not proof of successfully delivered callback reports.

## 7. Host analysis and protocol verification

```sh
./tools/bgt60-analyze terminal.log --peaks --out-dir /tmp/peaks
./tools/bgt60-analyze distance.log --check-peaks --out-dir /tmp/distance
```

`--peaks` works on any valid BGTD v2/v3 log, regardless of the selected sensing mode.
It computes independent Float64 interpolation using the exact captured
integer powers (not the host FFT). Both options generate `*_peaks.csv`
when an output directory is provided. `--check-peaks` additionally requires
at least one complete BGTP per BGTD capture. Match the most recent preceding
valid BGTD in log order, not a global frame-ID map. Use the paired command
sequence above and do not concatenate unrelated boot sessions with unpaired
records. Verify exact count, ordering, bin, method and center power; compare
offset and contrast to 2e-7 absolute tolerance and range to
2e-7 * max(1, reference_range_m) meters. The analyzer checks `gap_id` and
`irq_tick` only as unsigned decimal values in the uint32 range. BGTD has
no independent reference for those fields, so their semantic correctness
is not established by `--check-peaks`. Missing, malformed or mismatched
reports yield nonzero exit status. The analyzer also performs its standard
BGTD Float64 DSP consistency checks. This checks digital extraction from
measured powers, not the physical accuracy of radar range or target identity.
