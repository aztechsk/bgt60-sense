# Space: radial distribution of scene features

SPACE describes the distribution of power and reference-relative change over
nominal range bins. It shares the Q31 acquisition, complex moments and frozen
reference with [Energy](energy.md), but adds contiguous distance zones and
shape metrics over the whole ROI. A one-TX/one-RX range spectrum is not an
angular image, an occupancy grid or a measurement of object dimensions. No
classification, target tracking, automatic learning or RF calibration is
performed. The common STM owns acquisition; one build-selected algorithm owns
its results.

SPACE uses the four [ENERGY powers](energy.md) for the entire ROI and for
each contiguous zone. Whole-ROI shape metrics describe where power is
concentrated without imposing a detection threshold. A narrow spectrum can
have a small effective bin count even when the integrated power is large.
A broad or multimodal spectrum can have a centroid between peaks.

![SPACE: illustrative zone boundaries, spectral centroid and percentile bins](images/space-shape.svg)

RAW describes the observed scene; RESIDUAL describes power remaining
relative to a valid reference. The latter is not a background-subtracted
power spectrum: it includes complex mean change and within-frame variance.
The two shapes are calculated independently over their respective
spectra, not by averaging the zone results.

## 1. Configuration and zone geometry

Select `BGT60_SENSE_SPACE` and `BGT60_SENSE_DSP_MOMENTS=1` in the parent
`sysconf.h`. RF profile and ROI selection follow the common
[integration contract](integration.md). Set the zone count to 1..8; the
optional default is three. For example:

```c
#define BGT60_SENSE_SPACE_ZONES 3U
#define BGT60_SENSE_SPACE_ZONE_CUTS_M {0.60F, 1.00F}
```

The cuts initializer contains exactly Z-1 internal boundaries in meters.
For each boundary, the first bin whose nominal float32 center `k*bin_len_m`
is greater than or equal to the cut belongs to the next zone. Cuts must be
finite, strictly increasing and greater than the first ROI bin center and
no greater than the last center. Every zone must contain at least one bin;
otherwise initialization is fatal (`BAD_PARAMETER`). This includes cuts
that differ but map to the same bin boundary. There is no silent clamping.
With no cuts macro, divide J ROI bins into Z zones of `J/Z` bins, assigning
one extra bin to each of the first `J%Z` zones. For one zone omit the cuts
macro. The zones cover the inclusive ROI without gaps or overlap. Their
boundaries and number are immutable after startup.

Example with `lab-b-hpf40-tx31` and nominal ROI 0.30..1.70 m: bins 10..54,
two cuts as above give Z0=10..19, Z1=20..32, Z2=33..54 (two internal
boundaries). With no cuts macro, the same ROI gives 10..24, 25..39, 40..54.
Zones need not have equal bin counts or equal physical extent. Integrated
powers are not normalized by zone width or distance.

## 2. Numerical contract

SPACE uses DSP contract 1 with moments. Let M be the chirps per frame, L the
number of reference training frames, P1[k] the DSP mean power and D_dsp[k]
the DSP complex variance (denoted D in the DSP contract). Both are in
ADC LSB^2 * 2^36. Let S[k] be the signed complex sum of FFT coefficients
across M chirps and T[k] the signed sum of S[k] over L reference frames.
For any inclusive zone or the whole ROI I, use the ENERGY definitions:

```
P = floor(sum_I P1[k] / 2^26)
D = floor(sum_I D_dsp[k] / 2^26)
Q = floor(sum_I |L*S[k]-T[k]|^2 / (M^2*L^2*2^26))
R = D + Q
```

All output powers use ADC LSB^2 * 1024. The global powers are exactly the
ENERGY result for the same frame and reference, not the sum of quantized
zone outputs. For Z zones each global P/D/Q exceeds or equals the sum of
its zonal counterparts by at most Z-1 output units; the corresponding R
bound is 2*(Z-1). Q/R are invalid and zero when L=0. A valid zero is distinct
from an invalid value.

The two whole-ROI shapes use the power spectra before final ENERGY
quantization. The squared complex change is rational (not floored) and
expressed in the common raw power units:

```
X_P[k] = P1[k]
X_R[k] = D_dsp[k] + |L*S[k]-T[k]|^2/(M^2*L^2)   (L > 0)
centroid_bin   = sum(k*X[k]) / sum(X[k])
effective_bins = sum(X[k])^2 / sum(X[k]^2)
bin10 = first k with 10*sum_{i<=k}(X[i]) >= sum(X[i])
bin90 = first k with 10*sum_{i<=k}(X[i]) >= 9*sum(X[i])
```

Sums are over the ROI, including the percentile bin. A nonzero spectrum
has a centroid within the ROI, an effective bin count in [1,J] and
`first <= bin10 <= bin90 <= last`. A single populated bin has an effective
count of one; a uniform spectrum has J. Multiply centroid by `bin_len_m`
for the nominal range of the centroid; `(bin90-bin10)*bin_len_m` gives the
separation of the two percentile bin centers. Discrete bin centers do not
necessarily bound exactly 80% of the power. The shape is not the physical
size or position of an object. Multipath, background and interference can
change it. A zero spectrum has no defined shape; the corresponding validity
flag is clear and all shape fields are zero. Residual shape also requires
L>0. Because shape uses unquantized values, a shape may be valid even when
the quantized integrated power is zero.

P/D/Q/R and percentile bins are exact. Centroid and effective count use
binary32 arithmetic with compensated summation and roundoff clamped to
their mathematical bounds.
The host Float64 shape comparison uses an absolute tolerance of 0.001 bins
for each fractional field; flag and percentile indices must match exactly.

### 2.1 Arithmetic bounds

The shared Q kernel returns a whole part and exact remainder in output
units, denominator `2^(2*h)` with `h=13+log2(M)+log2(L)<=21`. For SPACE,
left-shift these fractions (and P/D remainders with denominator `2^26`)
to the common denominator `2^42`. Accumulate whole and fractional parts
separately. The combined residual fractional accumulator is below `2^51`
for J<=255; even multiplication by ten for exact percentile comparisons
fits uint64_t. Whole sums are below `2^48` (see [Energy](energy.md#11-bounds)).
Only carry fractions when reducing an interval or comparing cumulative
weights. Per-bin Q is computed once; the residual pair is retained in the
workspace for the percentile pass. Shape accumulation converts the pairs
to float32 in output units. Kahan summation maintains a separate rounding
correction for each of the three sums (weight, weighted bin and squared
weight) for each spectrum. Compiler options that permit floating-point
reassociation, including fast math, must not be used for this kernel.
The smallest nonzero weight is at least
`2^-42`; the total is below `2^48`. The positive weights and their squares
remain within the normal float32 range. No int128, second FFT or float64
calculation is needed in the frame kernel.

## 3. Client interface and reports

Use `init_bgt60_sense()` or the compatibility alias `init_bgt60_sense_space()`
(never both). The public interface is `src/bgt60_sense_space.h`.
`bgt60_sense_space_capture_reference(L)` and
`bgt60_sense_space_clear_reference()` have the exact ENERGY request and gap
semantics (see [Energy](energy.md#2-reference-lifecycle)). The reference is
one ROI-sized frozen complex array, not a separate reference per zone.
No capture on boot. A completed reference applies on the frame after
training; DIAG cancels incomplete training but keeps completed reference,
ERROR invalidates it. The caller chooses the reference scene. No RF phase
continuity is guaranteed across gaps.

With `BGT60_SENSE_REPORT_BIN_FN=1`, register the typed callback at startup
via `bgt60_sense_space_set_report_bin_fn()`. The immutable native result
contains frame/tick/gap/reference metadata, zone count and flags, nominal
bin length, global powers, RAW and RESIDUAL shapes and a flexible array of
zones in ascending bin order. `BGT60_SENSE_SPACE_RAW_SHAPE_VALID` (bit 0)
and `BGT60_SENSE_SPACE_RESIDUAL_SHAPE_VALID` (bit 1) indicate defined shapes.
The reference-validity field is `reference_frames`, not the shape flag.
A callback can copy the native result using `bgt60_sense_space_result_size()`
into suitably aligned client storage. See [common reporting](integration.md#7-common-reporting)
for rate gates, callback context and ownership. No native padding or
endianness is specified as a wire format.

Example with `BGT60_SENSE_REPORT_BIN_FN=1`: retain a bounded selection of
native fields in client-owned storage and iterate over the valid zones.
The flag bits, not a nonzero centroid, determine whether shape values
are defined.

```c
#include "bgt60_sense_space.h"

static struct {
	uint32_t frame_id;
	uint32_t reference_frame_id;
	uint16_t reference_frames;
	uint16_t learning_frames;
	uint16_t num_zones;
	uint16_t flags;
	float bin_len_m;
	float raw_centroid_m;
	float residual_centroid_m;
	struct bgt60_sense_space_power power;
	struct bgt60_sense_space_zone zones[BGT60_SENSE_SPACE_MAX_ZONES];
} latest_space;

static boolean_t space_report(const struct bgt60_sense_space_result *r)
{
	if (r->num_zones > BGT60_SENSE_SPACE_MAX_ZONES) {
		return (FALSE);
	}
	latest_space.frame_id = r->frame_id;
	latest_space.reference_frame_id = r->reference_frame_id;
	latest_space.reference_frames = r->reference_frames;
	latest_space.learning_frames = r->learning_frames;
	latest_space.num_zones = r->num_zones;
	latest_space.flags = r->flags;
	latest_space.bin_len_m = r->bin_len_m;
	latest_space.power = r->power;
	latest_space.raw_centroid_m = 0.0F;
	latest_space.residual_centroid_m = 0.0F;
	if (r->flags & BGT60_SENSE_SPACE_RAW_SHAPE_VALID) {
		latest_space.raw_centroid_m = r->raw_shape.centroid_bin * r->bin_len_m;
	}
	if (r->reference_frames != 0 && (r->flags & BGT60_SENSE_SPACE_RESIDUAL_SHAPE_VALID)) {
		latest_space.residual_centroid_m = r->residual_shape.centroid_bin * r->bin_len_m;
	}
	for (unsigned int z = 0; z < r->num_zones; z++) {
		latest_space.zones[z] = r->zones[z];
	}
	return (TRUE);
}

void start_space(void)
{
	bgt60_sense_space_set_report_bin_fn(space_report);
	init_bgt60_sense();
}

boolean_t capture_space_reference(void)
{
	return (bgt60_sense_space_capture_reference(8U));
}
```

Call `start_space()` once at startup and `capture_space_reference()`
separately from task context with the scheduler running after initialization.
The capture return value acknowledges queuing only. A later report with
`reference_frames != 0` uses a completed reference. Use the reference
metadata and the caller's request sequencing to distinguish it from a
previous capture. Global and zonal Q/R are meaningful only when the
reference is valid, including numerical zero. Only the first `num_zones`
entries in the client copy are meaningful. Centroids are nominal ranges;
validity must still be checked using the copied flags and reference count.

The example copies fields before return, not the flexible-array pointer.
For a full native copy, use `bgt60_sense_space_result_size()` and suitably
aligned, sufficiently large preallocated storage. The example's static
storage is acquisition-callback-owned; synchronize any reader in another
task through a bounded nonblocking handoff. No runtime allocation or
slow I/O belongs in the callback.

TXT uses the common 100-byte buffer including newline and NUL, for example:

```
BGT60 SP f=100 P/R=80515/- z=830/108/60
BGT60 SP f=101 P/R=80515/- z=830/108/60 learn=1
BGT60 SP f=109 P/R=80515/2306 z=666/115/217
```

These are illustrative. P/R are global integer output units. `-` in the R
field means no reference. `z` contains ascending zone shares in per mille
(0..1000), `floor(1000*zone_value/sum(zone_values))`, using the separately
quantized R of each zone when reference valid, otherwise its P. The sum
of shares may be less than 1000 due to truncation. If the denominator is
zero, `z=-`. `learn=N` occurs only in a training result. Reporting cadence
may skip intermediate training frames. Complete absolute zone powers and
shape data are in BIN and BGSP, not in this compact TXT view.

## 4. Diagnostic commands

When `BGT60_SENSE_DIAG=1`, the additional commands are:

| Command | Behavior |
| --- | --- |
| `bgtspr` | Queue eight-frame reference capture; `BGSP CAPTURE 8 QUEUED`. |
| `bgtspc` | Queue reference invalidation; `BGSP CLEAR QUEUED`. |
| `bgtsp` | Dump result and exact reference used by the last BGTD snapshot, or `BGSP EMPTY`. |

Use a stable known scene for `bgtspr`. The QUEUED message confirms only
request acceptance. As in [ENERGY](energy.md#4-diagnostic-commands), eight
accepted training frames have `reference_frames=0`; the ninth is the first
result using the new reference. Confirm it through BIN or BGSP metadata,
not elapsed time or a cached earlier result. TXT does not expose the
reference count or last training frame ID. A premature `bgtd` can cancel
unfinished training.

For paired validation, request `bgtd`, wait for `BGTD RESUME`, then use
`bgtsp` before another `bgtd`. Check L and ref_frame in BGSP. If the
snapshot has `learning_frames=8` and L=0, training completed on that
frame; the next accepted frame can use the reference. If DIAG canceled
unfinished training or ERROR invalidated the reference, queue capture
again. The saved result and reference are independent of callback delivery and live reference
state. See [paired snapshots](diagnostics.md#paired-algorithm-snapshots) for
publication, replacement, repeated dumps and error behavior.

BGSP v1 has the following ordered records (all on individual lines):

```
BGSP BEGIN 1 frame gap tick first_bin last_bin M L ref_frame learning_frames zones flags bin_len_bits
BGSP E raw variance change residual
BGSP S P centroid_bits effective_bits bin10 bin90
BGSP S R centroid_bits effective_bits bin10 bin90
BGSP Z zone first_bin last_bin raw variance change residual
...
BGSP B bin sum_re sum_im
...
BGSP END frame
```

Header, indices, counts and flags are unsigned decimal except `bin_len_bits`,
which is eight hex digits. The other float fields are also exactly eight
hex digits, IEEE 754 binary32 bit patterns in most significant digit first
order. Invalid shapes have all zero fields. Powers are exactly 16 hex
unsigned digits; B components are exactly 16 hex signed two's-complement
64-bit digits. Z rows cover all zones in ascending order, starting at
zero; B rows cover the inclusive ROI in ascending order only when L>0.
When L=0 ref_frame and all Q/R fields are zero and there are no B rows.
All rows fit the common terminal row budget. BGSP pairs with BGTD v3
and has no separate checksum.

`bgt60-analyze LOG --check-space` requires every BGTD capture in the
input log to be v3 and to have a complete matching BGSP v1 report after it.
Mixed v2/v3 logs are accepted by standard BGTD analysis but not by this
additional check. The check validates metadata, contiguous zone coverage,
exact powers from integer P/M/B arrays, flags and percentiles, and shape
values against independent Float64 calculations. It validates the declared
zone count and intervals, not their agreement with the parent firmware's
`BGT60_SENSE_SPACE_ZONES` or `BGT60_SENSE_SPACE_ZONE_CUTS_M`; these settings
are not recorded in BGTD. It cannot verify reference training history,
gap/tick independently or RF calibration. Default BGTD validation still
checks raw ADC, power and moments.

## 5. Memory and execution

For J inclusive ROI bins and Z zones, expected native sizes on a 32-bit
ARM ABI with 32-bit RTOS ticks, binary32 float and 8-byte uint64 alignment:

- reference: `16*J` bytes, plus two copies with DIAG;
- result: `88+40*Z` bytes, plus two copies with DIAG;
- work: `144+16*J` bytes, including residual weights and accumulators.

For J=45 and Z=3 this gives 720 B reference, 208 B result and 864 B work,
1792 B payload without DIAG or 3648 B with DIAG. These exclude allocator
rounding, common ADC/DSP/MOMENTS, command registration, task and static
state. TXT uses a static 100 B buffer. All buffers are allocated once at
startup. SPACE uses the common tasks and requires no additional task or
queue and no allocation/free in normal runtime or recovery.
Computational complexity is O(J+Z), with one traversal for powers and shape
accumulation and cumulative traversals for percentiles. Actual execution
budget, allocation alignment, heap, stack and FIFO margin must be verified
in the full target firmware. Native tests verify numerical behavior, not
hard real-time service or physical object detection.
