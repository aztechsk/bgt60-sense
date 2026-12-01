# Energy: integrated scene features

ENERGY is a descriptive sensing algorithm over the shared acquisition STM
and Q31 DSP. It integrates the inclusive nominal range ROI without searching
for peaks or deciding whether a physical target is present. It distinguishes
within-frame complex variability from changes relative to a frozen observed
scene. A reference is not necessarily an empty scene. See the
[integration guide](integration.md) for shared startup, reporting and recovery.

The four result fields answer different questions:

| Symbol | Native field | Meaning | Reference required |
| --- | --- | --- | --- |
| P | `raw` | Integrated mean power of the observed scene | No |
| D | `variance` | Integrated within-frame complex deviation | No |
| Q | `change` | Integrated squared difference of the complex mean from the reference | Yes |
| R | `residual` | Sum of separately quantized D and Q | Yes |

![ENERGY: common spectrum, complex moments and frozen reference](images/energy-features.svg)

A strong stationary reflector can have high P with little D. If it is part
of the reference, Q may be small; if the scene changes, Q can increase
without large D. A change can also be caused by an obscured reflector,
phase shift or multipath. R quantifies the residual, not a physical object
or a detection decision.

## 1. Numerical contract

ENERGY requires `BGT60_SENSE_DSP_MOMENTS=1`. For M chirps per frame, let
`S[k]` be the exact signed complex sum of the Q31 FFT outputs,
`C[k]=S[k]/M` their rational mean, `P1[k]` the common contract-1 mean
power and `D_dsp[k]` the common independently floored complex variance (the DSP field `variance`,
denoted D in the DSP contract). Both are in ADC LSB^2 * 2^36.
Unsubscripted P, D, Q and R denote the integrated output fields above. See
[signal processing](signal-processing.md#21-optional-complex-moments).

An explicit capture of L accepted frames accumulates `T[k]=sum_l S_l[k]`
for the ROI only. The frozen complex reference is `B[k]=T[k]/(M*L)`. The array
contains two signed 64-bit sums per bin; no mean is rounded before
subtraction, and no second FFT is needed.

The native unsigned 64-bit output fields are defined as follows:

```
raw      = floor(sum_ROI P1[k] / 2^26)
variance = floor(sum_ROI D_dsp[k] / 2^26)
change   = floor(sum_ROI |L*S[k]-T[k]|^2 / (M^2*L^2*2^26))
residual = variance + change
```

All use ADC LSB^2 * 1024. Divide by 1024 for integrated ADC LSB^2.
The reduction rounds down after summing the ROI, not separately per bin.
Residual sums the separately rounded variance and change; it need not
match a single rounding of their exact sum. P1 retains its per-chirp
truncation and D_dsp its per-bin truncation. The input is DSP contract 1
with moments (BGTD v3). There is no conversion to calibrated RF
power, energy in joules, RCS, distance-weighted or window-corrected units.

In exact arithmetic the mean residual per bin is
`mean_j |z_j[k]-B[k]|^2 = D_exact[k] + |C[k]-B[k]|^2`, where
`z_j[k]` is the integer complex FFT output of chirp j and `D_exact[k]`
is the variance before DSP truncation. Subtracting background power instead
would lose the complex cross term; an added object can reduce raw power.
The within-frame variance D is not a Doppler FFT, velocity estimate or
exclusive motion detector. It is zero for one chirp or identical chirps. A stable object can produce
nonzero change with low variance, and drift, sensor displacement, phase
changes, occlusion and multipath also affect change. Quantization can
produce a zero even for nonzero underlying power. A reference is specific
to the active geometry and RF configuration, and cross-profile comparisons
require care.

### 1.1 Bounds

With N=256/512, power-of-two M<=16, L=1/2/4/8/16 and at most 255 ROI bins,
each component of T[k] is bounded in magnitude by M*L*2^31 <= 2^39. Each
component of L*S[k]-T[k] has magnitude < M*L*2^32 <= 2^40. Directly squaring these
components or summing full unscaled powers across the ROI can overflow
64 bits. The implementation uses quotient/remainder splitting with
`h=13+log2(M)+log2(L)` and `a=abs(L*S[k]-T[k])=q*2^h+r`
for each real or imaginary component. For the two axes,
`cross=2^(h+1)*(q_re*r_re+q_im*r_im)+r_re^2+r_im^2`. The sum of squares
scaled by `2^(2*h)` is `q_re^2+q_im^2+cross/2^(2*h)`. Here h<=21,
q<2^19, r<2^21, cross<2^63. Accumulate whole and fractional parts
separately across the ROI, then discard the combined fractional remainder.
P and D use the same whole/fractional reduction with shift 26.
Fractional sums are <2^34 (P,D) and <2^50 (change); final raw/variance
are <2^45, change <2^47 and residual <2^48. No saturation or int128 is
needed. These bounds cover full signed int32 FFT components, not just
nominal ADC scenes.

## 2. Reference lifecycle

- Boot: no valid reference; raw and variance are still computed for every frame.
- `bgt60_sense_energy_capture_reference(L)`: L is 1, 2, 4, 8 or 16. The
  request is asynchronous and nonblocking. A valid request returns TRUE;
  an invalid L returns FALSE without changing the mailbox, reference or
  training state. The acquisition task consumes a pending request at the
  next accepted frame boundary,
  invalidates the old reference and collects L frames. The last training
  frame is still a training result. The following frame is the first
  independent result evaluated using the frozen reference.
- `bgt60_sense_energy_clear_reference()`: cancels learning and invalidates
  the reference at the next accepted frame boundary.
- DIAG: unfinished training is canceled; a completed reference is retained.
  The deliberate stop/FIFO clear/restart does not guarantee phase continuity.
- ERROR: unfinished training and any completed reference are invalidated.
  Recovery does not automatically capture a new one.

The mailbox holds one pending request. A successfully queued capture or
clear replaces any pending request; a rejected capture does not replace it.
The API supplies neither a request identifier nor an individual completion
acknowledgement. A successful capture call confirms queuing, not completion
of training. Callers must coordinate if more than one task issues requests.
Requests that have not yet been consumed survive a gap and apply to the
next accepted frame. Requests and their mailbox access are task-context
only, after initialization with the scheduler running. No ISR requests.
The caller selects a stable, known reference scene. No adaptive learning,
threshold, classifier, motion decision, smoothing or hysteresis is imposed.
A reference remains unchanged until an explicit new request or ERROR.
No guarantee of consecutive hardware frames is implied by accepted FIFO
blocks. There is no persistent storage of a reference across reboot.

## 3. Client interface and reports

Select ENERGY with the common startup, and set
`BGT60_SENSE_DSP_MOMENTS=1`. RF selection is independent.
`init_bgt60_sense_energy()` is a compatibility alias for
`init_bgt60_sense()`; call one only. The public header is
`src/bgt60_sense_energy.h`. Register the typed binary callback during
startup when `BGT60_SENSE_REPORT_BIN_FN=1`:

```c
#include "bgt60_sense_energy.h"

static struct bgt60_sense_energy_result latest_energy;
static boolean_t energy_reference_valid;

static boolean_t energy_report(const struct bgt60_sense_energy_result *r)
{
	latest_energy = *r;
	energy_reference_valid = r->reference_frames != 0 ? TRUE : FALSE;
	return (TRUE);
}

void start_energy(void)
{
	bgt60_sense_energy_set_report_bin_fn(energy_report);
	init_bgt60_sense();
}

boolean_t capture_energy_reference(void)
{
	return (bgt60_sense_energy_capture_reference(8U));
}
```

Call `start_energy()` once during firmware startup. Call
`capture_energy_reference()` separately from task context after
initialization, with the scheduler running and the intended reference
scene present. TRUE means the request was queued, not that learning has
completed. In a subsequent result, a nonzero `reference_frames` indicates
that a completed reference was actually used; `reference_frame_id`
identifies its last training frame. A callback can miss training reports
or the first valid result because of report cadence. Do not treat request
acceptance or an earlier cached report as completion of a new capture.

The static copies illustrate client-owned storage. Access them from the
acquisition callback only, or arrange a synchronized nonblocking handoff
to another task; unsynchronized reads of multiword results are not safe.
No pointer to the native result is retained. See [common reporting](integration.md#7-common-reporting)
for TXT and BIN gates, callback ownership, errors and cadence.
Each result contains frame_id, irq_tick and gap_id, the reference training
count and final training frame ID (`reference_frames`, `reference_frame_id`),
`learning_frames` (including the current training frame) and the four
uint64 powers. Reference-dependent fields are valid only when
`reference_frames != 0`. Otherwise change/residual and reference_frame_id
are zero; these zeros are not measurements. A valid frame ID can wrap to
zero. Learning and valid-reference counts are mutually exclusive in a result.
Reporting cadence does not affect training or processing cadence. The
native result is not a wire format, and is immutable only through return.

Text output is decimal, within the common 100-byte buffer:

```
BGT60 EN f=100 P/D/Q/R=88321/912/-/-
BGT60 EN f=101 P/D/Q/R=87420/813/-/- learn=1
BGT60 EN f=109 P/D/Q/R=86110/790/267/1057
```

These are illustrative values. `-/-` means no valid reference was used;
`learn=N` identifies a training frame. Reporting can skip intermediate
training frames due to configured cadence or delivery failure. The first
frame using a new reference follows the same common reporting gate.

## 4. Diagnostic commands

When `BGT60_SENSE_DIAG=1`, ENERGY adds:

| Command | Behavior |
| --- | --- |
| `bgter` | Queue an explicit eight-frame capture; `BGTE CAPTURE 8 QUEUED` is request acceptance, not completion. |
| `bgtec` | Queue invalidation/cancellation; `BGTE CLEAR QUEUED`. |
| `bgte` | Print result and exact reference used by the last local BGTD snapshot; `BGTE EMPTY` if none exists. |

Use a stable known scene for `bgter`. The QUEUED message confirms only
request acceptance. From the boundary at which the request is consumed,
eight accepted frames train the reference; the ninth is the first result
using it. All eight training results have `reference_frames=0`. With BIN
reporting enabled, look for a fresh result with `reference_frames=8` and
the new last training frame ID; TXT does not expose those two fields.
Report cadence may hide training results. Time alone cannot establish
completion, and a cached earlier result is not confirmation. A premature
`bgtd` can cancel unfinished training.

For paired validation, request `bgtd`, wait for `BGTD RESUME`, then use
`bgte` before another `bgtd`. Check L and ref_frame in BGTE. If the
snapshot has `learning_frames=8` and L=0, training completed on that
frame; the next accepted frame can use the reference. If DIAG canceled
unfinished training or ERROR invalidated the reference, queue capture
again. The snapshot records the actual reference used for that frame, not the current live
reference. See [paired snapshots](diagnostics.md#paired-algorithm-snapshots)
for replacement, repeated dumps and error behavior.

BGTE v1 is a separate line-oriented diagnostic, not native C layout:

```
BGTE BEGIN 1 frame gap tick first_bin last_bin M L ref_frame learning_frames
BGTE E raw variance change residual
BGTE B bin sum_re sum_im
...
BGTE END frame
```

Header and bin fields are unsigned decimal. The E fields are exactly 16
hex digits each, unsigned; B components are exactly 16 hex digits each,
signed two's-complement 64-bit sums T. B rows are ascending inclusive ROI
bins, present only for L>0; L=0 has no B rows and Q/R zero. `ref_frame` is
the last training frame ID (zero for L=0). Frame IDs pair with BGTD v3;
BGTD does not independently supply gap/tick or training history. BGTE has
no additional checksum. `bgt60-analyze LOG --check-energy` requires every
BGTD capture in the input log to be v3 and to have a complete matching
BGTE v1 report after it. It independently recomputes the four powers from
the preceding BGTD v3 and BGTE reference sums using arbitrary-precision
integers. This validates the reduction, not the unseen training inputs.
Mixed v2/v3 logs are accepted by standard BGTD analysis but not by this
additional check.

## 5. Memory and execution

For J inclusive ROI bins, ENERGY allocates 16*J bytes at startup for the
reference. With diagnostics it allocates two additional 16*J-byte arrays
for the snapshot and command copy. For a 45-bin ROI this is 720 B without
diagnostics or 2160 B with diagnostics (excluding allocator overhead).
The common MOMENTS array (8192 B for N512) is required in both cases.
The native result is expected to be 56 B on the 32-bit target ABI with
32-bit RTOS ticks and 8-byte uint64 alignment; static snapshot adds another
result with diagnostics, and TXT adds a static 100 B buffer. The command
uses a local result copy. State, pointers, alignment and allocation headers
add overhead; measure actual target totals and stack high-water marks.

Processing is O(J) with bounded integer arithmetic, and learning adds one
O(J) accumulation. A new capture clears the reference at the frame boundary.
ENERGY uses the common acquisition and optional logging tasks; it requires
no additional task, queue, FFT, runtime allocation or full spectrum. Check target CPU service time,
stack, heap and FIFO margin; the numerical host tests do not establish
real-time performance or radar detection qualification.
