# Q31 signal processing

## 1. Data contract

The common acquisition STM processes one complete FIFO block at a time through the common
DSP implementation in `src/bgt60_sense_dsp.c`. It accepts chirp-major
unsigned 12-bit samples, one RX channel and one TX, N=256 or 512 samples
per chirp and M a positive power of two within the FIFO limit (N*M <= 4096).
All supplied catalog profiles use 512/4; other supported geometries can be
generated from valid requests. The ADC and SPI
buffers are sized from the selected profile. Each 24-bit FIFO word contains
two samples; the platform port unpacks them into `uint16_t` samples
on behalf of the LL. See the
[RF configuration model](rf-configuration-model.md) for FIFO and service math.

## 2. DSP contract 1

For each chirp, the shared DSP removes the exact ADC mean in a fixed-point scale
of `2^18` per ADC LSB, preserving one bit of headroom for 12-bit inputs.
It applies a Q31 Hamming window (rounded product), runs the profile-specific
forward `arm_rfft_q31()` with natural bin order and accumulates the squared
complex components as unsigned 64-bit power. CMSIS normalizes the FFT by N.
Each chirp's power is shifted by `log2(M)` (0..4, including zero for M=1)
before accumulation to avoid overflow. No further division is required.

`radar_q31.integrated` holds N/2 bins (DC included, Nyquist excluded), in
raw units of ADC LSB squared times `2^36`, with no amplitude/window-gain
correction or dB conversion. This is mean power, not mean magnitude.
The common STM provides the full power array in the read-only algorithm frame
view, but does not stream it externally or perform detection.
All DSP buffers are allocated once at initialization; `pvPortMalloc()` must
provide suitable alignment for `uint64_t` as well as `q31_t`. Base DSP payload
is 10240 bytes (512) or 5120 bytes (256), excluding allocator overhead.

For a chirp `a[i]`, the exact scaled mean removal can be expressed as
`x[i] = a[i] * 2^18 - sum(a) * (2^18 / N)`. Both supported lengths divide
2^18 exactly. The symmetric Hamming window is `0.54 - 0.46*cos(2*pi*i/(N-1))`,
calculated using float32/cosf at startup, scaled by 2^31 and truncated to
Q31 (unity is capped at INT32_MAX). The product is rounded by adding 2^30
before an arithmetic right shift by 31.
`arm_rfft_q31` uses a forward transform and bit reversal for natural bin
order. The squared real and imaginary values are accumulated using signed
64-bit multiplication, unsigned 64-bit addition and the profile's per-chirp
right shift. The shift truncates each chirp before the sum; it is not an
unbounded sum followed by division. The internal mean-power buffer is cleared
for each frame. No floating-point FFT, square root, or runtime buffer
allocation is needed in the DSP processing loop.

For interpretation, if `P[k]` is the stored unsigned integer power, then
`P[k] / 2^36` is windowed mean bin power in ADC LSB squared. No coherent-gain
or noise-bandwidth correction is applied. These values are not dBm, calibrated
RCS, physical signal energy or amplitude. Mean power is not mean magnitude.
The contract-1 power array alone discards chirp-to-chirp phase; optional
complex moments preserve its mean (see below). There is no Doppler or angle
estimator. SENSE has no application detector.

### 2.1 Optional complex moments

Set `BGT60_SENSE_DSP_MOMENTS=1` to also obtain `frame->moments[k]` for
all N/2 bins. With the default 0, the pointer is NULL and the optional
array is not allocated. The ADC and contract-1 power are unchanged.
Each moment is a 32-byte structure with two signed int64 sums and two
uint64 powers. For integer complex FFT outputs `z_j = re_j + i*im_j`,
let `s = log2(M)`, `p_j = re_j^2 + im_j^2` and
`S = sum(z_j)`. The definitions are exact for those FFT outputs:

```
P1 = sum(floor(p_j / M))        (DSP contract 1)
S  = sum(z_j)                  (sum_re, sum_im)
C  = S / M                     (not rounded to int32)
K  = floor(|S|^2 / M^2)         (coherent_power)
D  = floor((M*sum(p_j) - |S|^2) / M^2)  (variance)
```

Convert C to ADC LSB by dividing each stored signed sum by `M*2^18`;
convert K and D to ADC LSB^2 by dividing by 2^36. K and D are independently
rounded down; `K+D-P1` lies in [-1, M-1] raw power units. Do not compute
variance as `P1-K` (which can even be negative due to P1 truncation).
D is mean squared complex deviation within this finite frame, not an
unbiased sample variance, a Doppler velocity estimate, or a motion detector.
Identical FFT values and M=1 yield exactly zero D. Physical interpretation
is subject to the same RF/window limitations as P1.

The FFT pass accumulates P1, both components of S, and the sum
`r` of `p_j mod M`. During accumulation `coherent_power` is reused for r.
The true mean power is `P1 + r/M`. For each absolute sum component write
`|S_x| = M*q_x + t_x` with `0 <= t_x < M`. Define
`cross = 2*M*(q_re*t_re + q_im*t_im) + t_re^2 + t_im^2`.
The whole coherent power is `kw = q_re^2 + q_im^2 + floor(cross/M^2)`;
its fractional numerator is `kf = cross mod M^2`. Similarly the whole
mean power is `pw = P1 + floor(r/M)` and fractional numerator is
`pf = (r mod M)*M`. Thus `K=kw` and `D=pw-kw-(pf<kf)`.
The inequality of exact mean and coherent power follows from the complex
variance identity; a violation is fatal, not clamped.

This split avoids squaring the full signed sums or summing unshifted
powers. For the entire int32 component range and M<=16, each absolute
sum is <=2^35, `p_j` and exact mean power are <=2^63, `r<=240`,
`cross<2^41`, and all whole powers fit in uint64. Shifts replace division
by M and M^2. No second FFT, per-chirp complex matrix, float calculation,
runtime allocation or int128 arithmetic is required. The optional
buffer is cleared per frame and finalized in a pass over its bins.

## 3. Nominal range and ROI

Nominal range spacing uses the effective bandwidth during ADC acquisition,
not the generated start/end frequency difference. For the 80 MHz radar
system clock, `fs = fSYS / ADC_DIV`, `S = 8 * fSYS^2 * RSU / 2^20`,
`bin_len = c * fs / (2 * S * N)` with `c = 299792458 m/s`.
For example, `lab-low` uses divider 80 and RSU 193, giving 3.1066576 cm
per bin; `lab-low-fast` uses divider 40 and RSU 385, giving 3.1147268 cm.
See BGT60UTR11AIP datasheet V1.4, sections 3.4.1, 3.4.2, 4.4 and 4.30.
This nominal model is not an RF calibration, detection range or resolution
guarantee. ROI selection compares nominal bin centers in float32 meters
inclusively; DC and Nyquist are excluded. For 0.30 to 1.70 m, both examples
select bins 10..54. Use the generated exact range fraction for every
profile; the ROI is selected independently. The host `--gate-m` option
compares exact rational centers instead of float32 centers. At a bin
boundary, it may differ from the firmware selection. Use the captured ROI
indices for exact agreement (see [RF configuration model](rf-configuration-model.md#51-range-grid-is-not-detection-performance)).

The nominal range grid assumes a stationary reflector and a linear ramp.
HPF/AAF response, chirp nonlinearity, oscillator tolerance, multipath,
window broadening and target SNR determine the usefulness of the grid.
Nyquist range is not a guaranteed detection range; bin spacing is not
physical two-target resolution. See the [RF configuration model](rf-configuration-model.md).

## 4. Memory and execution

| Buffer | Formula (bytes) |
| --- | ---: |
| Q31 window | 4*N |
| Q31 input | 4*N |
| Interleaved Q31 FFT output | 8*N |
| uint64 mean-power array | 4*N |
| Base DSP heap payload | 20*N |
| Optional complex moments payload | 16*N |
| Static ADC buffer | 2*N*M |
| Static SPI payload buffer | 3*N*M/2 |

Example buffer sizes (not a list of supplied profiles):

| Geometry | 256/4 | 512/8 | 512/4 |
| --- | ---: | ---: | ---: |
| DSP payload (B) | 5120 | 10240 | 10240 |
| DSP heap with reference allocator overhead (B) | 5184 | 10304 | 10304 |
| ADC buffer (B) | 2048 | 8192 | 4096 |
| SPI buffer (B) | 1536 | 6144 | 3072 |
| Base sum with reference allocator overhead (B) | 8768 | 24640 | 17472 |
| Optional moments heap with reference overhead (B) | 4112 | 8208 | 8208 |
| Sum with moments enabled (B) | 12880 | 32848 | 25680 |

The shared algorithm boundary adds one static geometry descriptor and a
short-lived frame view on the acquisition task stack. It does not add a
second ADC buffer or any heap allocation by itself. The DSP context has one
additional moments pointer; only MOMENTS=1 allocates the array. The IRQ
timestamp is retained even with diagnostics disabled. On the 32-bit target the geometry is
expected to occupy 32 bytes and the frame view 28 bytes (32-bit ticks);
actual placement, padding and stack use must be checked in the target build.

The reference allocator has a four-byte header and rounds each of four
base allocations (five total with moments enabled) to 16-byte chunks.
The overhead rows assume that allocator and its linker placement/alignment contract; confirm the actual `pvPortMalloc`
backend. The sum excludes the task stack, descriptors, RTOS objects,
diagnostic structures and all other system resources. Q31 RFFT coefficient
tables alone can occupy 64 KiB of flash if linked in full. Verify the parent
link map, free heap and stack high-water marks on target. The `bgtt` command
measures elapsed task/ISR timing in RTOS ticks, including preemption, not
pure execution time or WCET. See [diagnostics](diagnostics.md).

## 5. Numeric verification

The `bgtd` diagnostic exports the exact ADC data and complete mean-power
array for the same accepted frame. `tools/bgt60-analyze` recomputes the
Hamming/FFT reference using Float64 and checks numerical agreement with the
Q31 contract. It validates sample counts, rail counts, raw powers and
configuration metadata as well as hashes. The comparison checks all N/2
bins. With raw Q31 power `p` and reference
power `r` in the same scale, the maximum `abs(sqrt(p) - sqrt(r))` must be
at most 512 Q31 counts. BGTD P records retain the original integer
powers in ADC LSB^2 * 2^36. For the host regression comparison, use ADC
LSB^2 * 1024 and round each compared bin to the nearest integer:
`p_report = (p + 2^25) >> 26`, and `r_report = floor(r / 2^26 + 0.5)`.
Each absolute report error must be at most `3 + r_report/10000`. These
are numeric regression bounds, not RF accuracy tolerances. This per-bin
rounding is not the ENERGY or SPACE reduction, which truncates the
integrated powers after summing the relevant interval (see
[Energy](energy.md) and [Space](space.md)). The reference
does not recreate
uncaptured or clipped data and does not qualify the analog signal chain.
With moments enabled, BGTD v3 additionally exports exact S, K and D. The
analyzer checks S/K/D integer bounds, K consistency with S and the possible
D interval given the truncated P1. It independently computes Float64 C,
K and D from the ADC, using direct squared deviations for D. Each maximum
amplitude error (complex distance for C, square-root power difference for
K and D) must be <=512 counts in the original Q31 scale. These are numeric
regression bounds, not RF accuracy tolerances. The exact truncation bits
of P1 are not exported, so the host wire consistency check cannot prove
the exact low bits of D. Host integer replay against the actual Q31 FFT
outputs is needed for bit-exact testing of the moments arithmetic.
Different FFT/window/normalization contracts must not reuse thresholds or
protocol contract identifiers without review.

## Range peak candidates (DISTANCE)

The shared Q31 FFT and power/moments contracts do not change with algorithm
selection. DISTANCE consumes the integer mean-power array. Its
allocation-free peak extraction, nominal range interpolation, contrast and
client report contract are described in [Distance](distance.md). Moments
are optional and do not influence these candidates. No implicit detection
threshold, background subtraction or RF calibration is introduced.

## Integrated scene features (ENERGY)

ENERGY requires moments and reduces P, D and coherent change relative to an
explicit frozen complex reference over the ROI. It does not modify the common
DSP contract. See [Energy](energy.md) for the exact reduction, units,
reference lifecycle and bounds.

## Radial distribution (SPACE)

SPACE uses the same moments, reference accumulation and power units as ENERGY.
It reduces P/D/Q/R over contiguous distance zones and the whole ROI, and
computes centroid, effective bin count and cumulative power percentiles over
RAW and unquantized reference-relative residual spectra. It does not change
the DSP contract, compute another FFT or estimate object dimensions. See
[Space](space.md) for the numerical, configuration and reporting contracts.
