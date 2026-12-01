# BGT60UTR11AIP RF characterization

## 1. Scope

This guide describes controlled RF measurements with the supplied profiles
and the host capture analyzer. The nominal configuration model and software
regression do not qualify RF performance, choose an application ROI or
establish detection range. Verify the board, measurement setup and actual
RF behavior before using any profile in an application.

References: [register reference](rf-register-reference.md),
[RF configuration model](rf-configuration-model.md),
[RF profile generation](rf-profile-generation.md),
[diagnostics](diagnostics.md).
Hardware assumptions and equations refer to the Infineon BGT60UTR11AIP
datasheet V1.4 (2026-11-11).

## 2. Preconditions for hardware work

Before operating any profile:

- Confirm the oscillator source and actual frequency/tolerance. The model
  assumes a direct 80 MHz clock, DIVSET=20, CLK_SEL=0 and a +/-50 ppm design
  budget. Verify this against the board, not the SPI clock. If different,
  stop and revise the model rather than silently rescaling the data.
- Confirm radar supply rails, VDDLF connection, decoupling and reset sequence
  against the board schematic and datasheet. Check the RF envelope, settling, PLL and clock limitations in the register reference.
- Use an appropriate controlled RF test environment. Confirm applicable
  RF limits and actual emitted frequency/power before claiming compliance.
  The nominal bounded ramp is a design constraint, not RF qualification.
- Build the synchronized firmware with BGTD v2 or v3; inspect the actual linker
  map, heap and stack high-water marks. Keep the 16 MHz standard-MISO SPI
  port and at least 200 ms FIFO interrupt timeout. The assumed host service
  budget is 20 ms, not a measured worst-case scheduling guarantee.
- Record board/firmware identity, `sharepo`, profile SHA, mounting and
  measurement geometry, ambient temperature and supply conditions. Start
  with the lowest lab settings and a low-reflection scene. Do not start by
  sweeping the highest gain or transmitting against an immediately adjacent
  strong reflector. Inspect the first captures before changing anything.

## 3. Controlled profile family

The authoritative profile definitions are in
[`config/profiles.json`](../config/profiles.json); each has complete
`parameters` and `request` objects. The generated JSON manifests in
[`config/generated/`](../config/generated/) provide exact encoded fields,
nominal geometry and timing. All current profiles use one TX/RX, 512
samples/chirp, four chirps/frame and the same fixed-field policy. The
three illustrative designs `lab-a`, `lab-b` and `lab-c` are described in
[RF profile generation](rf-profile-generation.md#6-illustrative-profiles).

### 3.1 Low-gain family (`lab-low*`)

The low-gain analog variants share one quantized design except for the
explicitly listed changes; `lab-low-fast` uses the coupled ADC/ramp change
below. `lab-low` is the lowest-gain
laboratory image, not a qualified profile. It uses TX DAC 0 (minimum setting,
**not TX off**), first stage 18 dB and VGA 0 dB. The lower HPF choice improves
access to low beat frequencies but can also admit stronger leakage; low gain
does not guarantee unclipped ADC data.

| Profile | TX DAC | First stage (dB) | VGA (dB) | HPF (kHz) | fs (MS/s) | Purpose |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| lab-low | 0 | 18 | 0 | 20 | 1 | Initial headroom check |
| lab-low-tx7 | 7 | 18 | 0 | 20 | 1 | TX setting step |
| lab-low-tx15 | 15 | 18 | 0 | 20 | 1 | TX setting step |
| lab-low-vga10 | 0 | 18 | 10 | 20 | 1 | VGA response |
| lab-low-first30 | 0 | 30 | 0 | 20 | 1 | First-stage gain response |
| lab-low-hpf40 | 0 | 18 | 0 | 40 | 1 | HPF response |
| lab-low-hpf80 | 0 | 18 | 0 | 80 | 1 | HPF response |
| lab-low-fast | 0 | 18 | 0 | 20 | 2 | ADC rate and slope comparison |

Relative to lab-low, each analog variant changes one field of either
CSU1_1 (0x11) or CSU1_2 (0x12). `lab-low-fast` is a coupled FMCW change:
ADC0.ADC_DIV, PLL1_1.RSU, PLL1_2.RTU and PLL1_7.T_SED are recalculated.
Its design range is 2 m instead of 5 m, to stay within the same 400 kHz IF
upper allocation. Do not interpret that comparison as an isolated change
of ADC clock. All use the same low AAF selection and STC=1 (100 ns nominal).
The supplied profiles do not include an isolated AAF, PLL, clock,
TX-off or undocumented-register sweep.

| Nominal quantity | lab-low and analog variants | lab-low-fast |
| --- | ---: | ---: |
| Samples/chirp | 512 | 512 |
| Chirps/frame | 4 | 4 |
| ADC rate (MS/s) | 1 | 2 |
| Sampled bandwidth (GHz) | 4.825 | 4.8125 |
| Ramp slope (MHz/us) | 9.423828125 | 18.798828125 |
| Range bin (cm) | 3.106657596 | 3.114726836 |
| Nyquist range (m) | 7.953043445 | 7.973700701 |
| 20 kHz HPF equivalent range (m) | 0.318122 | 0.159474 |
| Ramp start (GHz) | 57.502875366 | 57.502875366 |
| Ramp end (GHz) | 62.479598999 | 62.618036499 |
| ADC end margin (ticks) | 401 | 401 |
| Frame period (ms) | 80.3243125 | 80.0683125 |
| FIFO words / capacity | 1024 / 2048 | 1024 / 2048 |
| Base DSP heap with reference allocator overhead (B) | 10304 | 10304 |
| Raw ADC / SPI buffers (B) | 4096 / 3072 | 4096 / 3072 |

The DSP heap row uses the reference allocation model in
[integration](integration.md#6-resource-lifetime-and-target-acceptance)
and excludes optional moments, algorithm buffers, tasks and parent costs.
The HPF equivalent range denotes the beat-frequency location of the nominal
cutoff; it is not a minimum measurable range. Nyquist range is not a detection
range. FFT spacing is not the ability to separate arbitrary targets. The
analog sweep does not change these range coordinates. The fast profile's
range-bin spacing changes slightly, so compare physical distances, not only
bin indices.

### 3.2 Illustrative design families (`lab-a*`, `lab-b*`, `lab-c`)

The base designs use TX DAC 15, first-stage gain 18 dB, VGA 15 dB,
20 kHz HPF, low AAF selection and STC=1. The suffixes identify intentional
analog changes relative to the base design. They do not indicate RF
qualification or a recommended operating point.

| Family | Nominal design | Available comparison types |
| --- | --- | --- |
| `lab-a*` | 1 MS/s, 4.825 GHz sampled bandwidth, 5 m design range constraint | HPF 20/40 kHz at the same gain and ramp. |
| `lab-b*` | 2 MS/s, 4.8125 GHz sampled bandwidth, 2 m design range constraint | HPF 20/40/80 kHz; TX DAC 23/31 at 40 kHz; selected VGA 20/25 dB and first-stage 30 dB variants. |
| `lab-c` | 1 MS/s, 2.025 GHz sampled bandwidth, 15 m design range constraint | Reduced-bandwidth design with a coarser nominal range grid; no separate analog sweep variants. |

In the current definitions, the A variants retain the `lab-a` geometry and
change only HPF. The B analog variants retain the `lab-b` geometry and
change only the requested analog fields. For example, compare `lab-b-hpf40`
with `lab-b-hpf40-tx23` or `lab-b-hpf40-tx31` for TX DAC changes at fixed
HPF and gain. Compare `lab-b-hpf40-tx31` with `lab-b-hpf40-tx31-vga20` for
an isolated VGA step. At HPF 80 kHz, the first-stage and VGA variants
are separate comparisons to `lab-b-hpf80`. Not every combination is
provided. Check the actual parameter sets before planning a one-variable
sweep; do not infer a linear RF power change from TX DAC code.

The 1 and 2 MS/s wideband designs have similar bin spacing, but the
faster ramp maps a given physical range to a higher IF. The C design trades
sampled bandwidth for a larger nominal range span. The design range
constraints are inputs to the model, not measured detection ranges or
application ROI limits. Use the manifests for exact nominal coordinates.
The measurement preconditions and low-gain headroom checks still apply to
all families.

The fixed template includes PLL loop/power settings, forced lock, clock
write ordering, inactive channel settings, and opaque RFT1/SADC_DFT0
writes. These choices still require board verification.

## 4. Reproducible selection and generation

The host generator has no hardware access. All named profiles are validated
against the same design and encoding rules and can generate a C header and
JSON manifest. Review new and changed configurations before RF operation.

```sh
./tools/bgt60-model --self-test
./tools/bgt60-config --self-test
./tools/bgt60-config --check-generated
./tools/bgt60-config --profile lab-low --format c > /tmp/lab-low.h
./tools/bgt60-config --profile lab-low --format json > /tmp/lab-low.json
cmp /tmp/lab-low.h src/profiles/lab-low.h
cmp /tmp/lab-low.json config/generated/lab-low.json
./sharepo
```

All named profile headers and manifests are versioned and checked against
fresh generator output. Temporary files should remain outside the hashed
repository trees. The firmware build does not invoke Perl. Do not hand-edit a generated C header; regenerate and check it instead.

Only after section 2 is satisfied, use the parent `sysconf.h` configuration
in [integration](integration.md#2-parent-firmware-configuration), with both
sensor test modes disabled. For a laboratory-only SENSE build, replace the
following definitions (including any enabled reporting from another mode):

```c
#define BGT60_SENSE_ALGO BGT60_SENSE_SENSE
#define BGT60_SENSE_PROFILE "profiles/lab-low.h"
#define BGT60_SENSE_REPORT_TEXT_FN 0
#define BGT60_SENSE_REPORT_BIN_FN 0
#define BGT60_SENSE_LOG 0
#define BGT60_SENSE_DIAG 1
#define BGT60_SENSE_RF_READBACK 1
```

The common acquisition STM must own the sensor exclusively. The selected lab-low image
uses FFT512 / 4 chirps. Use 16 MHz SPI and a FIFO timeout of at least
200 ms for the characterization setup. Readback defaults to 1 for all
profiles; enable both readback and diagnostics for characterization. They
are independent build options, not prerequisites of the profile interface.
The ROI remains independent; record the selected ROI with each capture.
Both BGTD versions export all N/2 stored power bins, including DC and
excluding Nyquist, even if the ROI is narrower. No runtime switching or arbitrary
register writes are supported. Rebuild and reset for each profile change.
To select another profile, change the header path and check the timeout
and RF prerequisites of that profile.

## 5. Measurement procedure

Use a repeatable scene. Photograph and measure the antenna orientation and
height, nearby walls, enclosure and other reflectors. Put the radar on
an isolated nonmetallic support if possible, with a known boresight and a
clear field. Keep the board, target, power supply, mounting and ambient
conditions unchanged within a sweep. Document anything that cannot be
removed. A metal plate or known reference reflector can provide repeatable
relative response, but without calibrated RCS and RF instrumentation it is
not an absolute sensitivity measurement. Measure slant range from a stated
antenna reference plane, not from an arbitrary board edge.

1. Record the board, firmware digest, profile, ROI and startup log. Check
   masked readback, `bgts`, `bgtt`, the actual frame cadence, heap and stack
   margins. Begin with low gain and inspect ADC headroom before changing
   TX or gain.
2. Collect complete `bgtd` snapshots after a recorded warm-up interval.
   Each snapshot stops and restarts the FSM; wait for `BGTD RESUME` and
   confirm fresh acquisition before the next request. Use repeated captures
   and independent boots when assessing repeatability; choose sample counts
   and intervals for the required measurement uncertainty.
3. For range measurements, capture a background and a reflector at measured
   slant ranges with fixed orientation. Peaks may arise from leakage,
   multipath, sidelobes or clipping, not just the reflector.
4. Compare the profile families at fixed scene and geometry. Use one-field
   variants for isolated analog comparisons; treat `lab-low-fast` as a
   coupled ADC/ramp change. Repeat the anchor configuration to assess drift.
5. Retain all complete logs, including errors and RESUME/ABORT messages.
   Record `bgts` and `bgtt` before and after each series. Analyze the logs
   with `bgt60-analyze`; keep the raw log, scene notes and exports together.

Suggested capture directory layout outside the repo:

```text
radar-captures/
    lab-low/
        boot-01-background/
            terminal.log
            analysis/
        boot-01-target-040cm/
            terminal.log
            analysis/
```

```sh
./tools/bgt60-analyze /path/to/terminal.log --out-dir /path/to/analysis --characterize
```

## 6. Measurement interpretation and checks

The following checks characterize the observed setup; they are not application acceptance criteria.

| Metric | Procedure / interpretation |
| --- | --- |
| Startup/readback | Successful masked readback; no unexpected reset or configuration error |
| Acquisition | No FIFO/SPI/GSR0/IRQ timeout errors in the observed series; compare accepted-frame count and elapsed time |
| Capture integrity | ADC, power and metadata hashes pass; BGTD v3 also requires the moments hash; expected profile SHA |
| Acquisition restart | `BGTD RESUME` seen and subsequent fresh acquisitions confirmed; separate from capture integrity |
| DSP | Float64 comparison passes; BGTT records elapsed ticks including scheduling, not pure CPU time |
| ADC rails | Count both 0 and 4095 and inspect contiguous/periodic rail runs; aim for no rails in the reference scene |
| ADC headroom | Record min/max and quantiles per chirp, investigate repeatable excursions before increasing gain/TX |
| Offset and noise | Per-chirp mean and variation, waveform shape, background power distribution; TX DAC 0 is not a TX-off noise floor |
| Target response | Peak and local integrated power in a fixed physical range gate, distance error and variation, local background level |
| Gain/HPF response | Relative changes for identical scene and one-field variants; look for compression, distorted waveform and shifted background |
| Memory/timing | Actual linked RAM/flash, heap and stack watermark; elapsed DSP and host service relative to frame/FIFO deadline |

A rail-free waveform does not establish linear analog operation; compression
can occur before the ADC. A successful FFT regression only establishes that
DSP matches the sampled input, not that the input is a valid RF measurement.
HPF attenuation depends on IF frequency and real analog response; the cutoff
is not a hard detection boundary. Measure absolute RF frequency/ramp and
true PLL behavior with suitable instrumentation before RF qualification.

If a check fails, retain the evidence and investigate before increasing
gain or TX. Synthetic regression is not RF qualification. The module
provides no AGC, runtime register changes, true PLL lock measurement or
application-specific detection thresholds.

## 7. Host characterization

`bgt60-analyze --characterize` extends analysis of validated BGTD captures
with raw ADC, chirp and spectral statistics. It uses core Perl modules;
standard exports are still produced.

```sh
./tools/bgt60-analyze /path/to/terminal.log --out-dir /tmp/radar-result --characterize
```

For a controlled sweep, retain the original logs and scene notes. Concatenate
complete logs with a newline between them to compare captures in one file;
`capture` is the ordinal of a valid capture in that log, not a sensor frame
counter (frame numbers can repeat after restart). For example:

```sh
{ cat /path/to/anchor.log; printf '\n'; cat /path/to/variant.log; } > /tmp/sweep.log
./tools/bgt60-analyze /tmp/sweep.log --out-dir /tmp/radar-sweep \
    --characterize --gate-m 0.30:1.70
```

Use a fresh output directory for each run. Existing
files at the generated paths can be overwritten and unrelated files are
not removed. `--characterize` requires `--out-dir`; `--gate-m` requires
`--characterize`. Its bounds are unsigned decimal metres, with up to nine
integer and nine fractional digits; minimum must be strictly below maximum.
These are host-side analysis parameters, not firmware settings or a new
application ROI. The example interval is illustrative only.

### 7.1 Additional files

| File | Content |
| --- | --- |
| `capture_NNN_frame_F_chirps.csv` | One row per chirp: ADC statistics and comparison to chirp 0 |
| `capture_NNN_frame_F_histogram.csv` | All 4096 ADC code counts (including zero counts) across the frame |
| `capture_NNN_frame_F_adc.svg` | Individual raw chirp waveforms at fixed 0..4095 code scale; nominal time within each chirp, rail samples marked red |
| `capture_NNN_frame_F_histogram.svg` | Histogram in 64-code groups; first and last guard groups marked red; exact rail counts shown separately |
| `characterization.csv` | One row per integrity-valid capture, including RF/DSP identity, pooled ADC statistics, chirp comparison, and spectral/gate metrics |

The CSV files use CRLF line endings and 17 significant digits for
floating-point values. An empty field denotes an unavailable or undefined
quantity, not zero. Exact counts and identities must be compared exactly;
Float64 values should be compared numerically, not by entire CSV SHA.
The plots use fixed ADC scale across captures, not per-chirp autoscaling;
there are no plotted or inferred RF measurements beyond captured data.

### 7.2 ADC and chirp statistics

For samples `a[i]` in one chirp, `mean_code` is their arithmetic mean,
`offset_from_2048_lsb = mean_code - 2048`, and `ac_rms_lsb` is
`sqrt(sum((a[i] - mean_code)^2) / N)`. The reference code 2048 is a
convention for unsigned 12-bit data, not a calibrated ADC zero voltage.
`peak_to_peak_lsb = max_code - min_code`; low/high headroom are `min_code`
and `4095 - max_code` respectively. The p01, p50 and p99 code quantiles
use the nearest rank, `ceil(p * count / 100)` in sorted one-based order.

`zero_count` and `full_count` count exact codes 0 and 4095. `rail_pct` is
the percentage of all samples at either rail. `low_guard_count` includes
codes 0..63, `high_guard_count` codes 4032..4095. These fixed 64-code
intervals include the rails and are analysis metrics, not acceptance thresholds.
`max_zero_run` and `max_full_run` are longest contiguous runs of the exact
rail codes **within one chirp**; a run never crosses a chirp boundary.

`corr_to_chirp0` is the Pearson correlation of equal-index samples after
subtracting each chirp's mean, with no delay compensation. It is undefined
if either chirp has zero AC variance. `rms_delta_to_chirp0_lsb` is the RMS of
raw sample differences and includes any DC shift. High correlation alone
is not an indication of good RF quality; repeated clipping can be highly
correlated.

The frame row pools ADC code counts, extrema, quantiles and mean across all
samples; its AC RMS is the square root of the mean of per-chirp AC RMS
squares, so differing chirp offsets do not inflate it. `mean_span_lsb`
is the largest minus smallest chirp mean. `min_chirp_ac_rms_lsb` and
`max_chirp_ac_rms_lsb` describe variation. `corr_defined_chirps` counts
non-reference chirps with a defined correlation; `min_corr_to_chirp0`
reports their minimum (blank if none), and `max_rms_delta_to_chirp0_lsb`
reports the maximum raw difference RMS (blank for a single chirp).

### 7.3 RF identity and spectral statistics

For BGTD v2/v3 the summary includes the register SHA, decoded sampling rate,
range-bin spacing, TX DAC, first-stage/VGA gain, HPF and AAF selection. The
label is resolved from a unique exact SHA match in the validated profile
catalog, when available. The console and metadata JSON use the same label.
Unknown or ambiguous images are `unclassified`. This classification does
not establish RF qualification or register readback.
The metadata JSON and terminal classification use the protocol contract described in [diagnostics](diagnostics.md).

`positive_median_bin_power_adc_lsb2` is the median of all positive-frequency
(non-DC, non-Nyquist) Q31 power bins converted by dividing by 2^36. Zeros
are included. This is a background-level proxy, not a measured receiver
noise floor or calibrated PSD. Clutter, leakage and window sidelobes can
contribute even outside the firmware ROI. A noise-floor measurement needs
controlled signal/noise conditions; TX DAC 0 is not TX off.

Without `--gate-m`, the gate uses each snapshot's recorded inclusive
firmware ROI indices. With it, bins are selected by their nominal physical
centers using the exact rational bin spacing; both bounds are inclusive
and DC/Nyquist are always excluded. Firmware ROI selection uses float32
centers and bounds. An explicit host gate can therefore differ at bin
boundaries. Omit `--gate-m` to analyze exactly the captured ROI. A gate extending above the last exported positive
bin centre has `gate_status=out-of-span` and no gate results, rather than
silently comparing a truncated interval. A gate containing no bin has
`gate_status=no-bins`; otherwise `gate_status=ok`. An unavailable gate
is not a corrupt capture and does not change the CLI exit status.

The gate exports the selected bin indices/count, sum and median of their
powers, and strongest nonzero bin (lowest index wins a tie), its nominal
range, IF frequency `k*fs/N`, and power. `gate_peak_to_median_db` is
`10*log10(peak/median)` if both are positive; otherwise blank. For an
all-zero gate, sum and median are zero but the peak fields are blank.
These are uncorrected windowed bin powers. The sum is not calibrated signal
energy; comparing different FFTs, bandwidths, filters or window contracts
requires accounting for normalization, bin bandwidth and transfer function.
A common range gate helps comparisons but is not sufficient to equate a
bin or spectral peak to a physical target, particularly with clipping or
moving targets. Do not mix scenes or hardware conditions in a gain sweep.

The parser rejects invalid captures. If integrity passes
but the independent FFT or (for v3) moment comparison fails, the
characterization is retained with `dsp_regression=FAIL` and the command
exits nonzero. The `dsp_regression` field in `characterization.csv` records
only the per-capture DSP comparison, including moments for v3. It does not
include BGTP, BGTE or BGSP validation. A partially corrupt log or a failed
algorithm-report check may still produce rows with `dsp_regression=PASS`.
Use the analyzer's exit status for the overall validation result. `resume_seen` records protocol evidence,
not confirmation of subsequent acquisitions.

## 8. Interpretation

ADC rail codes, repeated clipping, DC displacement and correlation between
chirps must be interpreted together. A valid snapshot and a successful
Float64 regression establish digital integrity, not the location of analog
saturation or the linearity of the RF/IF chain. Use controlled scene, gain
and TX setting changes to isolate likely causes.
