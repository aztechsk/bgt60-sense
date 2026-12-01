# BGT60UTR11AIP RF configuration model

## 1. Scope and references

This model defines the nominal mathematical contract for a radar profile:
clock and quantized PLL fields, ADC sampling, range grid, timer encodings,
FIFO capacity and host service budgets. It does not choose application
requirements or qualify actual RF performance. The executable model is
`tools/BGT60/Model.pm`; `tools/bgt60-model` reports reference designs and
performs arithmetic self-tests. `tools/bgt60-config` encodes complete
register images from the same model (see [RF profile generation](rf-profile-generation.md)).

Primary reference: Infineon, *BGT60UTR11AIP Datasheet*, V1.4, 2026-11-11
(DS), especially sections 3.1, 3.3.2-3.4.2 (shape and timing), 4.4,
4.7-4.9, 4.13, 4.18-4.20, 4.25-4.37, 4.44-4.45 (register encoding),
5.2-5.3 (FIFO/SPI), 6.1-6.2 (PLL/clock), 7.1-7.2 (RF and analog baseband),
and 8.3-8.5 (ADC). See [register reference](rf-register-reference.md) for
the field-level interpretation of the reference profiles and known
ambiguities. The LL implements the FIFO configuration and read port.

Supported topology: direct nominal 80 MHz radar reference clock, DIVSET=20,
one TX and one RX, one active positive-slope sawtooth shape, no sampled
downchirp, no FIFO prefixes, continuous frames with deep sleep between
chirps/frames. The model supports 256/512-point FFTs and positive
power-of-two chirp counts within the FIFO budget. All named profiles use the same generator and integration contract. Model
support for additional geometries is not firmware approval. Other clock
modes, triangular ramps, multiple shapes, interchirp/idle-only power modes,
CW sensing and streaming FIFO reads are outside the model's scope.

## 2. Separate design domains

| Domain | Inputs / independent controls | Derived quantities / acceptance |
| --- | --- | --- |
| Board and clock | OSC source, SYS_CLK mode and tolerance, rails, oscillator jitter, temperature | Permissible PLL frequency and clock bounds; valid supply/clock sequence |
| FMCW and ADC | Required sampled bandwidth or range-bin spacing, useful beat-frequency band, N, ADC_DIV, ADC control encodings, timing guards | Quantized FSU/RSU/RTU, slope, ramp endpoints, sampled aperture, ADC throughput |
| Analog signal path | TX code, first-stage gain, VGA, HPF, AAF | Measured dynamic range, headroom, noise, transfer function, gain and leakage |
| Frame and service | M chirps, requested period, power-state policy, FIFO reserve, host timing budget | CCR and delay fields, FIFO threshold, payload, SPI service window, timeout |
| DSP and application | FFT length N and chirp count M from the selected profile; parent range ROI and mode selection | Nominal range grid, buffer sizes and algorithm input geometry |

The DSP window (Hamming), FFT scaling and chirp power integration follow
[signal processing](signal-processing.md); they are fixed by the DSP
contract, not profile design controls. There is no Doppler FFT or Doppler
ROI in the module. Execution budget and detection performance require
application and target evaluation.

A configuration is a coupled result of these domains, not a set of independently adjustable register values. Any final profile must have a single authoritative parameter set from which register fields and all matching firmware metadata are derived. Do not separately maintain the same physical quantities in a JSON comment, register words, C macros and DSP assumptions.

Target class, minimum/maximum detection distance, velocity, update rate, false alarm probability and allowed power consumption are application requirements, not model outputs. The design examples exercise tradeoffs only.

## 3. Clock and numerical representation

Use SI units internally: frequency in Hz, slope in Hz/s, time in SYS_CLK cycles or seconds, distance in meters. Use `c = 299792458 m/s` and `L = 2^20`. For 80 MHz nominal, `f = 80000000 Hz`, `tclk = 1/f = 12.5 ns`, `DIVSET=20` and `K = 4*(DIVSET+2)+8 = 96`. The host MCU clock is independent of the radar clock.

In the design tool, perform field encodings and acceptance comparisons using integers and exact rational arithmetic. Round display values only. Signed 24-bit values occupy -8388608..8388607; encode as `value & 0xFFFFFF` after checking the signed range. Never clamp a requested field silently into its bit width.

The board clock contract must specify a board-confirmed nominal reference and a worst-case tolerance covering initial accuracy, temperature, aging and relevant clock mode. For an assumed tolerance `e` in ppm:

```text
f_min = f_nom * (1 - e/1e6)
f_max = f_nom * (1 + e/1e6)
```

For fixed register counts, RF frequencies and swept bandwidth scale linearly with `f`; slope scales with `f^2`; times and inferred range-bin spacing scale with `1/f`. Check minimum physical time at the fast clock, maximum duration at the slow clock, positive-slope lower RF endpoint at the slow clock and upper RF endpoint at the fast clock. Clock jitter and ramp nonlinearity are not captured by a ppm interval. The reference model restricts the illustrative clock tolerance to 0..999 ppm; this is a tool scope restriction, not a chip limit.

DS 6.1-6.2: nominal RF band 57.4..63.0 GHz, continuous chirp BW up to 5.6 GHz, slope up to 400 MHz/us, full specified bandwidth conditional on VDDLF >=3.3 V and other supply/temperature specifications. Typical fast-chirp settling time is 5 us, not a worst-case bound. Ramp linearity spec (1% of FM bandwidth, after settling, for the stated >=2 GHz condition) is not a calibration of instantaneous slope or a measured emission margin. Board oscillator, VDDLF and applicable emission constraints remain unverified. Any narrower allowed RF band must take precedence over the silicon envelope.

## 4. Quantized FMCW ramp

### 4.1 Forward model (DS 3.4.2)

For a positive upchirp, define `q = signed24(FSU)`, `r = signed24(RSU) > 0`, `u = RTU`, `1 <= u <= 16383`. Relative to the PLL ramp start (not the FSM trigger):

```text
f0        = 8*f * (K + q/L)           # Hz at ramp start
step      = 8*f*r/L                   # Hz per SYS_CLK cycle
S         = step*f                    # Hz/s
ramp_ticks = 8*u
f_rf(j)   = 8*f * (K + (q + r*j)/L)  # nominal RF at tick j
T_ramp    = ramp_ticks/f
B_ramp    = step*ramp_ticks
```

For nominal 80 MHz, one FSU unit is 610.3515625 Hz; one RSU unit changes slope by 0.048828125 MHz/us. One RTU unit is 0.1 us. Fractional frequency steps in the model describe the ideal synthesized ramp, not RF phase noise or actual PLL settling.

A design should use the entire ramp, including PA-off portions, for conservative nominal envelope checks. Do not confuse `B_ramp`, PA-on bandwidth and sampled bandwidth.

### 4.2 Timing and sampled aperture (DS 3.4.1, 4.25-4.32)

Let `N=APU`, `D=ADC_DIV`, and express every quantity below in radar clock cycles:

```text
start   = 8*TR_START + 10              # FSM trigger -> PLL ramp start
paen    = 8*TR_PAEN                    # FSM trigger -> PAON (1..511)
sstart  = 8*TR_SSTART + 1              # PAON -> first ADC trigger (0..63)
reset   = 8*BB_RSTCNT                  # BB reset starts at PAON (0..63)
pa_guard = paen - start                # PAON relative to ramp start
SCM     = paen + sstart - start        # ADC start relative to ramp start
acqu    = N*D                          # acquisition timer interval
ECM     = 8*u - SCM - acqu             # ADC completion -> ramp end
```

Checks:

- `pa_guard > 0`, `SCM > 0`, `ECM > 0`. DS 3.4.1 is authoritative over the reversed inequality printed in Table 16/17 (see the register reference, section 4.2).
- Choose explicit empirical minimum start, PA, baseband recovery and end guards. Require `sstart - reset` to cover post-reset settling; `SCM` to cover PLL settling; `ECM` to cover acquisition completion/PAOFF and end transients. The PA-on guard itself must be justified independently of the ADC guard. Convert a specified minimum physical time to `ceil(f_max*t_min)` cycles.
- ADC acquisition including the last conversion fits in the allotted interval if `D >= N_ADC_CONV`; verify actual ADC completion and PAOFF timing on silicon. Last sample trigger at `(N-1)*D` after the first; the DS acquisition budget is `N*D`, not `(N-1)*D`. Do not reclaim that final interval as a guard.
- For a requested N, minimum integer `u = ceil((SCM + N*D + end_guard_ticks)/8)`; validate RTU field and actual end guard after quantization. It is not sufficient to round a floating-point ramp duration to the nearest register count.
- If power sensing is enabled, independently enforce `T_PSSTART <= T_SSTART - 1.3 us` (DS 4.37); the normal RX stream must not switch ADC source. The example model leaves sensing disabled.

Derived frequencies at PLL start, PAON, ADC first trigger, ADC completion and ramp end are `f_rf(0)`, `f_rf(pa_guard)`, `f_rf(SCM)`, `f_rf(SCM+N*D)` and `f_rf(8*u)` respectively. A measured emission margin is still required even if all nominal endpoints fit.

### 4.3 Sample rate and ADC conversion budget (DS 4.4, 8.3-8.5)

```text
fs           = f / D                        # samples/s
N_samp       = 4 * 2^STC                    # STC 0..3
N_conv       = 16 + MSB_CTRL               # MSB_CTRL 0/1; conservative
N_track      = 8 * (2^TRACK_CFG - 1)        # TRACK_CFG 0..3 -> 0/1/3/7 tracking
N_ADC_CONV   = N_samp + N_conv + N_track
```

| STC | Sample cycles | Sampling time at 80 MHz |
| ---: | ---: | ---: |
| 0 | 4 | 50 ns |
| 1 | 8 | 100 ns |
| 2 | 16 | 200 ns |
| 3 | 32 | 400 ns |

Require `20 <= D <= 1023`, `D >= N_ADC_CONV`, `f_max/D <= 4 MS/s`. Maximum advertised sampling rate is not available with every conversion setting. DS 8.5.2 contains an inconsistent cycle-count expression; use the stated 16/17 counts, consistent with the figures and Table 38 (the register reference 4.1). At STC=1, MSB_CTRL=0 and TRACK_CFG=1, 32 cycles are required, so nominal 2.5 MS/s is the throughput limit before added margin. The examples below use 1/2 MS/s. ADC0.ADC_OVERS_CFG=0 and calibrated tracking output are assumed for compatibility with the current unsigned 12-bit FIFO contract. Other conversion settings may be examined arithmetically, but their resolution/coding, settling and noise must be validated before firmware use. Do not change ADC configuration during conversion (DS 8.3).

## 5. Range model and inverse design

### 5.1 Range grid is not detection performance

For a stationary point reflector and ideal linear ramp:

```text
f_b(R) = 2*S*R/c                  # IF beat frequency
B_ADC  = S * N/fs = 8*f*r*N*D/L   # nominal DFT aperture bandwidth
DeltaR = c/(2*B_ADC)              # N-point FFT bin spacing
R[k]   = k*DeltaR
R_Nyq  = c*fs/(4*S) = N*DeltaR/2
```

The real ADC produces a symmetric FFT. Current DSP stores bins `0..N/2-1`, excludes DC and Nyquist from ROI; the last stored positive center is `(N/2-1)*DeltaR`. Nyquist range is an unambiguous static-target sampling bound for one slope, not a guaranteed detectable distance. Hamming window main-lobe broadening, leakage, target RCS, SNR, analog bandwidth, antenna pattern and multipath affect target separation and detection. Zero padding would only densify the grid, not improve physical resolution. At close range the point-target approximation and far-field radar equation may be poor. A single TX/RX cannot independently resolve azimuth/elevation.

For a moving target, include a conservative absolute Doppler allocation `f_D_max` (approximately `2*|v|max*f_RF/c`, with suitable RF bound); an upchirp beat can shift by either sign. Real mixing can fold negative beat frequencies; a single upchirp does not independently resolve range and velocity. Coherent slow-time Doppler processing is outside the present non-coherent mean-power DSP.

The digital ROI is an application selection of bin centers, not a setting of the analog receive path. For valid physical interval `[Rlo,Rhi]` with finite nonnegative bounds and `Rhi > Rlo`:

```text
k_lo = max(1, ceil(Rlo / DeltaR))
k_hi = min(N/2 - 1, floor(Rhi / DeltaR))
```

These formulas describe selection with exact nominal arithmetic. The firmware
instead converts the generated bin fraction by double-precision division
followed by float32 conversion. Its configured bounds and each product
`k*bin_len_m` are float32. Both bounds are inclusive; the upper bound must
not exceed the float32 Nyquist range. The firmware requires at least three
included bins, permits a lower bound of zero (DC still excluded), and never
silently expands the ROI. This is a DSP condition, not a chip constraint.

The host characterization option `--gate-m` uses exact rational bin spacing
and decimal bounds. Near a bin boundary, it can select different indices
from the firmware even for the same nominal meter interval. For example,
with `lab-b-hpf40-tx31` and lower bound 0.62294537 m, the firmware includes
bin 20 (rounded float32 center 0.6229453682899 m), whereas the exact
rational gate excludes it (center approximately 0.6229453672727 m).
For the captured firmware ROI, omit `--gate-m` and use the recorded
`first_bin` and `last_bin` indices rather than recomputing them from meters.
See [RF characterization](rf-characterization.md#73-rf-identity-and-spectral-statistics).

The RF design tool's `range_max_m > range_min_m >= 0` requirement and
last-positive-bin check at the fast clock are conservative planning
constraints, not a firmware ROI validator. For clock tolerance and
bin-edge effects, derive worst-case range calibration bounds separately.

### 5.2 Useful IF interval

Introduce an upper beat allocation `F_if_hi` and optionally a lower allocation `F_if_lo`, both in Hz. These are **requirements based on characterized analog performance**, not simply the programmed filter cutoff frequencies. `F_if_hi < f_min/(2*D)` with guard below Nyquist; a low-pass filter provides finite attenuation, so separate alias rejection tests are required. If a positive beat floor is required at `Rlo > 0`, impose:

```text
2*S_min*Rlo/c - f_D_max >= F_if_lo
2*S_max*Rhi/c + f_D_max <= F_if_hi
```

The lower inequality is optional, not a requirement that every target lie above the HPF -3 dB point. Use a target-SNR criterion after analog characterization. HPF affects the useful amplitude, not the sampled frequency grid. A strong reflector outside the digital ROI still contributes to ADC loading.

### 5.3 Inverse design procedure

For a fixed clock contract, supported `N`, ADC divider `D`, requested minimum sampled bandwidth `B_goal` (or `B_goal=c/(2*DeltaR_goal)`), RF envelope `[Flo,Fhi]`, edge guard `G`, IF allocation and timing policy:

1. Validate ADC conversion rate and format, choose start/PA/ADC/reset/end guards and compute `u` from section 4.2. Validate every field width.
2. Compute the smallest integer positive `r` which meets `B_goal` at `f_min`:

   ```text
   r_min = ceil(L*B_goal / (8*f_min*N*D))
   ```

   If a beat floor is specified, also require `r >= ceil(L*c*(F_if_lo+f_D_max)/(16*f_min^2*Rlo))`. Use the larger lower bound. If a minimum slope cannot meet the IF upper limit, increasing it cannot solve that conflict.
3. Check `S(f_max) <= 400 MHz/us`, useful IF upper bound and last stored positive bin. For a fixed IF upper edge and `Rhi`, the slope must be <= `c*(F_if_hi-f_D_max)/(2*Rhi)`. Quantization must not cross this bound.
4. Quantize the lowest guarded start frequency upward:

   ```text
   q = ceil(L * ((Flo+G)/(8*f_min) - K))
   ```

   Check signed 24-bit range, `f_rf(0,f_min) >= Flo+G`, `f_rf(8*u,f_max) <= Fhi-G`, and full `B_ramp(f_max) <= 5.6 GHz` (or a smaller verified rail-dependent limit). Quantization must be checked after encoding. If a design calls for a different center frequency, search within the feasible FSU interval rather than reducing a guard.
5. Verify frame, FIFO, host and DSP budgets from sections 7-8. If constraints conflict, report the reason; search alternative N, D, B_goal, slope or cadence only within user-approved design requirements. Do not silently relax the requirements or RF guard.
6. Record exact fields and nominal/clock-corner outputs as one profile contract; independently validate the complete register encoding, power-state schedule and actual RF behavior before issuing a list to firmware.

For a fixed N and B_ADC, changing D changes `S` and IF frequencies approximately inversely, but `DeltaR` and `R_Nyq` are nearly unchanged (apart from integer RSU quantization). This is an important lever: faster sampling and a steeper ramp move close-target beat signals higher relative to HPF, but also move distant-target signals closer to AAF attenuation, and use more of the ramp span for fixed-time settling guards. A larger N at the same B_ADC increases the theoretical range bound, with more RAM, data transfer and DSP work. Reducing B_ADC extends the sampled range at the cost of coarser bins; detection at very close range can worsen because the beat falls lower into the HPF response.

## 6. Analog signal path and characterization contract

DS 7.1-7.2, 4.18-4.20. The nominal IF path is mixer -> AC coupling/HPF and first gain stage -> VGA -> four-pole AAF -> unity-gain ADC driver -> ADC. The independent settings must not be collapsed into one arbitrary gain code.

| Control | Encodings | Physical interpretation / limitation |
| --- | --- | --- |
| TX1_DAC | 0..31 | Monotonic intended power setting, not a calibrated dBm scale; TX1_EN separately controls enable. |
| HP1_GAIN | 0 / 1 | 30 / 18 dB first-stage gain. |
| VGA_GAIN1 | 0..6 | 0..30 dB nominal in 5 dB steps (actual step tolerance per DS Table 35). Code 7 reserved. |
| HPF_SEL1 | 0..4 | 20, 40, 80, 140, 160 kHz nominal -3 dB; codes 5..7 reserved. |
| ABB1_AAF_CTRL | 0 / 1 | Lower nominal 600 kHz selection (actual typ. 500 kHz, 450-650 kHz) / 1 MHz. |

First-stage and VGA controls affect different overload points. Nominal voltage gain for the combined IF stages is `10^((G1+Gvga)/20)`, valid only for a linear unsaturated path at a frequency within the passband. Actual gain versus frequency and temperature must be measured; do not treat mixer gain or TX DAC code as equivalent to IF gain. The AAF is not a brick-wall filter. Neither HPF order nor the complete transfer function may be assumed from cutoff frequency alone.

A nominal cutoff frequency `F_hpf` maps to `R_hpf=c*F_hpf/(2*S)`, the static-target -3 dB distance for the HPF alone. It is not a hard detection minimum. Analog transfer at a range also depends on the AAF, mixer and ADC driver. The hardware can be overloaded by leakage, clutter or targets outside the selected digital ROI. Reducing VGA may not resolve upstream clipping.

Establish a measured usable IF interval and gain policy using a repeatable background/reflector setup (see [RF characterization](rf-characterization.md)). Compare one analog
setting at a time using compatible generated profiles. CW and internal
RF/IF test-tone acquisition are outside the module's supported modes. For each configuration retain full raw ADC, power spectrum, min/max/mean, rail counts, target response and background/noise statistics. Check low and high target return, rail headroom and distortion; zero rail samples alone does not establish linearity. Repeated lower-rail codes and a repeatable intra-chirp waveform do not identify which analog stage or other mechanism is responsible. Do not infer the final gain from one capture.

## 7. Wake-up, frame and power-state timing

### 7.1 Timer encodings and minimum-time selection

For multipliers (WU, INIT0, INIT1, SED, FED), `ticks(n,m)=1` when `n=0`, otherwise `8*n*2^m + m + 3` (DS register formulas). Choose the representable value >= requested count, closest from above; ties use the smaller multiplier. For nonzero count request `x > 1`, enumerate all allowed `m`, compute `n=max(1,ceil((x-m-3)/(8*2^m)))`, discard out-of-width `n`, and select the smallest realized count. Do not assume every integer delay is representable.

| Timer | n maximum | m maximum | Reference |
| --- | ---: | ---: | --- |
| WU | 255 | 15 | DS 4.45 |
| INIT0 | 127 | 3 | DS 4.28: seven-bit field, despite inconsistent 255 in field prose |
| INIT1 | 255 | 3 | DS 4.25 |
| SED | 255 | 31 | DS 4.36 |
| FED | 255 | 31 | DS 4.26 |

Additional timing rules for deep sleep startup (DS 3.3, 4.13, 4.25, 4.28, 8.4-8.5):

- Wake delay must cover delayed bandgap enable and settling. DS Table 38/39 lists up to 1000 us for bandgap wake-up. Use a conservative physical time budget, rather than assuming nominal timer settings guarantee settling.
- INIT0 must exceed T_PLL_ISOPD and T_MADCEN; DS recommends >=70 us after wake-up. INIT1 must exceed T_DIVEN; DS recommends >=15 us. Actual minimums depend on PLL and power gating.
- Startup calibration with DSCAL=0: `N_SUCAL=1792*2^STC+896*MSB_CTRL+1569`, plus ADC wake-up 660 clocks (Table 38). Include delayed MADC enable, common-mode setup and additional margin. The nominal `INIT0+INIT1` timer sum minus delayed enable must allow this time; that condition alone does not prove correct gating or calibration completion.
- PLL lock must be independently assessed. The fixed LOCKFORC=1 means the lock signal is forced high; simply increasing delays cannot certify lock. Do not speculate about undocumented PLL/power writes, remove them, change clock source or independently alter PLL loop parameters in this model.

Other fixed delay encodings: `T_END=8*TR_END+5` cycles, `T_EDU/EDD=2` cycles if zero else `8*n+5`, fast down FSDNTMR=5 -> 6 cycles (the register reference). These and the power-state transitions require measured verification. Use the actual field formulas rather than a single common timer expression for all fields.

### 7.2 Single-shape frame model

In the supported mode, one sawtooth per shape group, `REPCS=REPS=0`, continuous frame, `FRAME_LEN=M-1`, `MAX_FRAME_CNT=0`, PD_MODE=2 between groups and frames. The fixed `REPT=15` is a repetition bound, not an assertion of 32768 chirps per frame. Use the frame length as the group count within this exact single-shape contract.

```text
base = WU + INIT0 + INIT1 + START + 8*RTU
       + END + FSTDN + EDU + EDD          # all in cycles
intra_frame_chirp_ticks = base + SED    # only if M > 1
boundary_chirp_ticks = base + FED
chirp_period_ticks = base + (M == 1 ? FED : min(SED, FED))
frame_period_ticks = M*base + (M-1)*SED + FED
```

FED replaces the final SED; overlapping PA/ADC, gating and divider timing is not added twice. `chirp_period_ticks` (manifest `derived.chirp`, header `BGT60_RF_CHIRP_TICKS`) is the shortest nominal consecutive chirp start interval, including frame boundaries. For M=1 it equals the frame period. This model reproduces the nominal frame metadata (not measured inter-frame latency). For an interchirp/idle rather than deep sleep state, the sequence may omit or change WU/INIT phases; derive its separate path from DS 3.3 before implementing. First-frame startup and stop/restart after BGTD are not steady-state frame intervals.

For a candidate minimum chirp separation `T_chirp_req`, require both `SED` and `FED` to be at least `ceil(f_max*T_chirp_req)-base` (and at least one tick). For a minimum frame period `T_frame_req`, also require `FED >= ceil(f_max*T_frame_req)-M*base-(M-1)*SED` and enforce the service budget below. Quantize SED first, then FED with the maximum of the three lower bounds. Validate the realized minimum chirp separation at the fast clock, the optional maximum frame period and the IRQ timeout budget at the slow clock. Frame rate is `f/frame_period_ticks`. Energy estimates require measured state currents and time in each state; it is not sufficient to equate TX duty cycle with whole-chip power consumption. The reference tool uses configurable minimum periods, an optional maximum frame period and a timeout check, not a general latency/energy optimizer.

## 8. FIFO, SPI and DSP integration constraints

### 8.1 Data and service budget

For the supported no-prefix, one-RX, full-frame read path, two 12-bit ADC samples pack into one 24-bit FIFO word (DS 5.2 and the LL FIFO unpacking contract):

```text
samples  = N*M                       # one RX
W        = samples/2                 # must be integral
payload  = 3*W                       # bytes on SPI
FIFO_CREF = W - 1                    # interrupt on fill > CREF
```

`0 < W <= 2048`. Optional design reserve `H` words gives `W <= 2048-H`; the reference candidates use H=256 (an illustrative margin, not a hardware requirement). N=512/M=8 uses 2048 words and has no capacity reserve; N=512/M=4 uses 1024. The interrupt threshold is programmed by the LL from sample count, not trusted from the original list. Prefix, multiple channels, partial-frame streaming and downchirp data would change the contract; do not enable them in isolation.

At current 16 MHz SPI, ideal lower bound for read wire time = `(4+payload)*8/SPI_HZ` (4-byte command including status; payload alone is not the complete transaction). Excludes bus arbitration, HAL, chip-select delays, DMA, RTOS latency, unpacking and verification. The common STM processes the frame before rearming IRQ. Both data drainage and IRQ rearm must complete within a validated service window; measured frame cadence must match the designed timeout policy.

A conservative example is to require the final `FED` interval by itself (excluding available ramp tail and next startup) to cover the wire time plus a separate measured/assumed host service budget including DSP and IRQ rearm. This is intentionally stronger than just checking average SPI throughput or `DSP_time < T_frame`. FIFO fill and IRQ latency assumptions must be measured; if service overlaps acquisition, check peak backlog over time, not just mean rate. `BGT60_SENSE_FIFO_INTR_TMO_MS` (default and minimum 200 ms) bounds the
semaphore wait in `state_wait_intr()`, including the first FIFO interrupt
after FRAME_START. Account for the radar's first-frame timing, frame
cadence, host scheduling and RTOS tick conversion. Sensor reset,
configuration, the recovery backoff and the 100 ms pre-start delay occur
outside that wait. The model checks the worst-clock frame period plus the
configured IRQ margin against the requested timeout; this is not a bound
on complete startup or recovery latency. Verify the actual wait on target.

### 8.2 Q31 contract and memory

Current DSP: N=256 or 512 (no zero padding), fractional-mean DC removal, ADC scale 2^18, Q31 Hamming, Q31 RFFT and uint64 non-coherent power averaging. The array stores N/2 power bins with raw scale ADC LSB^2 * 2^36. The per-chirp shift requires M a power of two and `BGT60_RF_CHIRP_SHIFT=log2(M)`; changing N, M, D or r requires consistent FFT init, frame counts, power scale/shift, range calculation and diagnostic metadata. The current scale 2^18 must be divisible by N. A different ADC format, window or integration contract needs numerical regression. New profiles cannot be installed by changing just `bgt60_sense_register_list[]`.

| Buffer | Formula (bytes) |
| --- | ---: |
| Q31 window | 4*N |
| Q31 input | 4*N |
| Q31 RFFT output | 8*N |
| uint64_t mean power | 4*N |
| Base DSP heap payload | 20*N |
| Base DSP heap with reference allocator | 20*N + 64 (for N=256/512) |
| Optional moments heap with reference allocator | 16*N + 16 (for N=256/512) |
| Static ADC buffer | 2*N*M |
| Static SPI payload buffer | 3*N*M/2 |

Four base startup allocations (five with `BGT60_SENSE_DSP_MOMENTS=1`).
The reference allocation model rounds each block including a four-byte
header up to 16 B (see [integration](integration.md#6-resource-lifetime-and-target-acceptance)).
The generated profile memory budget covers base DSP only. Actual occupied
heap and payload alignment depend on the verified allocator/linker contract. Free heap is a parent firmware property and must be measured after initialization; it is not available static RAM. A new profile's full SRAM/heap, stack and flash fit require parent linker map and HW logs. In particular, do not infer flash availability from data-buffer sizes: Q31 RFFT real-coefficient tables alone occupy 64 KiB if linked in full. Additional CMSIS/DSP support and chosen FFT length affect flash. The common STM performs no per-frame DSP allocations.

Use actual measured wire, DMA/IRQ, unpacking and DSP times, stack high-water
and service latency for each selected profile. See [diagnostics](diagnostics.md)
for `bgtt`; it reports elapsed RTOS ticks, not CPU utilization or WCET.

## 9. Offline reference results

Run from the root of `bgt60-sense` (64-bit Perl and core modules only):

```sh
./tools/bgt60-model --self-test
./tools/bgt60-model
```

The CLI loads every named profile in `config/profiles.json`, verifies the
encoded fields against its complete request, and reports the modeled
quantities. The mathematical model has no dependency on the encoder.
`BGT60::Model::design()` accepts a hash reference of explicit requests;
ranges are exact `Math::BigRat` objects created by `ratio()`. The CLI also
prints three fixed arithmetic cases. The configurator exposes timing guards,
chirp/frame period limits, the host service allowance and timeout budget.
See [RF profile generation](rf-profile-generation.md) and [host tools](host-tools.md).

### 9.1 Illustrative guarded arithmetic cases

The following arbitrary requirements are chosen solely to expose the tradeoffs; there is no application ROI in these examples. They assume direct 80 MHz, +/-50 ppm (not measured), 100 MHz additional guard at each 57.4/63.0 GHz band edge (not a regulatory/settling certification), suitable VDDLF and other supplies, static targets, no Doppler guard, 400 kHz assumed usable IF upper edge (not measured), no hard IF lower edge. Use N=512, M=4, STC=1, MSB_CTRL=0, TRACK_CFG=1, calibrated ADC, 256 FIFO words reserve, 4.2 ms minimum chirp period and 80 ms minimum frame period. For illustration only, analog settings are TX DAC=15, first gain=18 dB, VGA=15 dB, HPF=20 kHz, AAF low. Those settings are valid encodings, not measured optimum gain or RF output. Host service allowance is the ideal read wire time plus an assumed 20 ms (not WCET).

| Requested property | A | B | C |
| --- | ---: | ---: | ---: |
| Example maximum range (m) | 5 | 2 | 15 |
| Minimum sampled BW (GHz) | 4.8 | 4.8 | 2.0 |
| ADC_DIV | 80 | 40 | 80 |
| Nominal fs (MS/s) | 1 | 2 | 1 |
| Signed FSU | -6450585 | -6450585 | -6450585 |
| RSU | 193 | 385 | 81 |
| RTU | 5281 | 2721 | 5281 |
| Nominal slope (MHz/us) | 9.423828 | 18.798828 | 3.955078 |
| Sampled BW (GHz) | 4.825000 | 4.812500 | 2.025000 |
| Nominal RF start (GHz) | 57.502875 | 57.502875 | 57.502875 |
| Nominal RF end (GHz) | 62.479599 | 62.618036 | 59.591552 |
| Fast-clock RF end (GHz) | 62.482723 | 62.621167 | 59.594532 |
| Worst-clock beat at required max range (kHz) | 314.377 | 250.850 | 395.821 |
| Bin spacing (cm) | 3.106658 | 3.114727 | 7.402283 |
| Nyquist range (m) | 7.953043 | 7.973701 | 18.949844 |
| HPF 20 kHz equivalent (m) | 0.318122 | 0.159474 | 0.757994 |
| Chirp period (ms) | 4.2122625 | 4.2122625 | 4.2122625 |
| Frame period (ms) | 80.3243125 | 80.0683125 | 80.3243125 |

All three start-frequency lower bounds are 57.500000222 GHz at the slow clock. PA after ramp start: 486 ticks (6.075 us nominal); PA-to-ADC: 401 ticks (5.0125 us); SCM=887 ticks (11.0875 us); ECM=401 ticks (5.0125 us). Guards are deliberately illustrative and unqualified. The WU timer is 88585 ticks (1107.3125 us nominal), INIT0=6406 ticks (80.075 us), INIT1=1603 ticks (20.0375 us). Quantized delay parameters `(n,m)` for WU=(173,6), INIT0=(100,3), INIT1=(200,0), SED=(193,7) or (213,7) for B; FED=(161,12) for all. The tool uses fixed delay encodings for bandgap, MADC, PLL isolation, divider and BB reset as explicit model assumptions; these are not independently validated power-state settings. It validates count/timing constraints and assumed numerical bounds, not actual PLL locking, full register map, EMC or RF power state.

N=512/M=4 uses 1024 FIFO words, CREF=1023, 3072 B payload, ideal read wire time 1.538 ms including four command bytes, 10,304 B base DSP heap blocks and 7168 B static ADC+SPI buffers. Optional moments add 8208 B of heap including allocator overhead. The static buffers scale with N*M, whereas the common DSP heap scales with N. Changing M also changes integration statistics; assess resource fit and detection performance for the selected geometry. The illustrative profiles use the same geometry and firmware header contract as all other profiles.

Case B illustrates the benefit of a steeper ramp for close-target IF response at similar range-bin spacing. Case C illustrates why an extended sampled range does not imply good close-range response, or detection at 15 m; that range is merely an input to an IF/grid constraint. A 15 m range request and 4.8 GHz sampled bandwidth with N=512/D=80 and the same IF allocation cannot be satisfied. The model rejects this request instead of silently adjusting bandwidth. Requesting 5.6 GHz sampled bandwidth with the illustrated start/end/edge guards also fails. Increasing N could change that tradeoff, but would exceed the current supported FFT/heap budget and is outside the current firmware contract.

### 9.2 Verification scope

Self-test: all named profile model/encoder comparisons; exact ADC and buffer counts; signed-24 boundary cases; comparison of timer quantizer against exhaustive search for 299 small requests; three feasible arithmetic examples, four chirp-boundary cases (including single-chirp frames), and sixteen incompatible requests covering geometry, divider, FIFO reserve, RF/IF/range limits, analog codes, frame/chirp periods, timeout, settling guards and input representation. All acceptance comparisons in the candidate model are exact integer/rational operations; formatted output is floating-point display only.

The model validates only the restricted arithmetic contract described above. It is not a simulator of analog transfer functions, PLL loop dynamics, FIFO service under actual scheduling, silicon timing, regulatory compliance, or the complete register map. The arithmetic examples are not board tests, RF measurements or complete firmware builds. The candidate calculation does not solve all feasible combinations or optimize a final profile; it rejects incompatible input requirements and provides the constraints used by the profile generator.

## 10. Model limits

The model does not establish hardware qualification. Apply the board, RF,
and integration constraints in [RF profile generation](rf-profile-generation.md)
and [RF characterization](rf-characterization.md). See [signal processing](signal-processing.md)
for the complete DSP and resource contract.
