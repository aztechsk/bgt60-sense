# BGT60UTR11AIP RF profile generation

## 1. Scope

The profile generator is a single-source mechanism that converts explicit
design requests into quantized parameter fields and encodes the complete
40-word register image. Nominal RF and geometry metadata are decoded from that
same image; the required host timeout comes from the design request. All firmware-selectable profiles use the same generated-header
contract and follow the bounded numerical design and fixed-field policy below.
None is RF qualified by generation or compilation alone.

See the [register reference](rf-register-reference.md) for the Infineon
BGT60UTR11AIP datasheet V1.4 (2026-11-11) field descriptions and limitations,
the [RF configuration model](rf-configuration-model.md) for the equations,
and [integration](integration.md) for firmware selection.

## 2. Source of truth and offline workflow

```text
Design requests (external JSON, format 1)
          |
          v
BGT60::Model::design()           exact integer/rational constraint model
          |
          v
config/profiles.json (format 2)  named requests and parameter sets
          |
          v
BGT60::Registers                 bounded field encoder + fixed register policy
          |
          v
40 ordered SPI write words       exact programmed configuration identity
          |
          v
reverse field decode             nominal quantities from encoded fields
          |
          +--> JSON manifest     host metadata, request, exact ratios, word SHA
          +--> C header           initializer + constants
```

All stored profiles use the same `parameters` object containing the 30
encoded integer fields defined by `%layout` in `Registers.pm`. These are
actual quantized values, not rounded dimensional targets: for example `n`
is samples/chirp, `d` is ADC_DIV, `frame_len` is M-1, `hp1` is the first-stage
gain code (0 = 30 dB, 1 = 18 dB), `hpf` is the selector (0..4 correspond to
20/40/80/140/160 kHz) and `vga` is gain in 5 dB steps. The PLL and timer
fields are the exact hardware encodings. See section 3 and the register
field tables in the register reference. All fields are required; there is no raw SPI list,
`type` selector or arbitrary fixed-bit override in the input file.

Every profile also requires its complete `request` object. The encoder
consumes `parameters` and rejects a mismatch against the result of
`candidate(request)`. The request never silently overrides stale
parameters. This reproduces both the design and the exact register list.

The Perl generator uses only core modules, including `Math::BigRat`,
`JSON::PP` and `Digest::SHA`. No implicit fallback defaults, unknown fields,
duplicate JSON keys, floating-point inputs, or arbitrary register writes are
accepted. Request quantities use SI units or the units specified by the field
name. Range requests are exact nonnegative rational strings (e.g. `"1.25"`
or `"5/4"`), and describe assumed IF allocation, not detection performance
or application ROI. Native integer JSON tokens are limited to absolute values
no greater than 2^53-1. Model ratios retain arbitrary precision.

Run from the root of `bgt60-sense`:

```sh
./tools/bgt60-model --self-test
./tools/bgt60-config --self-test
./tools/bgt60-config --profile lab-low
./tools/bgt60-config --profile lab-a --format json > /tmp/lab-a.json
./tools/bgt60-config --profile lab-a --format c > /tmp/lab-a.h
./tools/bgt60-config --check-generated
```

`--profiles PATH` selects another format-2 profile file for generation or
self-test. `--root DIR` selects the project root (and its default profile
file); `--check-generated` always checks the selected root's actual inputs
and the versioned outputs for every named profile (one C header and one
JSON manifest per entry).
It rejects missing or unexpected entries with the respective `.h` or `.json`
extension (case-insensitive extension match, exact filename match) in the
immediate generated directories, as well as differing file contents.
Other extensions are outside the inventory check. Keep temporary exports outside these directories. Errors are fatal, with no valid output
for a rejected request. The manifest remains format 1; input and output
version numbers are separate.

### 2.1 Design a new profile

The design operation is distinct from generation. Make a temporary format-1
request file with the same complete dimensional request fields as the
`request` object of `lab-a`, `lab-b` or `lab-c`. Its structure is
`{"format": 1, "profiles": {"new-name": <complete request object>}}`.
For example, the following extracts the lab-a request, changes only the
VGA gain, and gives the result a new name (all other fields are retained):

```sh
perl -MJSON::PP -0777 -ne '
    $d = decode_json($_); $r = $d->{profiles}{"lab-a"}{request};
    $r->{vga_db} = 10;
    print JSON::PP->new->canonical->pretty->encode({format=>1, profiles=>{"lab-a-vga10"=>$r}});
' config/profiles.json > /tmp/bgt60-request.json
./tools/bgt60-config --design /tmp/bgt60-request.json > /tmp/bgt60-profile.json
./tools/bgt60-config --profiles /tmp/bgt60-profile.json --profile lab-a-vga10 --format c
```

The design output is a format-2 profile file containing the calculated
`parameters` and complete `request` for each requested new name. After
review, add its named profile object to the `profiles` object of the
repository's `config/profiles.json`. Do not replace the repository file
with a single-profile temporary output. There is no second versioned
request file. Generate both artifacts for the new entry:

```sh
./tools/bgt60-config --profile lab-a-vga10 --format c > src/profiles/lab-a-vga10.h
./tools/bgt60-config --profile lab-a-vga10 --format json > config/generated/lab-a-vga10.json
./tools/bgt60-config --check-generated
```

Select the header using `BGT60_SENSE_PROFILE` in the parent `sysconf.h`.
Generation is deterministic and contains no timestamp, absolute path or
platform-dependent formatting. No source-code change or allowlist is needed.
Review RF constraints before enabling acquisition.

Do not put ad hoc generated output or caches into `doc/`, `src/`, `tools/` or
`config/`: `sharepo` hashes these trees recursively. Use a temporary/output directory outside the
hashed trees until a particular output is intentionally versioned for firmware
integration. The generator does not edit the source tree or send SPI commands.

### 2.2 Complete request reference

All 37 fields below are mandatory. Unless stated otherwise, values are JSON
integer tokens (not strings); ranges are exact rational strings as described
above. Time requests use microseconds, not radar-clock counts. The limits
are the generator's admissible input domain, not a guarantee that every
combination is feasible. A request outside the quantized register, clock,
RF, ADC, FIFO or timing constraints is rejected rather than relaxed. See
[RF configuration model](rf-configuration-model.md) for the equations.

#### Geometry and ADC

| Field | Unit | Valid values and constraints |
| --- | --- | --- |
| `n` | samples/chirp | 256 or 512; Q31 FFT length. |
| `m` | chirps/frame | Positive power of two. `n*m <= 4096`; additionally satisfy FIFO reserve. |
| `d` | system-clock cycles/sample | Integer 20..1023, divides 80 MHz exactly; at least the ADC conversion length; `fmax/d <= 4 MHz`. |
| `fifo_reserve_words` | 24-bit words | 0..2047; require `n*m/2 <= 2048 - fifo_reserve_words`. Zero allows full FIFO, not a service guarantee. |
| `stc` | ADC0 code | 0..3, sampling aperture `4*2^stc` clocks. Also affects startup calibration. |
| `msb` | ADC0 code | 0 single, 1 double MSB decision; affects conversion and calibration time. |
| `tracking` | ADC0 code | 0..3, respectively 0/1/3/7 tracking conversions. |

The conservative conversion count is `4*2^stc + 16 + msb + 8*(2^tracking-1)`;
`d` must be at least that count. Nominal sample rate is `80000000/d` Hz.
The supported topology is one RX and one TX, one upchirp per shape group,
with no FIFO prefixes or downchirp samples. ADC encoding and calibration
limitations are described in [the register reference](rf-register-reference.md#41-adc-throughput-and-settling).

#### RF envelope, range and IF allocation

| Field | Unit | Valid values and constraints |
| --- | --- | --- |
| `bw_goal_hz` | Hz | Positive minimum bandwidth during ADC sampling, evaluated at the slow clock; full ramp bandwidth and endpoints must fit the RF envelope. |
| `range_min_m` | m (rational string) | Nonnegative lower design range, strictly below `range_max_m`; positive if a nonzero IF floor is required. |
| `range_max_m` | m (rational string) | Positive upper design range; maximum beat must fit `if_high_hz` and range must not exceed the last positive FFT bin center at the fast clock. |
| `if_low_hz` | Hz | Nonnegative lower beat allocation; 0 disables the lower beat constraint. Less than `if_high_hz`. |
| `if_high_hz` | Hz | Upper beat allocation, greater than both `if_low_hz` and `doppler_guard_hz`, strictly below `fmin/(2*d)`. |
| `doppler_guard_hz` | Hz | Nonnegative absolute Doppler allocation, added to the upper beat estimate and subtracted from the lower. |
| `ppm` | ppm | 0..999, assumed symmetric system-clock tolerance about 80 MHz; not a measured oscillator specification. |
| `edge_guard_hz` | Hz | 0..2799999999, margin at each nominal silicon band edge (57.4 and 63.0 GHz); narrower applicable RF limits still take precedence. |

The model selects a positive quantized slope meeting the bandwidth and any
nonzero lower beat allocation at the slow clock. At the fast clock it checks
slope (at most 400 MHz/us), full PLL ramp bandwidth (at most 5.6 GHz), upper
beat allocation and the last stored positive bin. The nominal silicon band
and bandwidth limits depend on appropriate supplies and other datasheet
conditions. Range inputs are **design constraints**, not application ROI,
guaranteed detection range or a measured IF passband. The firmware's ROI
is independently selected in `sysconf.h`.

#### Analog controls

| Field | Unit | Valid values and constraints |
| --- | --- | --- |
| `tx_dac` | TX1_DAC code | 0..31; 0 is the minimum code, not TX disabled. No calibrated dBm mapping is assumed. |
| `first_gain_db` | dB | 18 or 30; first IF gain stage, not total receiver gain. |
| `vga_db` | dB | 0, 5, 10, 15, 20, 25 or 30; second IF gain stage. |
| `hpf_khz` | kHz | 20, 40, 80, 140 or 160, nominal HPF cutoff. Not a sharp minimum range. |
| `aaf` | ABB1_AAF_CTRL code | 0 (lower nominal 600 kHz selection, typical 500 kHz -3 dB) or 1 (nominal 1 MHz). |

Analog codes do not qualify gain, linearity or noise performance. The IF
allocation above must be independently justified by measurements; it is not
computed from the programmed filter cutoff.

#### Startup, chirp, frame and host timing

| Field | Unit | Valid values and constraints |
| --- | --- | --- |
| `start_us` | us | Positive minimum START delay before the ramp; `TR_START` fits 9 bits. |
| `pa_guard_us` | us | Positive minimum ramp-start to PAON delay; PAEN absolute count includes START, `TR_PAEN` is 1..511. |
| `pa_to_adc_us` | us | Positive minimum PAON to ADC trigger delay; `TR_SSTART` is 0..63. Must also satisfy reset and fixed ADC1 delay guards. |
| `bb_reset_count` | BB_RSTCNT code | 0..63, baseband reset lasts `8*count` clocks from PAON (0 disables reset). |
| `bb_recovery_us` | us | Positive minimum time from end of baseband reset to ADC trigger. |
| `end_guard_us` | us | Positive minimum PLL ramp tail after the N-sample ADC interval; RTU is 1..16383. |
| `wake_after_bg_us` | us | At least 1000; minimum bandgap settling after its delayed enable; determines WU. |
| `init0_us` | us | At least 70; minimum INIT0, also exceeds fixed MADC enable and PLL isolation delays. |
| `init1_us` | us | At least 15; minimum INIT1, increased as needed for divider enable and ADC calibration. |
| `cal_guard_us` | us | At least 1; additional margin after modeled ADC startup and calibration. |
| `end_delay_us` | us | Positive minimum END delay after ramp; `TR_END` fits 9 bits. |
| `chirp_min_us` | us | Positive minimum start-to-start separation of consecutive chirps, including the frame boundary. SED and FED must both meet this floor together with base duration. |
| `frame_min_us` | us | Positive minimum frame period, implemented by choosing FED with the chirp and service constraints. |
| `frame_max_us` | us | 0 disables the upper frame-period limit; otherwise at least `frame_min_us`. Enforced after quantization at the slow clock. |
| `host_service_us` | us | Nonnegative assumed service allowance beyond ideal SPI wire time, including MCU processing/IRQ rearm; FED must cover both. |
| `irq_margin_us` | us | Nonnegative allowance added to the worst modeled frame period for the host wait budget. |
| `irq_timeout_us` | us | Positive; strictly greater than worst modeled frame period plus IRQ margin. At most 4294967295000 us for 32-bit generated milliseconds. |

Minimum physical-time constraints use the fast clock for timer rounding;
upper frame-period and timeout constraints use the slow clock. The encoder
requires `(SSTART_ticks - 80)/fmax >= 1.3 us` for the fixed ADC1 delay. WU,
INIT0, INIT1, SED and FED must fit their multiplier encodings. The complete
nominal frame count must fit uint32_t. In particular, FED replaces the last
SED; a one-chirp frame has no intra-frame chirp interval. A conflicting
minimum chirp separation, maximum frame period or IRQ timeout is rejected.

The ideal SPI wire-time bound is `(4 + 3*n*m/2)*8/16000000` seconds. Host
service and IRQ margins are assumptions to validate on hardware, not measured
worst-case latency. `BGT60_RF_IRQ_TIMEOUT_MS` is `ceil(irq_timeout_us/1000)`.
The parent firmware must configure a wait at least that large and at least
200 ms, representable as a finite FreeRTOS tick count; see
[integration](integration.md) for the conversion contract.

## 3. Register policy and field ownership

The register order and set of addresses match the audited 40-word sequence.
A word is `(address << 25) | (1 << 24) | data24`. The fixed template in
`tools/BGT60/Registers.pm` names every written register. The `%layout` table lists the
30 parameter-dependent fields with address, bit offset, width and signedness.
The encoder checks field completeness, width, overlap, fixed-value masks and
word format, including signed 24-bit PLL encodings. The decoder rejects a
changed address/order or any change to a fixed bit. All parameter-dependent fields are read from `parameters`; new designs
must reproduce exactly the same fields when the model is run on `request`.

### 3.1 Parameter-dependent fields

| Address | Register | Fields | Source / relationship |
| --- | --- | --- | --- |
| 0x01 | ADC0 | STC, TRACK_CFG, MSB_CTRL, ADC_DIV | Request; conversion-time and rate check |
| 0x06 | SFCTL | FIFO_CREF | N*M/2-1; LL overrides during config |
| 0x10 | CSU1_0 | ABB1_AAF_CTRL | Request, encoding 0 or 1 |
| 0x11 | CSU1_1 | TX1_DAC, HP1_GAIN, BB_RSTCNT | DAC code, 18/30 dB first stage, reset count |
| 0x12 | CSU1_2 | HPF_SEL1, VGA_GAIN1 | Discrete cutoff, 5 dB VGA steps |
| 0x2C | CCR0 | TR_END, TR_INIT1, TR_INIT1_MUL | Model, quantized timers |
| 0x2D | CCR1 | TR_START, TR_FED, TR_FED_MUL | Model, quantized timers |
| 0x2E | CCR2 | FRAME_LEN | M-1, endless continuous frames |
| 0x2F | CCR3 | TR_PAEN, TR_SSTART, TR_INIT0, TR_INIT0_MUL | Model, quantized timers |
| 0x30 | PLL1_0 | FSU | Signed 24-bit start word |
| 0x31 | PLL1_1 | RSU | Signed 24-bit positive ramp step |
| 0x32 | PLL1_2 | RTU | Ramp time in eight-clock units |
| 0x33 | PLL1_3 | APU | N ADC samples, no down samples |
| 0x37 | PLL1_7 | TR_SED, TR_SED_MUL | Model, quantized timers |
| 0x60 | WU | TR_TWKUP, TR_TWKUP_MUL | Model, quantized timers |

See the register reference field tables for bit positions and legal encodings. Fixed
bits are not automatically defaults: they are explicit policy values whose
provenance and experimental status are documented below. `model_field_mask`
in the manifest identifies encoder-owned bits; **it is not a hardware RW or
readback mask**. In particular, a zero mask does not establish that a register
may be omitted or safely read back.

### 3.2 Fixed-field policy

All profiles use the same fixed-field template and preserve documented
reserved/reset fields in MAIN, SFCTL and unused PLL shape controls.

| Address / field | Value | Rationale / status |
| --- | --- | --- |
| MAIN bit 10 | 0 | DS reserved reset value |
| SFCTL bit 13 | 1 | DS reserved reset value |
| SFCTL bits 23:20 | 7 | DS reserved reset value |
| PLL2_7, PLL3_7, PLL4_7 | 0x000000 | Unused shapes use documented defaults |
| RFT1 (0x56), SADC_DFT0 (0x5B) | 0x000000 each | Opaque fixed writes; semantics unconfirmed |


The following choices are fixed by the generator policy, but are NOT independently
qualified. The precise values and every field are in the register reference section 3.

| Group | Frozen choice | Open dependency |
| --- | --- | --- |
| MAIN pull-ups, LDO mode | Fixed board-interface controls | Schematic and rail/settling behavior |
| ADC0 fixed controls | No oversampling, BG_TC_TRIM=4, BG_CHOP_EN=0, DSCAL=0 | Temperature trim rationale and calibration readiness |
| PACR1/PACR2 | Fixed PLL loop, regulator settings, LOCKFORC=1, DIVSET=20, fast down | PLL lock/settling, RF envelope and VDDLF |
| CSCI/CSCDS/CSI/CSDS | Fixed isolation, bandgap and power-state sequence | Wake-up/settling; the configuration model timing constants depend on this |
| CSU1 fixed controls | TX1/RX1 LO, VCO, mixer and MADC channel enabled; no sensor test | Ordinary FMCW receive path only |
| CSC1-4 | CS1 enabled, REPCS=0; CSC2-4 disabled, retain fixed nondefault power controls | Inactive-set behavior, no multichannel support |
| CCR0/1/2, PLL1_7 | Continuous one-shape/one-channel-group operation, deep sleep at boundaries, no finite frame count | Nominal FSM accounting, not measured cadence |
| PLL1_2/3/4/5/6 | No down samples/ramp, TR_EDU=TR_EDD=0 | Sawtooth return behavior |
| ADC1 | RX ADC selected, TR_PSSTART=10 (TX sensor inactive) | Guard check retained, separate test mode needed for sensor ADC |
| SFCTL other bits | Standard MISO, no prefix, no LFSR, FIFO DS+idle PD | LL contract, no changes to transport |
| CLK_IN and list order | Direct clock, nominal 80 MHz, fixed order | Confirm oscillator and startup ordering |

The configuration uses a fixed register template and request-derived fields.
Fixed analog and power-state controls require separate characterization. No opaque, reserved, power-rail, or PLL-loop controls are exposed
as ordinary profile inputs. Do not write nonzero test/DFT values. Reset
defaults alone are not a general prescription for enabling a functional
RF path. Do not simultaneously change all the fixed policies on hardware.

## 4. Validation contract

`BGT60::Model::design()` is the arithmetic authority. It checks quantization,
clock tolerance, full ramp envelope/bandwidth, positive slope, sample
conversion duration, start/end and wake/initialization timing, IF allocation,
last positive FFT bin, FIFO reserve and modeled service/timeout budget.
Candidate generation decodes the resulting 40 words and compares the
geometry, PLL words, timing counts, minimum chirp separation, frame period, ADC conversion count,
FIFO threshold and payload geometry against the model. The same decoded words
are the source of nominal RF and geometry metadata, not the original requested
bandwidth or timing. The required host timeout is taken from the request and
rounded up to a whole millisecond; it must fit uint32_t. This prevents a second independent set of rounded values from
silently diverging from the register list.

Additional encoder restrictions:

- Only nominal 80 MHz direct clock, DIVSET=20, the supported single-shape
  topology and supported N=256/512. M must be a positive power of two for
  the shift-before-sum Q31 power integration. No triangle, CW, multi-shape,
  prefix or sensor ADC mode. Only one active profile is selected at compile time.
- The nominal sample rate must be integral (`80000000 % ADC_DIV == 0`) to
  match the firmware's integer sample-rate interface. This is a
  deliberate software restriction, not a silicon limitation. A frame's
  modeled radar-clock count must fit uint32_t.
- The fixed ADC1 power-sense delay is 80 clocks; conservatively require
  `(SSTART_ticks - 80) / fmax >= 1.3 us`, even though that sensor path is
  inactive. The baseband reset must finish before sampling and the configuration model
  additionally checks the requested post-reset recovery interval.
- Documented reserved-bit values at MAIN/SFCTL are preserved;
  remaining fixed choices must match the explicit template. No silent
  clamping of input fields or conversion of invalid fractional encodings.
- The nominal C metadata uses unsigned counts and exact nonnegative
  numerator/denominator ratios where necessary. Signed FSU is separate.
  The range grid uses `c/(2*B_ADC)`, not the programmed total ramp span.

A successful result means arithmetic and encoding consistency under the
specified assumptions. It does NOT mean analog linearity, PLL lock, actual
frequency compliance, ADC headroom, reliable target detection, actual power
consumption, WCET, lossless frame service or available total RAM/flash. The
assumed IF upper edge is a design input, not a measured AAF passband. The
HPF setting is not a sharp distance cutoff. A lower first-stage/VGA/TX
setting is an experimental choice, not proof that clipping will disappear.

## 5. Manifest and C header contract

The JSON output is versioned (`format: 1`). Its `register_sha256_be` is SHA-256
of the 40 ordered unsigned 32-bit SPI words, serialized big-endian (160 bytes).
This identifies the requested list, not the effective readback state or the
actual clock. `encoded_fields` is the decoded set of parameter fields;
`registers` lists addresses, names, 24-bit data, SPI words, and model field
masks. `derived` contains exact nominal metadata: ratios are objects with
integer `num` and positive `den`, plain counts are integers. The `request`
contains the assumed design constraints, including oscillator tolerance and
IF allocation. `assumed_constraint_results` reports the corresponding
nominally bounded RF endpoints, maximum beat frequency, end-margin time,
frame/service estimates and FIFO reserve. The manifest status is
`unqualified` for all generated profiles. Generation does not establish
hardware verification or RF qualification.

The generated C header has only preprocessor constants and a list initializer;
it does not define an object or require a host scripting runtime on the MCU.
Every valid named profile generates the same header contract. The headers
in `src/profiles/` and matching JSON manifests in `config/generated/` are
versioned and checked with `--check-generated`. This is not RF acceptance. The mapping is:

| Quantity | Generated quantity (prefix `BGT60_RF_`) |
| --- | --- |
| `bgt60_sense_register_list[]` | `REGISTER_WORDS` initializer |
| Register count | `NUM_REGS` |
| `FFT_SAMPLES`, `NUM_CHIRPS`, `NUM_SAMPLES_PER_FRAME` | `FFT_SAMPLES`, `NUM_CHIRPS`, `SAMPLES_PER_FRAME` |
| TX/RX antenna counts | `NUM_TX`, `NUM_RX` (both 1) |
| Radar clock, ADC divider, quantized PLL fields | `SYS_CLK_HZ`, `ADC_DIV`, `FSU`, `RSU`, `RTU` |
| Chirp integration shift | `CHIRP_SHIFT`, derived log2(M) |
| Sample rate | `SAMPLE_RATE_HZ`, exact at nominal clock |
| Nominal minimum consecutive chirp separation / frame period | `CHIRP_TICKS / SYS_CLK_HZ`, `FRAME_TICKS / SYS_CLK_HZ` |
| Nominal bin spacing | `BIN_M_NUM / BIN_M_DEN` (meters; cast before division in C) |
| RF endpoint / sampled BW | Separate exact ratios `RAMP_START_HZ_*`, `RAMP_END_HZ_*`, `ADC_START_HZ_*`, `ADC_END_HZ_*`, `SAMPLED_BW_HZ_*` |
| FIFO service limit | `FIFO_WORDS`, `FIFO_CREF`, `LIST_FIFO_CREF`, `FIFO_PAYLOAD_BYTES` |
| Required host timeout | `IRQ_TIMEOUT_MS` (request `irq_timeout_us` rounded up to ms) |
| Power array size | `POWER_BINS` |
| ADC start/end guard | `SCM_TICKS`, `ECM_TICKS` |
| Analog controls | `TX_DAC`, `FIRST_GAIN_DB`, `VGA_DB`, `HPF_KHZ`, `AAF` |
| Array memory budget | `DSP_HEAP_BYTES`, `ADC_BUFFER_BYTES`, `SPI_BUFFER_BYTES` |
| Configuration identity | `PROFILE_NAME`, `REGISTER_SHA256` |

`DSP_HEAP_BYTES` describes the base DSP with reference allocator overhead,
excluding the optional moments array; actual allocator
requirements and raw payload are described in [signal processing](signal-processing.md).
Calculate range from the generated nominal sampled bandwidth and bin fraction.
ROI remains an independent application setting; bounds must be validated
against the positive bin centers and required number of bins for the selected
profile. `BGT60_SENSE_PROFILE` selects the complete generated header for
the shared acquisition STM, independently of algorithm selection. FFT length,
chirp count and all other geometry are derived from that image. The LL/HAL,
STM ownership and startup-only allocation contracts remain.

### 5.1 Diagnostic metadata

BGTD v2 and v3 include the ordered 40-word configuration image, its SHA-256,
explicit nominal clock and exact range-bin fraction, DSP contract, and a
separate metadata FNV-1a hash. The analyzer recomputes the SHA, validates
register geometry and scale with the exact model, and exports decoded
metadata without requiring the profile catalog; the catalog is used only
to resolve a unique matching profile name. V3 additionally exports complex moments. The transmitted register list
is not hardware readback and the nominal clock/range scale is not measured
calibration. See [diagnostics](diagnostics.md).

## 6. Illustrative profiles

The three named requests reproduce the configuration model examples, with every input
explicit in JSON. They use the same candidate fixed-field policy, TX DAC 15,
18 dB first-stage gain, 15 dB VGA, 20 kHz HPF, low AAF selection (code 0),
calibration enabled, STC=1 and TRACK_CFG=1. These are exploratory settings,
not an approved analog sensitivity target. The oscillator +/-50 ppm, 100 MHz
edge guard and 400 kHz useful IF upper edge are assumptions. `range_max_m`
is a constraint in the arithmetic examples, not a demonstrated detection
range. The module imposes no application range requirement; the supplied
requests are illustrative.

| Quantity | lab-a | lab-b | lab-c |
| --- | ---: | ---: | ---: |
| N / M | 512 / 4 | 512 / 4 | 512 / 4 |
| ADC divider / MS/s | 80 / 1 | 40 / 2 | 80 / 1 |
| Requested sampled BW (GHz) | 4.8 | 4.8 | 2.0 |
| Assumed static target range constraint (m) | 5 | 2 | 15 |
| FSU | -6450585 | -6450585 | -6450585 |
| RSU / RTU | 193 / 5281 | 385 / 2721 | 81 / 5281 |
| Sampled BW (GHz) | 4.825 | 4.8125 | 2.025 |
| Bin spacing (cm) | 3.106658 | 3.114727 | 7.402283 |
| Nyquist range (m) | 7.9530 | 7.9737 | 18.9498 |
| HPF 20 kHz equivalent (m) | 0.3181 | 0.1595 | 0.7580 |
| Nominal end margin (ticks) | 401 | 401 | 401 |
| Nominal minimum chirp separation (ms) | 4.2122625 | 4.2122625 | 4.2122625 |
| Nominal frame period (ms) | 80.3243125 | 80.0683125 | 80.3243125 |
| FIFO words / CREF | 1024 / 1023 | 1024 / 1023 | 1024 / 1023 |
| DSP heap / ADC / SPI bytes | 10304 / 4096 / 3072 | same | same |

A/B demonstrate a similar range grid with a different IF mapping for near
objects. C demonstrates reduced bandwidth for a longer nominal range grid.
None fixes the final design. FIFO usage is 50% in all three examples, not a
claim that the actual service deadline is always met. The total RAM, flash and stack budgets
still need the parent linker map and measurements.

Configuration register-word identities (not `sharepo`):

```text
lab-a         b96e92078d90f2187e7c24268bfa60133f04b2821d315a28bad16e0c8f0d8849
lab-b         d8e6b851fe43721f55832055758b40661a276cbde3069784eb537ee6e0cc4ef0
lab-c         740be87e6686eb9403d4da3c811c7d7efeeb2072e782e014686ffd3c6edb744c
```

For example, lab-a requests `CSU1_1=0x14040F`, `CSU1_2=0x000018`,
`PLL1_0=0x9D9267`, `PLL1_1=0x0000C1`, `PLL1_2=0x0014A1`. These are 24-bit
register data; the generator produces the address/write-bit packed SPI words.
The configuration model is the source of timing and PLL encodings; the candidate
metadata is decoded from those actual words. The file names lab-a/b/c are
illustrative, not final short/medium/long application profiles.

## 7. Integration and qualification

Review the complete field encoding, clock and rail assumptions, timing and
FIFO constraints, RF envelope and DSP geometry for any new or changed
profile. Generate and check the matching header and manifest, and select
the header via `BGT60_SENSE_PROFILE`. The firmware FIFO interrupt timeout
must meet the profile's `IRQ_TIMEOUT_MS` requirement as well as the module's
200 ms minimum. The register list is programmed in a stopped/reset state
by the sole sensor owner. No runtime register editing, automatic gain
control or runtime profile switching is supported.

The full configuration readback and post-start SFCTL checks are described in
[diagnostics](diagnostics.md). The encoder's field masks are not hardware
readback masks. Qualification requires the real board and measurements
listed in [RF characterization](rf-characterization.md); model and generator
checks cannot establish PLL lock, RF emission, ADC linearity or scheduling
latency. Run the model and generator self-tests and check the generated files
when changing profiles.
