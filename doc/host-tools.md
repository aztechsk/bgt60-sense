# Host tools

## 1. Runtime requirements

The host tools are executable, extensionless Perl commands with
`#!/usr/bin/env perl` shebangs; modules use `.pm`. They use core Perl
modules only (including Math::BigRat, Math::BigInt, JSON::PP, Digest::SHA
and List::Util). Use 64-bit Perl with floating-point support of at least
64 bits. No Python, external CPAN module or live hardware connection is
required. Firmware builds consume versioned C headers and do not invoke
these tools. Run the examples from the root of `bgt60-sense`. The optional
`bgt60-test` runner also requires a native C compiler; its DSP suite uses
the sibling CMSIS-DSP source tree (see Section 5).

## 2. File organization

| Path | Responsibility |
| --- | --- |
| `tools/bgt60-model` | Nominal arithmetic report and model self-test |
| `tools/BGT60/Model.pm` | Exact arithmetic, timers, ADC/FIFO/PLL model |
| `tools/bgt60-config` | Profile design, register generation, artifact check and self-test |
| `tools/BGT60/Registers.pm` | Strict JSON input reader, field codec, manifest and C header generation |
| `tools/bgt60-analyze` | BGTD v2/v3 parser, integrity checks, independent Float64 FFT and exports |
| `tools/BGT60/Scene.pm` | Independent arbitrary-precision ENERGY/SPACE reduction and Float64 spectrum shapes, BGTE/BGSP validation |
| `tools/BGT60/Peaks.pm` | Independent Float64 peak extraction over exact captured powers, optional BGTP validation |
| `tools/bgt60-test` | Numerical regression runner and RF checks |
| `tools/tests/` | Native C drivers, minimal host declarations and independent numerical references |
| `tools/BGT60/Characterize.pm` | ADC/chirp/histogram and spectral gate characterization |
| `config/profiles.json` | Unified encoded parameter sets and design requests |
| `src/profiles/`, `config/generated/` | Versioned firmware headers and matching manifests |
| `sharepo` | Repository content digest |

## 3. Usage

All four commands accept `--help`. Options are specific to each command:

| Command | Options |
| --- | --- |
| `bgt60-model` | `--self-test`, `--root DIR` |
| `bgt60-config` | One of `--profile NAME`, `--design FILE`, `--self-test`, `--check-generated`; `--profiles FILE`, `--root DIR`, `--format json` or `--format c` |
| `bgt60-analyze LOG` | `--profiles FILE`, `--peaks` or `--check-peaks`, `--check-energy` or `--check-space`, `--out-dir DIR` (with optional `--characterize` and `--gate-m MIN:MAX`) |
| `bgt60-test` | `--dsp`, `--peaks`, `--energy`, `--space`, `--cmsis-dsp DIR`, `--cc COMPILER` |

From the `bgt60-sense` root:

```sh
./tools/bgt60-model --self-test
./tools/bgt60-model
./tools/bgt60-config --self-test
./tools/bgt60-config --profile lab-low
./tools/bgt60-config --profile lab-a --format c > /tmp/lab-a.h
./tools/bgt60-config --profile lab-a --format json > /tmp/lab-a.json
./tools/bgt60-config --profile lab-low --format c > /tmp/lab-low.h
./tools/bgt60-config --check-generated
./tools/bgt60-analyze terminal.log --out-dir /tmp/capture
./tools/bgt60-analyze terminal.log --peaks --out-dir /tmp/peaks
./tools/bgt60-analyze distance.log --check-peaks --out-dir /tmp/distance
./tools/bgt60-analyze energy.log --check-energy
./tools/bgt60-analyze space.log --check-space
./tools/bgt60-analyze terminal.log --out-dir /tmp/characterization --characterize --gate-m 0.30:1.70
```

For `bgt60-config`, select exactly one operation. The accepted combinations
are:

| Operation | `--format` | `--profiles FILE` |
| --- | --- | --- |
| `--profile NAME` | `json` (default) or `c` | Optional |
| `--design FILE` | `json` only | Not accepted |
| `--self-test` | `json` only (prints a test summary) | Optional |
| `--check-generated` | `json` only (prints a check summary) | Not accepted |

`--profiles FILE` selects an alternative format-2 profile catalog.
`--root DIR` selects the project root for `bgt60-model` and
`bgt60-config`; for the latter it sets the default catalog and the
artifact paths checked by `--check-generated`. Design requests do not
use a catalog. `--design FILE` accepts a complete format-1 design request
file and emits format-2 parameter sets. See
[RF profile generation](rf-profile-generation.md) for the design workflow.
Profile and design outputs are produced only after configuration validation.
All valid named profiles use the same C header contract. `--check-generated` checks one header and one manifest for every
name in the selected root's `config/profiles.json`, including the exact
artifact inventory (no unexpected or missing `.h` or `.json`
entries in their respective directories). Configuration validation errors
return nonzero status (1 for rejected requests; 2 for CLI usage errors).
BGTD analysis returns 0 for successful integrity and numerical checks, 1 for
invalid/missing captures or failed numerical regression. Fatal file I/O
errors are reported with a nonzero exit status.

For `--characterize` and `--gate-m` use a fresh output directory and see
[RF characterization](rf-characterization.md#7-host-characterization).
An explicit gate uses exact rational nominal bin centers; it is not a
firmware ROI setting and can differ from float32 ROI selection near bin
boundaries. Without `--gate-m`, characterization uses the captured ROI
indices. A valid snapshot with missing RESUME remains valid; the analyzer
reports restart evidence separately. See [diagnostics](diagnostics.md) for
the capture protocol and export contract. `--peaks` calculates ranked candidates from validated
BGTD v2/v3 power arrays and optionally writes `*_peaks.csv`.
`--check-peaks` also requires a complete matching BGTP record after each
BGTD and returns 1 for any mismatch or missing record. `gap_id` and
`irq_tick` are checked only as uint32 decimal fields; BGTD does not supply
independent values for comparison. See [Distance](distance.md)
for the wire layout and numerical tolerances. `--check-energy` and
`--check-space` require every BGTD capture in the input log to be v3
and to have a complete matching BGTE v1 or BGSP v1 report, respectively.
Standard BGTD analysis accepts mixed v2/v3 logs, but either of these
additional checks rejects a log containing v2 captures or missing pairs.
They verify exact integer powers, reference bounds and validity, and
(SPACE) contiguous zone coverage, exact percentile bins and Float64 shape
agreement. SPACE validation uses the declared zone intervals; it cannot
check them against the parent firmware's configured zone count or cuts.
Neither check can reconstruct reference training inputs or independently
verify frame gap/tick metadata.
See [Energy](energy.md) and [Space](space.md). These options add validation
to the standard BGTD analysis and export. Select the paired validation
option matching the algorithm that produced the log: `--check-peaks` for
DISTANCE, `--check-energy` for ENERGY or `--check-space` for SPACE. The
parser accepts combinations, but every selected paired check must pass for
every capture. `--check-peaks` already includes the candidate calculation
and optional CSV export of `--peaks`; specifying both is redundant.

## 4. Numerical and input contracts

The model uses integers for bounded register fields and clock counts and
Math::BigRat for exact physical ratios, quantization and acceptance bounds.
Math::BigInt values are serialized as JSON numbers, not quoted strings or
approximated doubles. Display formatting alone uses floating-point. Design
input format 1 contains dimensional requests; stored profile format 2
contains encoded integer parameters and the associated complete request
for every profile. The reader rejects duplicate object keys,
unknown fields, incorrect types, floating-point JSON numbers, booleans,
null and unsupported structures in the input fields. Range requests are
exact rational strings. Native integer inputs are limited to absolute values
of 2^53-1 or less; exact rational intermediates have arbitrary precision.
Direct calls to `BGT60::Model::design()` use a complete request hash and
Math::BigRat objects for range fields. Refer to [RF profile generation](rf-profile-generation.md).

The analyzer checks the FNV-1a envelope, exact uint64 powers up to 2^63,
per-chirp statistics, ROI, RF identity/geometry, and independent
radix-2 Float64 FFT agreement. It reads a saved log into host memory, not
an unbounded live stream. When comparing exports of the same capture,
ADC codes, raw integer powers and moment components must be preserved
exactly. Independent integer reductions and percentile indices also
require exact agreement. The Q31 FFT and moment comparison with Float64
uses the tolerances in [signal processing](signal-processing.md), not
bitwise equality. Compare floating-point CSV values numerically; their
last digits may differ across hosts. No host configuration catalog or generated C headers are required for
capture analysis. A validated catalog (default `config/profiles.json` if
present, or explicit `--profiles FILE`) resolves unique profile names by
SHA; otherwise the image is `unclassified`. BGTD v2 and v3 are supported; v3 also validates and exports complex moments.

## 5. Verification commands

```sh
./tools/bgt60-model --self-test
./tools/bgt60-config --self-test
./tools/bgt60-config --check-generated
```

Model self-tests cover nominal arithmetic of every named profile, 299
exhaustive timer quantization cases, three arithmetic examples, four
chirp-boundary cases and sixteen incompatible requests. Generator self-tests cover all named profile round-trips,
140 analog combinations, three additional
geometries and rejection of invalid field/request inputs. Generated checks
compare complete files, not only register SHA. These are offline checks,
not a parent firmware build, analog measurement or RF qualification.

### Native numerical regression

```sh
./tools/bgt60-test
./tools/bgt60-test --dsp
./tools/bgt60-test --peaks
./tools/bgt60-test --energy
./tools/bgt60-test --space
./tools/bgt60-test --cmsis-dsp /path/to/cmsis-dsp --cc clang
```

Without a suite selector, the runner executes the RF self-tests
and generated checks above, followed by DSP, PEAKS, ENERGY and SPACE. `--dsp`, `--peaks`,
`--energy` and `--space` select only the requested numerical suites; they can be combined.
The exit status is nonzero on any build or verification failure. A native
C11 compiler (GCC or Clang, default `cc` or the executable specified by
`CC`/`--cc`) and 64-bit Perl with core modules are required. The DSP suite
compiles the required scalar Q31 transform sources from `../cmsis-dsp`
relative to the module root, or `--cmsis-dsp DIR`. This is the CMSIS-DSP
module root containing `src/Include`, `src/PrivateInclude` and
`src/Source`, not an installed target library. PEAKS, ENERGY and SPACE require no CMSIS-DSP.
All compiler arguments are passed directly, without shell expansion.
Build products and synthetic inputs are temporary files outside the
repository; no hardware logs or generated results are stored in the tree.

The DSP suite compiles the production `bgt60_sense_dsp.c` for every
supported N/M geometry (256 with M=1/2/4/8/16 and 512 with M=1/2/4/8),
with MOMENTS both disabled and enabled. It tests deterministic DC,
impulse, multi-tone, fractional-bin, varying chirp phase, low-amplitude,
rail and pseudo-random ADC inputs against an independent Float64 FFT.
The contract-1 amplitude and report-error limits apply in both builds. P must also agree bit for bit between the two native builds.
A test-only FFT adapter records the actual CMSIS complex outputs and
injects full-range Q31 components in separate arithmetic stress cases.
The reference computes bounded integer powers and signed sums exactly;
`Math::BigInt` evaluates the untruncated sum of powers and the independent
coherent-power and variance formulas without intermediate overflow. The
stress cases do not pass through the real FFT and do not claim ADC-to-FFT
validity. The synthetic profile headers describe geometry only, not a
programmable RF register image.

The PEAKS suite compiles `bgt60_sense_peaks.c` and compares its output
against `BGT60::Peaks::reference()`. It covers inclusive ROI boundaries,
strict maxima, plateaus, ties, zero neighbors, large integer powers,
capacity limits and invalid arguments. Count, rank, bin, method and raw
power must agree exactly; fractional fields use the same numerical
tolerances as BGTP validation. Unused output entries must remain intact.

The ENERGY suite compiles `bgt60_sense_power.c` for all nine DSP
geometries. It checks exact reference accumulation, per-bin change
quotient/remainder pairs and ROI reductions against
an independent Math::BigInt oracle, including invalid references, all allowed
reference lengths, ROI bounds, fractional carries, identical sums and opposite
full-range Q31 components. Independent synthetic fields stress arithmetic
bounds; they need not represent an achievable physical spectrum. The test
does not simulate reference requests, scheduling or gap handling. See
[Energy](energy.md) for the numerical and lifecycle contracts.

The SPACE suite compiles the production zone and shape kernel for all nine
DSP geometries, comparing its global powers to the production ENERGY reduction
and both global and zonal powers to an independent Math::BigInt oracle. It
checks all reference lengths, 1..8 zones, equal and explicit boundaries,
invalid layouts, zero and fractional-only spectra, full-range stress,
exact percentile ties and long spectra with uniform, near-uniform,
dominant-bin and high-dynamic-range weights. Float64 shape tolerances are
specified in [Space](space.md#2-numerical-contract). Synthetic arithmetic stress cases
need not describe an achievable RF spectrum.

Only minimal type, allocation, fatal-error and message declarations are
provided by the native drivers; no FreeRTOS scheduler or HAL is simulated.
These are numerical regression checks, not target qualification. Target
builds, real-time behavior, memory usage, hardware acquisition, recovery,
and logging are evaluated on the target. Native scalar CMSIS results
need not be bit-identical to ARM-optimized FFT results.

## 6. Repository synchronization

`sharepo` hashes the explicit root files `LICENSE`, `Makefile`, `README.md`, `bgt60-sense.hzp`, `sharepo`, and every regular file recursively under `src/`, `doc/`, `tools/` and `config/`, excluding `.DS_Store`, AppleDouble `._*`, and files inside `.svn` or `.git` directories. All four directories are required. Keep build products, caches and ad hoc generated reports outside the hash scope.

The manifest is sorted by relative path using `LC_ALL=C`. Each line contains a lowercase SHA-256 digest, two ASCII spaces, the original relative path and a newline. SHA-256 of those manifest bytes is printed as a single hexadecimal digest. Hashing via standard input avoids filename-escaping differences between `shasum` and GNU `sha256sum`; the format is stable across the two supported hash backends. Renaming or editing a hashed file changes the digest even if firmware is unchanged.

Run `./sharepo` in either project copy (or invoke it by its path); compare the resulting single digest. The file set includes uncommitted regular files in these directories, so a dirty copy is detected, not normalized to SVN HEAD. File bytes and paths are covered, not permissions, directory timestamps, empty directories, symlink targets, files elsewhere in the parent project or the state of external submodules. Filenames must not contain newline characters. An unreadable/missing required file or failed manifest/hash operation is an error, not a valid partial digest. SVN/export tooling must include `doc/`, `tools/`, `config/` and the executable `sharepo`.

Preserve executable permissions for `sharepo` and all four CLI commands
(`svn:executable` in SVN). Keep generated reports and capture logs outside
the hashed trees unless deliberately included in a source release.
