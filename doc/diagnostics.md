# Firmware diagnostics and BGTD capture protocol

## 1. Scope

The common acquisition STM implements configuration readback, cumulative acquisition statistics,
elapsed service timing and an optional one-shot capture. These mechanisms
verify different properties: the register readback checks masked sensor
configuration, BGTD hashes check the captured image and data, and the host
Float64 regression checks DSP arithmetic. They do not measure actual RF
frequency, true PLL lock, analog linearity or detector performance.
See [integration](integration.md), [signal processing](signal-processing.md)
and [RF register limitations](rf-register-reference.md#6-configuration-limitations).

## 2. RF configuration readback and start check

The LL verifies selected MAIN/SFCTL RW fields and CHIP_ID
while writing a configuration. The common acquisition STM performs an optional masked comparison
of 30 documented addresses in SENSE, DISTANCE, ENERGY and SPACE, after the LL has set the final FIFO
threshold, before IRQ configuration and FRAME_START. It runs after each
full configuration, including recovery, not after every sample or snapshot
restart. `BGT60_SENSE_RF_READBACK` defaults to 1 for all profiles. A separate SFCTL/GSR0
check runs after every FRAME_START, including snapshot restart, regardless
of the full-readback setting; this does not prove the FSM has started.

The whitelist in `check_rf_readback()` covers all 30 encoded parameter
fields plus selected fixed controls, including channel/shape enables, ADC
mode, clock selection and PLL timing. It excludes reserved and command
bits, opaque registers 0x56/0x5B, and the FSM-controlled power bits of
PACR1/PACR2. The actual SFCTL expectation substitutes the final
`BGT60_RF_FIFO_CREF` and standard MISO; it does not blindly compare the
original SPI write image. The generated list already specifies the
full-frame CREF; the LL reapplies the same threshold.

Each read checks transport, GSR0 clock/burst/FIFO errors, MISO mode and
masked value. A mismatch logs address, expected data, observed data and
mask, increments the readback and configuration error counters and returns
to the recovery path. A failure never advances the current
configuration to FRAME_START. Stop repeated reset/retry on the bench and
investigate a failure; do not disable the guard to obtain a capture. A
successful read prints `BGT60UTR: RF readback PASS (30 registers, NAME)`.
The masks are based on the documented fields and still require hardware
verification. The check is not a full register dump or a measurement of
PLL lock, clock frequency, analog gain or RF output. BGTD metadata remains
an image of the selected configuration rather than a live register dump.

No new runtime allocation, task, ADC array or SPI array is introduced by
readback. Its table is const and the check runs in the acquisition task
while the sensor is configured but not running. Verify real logger behavior,
stack margin, FIFO cadence and recovery on hardware.

## 3. Terminal commands and timing

The parent terminal service must serialize command execution. In particular,
paired algorithm dump commands use shared command buffers: critical sections
protect the snapshot copies, not the subsequent output. Concurrent terminal
command invocations must not overwrite those buffers while they are being
printed. The commands do not change the caller's task priority.

The `bgts` command snapshots cumulative diagnostics since MCU boot, including
accepted FIFO blocks, STM recovery/timeout counts, LL and SPI failures,
last native SPI error and GSR0 counters. These are not independent counts of
unique physical errors. The fields are grouped by subsystem:

| Group | Fields | Meaning |
| --- | --- | --- |
| cnt | fifo_read, stm_rst, wait_int_tmo | Accepted FIFO blocks, completed error-reset backoffs, IRQ wait timeouts |
| STM err | init, cfg, fifo_limit, test_mode, start, fifo | Failures in initialization, configuration, threshold, LFSR disable, start/check and FIFO read |
| SPI err | spi, spi_ret | Transport error count and last native SPI error |
| LL err | chip_id, miso_mode, readback, soft_rst_tmo | LL identity, MISO, readback and software-reset timeout events |
| GSR0 err | total, clk, burst, fou, last | GSR0 error events, clock/burst/FIFO overflow-underflow indications, last GSR0 byte recorded by an error event |

The `last` field (`last_gsr0` internally) records the byte supplied with
`XENSIV_BGT60TRXX_DIAG_GSR0`; it is initially zero. It is not a live
register read or the last GSR0 byte from an arbitrary successful transfer.
When either reporter is compiled, `BGT60UTR report: text=... text_err=...
bin=... bin_err=...` gives completed callback attempts and FALSE returns.
Disabled or unregistered channels have zero counts; skipped intervals are
not errors. The acquisition statistics and report counters are copied in
separate critical sections. Each group is a consistent snapshot, but the
complete `bgts` output is not one atomic snapshot across both groups.
These boot-local counters survive gaps and wrap modulo 2^32.

### Optional timing and capture diagnostics

Define `BGT60_SENSE_DIAG 1` in the parent `sysconf.h` to register `bgtd` and
`bgtt` alongside `bgts`, plus `bgtp` in DISTANCE, `bgte`, `bgter` and `bgtec` in ENERGY, or
`bgtsp`, `bgtspr` and `bgtspc` in SPACE. The default is 0; neither additional command nor
per-frame timing statistics are compiled when disabled. The accepted IRQ
timestamp remains available to the selected algorithm in both builds. No additional task or
ADC/power buffer is created; common diagnostic state and a 65-byte hex formatting
buffer have static lifetime. Distance also allocates two result copies at startup
for its separate `bgtp` command (see [Distance](distance.md)). ENERGY allocates
two reference copies for BGTE (see [Energy](energy.md#4-diagnostic-commands)).
SPACE allocates two copies each of the reference and native result for BGSP
(see [Space](space.md#4-diagnostic-commands)).
Command registration may allocate startup memory
through the parent command-line module. No runtime heap allocations are made
by these diagnostics themselves.

`bgtt` reports elapsed RTOS ticks for four intervals of continuous frame
service. The ISR records a tick when it accepts the radar IRQ, before masking
it and giving the semaphore. The task measures:

| Metric | Interval |
| --- | --- |
| `irq_latency` | Accepted IRQ callback to the tick read after successful semaphore take |
| `fifo` | From that tick read through the LL FIFO read, unpacking and accepted-frame bookkeeping, up to DSP start |
| `dsp` | Around `bgt60_sense_process_frame()` |
| `service` | Accepted IRQ callback to the tick read immediately before IRQ rearm, including algorithm processing and due callbacks |

All four statistics use the same count of successful non-snapshot frames.
Failed reads, interrupt timeouts and frames claimed for a snapshot do not
contribute. BGTD still records the captured frame's own DSP ticks in its
selected v2/v3 wire format. Statistics are updated after IRQ rearm using saved
local timestamps, so a new IRQ cannot replace the preceding frame's timing.

Example output (illustrative values, in ticks):

```text
BGTT count=3 hz=500 resumed=1 aborted=0 state=0
BGTT irq_latency last=1 min=0 max=1 mean=0.666 ticks
BGTT fifo last=2 min=1 max=2 mean=1.666 ticks
BGTT dsp last=5 min=5 max=6 mean=5.333 ticks
BGTT service last=8 min=7 max=8 mean=7.666 ticks
```

The timing includes preemption and is quantized by the OS tick. `service`
includes intervening task work but excludes the IRQ enable call itself and
statistics update. It does not measure physical IRQ assertion to callback
entry, frame cadence, pure CPU time or a worst-case execution-time bound.
Unsigned `TickType_t` subtraction handles wraparound provided each measured
interval is shorter than one full tick-counter period. Statistics start at
MCU boot, survive sensor recovery and stop accumulating at UINT32_MAX
observations (last still updates). Before the first observation, all timing
values and count are zero. Means are truncated to three decimal places.
`resumed` counts successful snapshot restart sequences (start transport,
post-start SFCTL/GSR0 checks and IRQ rearm, not proof of a new frame);
`aborted` counts cancelled requests, including restart errors. `state`:
0 idle, 1 pending, 2 dumping/restarting. These are boot counters.

## 4. One-shot capture operation

`bgtd` arms one request and returns immediately to the command task. A second
request while pending or dumping/restarting reports BUSY. The acquisition task
claims the request after a successful frame, DSP and algorithm processing, while the IRQ
is masked. It stops radar generation with the LL FSM reset and explicitly clears
FIFO using the LL FIFO reset, then notifies the algorithm of a DIAG gap.
It dumps the captured ADC, mean-power and optional complex moments
buffers from the same accepted frame. After the dump, the normal start state
clears the interrupt semaphore, disables LFSR, starts frame generation and
checks the post-start SFCTL/GSR0 response and rearms the IRQ; RESUME marks
success of that start sequence, not reception of another frame. No intentional
pause increments the ordinary STM error-reset counter. On an acquisition, stop, FIFO reset or
restart error, the request is aborted through recovery. An END record
may precede an ABORT if restart fails; it still describes the captured frame.
A request issued during recovery can be serviced after successful restart.

**A snapshot intentionally interrupts acquisition.** Frames during that pause
are not recorded. This is diagnostic use only, not a continuous lossless stream
or a measurement of frame loss. The ADC and spectrum remain stable without a
second copy. The dump runs at the normal acquisition task priority and calls
`vTaskDelay(ms_to_os_ticks(BGT60_SENSE_DIAG_ROW_DELAY_MS))` after each record;
the default delay is 10 ms. The nominal pacing depends on the frame geometry.
Each BEGIN/ID/RF/DSP, R/C/A/P, optional M and END record is paced; RESUME is emitted after restart.

| Geometry | v2 records / pacing | v3 records / pacing |
| --- | ---: | ---: |
| 256/4 | 110 / 1.10 s | 238 / 2.38 s |
| 512/8 | 338 / 3.38 s | 594 / 5.94 s |
| 512/4 | 206 / 2.06 s | 462 / 4.62 s |

Actual duration includes tick conversion, scheduling, logging and stop/reset/restart overhead.
At 230400 baud the longest record takes less than 4 ms to transmit without
other output; slower links or concurrent logging may require a longer delay.
There is no terminal delivery acknowledgement. Check the parent logger
statistics (for example `tost` if available) and verify the dump counts/hashes
on the host. A missing/truncated record invalidates the dump.

The 65-byte `diag_hex` buffer formats RF, R, A, P and M rows. The metadata
FNV-1a is calculated incrementally as records are produced. The register
SHA is generated with the profile; SHA-256 is calculated on the host for
validation, not on the MCU. No additional frame, register or power buffer,
task or runtime allocation is needed.

### Paired algorithm snapshots

For DISTANCE, ENERGY and SPACE, request `bgtd`, wait for `BGTD RESUME`,
then invoke the corresponding `bgtp`, `bgte` or `bgtsp` command before
another `bgtd`. Each command prints the locally saved result for the frame
claimed by BGTD, independently of TXT/BIN callback delivery. It does not
process a new frame or interrupt acquisition. Before the first successful
capture, the paired command prints its `EMPTY` record.

The acquisition task publishes the paired snapshot at the successful
stop/FIFO-clear boundary, before applying the algorithm's DIAG gap policy.
A stop or FIFO reset failure leaves the previous snapshot intact. A restart
failure after publication does not erase the new snapshot; check BGTD
completion and restart evidence separately. A later ERROR also leaves the
saved snapshot intact, even if it invalidates a live ENERGY/SPACE reference.
Repeated paired commands print the same historical result until a new
successful capture replaces it. The serialized command copies the snapshot
under a bounded critical section and prints outside it with the configured
row delay. The local snapshot is not an acknowledgement of terminal delivery.

## 5. BGTD v2/v3 wire format

With `BGT60_SENSE_DSP_MOMENTS=0` (default), the emitter uses v2. With
moments enabled, it uses v3, which includes the moments array and its
hash. Both versions use DSP contract 1 and the same P units; v3 also
identifies the moments semantics in
[signal processing](signal-processing.md#21-optional-complex-moments).

All records are whitespace-separated ASCII. The field order is normative.
Unsigned decimal fields fit in uint32. Hex payloads and FNV hashes are
fixed-width hexadecimal (emitter uppercase); ID is exactly 64 lowercase
hex digits. The values within hex payloads have most significant digit first.

```text
BGTD BEGIN 2 frame N chirps roi_first roi_last tick_hz dsp_ticks
BGTD ID register_sha256_be
BGTD RF nominal_sys_clock_hz hex_bin_fraction
BGTD DSP contract adc_scale_shift power_scale_shift chirp_shift
BGTD R register_word_offset hex_register_words
BGTD C chirp min max sum zero_count full_count
BGTD A sample_offset hex_samples
BGTD P bin_offset hex_power
BGTD END frame adc_hash power_hash metadata_hash
BGTD RESUME frame
```

For v3, BEGIN uses version 3 and the following records replace the v2 END
(after all P rows):

```text
BGTD M bin_offset hex_sum_re_sum_im_coherent_power_variance
BGTD END frame adc_hash power_hash metadata_hash moments_hash
```

There is one M row per bin, starting at offset 0, with four consecutive
16-hex-digit 64-bit words (64 hex digits total). The first two are signed
two's-complement sums and the last two are unsigned powers. No per-chirp
complex FFT values or discarded power bits are transmitted. DC is included,
Nyquist excluded, as for P. V3 otherwise uses the v2 records unchanged,
including RESUME. A v2 capture must not contain M rows.

A complete capture has exactly one BEGIN, ID, RF and DSP in that order,
then all R rows, all C rows, all A rows, all P rows, all M rows (v3 only), then END. There is no
additional record between C, A and P. Unrelated terminal messages and asynchronous
ARMED/BUSY acknowledgements may interleave. The RESUME indication is outside
the integrity envelope and is optional for a valid capture. It confirms
start transport, the post-start SFCTL/GSR0 check and IRQ rearm, not the
arrival of another frame. A complete END
followed by restart failure and ABORT is still valid data, without evidence
of successful restart. The frame number is a cumulative software FIFO-block
counter, not a sensor sequence number or timestamp.

### 5.1 Metadata records

| Record | Meaning |
| --- | --- |
| BEGIN | Protocol version, software frame counter, FFT length, chirp count, inclusive ROI bins, OS tick rate and elapsed DSP ticks. |
| ID | SHA-256 of the ordered 40 SPI words, each serialized as big-endian uint32 (160 bytes total). |
| RF | Nominal radar system clock in Hz, followed by two concatenated 16-digit hex uint64 values: numerator and denominator of the reduced range-bin spacing fraction in meters. |
| DSP | Contract ID, input ADC scale exponent, output power scale exponent, per-chirp integration right shift. |
| R | Eight consecutive 32-bit SPI words (64 hex digits), offset measured in words: 0, 8, 16, 24, 32. |

The register list is the exact configuration image supplied to the LL
configuration routine. It is not a readback of current silicon registers.
The subsequent LL operation sets the FIFO threshold to the frame's required
word count, which equals SFCTL.CREF + 1 in the generated list.
LFSR is disabled and the FSM is controlled separately. Neither the ID nor
any hash proves that writes reached the hardware, PLL lock, actual clock,
TX power, gain, filter response, RF qualification or measured range scale.

The host derives ADC divider/rate, PLL slope, sampled bandwidth, nominal
range scale, TX DAC, RX first-stage and VGA gain, HPF/AAF selection, timing,
FIFO geometry and other known fields from the register image using the
`BGT60::Registers` and `BGT60::Model` modules. It verifies the nominal
clock and exact reduced fraction against the independent register-derived
values; it does not accept a mismatched fraction even if its FNV is valid.
The nominal radar clock remains 80 MHz; the OS tick rate is separate.
No host-side catalog is needed to decode the capture. If available, the
validated profile catalog supplies an optional name for a unique matching
register SHA-256. All images must pass the same supported register-layout
and structural checks. This is not a design-request check or proof of RF
qualification. Unrecognized layouts or DSP contracts are rejected.

### 5.2 DSP and array records

DSP contract 1 is the common Q31 pipeline: 12-bit unsigned ADC codes,
exact per-chirp mean removal, input scale 2^18, symmetric Hamming window
with Q31 coefficients and rounded product, forward CMSIS real FFT with
normalization by N, and non-coherent mean power from squared complex
components. Each chirp's power is truncated by a right shift before
accumulation. Output units are ADC LSB^2 * 2^36. The explicit scale fields
must be 18 and 36 and `2^chirp_shift == chirps`. A different algorithm or
normalization requires a reviewed new DSP contract.

Both versions accept the supported 256/512-point FFTs and positive power-of-two chirp
counts up to the 4096-sample FIFO limit, subject to the actual register
layout checks. DC is included in the exported power array; Nyquist is not.
ROI excludes both and must include at least three bins. All supplied profiles have 512/4 geometry. New profiles may use any geometry
that passes the model, register and firmware constraints.

C records retain exact min, max, sum, and counts of codes 0 and 4095 for
each chirp, in chirp order. These are digital rail observations, not proof
of where clipping or saturation occurred in the analog signal path.
A rows contain 16 unsigned 12-bit samples (48 hex digits) in chirp-major
order; P rows contain four unsigned uint64 powers (64 hex digits). Offsets
start at zero and increase by the respective row size. The host recomputes
chirp statistics and checks the exact counts, order and power bound (2^63).

### 5.3 Integrity envelope

The END record has three (v2) or four (v3) independent FNV-1a 32-bit hashes with initial
value 2166136261 and multiplier 16777619; arithmetic is modulo 2^32.
ADC values are uint16 little-endian and
power as uint64 little-endian. The v3 moments hash consumes all bins in M
order, each as two int64 (two's complement) and two uint64 little-endian
words, in the same field order as the ASCII row. The metadata hash consumes the following
canonical binary sequence (not the ASCII representation of entire records):

| Order | Data | Encoding | Bytes |
| --- | --- | --- | ---: |
| 1 | BEGIN values, including protocol version | 8 uint32 LE | 32 |
| 2 | ID | 64 lowercase ASCII bytes, no terminator | 64 |
| 3 | RF nominal clock | uint32 LE | 4 |
| 4 | RF numerator, denominator | 2 uint64 LE | 16 |
| 5 | DSP contract and three shift fields | 4 uint32 LE | 16 |
| 6 | All register words in R order | 40 uint32 LE | 160 |
| | Total | | 292 |

The SHA-256 of the register list is calculated over big-endian words,
independently of the little-endian FNV envelope. C records are validated by
recomputing statistics from the ADC array. END frame must match BEGIN.
The hashes and order checks detect accidental corruption or incomplete
captures; they are not authentication or protection against deliberate
replacement of data and recomputation of the hashes.

## 6. Host operation and export

```sh
tools/bgt60-analyze terminal.log --out-dir /tmp/bgt60-capture
```

The command accepts a saved terminal log containing one or more BGTD v2/v3
captures, including mixed versions. Other protocol versions are rejected. Invalid, missing or incomplete captures and
failed numerical regression yield nonzero exit status. Valid captures may
still be exported from a mixed log that contains a failed capture. Restart
status is reported separately; a missing RESUME is not a data-integrity
failure. The analyzer associates a RESUME only with the most recent valid
END, provided no subsequent BEGIN, ABORT, ERROR or parser error intervenes.
The first RESUME consumes this association even if its frame number does
not match. ARMED/BUSY and unrelated terminal messages do not invalidate it.
A completed capture remains valid after a restart failure. The protocol has
no session identifier; arbitrary concatenation of logs from different boots
can still be ambiguous. Prefer a separate log for each boot. The analyzer independently computes the Float64
Hamming/FFT reference and checks the Q31 numeric tolerances. The
input is read into host memory, not streamed from a live port.

Exports: `*_adc.csv`, `*_power.csv`, `*_power.svg` and `*_meta.json`.
V3 additionally exports `*_moments.csv` with exact signed sums, unsigned
K/D, converted ADC LSB/LSB^2 values, independent Float64 values and error
metrics. Its metadata includes `moments_fnv1a`. Failure of either the
power or moments Float64 checks yields nonzero exit status. V2 has no
moments export or moments hash field in its metadata.
The metadata JSON contains protocol, frame, ROI, elapsed DSP timing,
RESUME status, metadata FNV, DSP contract/scale fields and a nested `rf`
manifest with the complete configuration image and decoded parameters.
The profile name in the console, RF manifest and characterization CSV
is resolved from a unique exact register SHA-256 in `config/profiles.json`
(if present), or in a format-2 catalog explicitly selected with
`--profiles FILE`. A missing catalog, unknown image or ambiguous match
is labeled `unclassified`. The catalog is validated when supplied.
The manifest status is `captured-unqualified`; the design request and
its constraint checks are null because they cannot be recovered from
captured register words. The exact rational physical quantities are
serialized as numerator and denominator. No RF qualification or calibration
is implied.

Integer ADC codes, raw power and register words are preserved exactly.
Float64 reference or formatted floating-point CSV values may differ in
last bits between host architectures and library implementations. Numerical
regression, not a byte hash of floating-point text, is the relevant check.

## 7. Characterization

Both versions support ADC/power characterization. For the additional `--characterize`
files, gate semantics and ADC/spectral metric definitions, see
[RF characterization](rf-characterization.md#7-host-characterization).

A successful capture is not continuous lossless streaming, a hardware frame
sequence guarantee, or proof that acquisition continued after RESUME. Verify
subsequent accepted frames, timing and stack/heap on the actual target.
