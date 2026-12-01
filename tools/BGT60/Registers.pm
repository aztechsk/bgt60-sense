#
# Registers.pm
#
# Author: Jan Rusnak.
# (c) 2026 AZTech.
#

package BGT60::Registers;

use strict;
use warnings;
use BGT60::Model ();
use Digest::SHA ();
use JSON::PP ();
use Math::BigInt ();

# Register order and fixed-field policy: see doc/rf-profile-generation.md.
my %fixed = (
	0x00 => ['MAIN', 0x1C0A20],
	0x01 => ['ADC0', 0x000010],
	0x04 => ['PACR1', 0xE967FD],
	0x05 => ['PACR2', 0x4805B4],
	0x06 => ['SFCTL', 0x70A000],
	0x08 => ['CSI_0', 0x000000],
	0x09 => ['CSI_1', 0x000000],
	0x0A => ['CSI_2', 0x000000],
	0x0B => ['CSCI', 0xD0D9E0],
	0x0C => ['CSDS_0', 0x000000],
	0x0D => ['CSDS_1', 0x000000],
	0x0E => ['CSDS_2', 0x000000],
	0x0F => ['CSCDS', 0x000960],
	0x10 => ['CSU1_0', 0x003C51],
	0x11 => ['CSU1_1', 0x100000],
	0x12 => ['CSU1_2', 0x000000],
	0x16 => ['CSC1', 0x000490],
	0x1D => ['CSC2', 0x000480],
	0x24 => ['CSC3', 0x000480],
	0x2B => ['CSC4', 0x000480],
	0x2C => ['CCR0', 0x003E00],
	0x2D => ['CCR1', 0x000400],
	0x2E => ['CCR2', 0x000000],
	0x2F => ['CCR3', 0x000000],
	0x30 => ['PLL1_0', 0x000000],
	0x31 => ['PLL1_1', 0x000000],
	0x32 => ['PLL1_2', 0x000000],
	0x33 => ['PLL1_3', 0x000000],
	0x34 => ['PLL1_4', 0x000000],
	0x35 => ['PLL1_5', 0x000000],
	0x36 => ['PLL1_6', 0x000000],
	0x37 => ['PLL1_7', 0x000510],
	0x3F => ['PLL2_7', 0x000000],
	0x47 => ['PLL3_7', 0x000000],
	0x4F => ['PLL4_7', 0x000000],
	0x50 => ['ADC1', 0x0A0000],
	0x56 => ['RFT1', 0x000000],
	0x5B => ['SADC_DFT0', 0x000000],
	0x5F => ['CLK_IN', 0x000400],
	0x60 => ['WU', 0x000000],
);
my %layout = (
	stc => [0x01, 6, 2, 0],
	tracking => [0x01, 9, 2, 0],
	msb => [0x01, 11, 1, 0],
	d => [0x01, 14, 10, 0],
	fifo_cref => [0x06, 0, 13, 0],
	aaf => [0x10, 20, 1, 0],
	tx_dac => [0x11, 0, 5, 0],
	hp1 => [0x11, 10, 1, 0],
	bb_reset_count => [0x11, 14, 6, 0],
	hpf => [0x12, 0, 3, 0],
	vga => [0x12, 3, 3, 0],
	tr_end => [0x2C, 0, 9, 0],
	tr_init1 => [0x2C, 14, 8, 0],
	tr_init1_mul => [0x2C, 22, 2, 0],
	tr_start => [0x2D, 0, 9, 0],
	tr_fed => [0x2D, 11, 8, 0],
	tr_fed_mul => [0x2D, 19, 5, 0],
	frame_len => [0x2E, 12, 12, 0],
	tr_paen => [0x2F, 0, 9, 0],
	tr_sstart => [0x2F, 9, 6, 0],
	tr_init0 => [0x2F, 15, 7, 0],
	tr_init0_mul => [0x2F, 22, 2, 0],
	fsu => [0x30, 0, 24, 1],
	rsu => [0x31, 0, 24, 1],
	rtu => [0x32, 0, 14, 0],
	n => [0x33, 0, 12, 0],
	tr_sed => [0x37, 11, 8, 0],
	tr_sed_mul => [0x37, 19, 5, 0],
	tr_wu => [0x60, 0, 8, 0],
	tr_wu_mul => [0x60, 8, 4, 0],
);
my @hpf = (20, 40, 80, 140, 160);

sub register_sha {
	my $words = shift();

	return Digest::SHA::sha256_hex(pack('N*', @$words));
}

sub fixed_values {
	return {map { $_ => $fixed{$_}[1] } keys(%fixed)};
}

sub masks {
	my %used = map { $_ => 0 } keys(%fixed);

	BGT60::Model::check(keys(%fixed) == 40 && keys(%layout) == 30, 'layout count changed');
	foreach my $name (sort keys(%layout)) {
		my ($addr, $shift, $width) = @{$layout{$name}};
		BGT60::Model::check(exists($used{$addr}) && $shift >= 0 && $width > 0 && $shift + $width <= 24,
			"bad layout: $name");
		my $mask = ((1 << $width) - 1) << $shift;
		BGT60::Model::check(!($used{$addr} & $mask), "overlapping field: $name");
		$used{$addr} |= $mask;
	}
	my $fixed = fixed_values();
	foreach my $addr (keys(%used)) {
		my $v = $fixed->{$addr};
		BGT60::Model::check($addr >= 0 && $addr < 128 && $v >= 0 && $v < (1 << 24) &&
			!($v & $used{$addr}), 'fixed data overlaps field or exceeds word');
	}
	return \%used;
}

sub unpack_words {
	my $words = shift();
	my @addresses = sort { $a <=> $b } keys(%fixed);
	my %r;

	BGT60::Model::check(@$words == 40, 'wrong register count');
	foreach my $i (0 .. $#addresses) {
		my $w = $words->[$i];
		BGT60::Model::check($w >= 0 && $w <= 0xFFFFFFFF && ($w & (1 << 24)), 'invalid SPI word/write bit');
		BGT60::Model::check(($w >> 25) == $addresses[$i], 'register order/address changed');
		$r{$addresses[$i]} = $w & 0xFFFFFF;
	}
	return \%r;
}

sub encode {
	my $values = shift();
	my $r = fixed_values();

	BGT60::Model::check(keys(%$values) == keys(%layout) && !grep(!exists($values->{$_}), keys(%layout)),
		'missing or unknown encoded field');
	masks();
	foreach my $name (keys(%layout)) {
		my ($addr, $shift, $width, $signed) = @{$layout{$name}};
		my $v = $values->{$name};
		my ($lo, $hi) = $signed ? (-(1 << ($width - 1)), (1 << ($width - 1)) - 1) : (0, (1 << $width) - 1);
		BGT60::Model::check(defined($v) && !ref($v) && $v =~ /\A-?[0-9]+\z/ && $v >= $lo && $v <= $hi,
			"$name outside field width");
		$r->{$addr} |= ($v & ((1 << $width) - 1)) << $shift;
	}
	return [map { ($_ << 25) | (1 << 24) | $r->{$_} } sort { $a <=> $b } keys(%$r)];
}

sub decode {
	my $words = shift();
	my $r = unpack_words($words);
	my $fixed = fixed_values();
	my $masks = masks();
	my %values;

	foreach my $addr (keys(%$masks)) {
		BGT60::Model::check(($r->{$addr} & ~$masks->{$addr}) == $fixed->{$addr},
			"fixed bits changed: $fixed{$addr}[0]");
	}
	foreach my $name (keys(%layout)) {
		my ($addr, $shift, $width, $signed) = @{$layout{$name}};
		my $v = BGT60::Model::field($r->{$addr}, $shift, $width);
		$values{$name} = $signed && ($v & (1 << ($width - 1))) ? $v - (1 << $width) : $v;
	}
	return \%values;
}

sub profile_words {
	my ($name, $profile) = @_;
	my $words = encode($profile->{parameters});

	BGT60::Model::check(exists($profile->{request}), "$name: missing design request");
	my $expected = candidate($profile->{request});
	BGT60::Model::check(pack('N*', @$words) eq pack('N*', @$expected),
		"$name: parameters do not match design request");
	return $words;
}

# Catalog labels are optional; the register image remains the capture authority.
sub profile_names {
	my $profiles = shift();
	my %names;

	foreach my $name (sort keys(%$profiles)) {
		my $sha = register_sha(encode($profiles->{$name}{parameters}));
		# An image shared by multiple names cannot identify a unique profile.
		$names{$sha} = exists($names{$sha}) ? undef : $name;
	}
	return \%names;
}

sub candidate {
	my $r = shift();
	my $p = BGT60::Model::design($r);

	BGT60::Model::check($r->{irq_timeout_us} <= 0xFFFFFFFF * 1000, 'C profile requires 32-bit timeout in ms');
	BGT60::Model::check(BGT60::Model::F() % $r->{d} == 0, 'C profile requires integer nominal sample rate');
	BGT60::Model::check(BGT60::Model::ratio($p->{sstart} - 80) / $p->{fmax} >= BGT60::Model::ratio(13, 10000000),
		'fixed ADC1.TR_PSSTART violates 1.3 us guard');
	my ($hp) = grep { $hpf[$_] == $r->{hpf_khz} } 0 .. $#hpf;
	my $v = {map { $_ => $r->{$_} } qw(stc tracking msb d aaf tx_dac bb_reset_count n)};
	@$v{qw(fifo_cref tr_end tr_start tr_paen tr_sstart fsu rsu rtu)} =
		@$p{qw(fifo_cref tr_end tr_start tr_paen tr_sstart fsu rsu rtu)};
	@$v{qw(hp1 hpf vga frame_len)} = ($r->{first_gain_db} == 18 ? 1 : 0, $hp, int($r->{vga_db} / 5), $r->{m} - 1);
	foreach my $name (qw(init0 init1 wu sed fed)) {
		my $t = $p->{$name eq 'sed' || $name eq 'fed' ? "${name}_fields" : $name};
		@$v{"tr_$name", "tr_${name}_mul"} = @$t[0, 1];
	}
	my $words = encode($v);
	my $decoded = decode($words);
	BGT60::Model::check(!grep($decoded->{$_} != $v->{$_}, keys(%$v)), 'candidate field round-trip mismatch');
	my $derived = derive($words);
	foreach my $name (qw(n m d fsu rsu rtu start paen sstart scm ecm base sed fed chirp frame
		fifo_words fifo_cref adc_cycles)) {
		BGT60::Model::check($derived->{$name} == $p->{$name}, "model/encoded $name mismatch");
	}
	return $words;
}

sub derive {
	my $words = shift();
	my $v = decode($words);
	my ($n, $m, $d) = ($v->{n}, $v->{frame_len} + 1, $v->{d});

	BGT60::Model::check(($n == 256 || $n == 512) && $m > 0 && !($m & ($m - 1)), 'unsupported frame/FFT');
	BGT60::Model::check($v->{rsu} > 0 && $v->{rtu} > 0 && $v->{tr_paen} > 0 && $d >= 20 && $d <= 1023,
		'invalid PLL or ADC timing');
	BGT60::Model::check($v->{hpf} < @hpf && $v->{vga} <= 6, 'reserved analog encoding');
	BGT60::Model::check(BGT60::Model::F() % $d == 0, 'noninteger nominal sample rate');
	my $conv = BGT60::Model::adc_cycles(@$v{qw(stc msb tracking)});
	BGT60::Model::check($conv <= $d, 'ADC conversion too slow');
	my ($fifo, $payload, $cref) = BGT60::Model::frame_counts($n, $m);
	BGT60::Model::check($v->{fifo_cref} == $cref, 'list FIFO threshold mismatch');
	my ($start, $paen, $sstart) = (8 * $v->{tr_start} + 10, 8 * $v->{tr_paen}, 8 * $v->{tr_sstart} + 1);
	my ($scm, $ramp) = ($paen + $sstart - $start, 8 * $v->{rtu});
	my $ecm = $ramp - $scm - $n * $d;
	BGT60::Model::check($paen > $start && $scm > 0 && $ecm > 0, 'ADC outside ramp');
	BGT60::Model::check($sstart >= 8 * $v->{bb_reset_count}, 'ADC during baseband reset');
	my %t = map { $_ => BGT60::Model::timer($v->{"tr_$_"}, $v->{"tr_${_}_mul"}) } qw(wu init0 init1 sed fed);
	my $base = $t{wu} + $t{init0} + $t{init1} + $start + $ramp + 8 * $v->{tr_end} + 5 + 6 + 2 + 2;
	my $frame = BGT60::Model::ds_frame($base, $t{sed}, $t{fed}, $m);
	BGT60::Model::check($frame > 0 && $frame <= 0xFFFFFFFF, 'C profile requires 32-bit frame tick count');
	my ($fs, $slope, $bw, $spacing, $nyq) = BGT60::Model::spectrum(BGT60::Model::F(), $v->{rsu}, $n, $d);
	my ($heap, $adc, $spi) = BGT60::Model::buffers($n, $m);
	my $freq = sub { return BGT60::Model::pll(BGT60::Model::F(), $v->{fsu}, $v->{rsu}, shift()); };
	my $shift = 0;
	$shift++ while ((1 << $shift) < $m);
	return {n => $n, m => $m, d => $d, fsu => $v->{fsu}, rsu => $v->{rsu}, rtu => $v->{rtu},
		sys_clk_hz => BGT60::Model::F(), sample_rate_hz => $fs, slope_hz_per_s => $slope, sampled_bw_hz => $bw,
		bin_m => $spacing, nyquist_m => $nyq, last_bin_m => (int($n / 2) - 1) * $spacing,
		ramp_start_hz => $freq->(0), paon_hz => $freq->($paen - $start), adc_start_hz => $freq->($scm),
		adc_end_hz => $freq->($scm + $n * $d), ramp_end_hz => $freq->($ramp), start => $start,
		paen => $paen, sstart => $sstart, scm => $scm, ecm => $ecm, ramp => $ramp, %t, base => $base,
		chirp => BGT60::Model::ds_chirp($base, $t{sed}, $t{fed}, $m), frame => $frame,
		adc_cycles => $conv, tx_dac => $v->{tx_dac},
		first_gain_db => $v->{hp1} ? 18 : 30, vga_db => 5 * $v->{vga}, hpf_khz => $hpf[$v->{hpf}],
		aaf => $v->{aaf}, bb_reset_count => $v->{bb_reset_count}, fifo_words => $fifo, fifo_cref => $cref,
		list_fifo_cref => $v->{fifo_cref}, fifo_payload_bytes => $payload, samples_per_frame => $n * $m,
		chirp_shift => $shift, power_bins => int($n / 2), dsp_heap_bytes => $heap, adc_buffer_bytes => $adc,
		spi_buffer_bytes => $spi};
}

# The request grammar permits objects, strings and integer tokens only. Preserve token types
# and reject duplicate keys before a hash can silently discard them. JSON::PP decodes strings.
sub json_value {
	my ($text, $depth) = @_;

	BGT60::Model::check($depth <= 8, 'profile JSON nesting too deep');
	$$text =~ /\G[ \t\r\n]*/gc;
	if ($$text =~ /\G\{/gc) {
		my %obj;
		return \%obj if ($$text =~ /\G[ \t\r\n]*\}/gc);
		while (1) {
			BGT60::Model::check(scalar($$text =~ /\G[ \t\r\n]*("(?:[^"\\\x00-\x1f]|\\.)*")[ \t\r\n]*:/gc),
				'invalid JSON object key');
			my $key = JSON::PP->new()->utf8()->allow_nonref()->decode($1);
			BGT60::Model::check(!exists($obj{$key}), "duplicate JSON key: $key");
			$obj{$key} = json_value($text, $depth + 1);
			last if ($$text =~ /\G[ \t\r\n]*\}/gc);
			BGT60::Model::check(scalar($$text =~ /\G[ \t\r\n]*,/gc), 'invalid JSON object separator');
		}
		return \%obj;
	}
	if ($$text =~ /\G("(?:[^"\\\x00-\x1f]|\\.)*")/gc) {
		return [str => JSON::PP->new()->utf8()->allow_nonref()->decode($1)];
	}
	if ($$text =~ /\G(-?(?:0|[1-9][0-9]*))(?=[ \t\r\n,}]|\z)/gc) {
		my $v = $1;
		# Bound native request integers before any shifts/products; rational intermediates remain exact.
		BGT60::Model::check(BGT60::Model::ratio($v)->babs() <= 9007199254740991,
			'integer request exceeds exact native input range');
		return [int => 0 + $v];
	}
	die "invalid JSON value: expected object, string or integer\n";
}

sub read_profile_file {
	my ($path, $format) = @_;
	my $text = BGT60::Model::read_file($path);
	my $data = json_value(\$text, 0);

	BGT60::Model::check(scalar($text =~ /\G[ \t\r\n]*\z/gc), 'trailing JSON data');
	BGT60::Model::check(ref($data) eq 'HASH' && keys(%$data) == 2 && ref($data->{format}) eq 'ARRAY' &&
		$data->{format}[0] eq 'int' && $data->{format}[1] == $format && ref($data->{profiles}) eq 'HASH' &&
		scalar(keys(%{$data->{profiles}})), 'unsupported profile file format');
	foreach my $name (keys(%{$data->{profiles}})) {
		BGT60::Model::check(scalar($name =~ /\A[a-z][a-z0-9-]{0,47}\z/), 'invalid profile identifier');
	}
	return $data->{profiles};
}

sub parse_request {
	my ($name, $raw) = @_;
	my $expected = BGT60::Model::defaults();
	my %r;

	BGT60::Model::check(ref($raw) eq 'HASH' && keys(%$raw) == keys(%$expected) &&
		!grep(!exists($raw->{$_}), keys(%$expected)), "$name: all request fields must be explicit");
	foreach my $key (keys(%$raw)) {
		my $v = $raw->{$key};
		if ($key eq 'range_min_m' || $key eq 'range_max_m') {
			BGT60::Model::check(ref($v) eq 'ARRAY' && $v->[0] eq 'str' &&
				scalar($v->[1] =~ /\A[0-9]+(?:\.[0-9]+|\/[1-9][0-9]*)?\z/),
				"$name: $key must be an exact nonnegative rational string");
			$r{$key} = BGT60::Model::ratio($v->[1]);
		} else {
			BGT60::Model::check(ref($v) eq 'ARRAY' && $v->[0] eq 'int', "$name: expected integer fields");
			$r{$key} = $v->[1];
		}
	}
	return \%r;
}

# Format 1 is the design input grammar, not a stored configuration format.
sub load_requests {
	my $path = shift();
	my $data = read_profile_file($path, 1);
	my %out;

	foreach my $name (sort keys(%$data)) {
		$out{$name} = parse_request($name, $data->{$name});
	}
	return \%out;
}

# All stored configurations use the same encoded-field representation (format 2).
sub load_profiles {
	my $path = shift();
	my $data = read_profile_file($path, 2);
	my %out;

	foreach my $name (sort keys(%$data)) {
		my $raw = $data->{$name};
		BGT60::Model::check(ref($raw) eq 'HASH' && keys(%$raw) == 2 &&
			ref($raw->{parameters}) eq 'HASH' && exists($raw->{request}),
			"$name: expected parameters and a design request");
		my %v;
		foreach my $key (keys(%{$raw->{parameters}})) {
			my $value = $raw->{parameters}{$key};
			BGT60::Model::check(ref($value) eq 'ARRAY' && $value->[0] eq 'int',
				"$name: $key must be an integer token");
			$v{$key} = $value->[1];
		}
		my $profile = {parameters => \%v};
		$profile->{request} = parse_request($name, $raw->{request});
		profile_words($name, $profile);
		$out{$name} = $profile;
	}
	return \%out;
}

sub design_profiles {
	my $requests = shift();
	my %out;

	foreach my $name (sort keys(%$requests)) {
		my $req = $requests->{$name};
		my %input = %$req;
		# Preserve exact range strings in the editable design input grammar.
		foreach my $key (qw(range_min_m range_max_m)) {
			$input{$key} = '' . $req->{$key}->bstr();
		}
		$out{$name} = {parameters => decode(candidate($req)), request => \%input};
	}
	return {format => 2, profiles => \%out};
}

sub exact_json {
	my $v = shift();

	if (ref($v) eq 'Math::BigRat') {
		return {num => $v->numerator(), den => $v->denominator()};
	} elsif (ref($v) eq 'HASH') {
		return {map { $_ => exact_json($v->{$_}) } keys(%$v)};
	}
	return $v;
}

sub manifest {
	my ($name, $words, $req) = @_;
	my $p = derive($words);
	my $mutable = masks();
	my $checks;

	if (defined($req)) {
		my $fmin = BGT60::Model::F() * (1 - BGT60::Model::ratio($req->{ppm}, 1000000));
		my $fmax = BGT60::Model::F() * (1 + BGT60::Model::ratio($req->{ppm}, 1000000));
		my (undef, $smax) = BGT60::Model::spectrum($fmax, @$p{qw(rsu n d)});
		my $wire = BGT60::Model::ratio(($p->{fifo_payload_bytes} + 4) * 8, BGT60::Model::SPI_HZ());
		$checks = exact_json({clock_min_hz => $fmin, clock_max_hz => $fmax,
			ramp_min_hz => BGT60::Model::pll($fmin, @$p{qw(fsu rsu)}, 0),
			ramp_max_hz => BGT60::Model::pll($fmax, @$p{qw(fsu rsu ramp)}),
			max_beat_hz => 2 * $smax * $req->{range_max_m} / BGT60::Model::C() + $req->{doppler_guard_hz},
			min_adc_end_margin_s => BGT60::Model::ratio($p->{ecm}) / $fmax,
			max_frame_s => BGT60::Model::ratio($p->{frame}) / $fmin,
			spi_design_hz => BGT60::Model::SPI_HZ(), wire_s => $wire,
			min_fed_s => BGT60::Model::ratio($p->{fed}) / $fmax,
			fifo_free_words => BGT60::Model::FIFO_WORDS() - $p->{fifo_words}});
	}
	my @registers = map { my $addr = $_ >> 25; {address => sprintf('0x%02X', $addr), name => $fixed{$addr}[0],
		data => sprintf('0x%06X', $_ & 0xFFFFFF), spi_word => sprintf('0x%08X', $_),
		model_field_mask => sprintf('0x%06X', $mutable->{$addr})} } @$words;
	return {format => 1, profile => $name, status => 'unqualified',
		register_sha256_be => register_sha($words), registers => \@registers,
		encoded_fields => decode($words),
		derived => exact_json($p), assumed_constraint_results => $checks, request => exact_json($req)};
}

sub header {
	my ($name, $words, $req) = @_;
	my $p = derive($words);
	my $timeout_ms = BGT60::Model::ceil_rat(BGT60::Model::ratio($req->{irq_timeout_us}, 1000));

	BGT60::Model::check($timeout_ms <= 0xFFFFFFFF, 'C profile requires 32-bit timeout in ms');
	my @lines = ('/**', ' * Generated by tools/bgt60-config; do not edit.',
		" * Profile: $name; RF UNQUALIFIED.", ' */', '',
		'#ifndef BGT60_RF_GENERATED_H', '#define BGT60_RF_GENERATED_H', '');
	push @lines, '#include <stdint.h>', '', "#define BGT60_RF_PROFILE_NAME \"$name\"",
		'#define BGT60_RF_REGISTER_SHA256 "' . register_sha($words) . '"',
		"#define BGT60_RF_IRQ_TIMEOUT_MS (${timeout_ms}U)";
	my @mapping = qw(SYS_CLK_HZ sys_clk_hz ADC_DIV d RSU rsu RTU rtu FFT_SAMPLES n NUM_CHIRPS m
		CHIRP_SHIFT chirp_shift SAMPLES_PER_FRAME samples_per_frame POWER_BINS power_bins FIFO_WORDS fifo_words
		FIFO_CREF fifo_cref LIST_FIFO_CREF list_fifo_cref FIFO_PAYLOAD_BYTES fifo_payload_bytes
		DSP_HEAP_BYTES dsp_heap_bytes ADC_BUFFER_BYTES adc_buffer_bytes SPI_BUFFER_BYTES spi_buffer_bytes
		CHIRP_TICKS chirp FRAME_TICKS frame SCM_TICKS scm ECM_TICKS ecm TX_DAC tx_dac
		FIRST_GAIN_DB first_gain_db
		VGA_DB vga_db HPF_KHZ hpf_khz AAF aaf);
	while (@mapping) {
		my ($key, $value) = splice(@mapping, 0, 2);
		push @lines, "#define BGT60_RF_$key ($p->{$value}U)";
	}
	push @lines, "#define BGT60_RF_FSU ($p->{fsu})",
		'#define BGT60_RF_SAMPLE_RATE_HZ (' . $p->{sample_rate_hz} . 'U)',
		'#define BGT60_RF_NUM_REGS (' . scalar(@$words) . 'U)',
		'#define BGT60_RF_NUM_RX (1U)', '#define BGT60_RF_NUM_TX (1U)';
	foreach my $key (qw(bin_m sampled_bw_hz ramp_start_hz adc_start_hz adc_end_hz ramp_end_hz)) {
		my $q = BGT60::Model::ratio($p->{$key});
		my ($num, $den) = ($q->numerator(), $q->denominator());
		my $limit = Math::BigInt->new('18446744073709551616');
		BGT60::Model::check($num >= 0 && $num < $limit && $den > 0 && $den < $limit,
			'C ratio exceeds uint64_t');
		push @lines, '#define BGT60_RF_' . uc($key) . "_NUM (${num}ULL)",
			'#define BGT60_RF_' . uc($key) . "_DEN (${den}ULL)";
	}
	push @lines, '', '#define BGT60_RF_REGISTER_WORDS { \\';
	push @lines, map { sprintf("\t0x%08XUL, /**< %s */ \\", $_, $fixed{$_ >> 25}[0]) } @$words;
	push @lines, '}', '', '#endif', '';
	return join("\n", @lines);
}

1;
