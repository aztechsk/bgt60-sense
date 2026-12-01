#
# Model.pm
#
# Author: Jan Rusnak.
# (c) 2026 AZTech.
#

package BGT60::Model;

use strict;
use warnings;
use Math::BigRat ();
use List::Util ();
use constant {
	C => 299792458,
	F => 80000000,
	DIVSET => 20,
	PLL_SCALE => 1 << 20,
	PLL_BASE => 96,
	F_LO => 57400000000,
	F_HI => 63000000000,
	BW_MAX => 5600000000,
	S_MAX => 400000000000000,
	FIFO_WORDS => 2048,
	SPI_HZ => 16000000
};

# check expects two scalar arguments. The prototype prevents list-context regex/grep results.
sub check($$) {
	my ($condition, $reason) = @_;

	die "$reason\n" unless $condition;
}

sub read_file {
	my $path = shift();
	my $data = '';

	open(my $fh, '<:raw', $path) or die "open $path: $!\n";
	while (1) {
		my $n = read($fh, my $buf, 65536);
		die "read $path: $!\n" unless defined($n);
		last if ($n == 0);
		$data .= $buf;
	}
	close($fh) or die "close $path: $!\n";
	return $data;
}

sub ratio {
	my ($num, $den) = @_;
	my $r = Math::BigRat->new($num);

	$r /= $den if defined($den);
	return $r;
}

sub ceil_rat {
	my $r = shift();

	return 0 + $r->copy()->bceil()->bstr();
}

sub field {
	my ($word, $lsb, $width) = @_;

	return ($word >> $lsb) & ((1 << $width) - 1);
}

sub signed24 {
	my $v = field(shift(), 0, 24);

	return $v & (1 << 23) ? $v - (1 << 24) : $v;
}

sub timer {
	my ($n, $m) = @_;

	return $n == 0 ? 1 : 8 * $n * (1 << $m) + $m + 3;
}

sub encode_timer {
	my ($min_cycles, $n_max, $m_max) = @_;
	my $best;

	check($min_cycles >= 0 && $n_max >= 1 && $m_max >= 0, 'invalid timer request');
	return [0, 0, 1] if ($min_cycles <= 1);
	foreach my $m (0 .. $m_max) {
		my $n = List::Util::max(1, ceil_rat(ratio($min_cycles - $m - 3, 8 << $m)));
		next if ($n > $n_max);
		my $count = timer($n, $m);
		$best = [$n, $m, $count] if (!defined($best) || $count < $best->[2]);
	}
	check(defined($best), 'timer request exceeds field capacity');
	return $best;
}

sub adc_cycles {
	my ($stc, $msb, $tracking) = @_;

	check($stc >= 0 && $stc <= 3 && ($msb == 0 || $msb == 1) && $tracking >= 0 && $tracking <= 3,
	      'invalid ADC control encoding');
	# Conservative conversion clocks; DS 8.5.2 is inconsistent.
	return (4 << $stc) + 16 + $msb + 8 * ((1 << $tracking) - 1);
}

sub pll {
	my ($f, $fsu, $rsu, $ticks) = @_;

	return 8 * $f * (PLL_BASE + ratio($fsu + $rsu * $ticks, PLL_SCALE));
}

sub spectrum {
	my ($f, $rsu, $n, $d) = @_;
	my $fs = ratio($f, $d);
	my $slope = ratio(8, PLL_SCALE) * $f * $f * $rsu;
	my $bw = $slope * $n / $fs;
	my $dr = C / (2 * $bw);
	my $nyq = $n * $dr / 2;

	return ($fs, $slope, $bw, $dr, $nyq);
}

sub frame_counts {
	my ($n, $m) = @_;

	check($n > 0 && $m > 0 && $m <= 4096 && ($n * $m) % 2 == 0, 'invalid packed sample count');
	my $words = int($n * $m / 2);
	check($words <= FIFO_WORDS, 'frame exceeds FIFO capacity');
	return ($words, 3 * $words, $words - 1);
}

sub ds_frame {
	my ($base, $sed, $fed, $m) = @_;

	return $m * $base + ($m - 1) * $sed + $fed;
}

sub ds_chirp {
	my ($base, $sed, $fed, $m) = @_;

	return $base + ($m == 1 ? $fed : List::Util::min($sed, $fed));
}

sub buffers {
	my ($n, $m) = @_;
	my $heap = 0;

	$heap += 16 * int(($_ + 19) / 16) foreach (4 * $n, 4 * $n, 8 * $n, 4 * $n);
	return ($heap, 2 * $n * $m, int(3 * $n * $m / 2));
}

sub defaults {
	return {n => 512, m => 4, d => 80, bw_goal_hz => 4800000000, range_max_m => ratio(5),
		if_high_hz => 400000, doppler_guard_hz => 0, range_min_m => ratio(0), if_low_hz => 0,
		ppm => 50, edge_guard_hz => 100000000, fifo_reserve_words => 256, stc => 1, msb => 0,
		tracking => 1, tx_dac => 15, first_gain_db => 18, vga_db => 15, hpf_khz => 20, aaf => 0,
		start_us => 3, pa_guard_us => 6, pa_to_adc_us => 5, bb_reset_count => 16, bb_recovery_us => 3,
		end_guard_us => 5, wake_after_bg_us => 1100, init0_us => 80, init1_us => 20, cal_guard_us => 2,
		end_delay_us => 3, chirp_min_us => 4200, frame_min_us => 80000, frame_max_us => 0,
		host_service_us => 20000, irq_margin_us => 20000, irq_timeout_us => 200000};
}

sub design {
	my $r = shift();
	my $expected = defaults();

	check(ref($r) eq 'HASH' && keys(%$r) == keys(%$expected) && !grep(!exists($r->{$_}), keys(%$expected)),
	      'all request fields must be explicit');
	foreach my $key (keys(%$r)) {
		my $v = $r->{$key};
		if ($key eq 'range_min_m' || $key eq 'range_max_m') {
			check(ref($v) eq 'Math::BigRat' && !$v->is_nan() && !$v->is_inf(),
			      "$key must be an exact rational");
		} else {
			check(defined($v) && !ref($v) && $v =~ /\A-?[0-9]+\z/ && abs($v) <= 9007199254740991,
			      "$key must be an integer within the native input range");
		}
	}
	my ($n, $m, $d) = @$r{qw(n m d)};
	check(!grep($r->{$_} <= 0, qw(start_us pa_guard_us pa_to_adc_us bb_recovery_us end_guard_us end_delay_us
		chirp_min_us frame_min_us irq_timeout_us)), 'invalid design timing policy');
	check($r->{bb_reset_count} >= 0 && $r->{bb_reset_count} <= 63 && $r->{wake_after_bg_us} >= 1000 &&
	      $r->{init0_us} >= 70 && $r->{init1_us} >= 15 && $r->{cal_guard_us} >= 1 &&
	      $r->{host_service_us} >= 0 && $r->{irq_margin_us} >= 0 &&
	      ($r->{frame_max_us} == 0 || $r->{frame_max_us} >= $r->{frame_min_us}), 'invalid design timing policy');
	check($n == 256 || $n == 512, 'only current CMSIS FFT lengths modeled');
	check($m > 0 && !($m & ($m - 1)), 'power integration requires power-of-two chirps');
	check($r->{ppm} >= 0 && $r->{ppm} < 1000 && $r->{edge_guard_hz} >= 0 && $r->{edge_guard_hz} < BW_MAX / 2,
	      'invalid example clock/edge budget');
	check($r->{bw_goal_hz} > 0 && $r->{range_min_m} >= 0 && $r->{range_min_m} < $r->{range_max_m},
	      'invalid measurement requirements');
	check($r->{doppler_guard_hz} >= 0 && $r->{if_low_hz} >= 0 && $r->{if_low_hz} < $r->{if_high_hz} &&
	      $r->{if_high_hz} > $r->{doppler_guard_hz}, 'invalid IF allocation');
	check($r->{if_low_hz} == 0 || $r->{range_min_m} > 0, 'beat floor needs nonzero minimum range');
	check($r->{tx_dac} >= 0 && $r->{tx_dac} <= 31 && ($r->{first_gain_db} == 18 || $r->{first_gain_db} == 30) &&
	      $r->{vga_db} >= 0 && $r->{vga_db} <= 30 && $r->{vga_db} % 5 == 0 &&
	      scalar(grep($_ == $r->{hpf_khz}, 20, 40, 80, 140, 160)), 'invalid analog encoding');
	check($r->{aaf} == 0 || $r->{aaf} == 1, 'invalid analog encoding');
	my $fmin = F * (1 - ratio($r->{ppm}, 1000000));
	my $fmax = F * (1 + ratio($r->{ppm}, 1000000));
	my $conv = adc_cycles(@$r{qw(stc msb tracking)});
	check($d >= 20 && $d <= 1023 && $d >= $conv && $fmax / $d <= 4000000, 'invalid ADC divider or throughput');
	my ($words, $payload, $threshold) = frame_counts($n, $m);
	check($r->{fifo_reserve_words} >= 0 && $r->{fifo_reserve_words} < FIFO_WORDS &&
	      $words <= FIFO_WORDS - $r->{fifo_reserve_words}, 'FIFO reserve requirement not met');
	check($r->{if_high_hz} < $fmin / (2 * $d), 'IF allocation reaches Nyquist');
	my $us = sub { return ceil_rat($fmax * ratio(shift(), 1000000)); };
	my $tr_start = List::Util::max(0, ceil_rat(ratio($us->($r->{start_us}) - 10, 8)));
	my $start = 8 * $tr_start + 10;
	my $tr_paen = ceil_rat(ratio($start + $us->($r->{pa_guard_us}), 8));
	my $paen = 8 * $tr_paen;
	my $tr_sstart = ceil_rat(ratio($us->($r->{pa_to_adc_us}) - 1, 8));
	my $sstart = 8 * $tr_sstart + 1;
	check($tr_start <= 511 && $tr_paen >= 1 && $tr_paen <= 511 && $tr_sstart >= 0 && $tr_sstart <= 63,
	      'chirp timer field overflow');
	check($sstart - 8 * $r->{bb_reset_count} >= $us->($r->{bb_recovery_us}),
	      'insufficient illustrative baseband guard');
	my $scm = $paen + $sstart - $start;
	my $rtu = ceil_rat(ratio($scm + $n * $d + $us->($r->{end_guard_us}), 8));
	check($rtu >= 1 && $rtu <= 16383, 'RTU field overflow');
	my $ecm = 8 * $rtu - $scm - $n * $d;
	# Lower constraints at slow clock; upper constraints at fast clock.
	my $rsu = ceil_rat(ratio($r->{bw_goal_hz}) * PLL_SCALE / (8 * $n * $d) / $fmin);
	if ($r->{if_low_hz}) {
		my $lower = ratio(C, 2) * ($r->{if_low_hz} + $r->{doppler_guard_hz}) / $r->{range_min_m};
		$rsu = List::Util::max($rsu, ceil_rat($lower * PLL_SCALE / (8 * $fmin * $fmin)));
	}
	check($rsu >= 1 && $rsu <= (1 << 23) - 1, 'RSU out of signed 24-bit range');
	my (undef, $slope) = spectrum(F, $rsu, $n, $d);
	my (undef, $s_max, undef, $dr_min) = spectrum($fmax, $rsu, $n, $d);
	my $beat = 2 * $s_max / C * $r->{range_max_m} + $r->{doppler_guard_hz};
	check($s_max <= S_MAX, 'PLL slope limit exceeded');
	check($beat <= $r->{if_high_hz}, 'range/bandwidth demand exceeds allocated IF upper edge');
	check($r->{range_max_m} <= (int($n / 2) - 1) * $dr_min, 'range extends past last positive FFT bin center');
	my $fsu = ceil_rat(PLL_SCALE * (ratio(F_LO + $r->{edge_guard_hz}, 8) / $fmin - PLL_BASE));
	check($fsu >= -(1 << 23) && $fsu <= (1 << 23) - 1, 'FSU out of signed 24-bit range');
	check(pll($fmin, $fsu, $rsu, 0) >= F_LO + $r->{edge_guard_hz}, 'RF lower edge');
	check(pll($fmax, $fsu, $rsu, 8 * $rtu) <= F_HI - $r->{edge_guard_hz}, 'RF upper edge');
	check(pll($fmax, $fsu, $rsu, 8 * $rtu) - pll($fmax, $fsu, $rsu, 0) <= BW_MAX, 'PLL bandwidth limit');

	# Fixed CSCI delays are not qualified power-state settings.
	my ($bg, $madc, $iso, $div) = (386, 257, 834, 65);
	my $wu = encode_timer($bg + $us->($r->{wake_after_bg_us}), 255, 15);
	my $init0 = encode_timer(List::Util::max($us->($r->{init0_us}), $madc + 1, $iso + 1), 127, 3);
	my $cal = 1792 * (1 << $r->{stc}) + 896 * $r->{msb} + 1569;
	my $init1 = encode_timer(List::Util::max($us->($r->{init1_us}), $div + 1,
		$madc + 660 + $cal + $us->($r->{cal_guard_us}) - $init0->[2]), 255, 3);
	my $tr_end = List::Util::max(0, ceil_rat(ratio($us->($r->{end_delay_us}) - 5, 8)));
	check($tr_end <= 511, 'TR_END overflow');
	my $base = $wu->[2] + $init0->[2] + $init1->[2] + $start + 8 * $rtu + 8 * $tr_end + 5 + 6 + 2 + 2;
	my $chirp_delay = List::Util::max(1, $us->($r->{chirp_min_us}) - $base);
	my $sed = encode_timer($chirp_delay, 255, 31);
	my $wire = ratio(($payload + 4) * 8, SPI_HZ);
	my $service = $wire + ratio($r->{host_service_us}, 1000000);
	my $fed = encode_timer(List::Util::max($chirp_delay,
		$us->($r->{frame_min_us}) - $m * $base - ($m - 1) * $sed->[2],
		ceil_rat($service * $fmax)), 255, 31);
	my $frame = ds_frame($base, $sed->[2], $fed->[2], $m);
	my $chirp = ds_chirp($base, $sed->[2], $fed->[2], $m);
	check($chirp >= $us->($r->{chirp_min_us}), 'quantized chirp separation below requested minimum');
	check($r->{frame_max_us} == 0 || ratio($frame) / $fmin <= ratio($r->{frame_max_us}, 1000000),
	      'quantized frame exceeds requested maximum period');
	check(ratio($frame) / $fmin + ratio($r->{irq_margin_us}, 1000000) < ratio($r->{irq_timeout_us}, 1000000),
	      'example IRQ timeout budget exceeded');
	return {n => $n, m => $m, d => $d, fsu => $fsu, rsu => $rsu, rtu => $rtu, scm => $scm, ecm => $ecm,
		start => $start, paen => $paen, sstart => $sstart, base => $base, sed => $sed->[2], fed => $fed->[2],
		chirp => $chirp, frame => $frame, tr_start => $tr_start, tr_paen => $tr_paen,
		tr_sstart => $tr_sstart, tr_end => $tr_end,
		wu => $wu, init0 => $init0, init1 => $init1, sed_fields => $sed, fed_fields => $fed,
		adc_cycles => $conv, fifo_words => $words, fifo_cref => $threshold, wire_s => $wire,
		fmin => $fmin, fmax => $fmax, beat_max => $beat,
		if_hpf_equiv => ratio(C * $r->{hpf_khz} * 1000, 2) / $slope};
}

1;
