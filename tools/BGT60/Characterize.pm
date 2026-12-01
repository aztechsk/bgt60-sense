#
# Characterize.pm
#
# Author: Jan Rusnak.
# (c) 2026 AZTech.
#

package BGT60::Characterize;

use strict;
use warnings;
use BGT60::Model ();
use List::Util ();
use POSIX ();

use constant {
	ADC_MAX => 4095,
	ADC_MID => 2048,
	GUARD_CODES => 64,
	HIST_WIDTH => 64,
	POWER_SCALE => 1 << 36,
};

my @adc_fields = qw(samples min_code max_code mean_code offset_from_2048_lsb ac_rms_lsb peak_to_peak_lsb
	low_headroom_codes high_headroom_codes p01_code p50_code p99_code zero_count full_count rail_pct
	low_guard_count high_guard_count max_zero_run max_full_run);
my @chirp_fields = ('chirp', @adc_fields, qw(corr_to_chirp0 rms_delta_to_chirp0_lsb));
my @summary_fields = (qw(capture frame protocol profile register_sha256 resume_seen dsp_regression fft_n chirps
	nominal_rf_source nominal_sample_rate_hz nominal_bin_m tx_dac first_gain_db vga_db hpf_khz aaf_selection
	roi_first roi_last dsp_ticks tick_hz), @adc_fields, qw(mean_span_lsb min_chirp_ac_rms_lsb max_chirp_ac_rms_lsb
	corr_defined_chirps min_corr_to_chirp0 max_rms_delta_to_chirp0_lsb positive_median_bin_power_adc_lsb2
	gate_mode gate_min_m gate_max_m gate_status gate_first gate_last gate_bins gate_power_sum_adc_lsb2
	gate_median_bin_power_adc_lsb2
	gate_peak_bin gate_peak_range_m gate_peak_if_hz gate_peak_power_adc_lsb2 gate_peak_to_median_db));

my %text_fields = map { $_ => 1 } qw(profile register_sha256 dsp_regression nominal_rf_source gate_mode gate_status);

sub parse_gate {
	my $text = shift();
	my @bounds;

	BGT60::Model::check($text =~ /\A([0-9]{1,9}(?:\.[0-9]{1,9})?):([0-9]{1,9}(?:\.[0-9]{1,9})?)\z/,
		'gate must be MIN:MAX in metres (unsigned decimal, up to 9 fractional digits)');
	@bounds = (BGT60::Model::ratio($1), BGT60::Model::ratio($2));
	BGT60::Model::check($bounds[0] < $bounds[1], 'gate minimum must be less than maximum');
	return \@bounds;
}

sub percentile {
	my ($sorted, $percent) = @_;

	# Nearest rank: ceil(percent * count / 100), one-based.
	return $sorted->[int(($percent * @$sorted + 99) / 100) - 1];
}

sub adc_metrics {
	my $values = shift();
	my @sorted = sort { $a <=> $b } @$values;
	my ($lo, $hi, $mean) = ($sorted[0], $sorted[-1], List::Util::sum(@$values) / @$values);
	my ($ss, $zero, $full, $low, $high, $zr, $fr, $zmax, $fmax) = (0) x 9;

	foreach my $v (@$values) {
		$ss += ($v - $mean) ** 2;
		$low++ if ($v < GUARD_CODES);
		$high++ if ($v > ADC_MAX - GUARD_CODES);
		$zr = $v == 0 ? $zr + 1 : 0;
		$fr = $v == ADC_MAX ? $fr + 1 : 0;
		$zero++ if $zr;
		$full++ if $fr;
		$zmax = List::Util::max($zr, $zmax);
		$fmax = List::Util::max($fr, $fmax);
	}
	return {samples => scalar(@$values), min_code => $lo, max_code => $hi, mean_code => $mean,
		offset_from_2048_lsb => $mean - ADC_MID, ac_rms_lsb => sqrt($ss / @$values),
		peak_to_peak_lsb => $hi - $lo, low_headroom_codes => $lo, high_headroom_codes => ADC_MAX - $hi,
		p01_code => percentile(\@sorted, 1), p50_code => percentile(\@sorted, 50),
		p99_code => percentile(\@sorted, 99), zero_count => $zero, full_count => $full,
		rail_pct => 100 * ($zero + $full) / @$values, low_guard_count => $low, high_guard_count => $high,
		max_zero_run => $zmax, max_full_run => $fmax};
}

sub compare_chirp {
	my ($a, $b, $ma, $mb) = @_;
	my ($xy, $delta) = (0, 0);
	my $corr;

	foreach my $i (0 .. $#$a) {
		$xy += ($a->[$i] - $ma->{mean_code}) * ($b->[$i] - $mb->{mean_code});
		$delta += ($a->[$i] - $b->[$i]) ** 2;
	}
	if ($ma->{ac_rms_lsb} > 0 && $mb->{ac_rms_lsb} > 0) {
		$corr = List::Util::max(-1, List::Util::min(1, $xy / (@$a * $ma->{ac_rms_lsb} * $mb->{ac_rms_lsb})));
	}
	return ($corr, sqrt($delta / @$a));
}

sub median {
	my @sorted = sort { $a <=> $b } @_;
	my $middle = int(@sorted / 2);

	return undef unless @sorted;
	return @sorted % 2 ? $sorted[$middle] : ($sorted[$middle - 1] + $sorted[$middle]) / 2;
}

sub characterize_capture {
	my ($c, $number, $dsp_ok, $gate) = @_;
	my ($n, $m) = @$c{qw(n chirps)};
	my $all = adc_metrics($c->{adc});
	my @hist = (0) x (ADC_MAX + 1);
	my (@chirps, @first);

	$hist[$_]++ foreach @{$c->{adc}};
	foreach my $j (0 .. $m - 1) {
		my @a = @{$c->{adc}}[$j * $n .. ($j + 1) * $n - 1];
		my $stats = adc_metrics(\@a);
		@first = @a if ($j == 0);
		@$stats{qw(corr_to_chirp0 rms_delta_to_chirp0_lsb)} =
			compare_chirp(\@a, \@first, $stats, $j == 0 ? $stats : $chirps[0]);
		$stats->{chirp} = $j;
		push @chirps, $stats;
	}
	# Chirps are separate acquisitions. Do not join rail runs across chirp boundaries.
	$all->{max_zero_run} = List::Util::max(map { $_->{max_zero_run} } @chirps);
	$all->{max_full_run} = List::Util::max(map { $_->{max_full_run} } @chirps);
	$all->{ac_rms_lsb} = sqrt(List::Util::sum(map { $_->{ac_rms_lsb} ** 2 } @chirps) / $m);
	my ($fs, $bin) = @{$c->{derived}}{qw(sample_rate_hz bin_m)};
	my $profile = $c->{name} // 'unclassified';
	my $row = {%$all, capture => $number, frame => $c->{frame}, protocol => $c->{version}, profile => $profile,
		register_sha256 => $c->{id}, resume_seen => $c->{resumed}, dsp_regression => $dsp_ok ? 'PASS' : 'FAIL',
		fft_n => $n, chirps => $m, nominal_rf_source => 'register-image',
		nominal_sample_rate_hz => $fs->numify(),
		nominal_bin_m => $bin->numify(), roi_first => $c->{first}, roi_last => $c->{last},
		dsp_ticks => $c->{ticks}, tick_hz => $c->{hz}};
	@$row{qw(tx_dac first_gain_db vga_db hpf_khz aaf_selection)} =
		@{$c->{derived}}{qw(tx_dac first_gain_db vga_db hpf_khz aaf)};
	my @means = map { $_->{mean_code} } @chirps;
	my @rms = map { $_->{ac_rms_lsb} } @chirps;
	my @corr = map { $_->{corr_to_chirp0} } grep { defined($_->{corr_to_chirp0}) && $_->{chirp} > 0 } @chirps;
	$row->{mean_span_lsb} = List::Util::max(@means) - List::Util::min(@means);
	$row->{min_chirp_ac_rms_lsb} = List::Util::min(@rms);
	$row->{max_chirp_ac_rms_lsb} = List::Util::max(@rms);
	$row->{corr_defined_chirps} = scalar(@corr);
	$row->{min_corr_to_chirp0} = @corr ? List::Util::min(@corr) : undef;
	$row->{max_rms_delta_to_chirp0_lsb} = $m > 1 ?
		List::Util::max(map { $_->{rms_delta_to_chirp0_lsb} } @chirps) : undef;
	my @power = map { $_ / POWER_SCALE } @{$c->{power}};
	$row->{positive_median_bin_power_adc_lsb2} = median(@power[1 .. $#power]);
	gate_metrics($row, $c, $fs, $bin, \@power, $gate);
	return {summary => $row, chirps => \@chirps, hist => \@hist};
}

sub gate_metrics {
	my ($row, $c, $fs, $bin, $power, $gate) = @_;
	my @bins;

	$row->{gate_mode} = defined($gate) ? 'explicit' : 'roi';
	my ($lo, $hi) = defined($gate) ? @$gate : ($bin * $c->{first}, $bin * $c->{last});
	@$row{qw(gate_min_m gate_max_m)} = ($lo->numify(), $hi->numify());
	if ($hi > $bin * $#$power) {
		$row->{gate_status} = 'out-of-span';
		return;
	}
	if (defined($gate)) {
		# Exact comparisons include bins whose nominal centres equal either bound.
		@bins = grep { $bin * $_ >= $lo && $bin * $_ <= $hi } 1 .. $#$power;
	} else {
		@bins = $c->{first} .. $c->{last};
	}
	$row->{gate_bins} = scalar(@bins);
	$row->{gate_status} = @bins ? 'ok' : 'no-bins';
	return unless @bins;
	@$row{qw(gate_first gate_last)} = ($bins[0], $bins[-1]);
	my @values = @$power[@bins];
	my $median = median(@values);
	$row->{gate_power_sum_adc_lsb2} = List::Util::sum(@values);
	$row->{gate_median_bin_power_adc_lsb2} = $median;
	my $peak = $bins[0];
	foreach my $k (@bins) {
		$peak = $k if ($c->{power}[$k] > $c->{power}[$peak]);
	}
	return unless $power->[$peak] > 0;
	@$row{qw(gate_peak_bin gate_peak_range_m gate_peak_if_hz gate_peak_power_adc_lsb2)} =
		($peak, ($bin * $peak)->numify(), ($fs * $peak / $c->{n})->numify(), $power->[$peak]);
	$row->{gate_peak_to_median_db} = 10 * POSIX::log10($power->[$peak] / $median) if ($median > 0);
}

sub csv_value {
	my ($field, $value) = @_;

	return '' unless defined($value);
	# Fixed labels and validated hex digests are literal text, even if a digest contains only digits.
	return $value if exists($text_fields{$field});
	return sprintf('%.17g', $value);
}

sub csv_rows {
	my ($fields, $rows) = @_;
	my $csv = join(',', @$fields) . "\r\n";

	foreach my $row (@$rows) {
		$csv .= join(',', map { csv_value($_, $row->{$_}) } @$fields) . "\r\n";
	}
	return $csv;
}

sub svg_start {
	my ($width, $height, $title) = @_;

	return ("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"$width\" height=\"$height\" " .
		"viewBox=\"0 0 $width $height\">", '<rect width="100%" height="100%" fill="white"/>',
		'<g font-family="sans-serif" font-size="12" fill="#222">',
		"<text x=\"78\" y=\"25\" font-size=\"18\">$title</text>");
}

sub waveform_svg {
	my ($c, $result) = @_;
	my ($n, $m) = @$c{qw(n chirps)};
	my ($left, $right, $height, $panel) = (78, 960, 82 + 145 * $m, 145);
	my $duration = ($n - 1) * 1000000 / $result->{summary}{nominal_sample_rate_hz};
	my @lines = svg_start(1000, $height, "Frame $c->{frame}: raw ADC by chirp (fixed full scale)");
	my $x = sub { return $left + ($right - $left) * shift() / ($n - 1); };

	foreach my $j (0 .. $m - 1) {
		my $stats = $result->{chirps}[$j];
		my $top = 58 + $panel * $j;
		my $bottom = $top + 98;
		my $y = sub { return $bottom - 98 * shift() / ADC_MAX; };
		my @a = @{$c->{adc}}[$j * $n .. ($j + 1) * $n - 1];
		push @lines, sprintf('<text x="%d" y="%d">Chirp %d | min %d max %d | rails %d/%d | ' .
			'AC RMS %.2f LSB</text>',
			$left, $top - 9, $j, @$stats{qw(min_code max_code zero_count full_count ac_rms_lsb)});
		foreach my $level (0, ADC_MID, ADC_MAX) {
			my $yy = $y->($level);
			push @lines, sprintf('<path d="M %d %.2f H %d" stroke="#ddd"/>', $left, $yy, $right),
				sprintf('<text x="%d" y="%.2f" text-anchor="end">%d</text>',
					$left - 7, $yy + 4, $level);
		}
		my $points = join(' ', map { sprintf('%.2f,%.2f', $x->($_), $y->($a[$_])) } 0 .. $#a);
		push @lines, "<polyline points=\"$points\" fill=\"none\" stroke=\"#1565c0\" stroke-width=\"1.1\"/>";
		foreach my $i (grep { $a[$_] == 0 || $a[$_] == ADC_MAX } 0 .. $#a) {
			push @lines, sprintf('<circle cx="%.2f" cy="%.2f" r="1.7" fill="#c62828"/>',
				$x->($i), $y->($a[$i]));
		}
		foreach my $i (0 .. 4) {
			push @lines, sprintf('<text x="%.2f" y="%d" text-anchor="middle">%.2f</text>',
				$x->(($n - 1) * $i / 4), $bottom + 17, $duration * $i / 4);
		}
	}
	push @lines, sprintf('<text x="%d" y="%d" text-anchor="middle">' .
		'Nominal time within chirp (us); red = rail code</text>',
		int(($left + $right) / 2), $height - 12), '</g></svg>';
	return join("\n", @lines) . "\n";
}

sub histogram_svg {
	my ($c, $result) = @_;
	my ($left, $right, $top, $bottom) = (78, 960, 72, 350);
	my $hist = $result->{hist};
	my $row = $result->{summary};
	my @bins;

	for (my $i = 0; $i <= ADC_MAX; $i += HIST_WIDTH) {
		push @bins, List::Util::sum(@$hist[$i .. $i + HIST_WIDTH - 1]);
	}
	my $max_count = List::Util::max(1, List::Util::max(@bins));
	my $width = ($right - $left) / @bins;
	my @lines = svg_start(1000, 405, "Frame $c->{frame}: ADC code histogram (64-code groups)");
	push @lines, sprintf('<text x="%d" y="47">Rails 0 / 4095: %d / %d | samples: %d</text>',
		$left, @$row{qw(zero_count full_count samples)});
	foreach my $i (0 .. 4) {
		my $y = $bottom - ($bottom - $top) * $i / 4;
		push @lines, sprintf('<path d="M %d %.2f H %d" stroke="#ddd"/>', $left, $y, $right),
			sprintf('<text x="%d" y="%.2f" text-anchor="end">%.1f</text>',
				$left - 7, $y + 4, $max_count * $i / 4);
	}
	foreach my $i (0 .. $#bins) {
		my $h = ($bottom - $top) * $bins[$i] / $max_count;
		push @lines, sprintf('<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="%s"/>',
			$left + $width * $i, $bottom - $h, $width - 0.6, $h,
			$i == 0 || $i == $#bins ? '#c62828' : '#1565c0');
	}
	foreach my $i (0 .. 8) {
		push @lines, sprintf('<text x="%.2f" y="%d" text-anchor="middle">%d</text>',
			$left + ($right - $left) * $i / 8, $bottom + 20, List::Util::min(ADC_MAX, 512 * $i));
	}
	push @lines, sprintf('<text x="%d" y="390" text-anchor="middle">ADC code; red = 64-code guard groups</text>',
		int(($left + $right) / 2)),
		'<text transform="translate(18 211) rotate(-90)" text-anchor="middle">Count</text>',
		'</g></svg>';
	return join("\n", @lines) . "\n";
}

sub write_file {
	my ($path, $data) = @_;

	open(my $fh, '>:raw', $path) or die "open $path: $!\n";
	print $fh $data or die "write $path: $!\n";
	close($fh) or die "close $path: $!\n";
}

sub export_characterization {
	my ($stem, $c, $result) = @_;
	my $hist = $result->{hist};
	my $csv = "adc_code,count\r\n";

	$csv .= "$_,$hist->[$_]\r\n" foreach 0 .. $#$hist;
	write_file("${stem}_chirps.csv", csv_rows(\@chirp_fields, $result->{chirps}));
	write_file("${stem}_histogram.csv", $csv);
	write_file("${stem}_adc.svg", waveform_svg($c, $result));
	write_file("${stem}_histogram.svg", histogram_svg($c, $result));
}

sub write_comparison {
	my ($dir, $rows) = @_;

	write_file("$dir/characterization.csv", csv_rows(\@summary_fields, $rows));
}

1;
