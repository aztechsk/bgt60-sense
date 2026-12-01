#
# DSP.pm
#
# Author: Jan Rusnak.
# (c) 2026 AZTech.
#

package BGT60Test::DSP;

use strict;
use warnings;
use Math::BigInt ();
use List::Util ();
use POSIX ();

use constant {
	PI => 4 * atan2(1, 1),
	ADC_SCALE => 1 << 18
};

sub cmsis_objects {
	my $c = shift();
	my $s = "$c->{cmsis}/src";
	my @sources = ((map { "TransformFunctions/$_" } qw(arm_rfft_q31.c arm_rfft_init_q31.c
		arm_cfft_q31.c arm_cfft_init_q31.c arm_cfft_radix4_q31.c arm_bitreversal.c arm_bitreversal2.c)),
		'BasicMathFunctions/arm_shift_q31.c', 'CommonTables/arm_common_tables.c',
		'CommonTables/arm_const_structs.c');
	my @objects;

	die "CMSIS-DSP source tree not found: $s (use --cmsis-dsp DIR)\n" unless (-f "$s/Include/arm_math.h");
	foreach my $src (@sources) {
		my ($name) = $src =~ m{([^/]+)\.c\z};
		my $obj = "$c->{tmp}/$name.o";
		BGT60Test::Host::run($c->{cc}, '-std=c11', '-O2', '-D__GNUC_PYTHON__',
			"-I$s/Include", "-I$s/PrivateInclude", '-c', "$s/Source/$src", '-o', $obj);
		push @objects, $obj;
	}
	return @objects;
}

sub driver {
	my ($c, $n, $m, $mom, $cmsis) = @_;
	my $s = "$c->{cmsis}/src";
	my $exe = "$c->{tmp}/dsp-$n-$m-$mom";
	my $obj = "$exe.o";
	my @flags = (BGT60Test::Host::flags($c), BGT60Test::Host::geometry_flags($n, $m),
		"-DBGT60_SENSE_DSP_MOMENTS=$mom", '-D__GNUC_PYTHON__', "-I$s/Include", "-I$s/PrivateInclude");

	BGT60Test::Host::run($c->{cc}, @flags, '-Darm_rfft_q31=test_rfft_q31', '-c',
		"$c->{root}/src/bgt60_sense_dsp.c", '-o', $obj);
	BGT60Test::Host::run($c->{cc}, @flags, "$c->{tests}/dsp/dsp.c", $obj, @$cmsis, '-lm', '-o', $exe);
	return $exe;
}

# Independent radix-2 DIT FFT in floating point; no CMSIS code or tables.
sub fft {
	my $re = shift();
	my $n = @$re;
	my @im = (0) x $n;
	my $j = 0;

	foreach my $i (1 .. $n - 1) {
		my $bit = $n >> 1;
		while ($j & $bit) {
			$j ^= $bit;
			$bit >>= 1;
		}
		$j ^= $bit;
		@$re[$i, $j] = @$re[$j, $i] if ($i < $j);
	}
	for (my $size = 2; $size <= $n; $size *= 2) {
		my $half = $size >> 1;
		my @cos = map { cos(-2 * PI * $_ / $size) } 0 .. $half - 1;
		my @sin = map { sin(-2 * PI * $_ / $size) } 0 .. $half - 1;
		for (my $base = 0; $base < $n; $base += $size) {
			foreach my $k (0 .. $half - 1) {
				my ($i, $j) = ($base + $k, $base + $k + $half);
				my $r = $re->[$j] * $cos[$k] - $im[$j] * $sin[$k];
				my $v = $re->[$j] * $sin[$k] + $im[$j] * $cos[$k];
				($re->[$i], $re->[$j]) = ($re->[$i] + $r, $re->[$i] - $r);
				($im[$i], $im[$j]) = ($im[$i] + $v, $im[$i] - $v);
			}
		}
	}
	return ($re, \@im);
}

sub float_reference {
	my ($adc, $n, $m) = @_;
	my @win = map { 0.54 - 0.46 * cos(2 * PI * $_ / ($n - 1)) } 0 .. $n - 1;
	my (@real, @imag, @ref);

	foreach my $j (0 .. $m - 1) {
		my @a = @$adc[$j * $n .. ($j + 1) * $n - 1];
		my $mean = List::Util::sum(@a) / $n;
		my ($re, $im) = fft([map { ($a[$_] - $mean) * $win[$_] * ADC_SCALE / $n } 0 .. $n - 1]);
		push @real, $re;
		push @imag, $im;
	}
	foreach my $k (0 .. $n / 2 - 1) {
		my $re = List::Util::sum(map { $_->[$k] } @real) / $m;
		my $im = List::Util::sum(map { $_->[$k] } @imag) / $m;
		my ($p, $d) = (0, 0);
		foreach my $j (0 .. $m - 1) {
			my ($r, $i) = ($real[$j][$k], $imag[$j][$k]);
			$p += ($r ** 2 + $i ** 2) / $m;
			$d += (($r - $re) ** 2 + ($i - $im) ** 2) / $m;
		}
		push @ref, [$p, $re, $im, $re ** 2 + $im ** 2, $d];
	}
	return \@ref;
}

# Exact independent formula using arbitrary precision, including inputs near INT32_MIN.
# P truncates each chirp; K and D use the untruncated sum of squared magnitudes.
sub integer_reference {
	my ($z, $m) = @_;
	my $sum = Math::BigInt->new(0);
	my ($p, $sr, $si, $shift) = (0, 0, 0, 0);

	$shift++ while ((1 << $shift) < $m);

	foreach my $j (0 .. $m - 1) {
		my ($r, $i) = @$z[2 * $j, 2 * $j + 1];
		die "invalid Q31 component\n" if ($r < -2147483648 || $r > 2147483647 ||
			$i < -2147483648 || $i > 2147483647);
		$sr += $r;
		$si += $i;
		# Each square fits int64; their sum and truncated mean fit uint64.
		my $v = $r * $r + $i * $i;
		$sum->badd("$v");
		$p += $v >> $shift;
	}
	my $s2 = Math::BigInt->new($sr)->bmul($sr)->badd(Math::BigInt->new($si)->bmul($si));
	my $d = $sum->bmul($m)->bsub($s2)->bdiv($m * $m);
	my $k = $s2->bdiv($m * $m);
	return ($p, $sr, $si, $k, $d);
}

sub check_float {
	my ($p, $sr, $si, $k, $d, $r, $m, $max, $where) = @_;
	my @err = (abs(sqrt($p) - sqrt($r->[0])), sqrt(($sr / $m - $r->[1]) ** 2 + ($si / $m - $r->[2]) ** 2),
		abs(sqrt($k) - sqrt($r->[3])), abs(sqrt($d) - sqrt($r->[4])));
	my $report = int($r->[0] / (1 << 26) + 0.5);
	my $report_err = abs((($p + (1 << 25)) >> 26) - $report);

	foreach my $i (0 .. 3) {
		die "$where: Float64 amplitude check failed (field $i, error $err[$i])\n"
			unless (POSIX::isfinite($err[$i]) && $err[$i] <= 512);
		$max->[$i] = List::Util::max($max->[$i], $err[$i]);
	}
	die "$where: power report error $report_err\n" if ($report_err > 3 + $report / 10000);
}

sub run_geometry {
	my ($c, $n, $m, $cmsis) = @_;
	my $where = "FFT$n M$m";
	my @exe = map { driver($c, $n, $m, $_, $cmsis) } 0, 1;
	my @fh;
	my @max = (0) x 4;
	my ($adc_cases, $q31_cases);

	foreach my $mom (0, 1) {
		open($fh[$mom], '-|', $exe[$mom]) or die "open $exe[$mom]: $!\n";
		my @g = BGT60Test::Host::record($fh[$mom], 'GEOMETRY', $where);
		die "$where: wrong geometry\n" unless (@g == 5 && $g[0] == $n && $g[1] == $m && $g[2] == $mom &&
			$g[3] == 16 && $g[4] == 8);
		($adc_cases, $q31_cases) = @g[3, 4];
	}
	foreach my $case (0 .. $adc_cases + $q31_cases - 1) {
		my $label = "$where case $case";
		foreach my $mom (0, 1) {
			my @f = BGT60Test::Host::record($fh[$mom], 'FRAME', $label);
			die "$label: wrong frame\n" unless (@f == 1 && $f[0] == $case);
		}
		my $ref;
		if ($case < $adc_cases) {
			my @adc = BGT60Test::Host::record($fh[1], 'ADC', $label);
			die "$label: invalid ADC samples\n" unless (@adc == $n * $m &&
				!grep { $_ !~ /\A[0-9]+\z/ || $_ > 4095 } @adc);
			$ref = float_reference(\@adc, $n, $m);
		}
		foreach my $bin (0 .. $n / 2 - 1) {
			my $at = "$label bin $bin";
			my @off = BGT60Test::Host::record($fh[0], 'P', $at);
			my @on = BGT60Test::Host::record($fh[1], 'P', $at);
			die "$at: P differs with MOMENTS enabled\n" unless (@off == 1 && @on == 5 + 2 * $m &&
				$off[0] eq $on[0]);
			my ($p, $k, $d) = map { BGT60Test::Host::hex_power($_) } @on[0, 3, 4];
			my ($sr, $si) = @on[1, 2];
			my ($ep, $er, $ei, $ek, $ed) = integer_reference([@on[5 .. $#on]], $m);
			die "$at: exact moment/power mismatch\n" unless ($ep == $p && $er == $sr &&
				$ei == $si && $ek->bcmp("$k") == 0 && $ed->bcmp("$d") == 0);
			check_float($p, $sr, $si, $k, $d, $ref->[$bin], $m, \@max, $at) if defined($ref);
		}
	}
	BGT60Test::Host::end_stream($_, $where) foreach @fh;
	printf "DSP %s PASS: %u ADC, %u injected Q31 frames; max Float64 P/C/K/D %.3f/%.3f/%.3f/%.3f\n",
		$where, $adc_cases, $q31_cases, @max or die "write stdout: $!\n";
	return ($adc_cases, $q31_cases, ($adc_cases + $q31_cases) * $n / 2);
}

sub run {
	my $c = shift();
	my @cmsis = cmsis_objects($c);
	my ($adc, $q31, $bins) = (0, 0, 0);

	foreach my $n (256, 512) {
		foreach my $m (1, 2, 4, 8, 16) {
			next if ($n * $m > 4096);
			my ($a, $q, $b) = run_geometry($c, $n, $m, \@cmsis);
			$adc += $a;
			$q31 += $q;
			$bins += $b;
		}
	}
	print "DSP PASS: 9 geometries, $adc ADC + $q31 Q31 frames, $bins exact bin comparisons and P parity\n"
		or die "write stdout: $!\n";
}

1;
