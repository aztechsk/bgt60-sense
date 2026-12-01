#
# PeaksTest.pm
#
# Author: Jan Rusnak.
# (c) 2026 AZTech.
#

package BGT60Test::Peaks;

use strict;
use warnings;
use BGT60::Peaks ();
use List::Util ();
use POSIX ();

my $rng = 0x5EED3456;

sub random32 {
	$rng ^= ($rng << 13) & 0xFFFFFFFF;
	$rng ^= $rng >> 17;
	$rng ^= ($rng << 5) & 0xFFFFFFFF;
	return $rng;
}

sub random64 {
	return unpack('Q>', pack('N2', random32(), random32()));
}

sub cases {
	my @cases;
	my $max = unpack('Q>', "\xFF" x 8);
	my $add = sub {
		my ($power, $first, $last, $spacing) = @_;

		foreach my $capacity (0, 1, 3, int(@$power / 2)) {
			push @cases, {power => $power, first => $first, last => $last,
				spacing => unpack('f', pack('f', $spacing)), capacity => $capacity};
		}
	};

	foreach my $p ([0, 0, 0, 0], [0, 9, 0, 0], [0, 0, 9, 0], [0, 0, 0, 9],
		[0, 1, 3, 9, 3, 1, 0], [0, 1, 3, 9, 9, 1, 0], [0, 1, 9, 0, 9, 0, 0],
		[0, 0, 8, 1, 7, 0, 0], [0, 1, 8, 0, 7, 1, 0], [0, 1, $max, 0],
		[0, $max - 1, $max, $max - 2], [0, $max - 3, $max, 1], [0, 1, $max, $max - 3],
		[0, 1, 2, 3, 4, 5, 6], [0, 6, 5, 4, 3, 2, 1]) {
		$add->($p, 0, $#$p, 0.031147268);
	}
	# A center on an ROI boundary may use a neighbor outside the ROI.
	$add->([0, 1, 8, 2, 9, 1, 0], 2, 2, 0.0625);
	$add->([0, 1, 8, 2, 9, 1, 0], 3, 4, 0.0625);
	$add->([0, 9, 0, 9], 1, 1, 0.0625);
	$add->([0, 9, 0, 9], 3, 3, 0.0625);

	$rng = 0x5EED3456;
	foreach my $n (128, 256) {
		foreach my $trial (0 .. 63) {
			my @p;
			foreach my $i (0 .. $n - 1) {
				my $kind = $trial % 6;
				push @p, $kind == 0 ? random64() : $kind == 1 ? $max - (random32() % 32) :
					$kind == 2 ? random32() % 5 : $kind == 3 ? ($i % 2 ? 1 : $max) :
					$kind == 4 ? (random32() % 2 ? 0 : random64()) : random32();
			}
			my $first = $trial % 2 ? 0 : random32() % $n;
			my $last = $trial % 2 ? $n - 1 : $first + random32() % ($n - $first);
			$add->(\@p, $first, $last, 0.031147268);
		}
	}
	return \@cases;
}

sub run {
	my $c = shift();
	my $exe = "$c->{tmp}/peaks";
	my $input = "$c->{tmp}/peaks-input";
	my $cases = cases();
	my ($checked, $max_offset, $max_range, $max_contrast) = (0, 0, 0, 0);

	BGT60Test::Host::run($c->{cc}, BGT60Test::Host::flags($c), BGT60Test::Host::geometry_flags(512, 4),
		"$c->{tests}/peaks/peaks.c", "$c->{root}/src/bgt60_sense_peaks.c", '-lm', '-o', $exe);
	open(my $in, '>:raw', $input) or die "open $input: $!\n";
	foreach my $id (0 .. $#$cases) {
		my $t = $cases->[$id];
		printf $in "%u %u %u %u %u %.9g\n", $id, scalar(@{$t->{power}}),
			@$t{qw(first last capacity spacing)} or die "write $input: $!\n";
		print $in join(' ', map { unpack('H*', pack('Q>', $_)) } @{$t->{power}}), "\n"
			or die "write $input: $!\n";
	}
	close($in) or die "close $input: $!\n";
	open(my $fh, '-|', $exe, $input) or die "open $exe: $!\n";
	foreach my $id (0 .. $#$cases) {
		my $t = $cases->[$id];
		my $ref = BGT60::Peaks::reference($t);
		my $stored = List::Util::min(scalar(@$ref), $t->{capacity});
		my @h = BGT60Test::Host::record($fh, 'CASE', "PEAKS case $id");
		die "PEAKS case $id: count mismatch\n" unless (@h == 3 && $h[0] == $id &&
			$h[1] == @$ref && $h[2] == $stored);
		foreach my $rank (0 .. $stored - 1) {
			my $at = "PEAKS case $id rank $rank";
			my @p = BGT60Test::Host::record($fh, 'P', $at);
			my $r = $ref->[$rank];
			die "$at: candidate mismatch\n" unless (@p == 6 && $p[0] == $r->{bin} &&
				$p[1] == $r->{method} && BGT60Test::Host::hex_power($p[2]) == $r->{power});
			my ($offset, $range, $contrast) = @p[3 .. 5];
			my ($oe, $re, $ce) = (abs($offset - $r->{offset}), abs($range - $r->{range}),
				abs($contrast - $r->{contrast}));
			die "$at: interpolation, range or contrast mismatch\n" unless (POSIX::isfinite($offset) &&
				POSIX::isfinite($range) && POSIX::isfinite($contrast) && abs($offset) <= 0.5 &&
				$contrast >= 0 && $contrast <= 1 && $oe <= 2e-7 && $ce <= 2e-7 &&
				$re <= 2e-7 * List::Util::max(1, $r->{range}));
			$max_offset = List::Util::max($max_offset, $oe);
			$max_range = List::Util::max($max_range, $re);
			$max_contrast = List::Util::max($max_contrast, $ce);
			$checked++;
		}
	}
	BGT60Test::Host::end_stream($fh, 'PEAKS');
	printf "PEAKS PASS: %u cases, %u candidates; max offset/range/contrast error %.3g/%.3g/%.3g\n",
		scalar(@$cases), $checked, $max_offset, $max_range, $max_contrast or die "write stdout: $!\n";
}

1;
