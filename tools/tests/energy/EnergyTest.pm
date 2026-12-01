#
# EnergyTest.pm
#
# Author: Jan Rusnak.
# (c) 2026 AZTech.
#

package BGT60Test::Energy;

use strict;
use warnings;
use Math::BigInt ();

my $rng = 0x5EED789A;

sub random32 {
	$rng ^= ($rng << 13) & 0xFFFFFFFF;
	$rng ^= $rng >> 17;
	$rng ^= ($rng << 5) & 0xFFFFFFFF;
	return $rng;
}

sub random_sum {
	my $m = shift();
	my $v = (random32() - 2147483648) * $m + random32() % $m;

	return $v > 2147483647 * $m ? 2147483647 * $m : $v;
}

# Independent arbitrary-precision oracle; sum squares before dividing.
# P and D here are already the common DSP's integer outputs.
sub expected {
	my ($power, $mom, $ref, $first, $last, $m, $frames) = @_;
	my ($p, $d, $q) = map { Math::BigInt->new(0) } 1 .. 3;
	my $den = Math::BigInt->new($m * $frames)->bpow(2)->blsft(26);
	my @parts;

	foreach my $k ($first .. $last) {
		$p->badd("$power->[$k]");
		$d->badd("$mom->[$k][0]");
		if ($frames) {
			my $binq = Math::BigInt->new(0);
			foreach my $axis (0, 1) {
				my $diff = Math::BigInt->new($mom->[$k][$axis + 1])->bmul($frames);
				$diff->bsub($ref->[$k][$axis]);
				$binq->badd($diff->bmul($diff));
			}
			$q->badd($binq);
			my ($whole, $fraction) = $binq->bdiv($den);
			push @parts, [$whole->bstr(), $fraction->bstr()];
		}
	}
	$p->brsft(26);
	$d->brsft(26);
	$q->bdiv($den) if ($frames);
	return ([$p->bstr(), $d->bstr(), $q->bstr(), $frames ? $d->copy()->badd($q)->bstr() : '0'], \@parts);
}

sub run_geometry {
	my ($c, $n, $m) = @_;
	my $exe = "$c->{tmp}/energy-$n-$m";
	my $input = "$exe-input";
	my $bins = $n / 2;
	my $min = -2147483648 * $m;
	my $max = 2147483647 * $m;
	my $pmax = unpack('Q>', pack('H*', '8000000000000000'));
	my @cases;

	BGT60Test::Host::run($c->{cc}, BGT60Test::Host::flags($c), BGT60Test::Host::geometry_flags($n, $m),
		'-DBGT60_SENSE_ALGO=3', '-DBGT60_SENSE_DSP_MOMENTS=1', "$c->{tests}/energy/energy.c",
		"$c->{root}/src/bgt60_sense_power.c", '-o', $exe);
	open(my $in, '>:raw', $input) or die "open $input: $!\n";
	foreach my $frames (0, 1, 2, 4, 8, 16) {
		foreach my $kind (0 .. 7) {
			my $first = $kind < 4 ? 1 : 1 + random32() % ($bins - 3);
			my $last = $kind < 4 ? $bins - 1 : $first + 2 + random32() % ($bins - $first - 2);
			my @ref = map { [0, 0] } 0 .. $bins - 1;
			my (@power, @mom);
			printf $in "%u %u %u %u\n", scalar(@cases), $first, $last, $frames or die "write $input: $!\n";
			foreach my $j (1 .. $frames) {
				foreach my $k (0 .. $bins - 1) {
					my ($r, $i) = $kind == 0 ? ($min, $min) : $kind == 1 ? ($max, $max) :
						$kind == 2 ? (0, 0) : $kind == 3 ? ($min, $max) :
						$kind == 4 ? ($j, -$j) : (random_sum($m), random_sum($m));
					$ref[$k][0] += $r;
					$ref[$k][1] += $i;
					print $in "$r $i\n" or die "write $input: $!\n";
				}
			}
			foreach my $k (0 .. $bins - 1) {
				my ($r, $i) = $kind == 0 ? ($max, $max) : $kind == 1 ? ($min, $min) :
					$kind == 2 ? (0, 0) : $kind == 3 ? ($min, $max) :
					$kind == 4 ? ($m * 8192 - 1, -$m * 8192 + 1) :
					$kind == 5 ? ($max - $k, $min + $k) : (random_sum($m), random_sum($m));
				my $p = $kind < 2 ? $pmax : $kind == 2 ? 0 : $kind == 3 ? (1 << 26) - 1 :
					unpack('Q>', pack('N2', random32() & 0x7FFFFFFF, random32()));
				my $d = $kind < 2 ? $pmax : $kind == 2 ? 0 : $kind == 3 ? (1 << 25) :
					unpack('Q>', pack('N2', random32() & 0x3FFFFFFF, random32()));
				push @power, $p;
				push @mom, [$d, $r, $i];
				printf $in "%016x %016x %d %d\n", $p, $d, $r, $i or die "write $input: $!\n";
			}
			my ($e, $parts) = expected(\@power, \@mom, \@ref, $first, $last, $m, $frames);
			push @cases, [$e, $frames ? [@ref[$first .. $last]] : [], $parts];
		}
	}
	close($in) or die "close $input: $!\n";
	open(my $out, '-|', $exe, $input) or die "open $exe: $!\n";
	my $ref_bins = 0;
	foreach my $id (0 .. $#cases) {
		my ($e, $ref, $parts) = @{$cases[$id]};
		my @got = BGT60Test::Host::record($out, 'E', "ENERGY $n/$m case $id");
		die "ENERGY $n/$m case $id: power mismatch (@got vs $id @$e)\n"
			unless (join(' ', @got) eq join(' ', $id, @$e));
		foreach my $b (@$ref) {
			my @b = BGT60Test::Host::record($out, 'B', "ENERGY $n/$m case $id");
			die "ENERGY $n/$m case $id: reference mismatch\n" unless (join(' ', @b) eq join(' ', @$b));
			$ref_bins++;
		}
		foreach my $part (@$parts) {
			my @q = BGT60Test::Host::record($out, 'Q', "ENERGY $n/$m case $id");
			die "ENERGY $n/$m case $id: change quotient/remainder mismatch\n"
				unless (join(' ', @q) eq join(' ', @$part));
		}
	}
	BGT60Test::Host::end_stream($out, "ENERGY $n/$m");
	return (scalar(@cases), $ref_bins);
}

sub run {
	my $c = shift();
	my ($cases, $bins) = (0, 0);

	foreach my $n (256, 512) {
		foreach my $m (1, 2, 4, 8, 16) {
			next if ($n * $m > 4096);
			my ($a, $b) = run_geometry($c, $n, $m);
			$cases += $a;
			$bins += $b;
		}
	}
	print "ENERGY PASS: 9 geometries, $cases exact reductions, $bins exact reference bins, " .
		"$bins exact change quotient/remainder pairs\n"
		or die "write stdout: $!\n";
}

1;
