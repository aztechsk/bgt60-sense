#
# SpaceTest.pm
#
# Author: Jan Rusnak.
# (c) 2026 AZTech.
#

package BGT60Test::Space;

use strict;
use warnings;
use BGT60::Scene ();

my $rng = 0x9E3779B9;

sub random32 {
	$rng ^= ($rng << 13) & 0xFFFFFFFF;
	$rng ^= $rng >> 17;
	$rng ^= ($rng << 5) & 0xFFFFFFFF;
	return $rng;
}

sub run_geometry {
	my ($c, $n, $m) = @_;
	my $exe = "$c->{tmp}/space-$n-$m";
	my $input = "$exe-input";
	my $max = 2147483647 * $m;
	my $min = -2147483648 * $m;
	my $pmax = unpack('Q>', pack('H*', '8000000000000000'));
	my @cases;

	BGT60Test::Host::run($c->{cc}, BGT60Test::Host::flags($c), BGT60Test::Host::geometry_flags($n, $m),
		'-DBGT60_SENSE_ALGO=4', '-DBGT60_SENSE_DSP_MOMENTS=1', "$c->{tests}/space/space.c",
		"$c->{root}/src/bgt60_sense_space_math.c", "$c->{root}/src/bgt60_sense_power.c", '-o', $exe);
	open(my $in, '>:raw', $input) or die "open $input: $!\n";
	foreach my $l (0, 1, 2, 4, 8, 16) {
		foreach my $kind (0 .. 21) {
			# Long spectra for compensated shape accumulation; retain the original random sequence.
			next if ($kind >= 16 && $l != 0 && $l != 8);
			my $first = $kind < 2 || $kind >= 14 ? 1 : 1 + random32() % ($n / 2 - 20);
			my $last = $kind < 2 || $kind >= 14 ? $n / 2 - 1 : $first + 7 + random32() % 12;
			$first = 1 + $n / 16 if ($kind >= 20);
			my $bins = $last - $first + 1;
			my $zones = 1 + $kind % 8;
			my (@zones, @cuts, @p, @mom, @ref);
			my $lo = $first;
			foreach my $z (0 .. $zones - 1) {
				my $len = int($bins / $zones) + ($z < $bins % $zones ? 1 : 0);
				# Unequal explicit cuts, including exact bin centers and half-bin offsets.
				$len = $z == $zones - 1 ? $last - $lo + 1 : 1 if ($kind % 2);
				my $hi = $lo + $len - 1;
				push @zones, [$lo, $hi];
				push @cuts, ($hi + 1 - ($z % 2 ? 0.5 : 0)) / 32 if ($kind % 2 && $z < $zones - 1);
				$lo = $hi + 1;
			}
			printf $in "%u %u %u %u %u %u %s\n", scalar(@cases), $first, $last, $l, $zones, scalar(@cuts),
				join(' ', @cuts) or die "write $input: $!\n";
			foreach my $k ($first .. $last) {
				my ($p, $d, $re, $im, $br, $bi) = (0, 0, 0, 0, 0, 0);
				if ($kind < 2) {
					($p, $d) = ($pmax, $pmax);
					($re, $im, $br, $bi) = $kind ? ($min, $max, $max * $l, $min * $l) :
						($max, $max, $min * $l, $min * $l);
				} elsif ($kind == 3) {
					($p, $d) = (1, 1); # Nonzero shapes even when all reported powers are zero.
				} elsif ($kind == 4) {
					($p, $d) = (1 << 26, 1 << 25) if ($k == $last);
				} elsif ($kind >= 5 && $kind <= 8) {
					# Exact 10/90 percentile ties, and one integer count either side.
					$p = (1 << 26) + $kind - 6 if ($k == $first);
					$p = 8 << 26 if ($k == $first + 1);
					$p = 1 << 26 if ($k == $last);
					$d = $p;
					$re = $kind == 8 ? 1 : 0;
				} elsif ($kind == 9) {
					# Smallest representable Q numerator, without rounding it to zero.
					$br = 1 if ($k == $first);
				} elsif ($kind == 10) {
					($p, $d) = ((1 << 26) - 1, (1 << 25) + 1);
					($re, $im, $br, $bi) = ($m * 8192 - 1, -$m * 8192 + 1, 1, -1);
				} elsif ($kind >= 14) {
					# Synthetic coherent chirps with exact P1 and S, including weak backgrounds.
					my $v = 1048474;
					$v = $k == $n / 4 ? 1048576 : 255 if ($kind == 15);
					$v += $k % 7 - 3 if ($kind == 16);
					$v += $k % 2 if ($kind == 17);
					$v = 1 << (($k * 17) % 30) if ($kind == 18);
					$v = $k == $last ? 1048576 : 255 if ($kind == 19);
					$v = 500000 + ($k * 104729 + 12345) % 1000000 if ($kind >= 20);
					$p = $v * $v;
					$re = $m * $v;
					# Nonzero fractional Q and a different residual distribution.
					$br = $m * $l * int($v / 2) + 1 if ($kind == 21 && $l);
				} elsif ($kind >= 11) {
					$p = unpack('Q>', pack('N2', random32() & 0x7FFFFFFF, random32()));
					$d = unpack('Q>', pack('N2', random32() & 0x3FFFFFFF, random32()));
					($re, $im) = map { (random32() - 2147483648) * $m } 1 .. 2;
					($br, $bi) = map { (random32() - 2147483648) * $m * $l } 1 .. 2;
				}
				$br = $bi = 0 unless ($l);
				$p[$k] = $p;
				$mom[$k] = [$re, $im, 0, $d];
				$ref[$k] = [$br, $bi];
				printf $in "%016x %016x %d %d %d %d\n", $p, $d, $re, $im, $br, $bi
					or die "write $input: $!\n";
			}
			my $s = BGT60::Scene::spectra({first => $first, last => $last, chirps => $m,
				power => \@p, moments => \@mom}, \@ref, $l);
			my @expected_zones = map { [@$_, @{BGT60::Scene::reduce($s, @$_)}] } @zones;
			push @cases, [BGT60::Scene::reduce($s, $first, $last),
				BGT60::Scene::shape($s->{p}, $first, $last),
				BGT60::Scene::shape($s->{r}, $first, $last), \@expected_zones];
		}
	}
	close($in) or die "close $input: $!\n";
	open(my $out, '-|', $exe, $input) or die "open $exe: $!\n";
	my $zones = 0;
	my $max_error = 0;
	foreach my $id (0 .. $#cases) {
		my ($e, $p, $r, $z) = @{$cases[$id]};
		my $where = "SPACE $n/$m case $id";
		my @got = BGT60Test::Host::record($out, 'E', $where);
		die "$where: id mismatch\n" unless (shift(@got) == $id);
		BGT60::Scene::check_power(\@got, $e);
		foreach my $s ($p, $r) {
			my @s = BGT60Test::Host::record($out, 'S', $where);
			BGT60::Scene::check_shape(\@s, $s);
			foreach my $i (1, 2) {
				my $err = abs($s[$i] - $s->[$i]);
				$max_error = $err if ($err > $max_error);
			}
		}
		foreach my $i (0 .. $#$z) {
			my @z = BGT60Test::Host::record($out, 'Z', $where);
			die "$where: zone mismatch (@z vs $i @{$z->[$i]})\n"
				unless (join(' ', @z) eq join(' ', $i, @{$z->[$i]}));
			$zones++;
		}
	}
	BGT60Test::Host::end_stream($out, "SPACE $n/$m");
	return (scalar(@cases), $zones, $max_error);
}

sub run {
	my $c = shift();
	my ($cases, $zones, $err) = (0, 0, 0);

	foreach my $n (256, 512) {
		foreach my $m (1, 2, 4, 8, 16) {
			next if ($n * $m > 4096);
			my ($a, $b, $e) = run_geometry($c, $n, $m);
			$cases += $a;
			$zones += $b;
			$err = $e if ($e > $err);
			printf "SPACE %d/%d PASS: %d ROI, %d zones, max shape error %.9g bins\n", $n, $m, $a, $b, $e
				or die "write stdout: $!\n";
		}
	}
	printf "SPACE PASS: 9 geometries, %d exact ROI reductions, %d exact zones, " .
		"%d shape checks, max error %.9g bins\n",
		$cases, $zones, 2 * $cases, $err or die "write stdout: $!\n";
}

1;
