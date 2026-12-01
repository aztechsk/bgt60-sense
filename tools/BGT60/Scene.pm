#
# Scene.pm
#
# Author: Jan Rusnak.
# (c) 2026 AZTech.
#

package BGT60::Scene;

use strict;
use warnings;
use Math::BigInt ();
use POSIX ();
use BGT60::Model ();

# Independent arbitrary precision oracle. Use a single integer numerator
# scale (M*L)^2 for all spectra, not the firmware quotient/remainder scheme.
sub spectra {
	my ($c, $ref, $l) = @_;
	my $scale = $l ? ($c->{chirps} * $l) ** 2 : 1;
	my (@p, @d, @q, @r);

	foreach my $k ($c->{first} .. $c->{last}) {
		my $mom = $c->{moments}[$k];
		$p[$k] = Math::BigInt->new("$c->{power}[$k]")->bmul($scale);
		$d[$k] = Math::BigInt->new("$mom->[3]")->bmul($scale);
		$q[$k] = Math::BigInt->new(0);
		if ($l) {
			foreach my $axis (0, 1) {
				my $diff = Math::BigInt->new("$mom->[$axis]")->bmul($l)->bsub($ref->[$k][$axis]);
				$q[$k]->badd($diff->bpow(2));
			}
		}
		$r[$k] = $l ? $d[$k]->copy()->badd($q[$k]) : Math::BigInt->new(0);
	}
	return {p => \@p, d => \@d, q => \@q, r => \@r, scale => $scale, valid => $l != 0};
}

sub reduce {
	my ($s, $first, $last) = @_;
	my @values;
	my $den = Math::BigInt->new($s->{scale})->blsft(26);

	foreach my $kind ('p', 'd', 'q') {
		my $sum = Math::BigInt->new(0);
		$sum->badd($s->{$kind}[$_]) foreach ($first .. $last);
		push @values, $sum->bdiv($den)->bstr();
	}
	push @values, $s->{valid} ? $values[1] + $values[2] : 0;
	return \@values;
}

sub shape {
	my ($s, $first, $last) = @_;
	my $total = Math::BigInt->new(0);
	my ($sum, $weighted, $squares) = (0, 0, 0);

	foreach my $k ($first .. $last) {
		$total->badd($s->[$k]);
		my $x = $s->[$k]->numify();
		$sum += $x;
		$weighted += $k * $x;
		$squares += $x * $x;
	}
	return [0, 0, 0, 0, 0] if ($total->is_zero());
	my $cum = Math::BigInt->new(0);
	my ($lo, $hi) = (0, 0);
	my $upper = $total->copy()->bmul(9);
	foreach my $k ($first .. $last) {
		$cum->badd($s->[$k]);
		my $scaled = $cum->copy()->bmul(10);
		$lo = $k if (!$lo && $scaled->bcmp($total) >= 0);
		if ($scaled->bcmp($upper) >= 0) {
			$hi = $k;
			last;
		}
	}
	return [1, $weighted / $sum, $sum * $sum / $squares, $lo, $hi];
}

sub decimal {
	my $v = shift();

	BGT60::Model::check($v =~ /\A[0-9]+\z/ && $v <= 0xFFFFFFFF, 'invalid scene unsigned decimal');
	return 0 + $v;
}

sub hex64 {
	my ($v, $signed) = @_;

	BGT60::Model::check($v =~ /\A[0-9A-Fa-f]{16}\z/, 'invalid scene 64-bit hex');
	return unpack($signed ? 'q>' : 'Q>', pack('H*', $v));
}

sub float32 {
	my $v = shift();

	BGT60::Model::check($v =~ /\A[0-9A-Fa-f]{8}\z/, 'invalid scene float bits');
	my $x = unpack('f>', pack('H*', $v));
	BGT60::Model::check(POSIX::isfinite($x), 'nonfinite scene float');
	return $x;
}

sub check_power {
	my ($got, $expected) = @_;

	BGT60::Model::check(join(' ', @$got) eq join(' ', @$expected),
		"power mismatch (@$got vs @$expected)");
}

# Absolute tolerance 1e-3 bins for the binary32 shape fields.
# Percentile indices and flags must match exactly.
sub check_shape {
	my ($got, $expected) = @_;

	BGT60::Model::check($got->[0] == $expected->[0] && $got->[3] == $expected->[3] &&
		$got->[4] == $expected->[4] && POSIX::isfinite($got->[1]) && POSIX::isfinite($got->[2]) &&
		abs($got->[1] - $expected->[1]) <= 0.001 && abs($got->[2] - $expected->[2]) <= 0.001,
		"shape mismatch (@$got vs @$expected)");
	BGT60::Model::check($got->[0] || (!$got->[1] && !$got->[2]), 'invalid shape must be zero');
}

# A dump is paired with the latest preceding complete BGTD in log order,
# including wrapping frame IDs. No inference of the unseen training frames.
sub check_log {
	my ($text, $captures, $tag) = @_;
	my (@errors, %checked);
	my ($active, $capture, $next, $lineno, $reports) = (undef, undef, 0, 0, 0);
	my $space = $tag eq 'BGSP';

	foreach my $line (split(/\r\n|\n|\r/, $text)) {
		$lineno++;
		while ($next < @$captures && $captures->[$next]{end_line} < $lineno) {
			$capture = $captures->[$next++];
		}
		next unless ($line =~ /\b\Q$tag\E\s+(.+)/);
		my ($kind, @fields) = split(' ', $1);
		local $@;
		my $ok = eval {
			if ($kind eq 'EMPTY' || $kind eq 'CAPTURE' || $kind eq 'CLEAR') {
				BGT60::Model::check(!defined($active), "unexpected $tag acknowledgement");
				BGT60::Model::check(join(' ', @fields) eq ($kind eq 'EMPTY' ? '' :
					$kind eq 'CAPTURE' ? '8 QUEUED' : 'QUEUED'), 'malformed acknowledgement');
			} elsif ($kind eq 'BEGIN') {
				BGT60::Model::check(!defined($active) && @fields == ($space ? 13 : 10),
					'malformed BEGIN');
				my ($v, $f, $gap, $tick, $first, $last, $m, $l, $refid, $learn) =
					map { decimal($_) } @fields[0 .. 9];
				BGT60::Model::check($v == 1 && defined($capture) && $capture->{version} == 3 &&
					$f == $capture->{frame} && $first == $capture->{first} &&
					$last == $capture->{last} && $m == $capture->{chirps},
					'does not match preceding BGTD v3');
				BGT60::Model::check($l <= 16 && !($l & ($l - 1)) && $learn <= 16 &&
					($l ? !$learn : !$refid), 'invalid reference metadata');
				$active = {capture => $capture, frame => $f, l => $l,
					ref => [], zones => [], shapes => [], first => $first,
					last => $last, m => $m, n => 0};
				if ($space) {
					my ($n, $flags) = map { decimal($_) } @fields[10, 11];
					my $spacing = float32($fields[12]);
					BGT60::Model::check($n >= 1 && $n <= 8 && $n <= $last - $first + 1 &&
						$flags <= 3 && $spacing > 0 &&
						pack('f>', $spacing) eq pack('f>', $capture->{spacing}),
						'invalid zone count, flags or spacing');
					@$active{qw(n flags)} = ($n, $flags);
				}
			} elsif ($kind eq 'E') {
				BGT60::Model::check(defined($active) && !defined($active->{power}) && @fields == 4,
					'bad E record or order');
				$active->{power} = [map { hex64($_, 0) } @fields];
			} elsif ($kind eq 'S') {
				BGT60::Model::check($space && defined($active) && defined($active->{power}) &&
					@fields == 5 && @{$active->{shapes}} < 2 &&
					$fields[0] eq (@{$active->{shapes}} ? 'R' : 'P'),
					'bad S record or order');
				my $valid = ($active->{flags} >> scalar(@{$active->{shapes}})) & 1;
				push @{$active->{shapes}}, [$valid, float32($fields[1]), float32($fields[2]),
					decimal($fields[3]), decimal($fields[4])];
			} elsif ($kind eq 'Z') {
				BGT60::Model::check($space && defined($active) && @{$active->{shapes}} == 2 &&
					@fields == 7, 'bad Z record or order');
				my ($z, $lo, $hi) = map { decimal($_) } @fields[0 .. 2];
				my $zones = $active->{zones};
				BGT60::Model::check($z == @$zones && $z < $active->{n} &&
					$lo == ($z ? $zones->[-1][1] + 1 : $active->{first}) && $hi >= $lo &&
					$hi <= $active->{last}, 'zone coverage/order mismatch');
				push @$zones, [$lo, $hi, map { hex64($_, 0) } @fields[3 .. 6]];
			} elsif ($kind eq 'B') {
				BGT60::Model::check(defined($active) && defined($active->{power}) && $active->{l} &&
					@fields == 3 && @{$active->{zones}} == $active->{n}, 'bad B record or order');
				my $k = decimal($fields[0]);
				my $ref = $active->{ref};
				my $expected = @$ref ? scalar(@$ref) : $active->{first};
				BGT60::Model::check($k == $expected && $k <= $active->{last}, 'reference bin order');
				my @v = map { hex64($_, 1) } @fields[1, 2];
				my $ml = $active->{m} * $active->{l};
				BGT60::Model::check(!grep($_ < -2147483648 * $ml || $_ > 2147483647 * $ml, @v),
					'reference exceeds Q31 bounds');
				$ref->[$k] = \@v;
			} elsif ($kind eq 'END') {
				BGT60::Model::check(defined($active) && @fields == 1 && defined($active->{power}) &&
					decimal($fields[0]) == $active->{frame} &&
					@{$active->{ref}} == ($active->{l} ? $active->{last} + 1 : 0),
					'incomplete END');
				my ($c, $first, $last) = @$active{qw(capture first last)};
				my $s = spectra($c, $active->{ref}, $active->{l});
				check_power($active->{power}, reduce($s, $first, $last));
				if ($space) {
					my $zones = $active->{zones};
					BGT60::Model::check(@$zones == $active->{n} && $zones->[-1][1] == $last &&
						@{$active->{shapes}} == 2, 'incomplete zone or shape coverage');
					foreach my $z (@$zones) {
						check_power([@$z[2 .. 5]], reduce($s, @$z[0, 1]));
					}
					check_shape($active->{shapes}[0], shape($s->{p}, $first, $last));
					check_shape($active->{shapes}[1], shape($s->{r}, $first, $last));
				}
				$checked{$c->{line}} = 1;
				$active = undef;
				$reports++;
			} else {
				BGT60::Model::check(0, "unknown $tag record $kind");
			}
			1;
		};
		if (!$ok) {
			my $error = $@;
			$error =~ s/\s+\z//;
			push @errors, "line $lineno: $tag: $error";
			$active = undef;
		}
	}
	push @errors, "EOF: incomplete $tag report" if defined($active);
	foreach my $c (@$captures) {
		push @errors, "frame $c->{frame}, line $c->{line}: missing valid $tag report"
			unless ($checked{$c->{line}});
	}
	return (\@errors, $reports);
}

1;
