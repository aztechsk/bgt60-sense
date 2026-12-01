#
# Peaks.pm
#
# Author: Jan Rusnak.
# (c) 2026 AZTech.
#

package BGT60::Peaks;

use strict;
use warnings;
use BGT60::Model ();
use POSIX ();

# Reference uses the captured integer power, not a second FFT or its rounded output.
sub reference {
	my $c = shift();
	my $p = $c->{power};
	my $lo = $c->{first} < 2 ? 2 : $c->{first};
	my $hi = $c->{last} > @$p - 2 ? @$p - 2 : $c->{last};
	my @peaks;

	foreach my $k ($lo .. $hi) {
		my ($l, $v, $r) = @$p[$k - 1, $k, $k + 1];
		next if ($v <= $l || $v <= $r);
		my ($dl, $dr) = ($v - $l, $v - $r);
		my $contrast = ($dl < $dr ? $dl : $dr) / $v;
		my $method = 2;
		if ($l && $r) {
			$dl = $dl <= ($v >> 1) ? -POSIX::log1p(-$dl / $v) : -log($l / $v);
			$dr = $dr <= ($v >> 1) ? -POSIX::log1p(-$dr / $v) : -log($r / $v);
			$method = 1;
		}
		my $offset = ($dl - $dr) / (2 * ($dl + $dr));
		push @peaks, {bin => $k, power => $v, method => $method, offset => $offset,
			range => ($k + $offset) * $c->{spacing}, contrast => $contrast};
	}
	@peaks = sort { $b->{power} <=> $a->{power} || $a->{bin} <=> $b->{bin} } @peaks;
	return \@peaks;
}

sub export_csv {
	my ($path, $peaks) = @_;

	open(my $fh, '>:raw', $path) or die "open $path: $!\n";
	print $fh "rank,bin,method,q31_power_raw,bin_offset,range_m,contrast\n" or die "write $path: $!\n";
	foreach my $i (0 .. $#$peaks) {
		printf $fh "%d,%d,%d,%u,%.12g,%.12g,%.12g\n", $i,
			@{$peaks->[$i]}{qw(bin method power offset range contrast)} or die "write $path: $!\n";
	}
	close($fh) or die "close $path: $!\n";
}

sub decimal {
	my $v = shift();

	BGT60::Model::check($v =~ /\A[0-9]+\z/ && $v <= 0xFFFFFFFF, 'invalid BGTP unsigned decimal');
	return 0 + $v;
}

sub fraction {
	my $v = shift();

	BGT60::Model::check($v =~ /\A[+-]?[0-9]+\.[0-9]{8}\z/ && POSIX::isfinite(0 + $v),
		'invalid BGTP decimal fraction');
	return 0 + $v;
}

# BGTP is read after the corresponding BGTD completes. Match the most recent
# preceding valid capture in log order, not a global map keyed by wrapping frame ID.
sub check_log {
	my ($text, $captures) = @_;
	my (@errors, %checked);
	my ($active, $capture, $next, $lineno, $reports) = (undef, undef, 0, 0, 0);

	foreach my $line (split(/\r\n|\n|\r/, $text)) {
		$lineno++;
		while ($next < @$captures && $captures->[$next]{end_line} < $lineno) {
			$capture = $captures->[$next++];
		}
		next unless ($line =~ /\bBGTP\s+(.+)/);
		my ($kind, @fields) = split(' ', $1);
		local $@;
		my $ok = eval {
			if ($kind eq 'EMPTY') {
				BGT60::Model::check(!defined($active) && !@fields, 'unexpected BGTP EMPTY');
			} elsif ($kind eq 'BEGIN') {
				BGT60::Model::check(!defined($active) && @fields == 5,
					'unexpected or malformed BGTP BEGIN');
				my ($version, $frame, $gap, $tick, $n) = map { decimal($_) } @fields;
				BGT60::Model::check($version == 1 && defined($capture) && $capture->{frame} == $frame,
					'BGTP does not match the preceding BGTD');
				my $ref = reference($capture);
				BGT60::Model::check($n == @$ref, 'BGTP candidate count mismatch');
				$active = {capture => $capture, ref => $ref, n => $n, rank => 0, frame => $frame};
			} elsif ($kind eq 'P') {
				BGT60::Model::check(defined($active) && @fields == 7, 'unexpected or malformed BGTP P');
				my ($rank, $bin, $method) = map { decimal($_) } @fields[0 .. 2];
				BGT60::Model::check($rank == $active->{rank} && $rank < $active->{n},
					'BGTP rank mismatch');
				BGT60::Model::check($fields[3] =~ /\A[0-9A-Fa-f]{16}\z/, 'invalid BGTP power hex');
				my $power = unpack('Q>', pack('H*', $fields[3]));
				my ($offset, $range, $contrast) = map { fraction($_) } @fields[4 .. 6];
				my $r = $active->{ref}[$rank];
				BGT60::Model::check($bin == $r->{bin} && $method == $r->{method} &&
					$power == $r->{power},
					'BGTP bin, method or power mismatch');
				BGT60::Model::check(abs($offset) <= 0.50000001 && $contrast >= 0 && $contrast <= 1 &&
					abs($offset - $r->{offset}) <= 2e-7 &&
					abs($contrast - $r->{contrast}) <= 2e-7 &&
					abs($range - $r->{range}) <= 2e-7 * ($r->{range} > 1 ? $r->{range} : 1),
					'BGTP interpolation, range or contrast mismatch');
				$active->{rank}++;
			} elsif ($kind eq 'END') {
				BGT60::Model::check(defined($active) && @fields == 1 &&
					decimal($fields[0]) == $active->{frame} && $active->{rank} == $active->{n},
					'incomplete or mismatched BGTP END');
				$checked{$active->{capture}{line}} = 1;
				$active = undef;
				$reports++;
			} else {
				BGT60::Model::check(0, "unknown BGTP record $kind");
			}
			1;
		};
		if (!$ok) {
			my $error = $@;
			$error =~ s/\s+\z//;
			push @errors, "line $lineno: $error";
			$active = undef;
		}
	}
	push @errors, 'EOF: incomplete BGTP report' if defined($active);
	foreach my $c (@$captures) {
		push @errors, "frame $c->{frame}, line $c->{line}: missing valid BGTP report"
			unless $checked{$c->{line}};
	}
	return (\@errors, $reports);
}

1;
