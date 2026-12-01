#
# Host.pm
#
# Author: Jan Rusnak.
# (c) 2026 AZTech.
#

package BGT60Test::Host;

use strict;
use warnings;
use IO::Handle ();

sub check_status {
	my ($status, $where) = @_;

	die "$where: terminated by signal " . ($status & 127) . "\n" if ($status & 127);
	die "$where: exit status " . ($status >> 8) . "\n" if ($status != 0);
}

sub run {
	my @cmd = @_;
	my $status = system { $cmd[0] } @cmd;

	die "cannot execute or wait for $cmd[0]: $!\n" if ($status == -1);
	check_status($status, "command failed: @cmd");
}

sub geometry_flags {
	my ($n, $m) = @_;
	my $shift = 0;

	$shift++ while ((1 << $shift) < $m);
	return ("-DTEST_N=${n}U", "-DTEST_M=${m}U", "-DTEST_SHIFT=${shift}U");
}

sub flags {
	my $c = shift();

	return ('-std=c11', '-O2', '-fno-fast-math', '-Wall', '-Wextra', '-Werror=undef',
		"-I$c->{root}/src", "-I$c->{tests}/common");
}

sub read_line {
	my ($fh, $where) = @_;

	local $! = 0;
	my $line = <$fh>;
	my $error = $!;
	if ($fh->error() || (!defined($line) && $error)) {
		die "$where: read driver: $error\n" if $error;
		die "$where: read driver failed\n";
	}
	return $line;
}

sub close_driver {
	my ($fh, $where) = @_;

	local $! = 0;
	return if close($fh);
	my $status = $?;
	my $error = $!;
	die "$where: close driver: $error\n" if $error;
	die "$where: cannot obtain driver status\n" if ($status == -1);
	check_status($status, "$where: driver failed");
	die "$where: close driver failed\n";
}

sub record {
	my ($fh, $type, $where) = @_;
	my $line = read_line($fh, $where);

	if (!defined($line)) {
		close_driver($fh, $where);
		die "$where: missing $type record\n";
	}
	my ($kind, @fields) = split(' ', $line);
	die "$where: expected $type, got $line" unless ($kind eq $type);
	return @fields;
}

sub hex_power {
	my $s = shift();

	die "invalid power: $s\n" unless ($s =~ /\A[0-9a-f]{16}\z/);
	return unpack('Q>', pack('H*', $s));
}

sub end_stream {
	my ($fh, $where) = @_;

	die "$where: unexpected trailing data\n" if defined(read_line($fh, $where));
	close_driver($fh, $where);
}

1;
