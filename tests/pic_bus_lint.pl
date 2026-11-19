#!/usr/bin/perl
# SPDX-License-Identifier: GPL-2.0-or-later
#
# pic_bus_lint.pl
#
# The PIC driver reaches its bus only through the rules of src/pic_bus.h,
# which the host tests own, and its board-only wiring is held to the call
# sites below. Comments and string literals do not count, and nothing the
# compiler may leave out counts as a call site: a listed call, an ops table
# member or the shutdown hook inside an #if, #ifdef or #ifndef region fails,
# and so does any #if 0 or if (0) in the files that hold them.
#
# Read from src/pic*.c and src/glowforge.c, the lint fails when:
#
#   - a listed call is not made exactly once from each function its row
#     names, and from nowhere else (the SPI transfer from pic_spi_xfer, the
#     bus's transfer from pic_transfer, its close from the close op, a
#     recovery from pic_recover, the probe's bus from pic_probe, the
#     shutdown's order from pic_shutdown, pic_recover from the probe and the
#     sampler's resync op, the sampler's rewrite from its restore op, the
#     sampler's stop from the close op and pic_remove);
#   - a listed function does not make the call its row names (the bus's
#     lock and unlock ops take and release the PIC's mutex, the restore op
#     rewrites the outputs, the flush op flushes the LED queue);
#   - an ops table holds other members, or other functions, than its row
#     names (the bus's may add a pre-close op);
#   - the PIC driver has no .shutdown = pic_shutdown.
#
# Read from every src/*.c and every src/*.h but pic_bus.h, it fails on:
#
#   - an SPI transfer call anywhere but pic_spi_xfer;
#   - an xfer member called, or the bus's ops table used, other than as a
#     pic_bus_* call's argument or by its own definition;
#   - the bus's state named anywhere but as the first argument of a
#     pic_bus_* call (&self->bus): no field read or write, no pointer to it.
#
# Usage: perl pic_bus_lint.pl [src-dir]
#
# Copyright 2026 514 LLC d/b/a OpenGlow
# Written by Scott Wiederhold
#
# This program is free software; you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation; either version 2 of the License, or
# (at your option) any later version.

use strict;
use warnings;

my $dir = shift // '../src';

# The SPI core's transfer calls.
my $spi_call = qr/\bspi_(?:sync|sync_transfer|sync_locked|async|write|read|write_then_read|w8r8|w8r16|w8r16be|bus_lock)\s*\(/;

# callee => the "file:function" call sites it has, each exactly once.
my %calls = (
  'spi_sync_transfer'   => ['pic.c:pic_spi_xfer'],
  'pic_bus_transfer'    => ['pic.c:pic_transfer'],
  'pic_bus_close'       => ['pic.c:pic_close_op_close_bus'],
  'pic_bus_recover'     => ['pic.c:pic_recover'],
  'pic_bus_init'        => ['pic.c:pic_probe'],
  'pic_close'           => ['pic.c:pic_shutdown'],
  'pic_recover'         => ['pic.c:pic_probe', 'pic_sampler.c:pic_sampler_op_resync'],
  'pic_restore_outputs' => ['pic_sampler.c:pic_sampler_op_restore'],
  'pic_sampler_stop'    => ['pic.c:pic_close_op_stop_sampler', 'pic.c:pic_remove'],
);

# "file:function" => a call its body must make.
my %makes = (
  'pic.c:pic_bus_op_lock'         => qr/\bmutex_lock\s*\(\s*&\s*self\s*->\s*lock\s*\)/,
  'pic.c:pic_bus_op_unlock'       => qr/\bmutex_unlock\s*\(\s*&\s*self\s*->\s*lock\s*\)/,
  'pic.c:pic_bus_op_restore'      => qr/\breturn\s+pic_restore_locked\s*\(/,
  'pic.c:pic_close_op_flush_leds' => qr/\bflush_workqueue\s*\(\s*self\s*->\s*led_wq\s*\)/,
);

# "file:table" => { member => function }, every member required; and the
# members a table may add.
my %tables = (
  'pic.c:pic_bus_ops' => { lock => 'pic_bus_op_lock', unlock => 'pic_bus_op_unlock',
                           xfer => 'pic_spi_xfer', restore => 'pic_bus_op_restore' },
  'pic.c:pic_close_ops' => { stop_sampler => 'pic_close_op_stop_sampler',
                             close_bus => 'pic_close_op_close_bus',
                             flush_leds => 'pic_close_op_flush_leds' },
);
my %table_optional = ('pic.c:pic_bus_ops' => { pre_close => 1 });
# "file:table" => { member => function } that must be among a table's members.
my %table_has = (
  'pic_sampler.c:pic_sampler_ops' => { resync => 'pic_sampler_op_resync',
                                       restore => 'pic_sampler_op_restore' },
);

my @errors;
my %seen;

# Comments and string literals become spaces, newlines kept, so offsets and
# line numbers stay those of the source.
sub blank { my ($s) = @_; $s =~ s/[^\n]/ /g; return $s; }
sub strip {
  my ($t) = @_;
  $t =~ s{(/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*')}{blank($1)}gse;
  return $t;
}
sub line_of { my ($t, $pos) = @_; return 1 + (substr($t, 0, $pos) =~ tr/\n//); }
sub slurp {
  my ($path) = @_;
  open(my $fh, '<', $path) or die "$path: $!";
  local $/;
  my $t = <$fh>;
  close $fh;
  return strip($t);
}
# The [start, end] of every #if/#ifdef/#ifndef ... #endif region.
sub regions {
  my ($t, $file) = @_;
  my (@open, @out);
  while ($t =~ /^[ \t]*#[ \t]*(if|ifdef|ifndef|endif)\b[^\n]*$/mg) {
    if ($1 eq 'endif') {
      my $s = pop @open;
      push @out, [$s, $+[0]] if defined $s;
    } else {
      push @open, $-[0];
    }
  }
  push @errors, "$file: an #if with no #endif" if @open;
  return @out;
}
sub in_regions {
  my ($at, @r) = @_;
  for my $r (@r) { return 1 if $at > $r->[0] && $at < $r->[1]; }
  return 0;
}

# Every source but the rules' own header: what no file may do.
my @all = grep { !m{/pic_bus\.h$} } (sort(glob("$dir/*.c")), sort(glob("$dir/*.h")));
for my $path (@all) {
  my $text = slurp($path);
  (my $file = $path) =~ s{.*/}{};
  while ($text =~ /$spi_call/g) {
    my $at = $-[0];
    (my $callee = substr($text, $at)) =~ s/\s*\(.*//s;
    next if $file eq 'pic.c' && $callee eq 'spi_sync_transfer';   # held by %calls
    push @errors, sprintf("%s:%d: %s: the PIC is reached only through pic_spi_xfer",
                          $file, line_of($text, $at), $callee);
  }
  while ($text =~ /(?:\.|->)\s*xfer\s*\(/g) {
    push @errors, sprintf("%s:%d: an xfer member called outside src/pic_bus.h",
                          $file, line_of($text, $-[0]));
  }
  while ($text =~ /\bpic_bus_ops\b/g) {
    my ($at, $end) = ($-[0], $+[0]);
    my $before = substr($text, 0, $at);
    next if $before =~ /\bstruct\s+\z/;                                  # the type's name
    next if $before =~ /\bstatic\s+const\s+struct\s+pic_bus_ops\s+\z/;   # its definition
    next if $before =~ /\bpic_bus_\w+\s*\(\s*&\s*self\s*->\s*bus\s*,\s*&\s*\z/
         && substr($text, $end) =~ /^\s*,/;                              # a pic_bus_* call's ops
    push @errors, sprintf("%s:%d: the bus's ops table used outside a pic_bus_* call",
                          $file, line_of($text, $at));
  }
  while ($text =~ /(?:\.|->)\s*bus\b/g) {
    my ($at, $end) = ($-[0], $+[0]);
    my $before = substr($text, 0, $at);
    next if $before =~ /\bpic_bus_\w+\s*\(\s*&\s*self\s*\z/ && substr($text, $end) =~ /^\s*[,)]/;
    push @errors, sprintf("%s:%d: the bus's state named outside a pic_bus_* call's first argument",
                          $file, line_of($text, $at));
  }
}

# The files that hold the driver's wiring.
my $hook = 0;
my @files = (sort(glob("$dir/pic*.c")), "$dir/glowforge.c");
push @errors, "no pic*.c sources in $dir" unless glob("$dir/pic*.c");
for my $path (@files) {
  my $text = slurp($path);
  (my $file = $path) =~ s{.*/}{};
  my @reg = regions($text, $file);

  while ($text =~ /^[ \t]*#[ \t]*if[ \t]*\(?[ \t]*0[ \t]*\)?[ \t]*$/mg) {
    push @errors, sprintf("%s:%d: #if 0 hides code from the compiler that this lint would read",
                          $file, line_of($text, $-[0]));
  }
  while ($text =~ /\bif\s*\(\s*(?:0|false)\s*\)/g) {
    push @errors, sprintf("%s:%d: if (0) hides code that this lint would read",
                          $file, line_of($text, $-[0]));
  }

  # Function definitions: a line at column 0 naming a function, not ending
  # in a semicolon. The body runs to the next one.
  my @funcs;
  while ($text =~ /^([A-Za-z_][\w \t\*]*?\b(\w+)\s*\([^\n]*)$/mg) {
    my ($line, $name, $at) = ($1, $2, $-[0]);
    next if $line =~ /;\s*$/;
    push @funcs, [$at, $name];
  }
  my $func_at = sub {
    my ($pos) = @_;
    my ($name, $start, $end) = ('(file scope)', 0, length $text);
    for my $i (0 .. $#funcs) {
      last if $funcs[$i][0] > $pos;
      ($start, $name) = @{$funcs[$i]};
      $end = $i < $#funcs ? $funcs[$i + 1][0] : length $text;
    }
    return ($name, $start, $end);
  };

  if ($file eq 'glowforge.c') {
    while ($text =~ /\.shutdown\s*=\s*pic_shutdown\b/g) {
      if (in_regions($-[0], @reg)) {
        push @errors, sprintf("%s:%d: .shutdown = pic_shutdown inside a conditional region",
                              $file, line_of($text, $-[0]));
      } else {
        $hook++;
      }
    }
    next;
  }

  my $names = join '|', map { quotemeta } sort keys %calls;
  while ($text =~ /\b($names)\s*\(/g) {
    my ($callee, $at) = ($1, $-[0]);
    my ($func, $fstart) = $func_at->($at);
    next if $func eq $callee && line_of($text, $at) == line_of($text, $fstart);   # its definition
    if (in_regions($at, @reg)) {
      push @errors, sprintf("%s:%d: %s in %s inside a conditional region", $file, line_of($text, $at),
                            $callee, $func);
      next;
    }
    push @{$seen{$callee}}, "$file:$func";
  }

  for my $key (grep { /^\Q$file\E:/ } sort keys %makes) {
    (my $want = $key) =~ s/^[^:]*://;
    my @f = grep { $_->[1] eq $want } @funcs;
    if (@f != 1) {
      push @errors, sprintf("%s is defined %d times, not once", $key, scalar @f);
      next;
    }
    my ($s, $e) = ($f[0][0], length $text);
    for my $g (@funcs) { if ($g->[0] > $s) { $e = $g->[0]; last; } }
    my $body = substr($text, $s, $e - $s);
    my $re = $makes{$key};
    my $n = () = $body =~ /$re/g;
    push @errors, "$key does not make the call its row names" unless $n == 1;
    if ($body =~ /$re/ && in_regions($s + $-[0], @reg)) {
      push @errors, "$key makes its call inside a conditional region";
    }
  }

  for my $key (grep { /^\Q$file\E:/ } (sort(keys %tables), sort(keys %table_has))) {
    (my $name = $key) =~ s/^[^:]*://;
    my @defs;
    while ($text =~ /\bstruct\s+\w+\s+\Q$name\E\s*=\s*\{([^}]*)\}/g) { push @defs, [$-[0], $1]; }
    if (@defs != 1) {
      push @errors, sprintf("%s is defined %d times, not once", $key, scalar @defs);
      next;
    }
    push @errors, "$key is defined inside a conditional region" if in_regions($defs[0][0], @reg);
    my $body = $defs[0][1];
    push @errors, "$key holds a conditional region" if $body =~ /^[ \t]*#/m;
    my %got;
    while ($body =~ /\.\s*(\w+)\s*=\s*([^,\s}]+)/g) { $got{$1} = $2; }
    my $want = $tables{$key} // $table_has{$key};
    for my $m (sort keys %$want) {
      push @errors, sprintf("%s.%s is %s, not %s", $key, $m, $got{$m} // 'missing', $want->{$m})
        unless ($got{$m} // '') eq $want->{$m};
    }
    next unless $tables{$key};
    for my $m (sort keys %got) {
      next if $want->{$m} || $table_optional{$key}{$m};
      push @errors, "$key holds a member its row does not name: .$m";
    }
  }
}

for my $callee (sort keys %calls) {
  my @want = sort @{$calls{$callee}};
  my @got = sort @{$seen{$callee} // []};
  push @errors, sprintf("%s is called from %s, not once from each of %s",
                        $callee, @got ? join(', ', @got) : 'nowhere', join(', ', @want))
    unless "@got" eq "@want";
}
push @errors, "glowforge.c: the PIC driver has no .shutdown = pic_shutdown" unless $hook == 1;

if (@errors) {
  print STDERR "pic_bus_lint: $_\n" for @errors;
  printf STDERR "pic_bus_lint: %d problem(s)\n", scalar @errors;
  exit 1;
}
printf "pic_bus_lint: the PIC's bus reached through its rules; %d call rows, %d bodies, %d tables held\n",
  scalar keys %calls, scalar keys %makes, scalar(keys %tables) + scalar(keys %table_has);
exit 0;
