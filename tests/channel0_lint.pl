#!/usr/bin/perl
# SPDX-License-Identifier: GPL-2.0-or-later
#
# channel0_lint.pl
#
# Every channel-0 transfer in the cnc sources reaches cnc_engine_note with
# the kind its call site has (enum cnc_xfer, src/cnc_backtrack.h), so a
# failed transfer always decides the engine's state and a clear's kind
# always comes from its flags. The lint reads src/cnc*.c and fails when:
#
#   - a channel-0 helper is called anywhere the table below does not name
#     (an unwrapped call, or a new one nobody classified);
#   - a call the table names is not the first argument of
#     cnc_engine_note(self, ...), or its kind is not the table's;
#   - an SDMA call is neither a channel-0 helper nor one of the known
#     calls that take no channel-0 transfer;
#   - a table entry is not found exactly once.
#
# The probe's script load (load_sdma_script) is the one unwrapped call: a
# failure there fails the probe, and the full context load is the resync.
#
# Usage: perl channel0_lint.pl [src-dir]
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

# The calls that make a channel-0 transfer: the SDMA driver's script, data
# memory and partial context helpers, and sdma_macros.h's register macros.
my %channel0 = map { $_ => 1 } qw(
  sdma_load_script sdma_load_partial_context sdma_fetch_partial_context
  sdma_write_datamem sdma_fetch_datamem sdma_print_context
  sdma_get_reg sdma_set_reg sdma_get_regs sdma_set_regs
);
# SDMA calls that take no channel-0 transfer.
my %other = map { $_ => 1 } qw(
  sdma_engine_get sdma_get_channel sdma_put_channel sdma_setup_channel
  sdma_event_enable sdma_event_disable sdma_set_channel_priority
  sdma_set_channel_interrupt_callback sdma_config_ownership
  sdma_channel_context_base sdma_context_address_for_channel
  sdma_reg_number sdma_context_show
);
# file:function:helper => the kind cnc_engine_note takes, "probe" for the
# unwrapped probe load, or "result:<kind>" for a helper whose answer is a
# byte count that the function notes when it is an error.
my %table = (
  'cnc.c:load_sdma_script:sdma_write_datamem'             => 'probe',
  'cnc.c:load_sdma_script:sdma_load_partial_context'      => 'probe',
  'cnc.c:verify_sdma_script:sdma_fetch_datamem'           => 'CNC_XFER_KEEPS_RING',
  'cnc.c:verify_sdma_script:sdma_write_datamem'           => 'CNC_XFER_KEEPS_RING',
  'cnc.c:cnc_get_position:sdma_fetch_partial_context'     => 'CNC_XFER_KEEPS_RING',
  'cnc.c:cnc_run_with_options:sdma_set_regs'              => 'CNC_XFER_CHANGES_RING',
  'cnc.c:cnc_run_with_options:sdma_set_reg'               => 'CNC_XFER_CHANGES_RING',
  'cnc.c:cnc_print_sdma_context:sdma_print_context'       => 'result:CNC_XFER_KEEPS_RING',
  'cnc.c:cnc_set_motor_lock:sdma_set_reg'                 => 'CNC_XFER_KEEPS_RING',
  'cnc.c:cnc_get_motor_lock:sdma_get_reg'                 => 'CNC_XFER_KEEPS_RING',
  'cnc_buffer.c:cnc_buffer_sync_head:sdma_get_reg'        => 'CNC_XFER_KEEPS_RING',
  'cnc_buffer.c:cnc_buffer_add_user_data:sdma_set_reg'    => 'CNC_XFER_CHANGES_RING',
  'cnc_buffer.c:cnc_buffer_clear:sdma_load_partial_context' => 'cnc_clear_xfer(flags)',
);

my @errors;
my %seen;
my $checked = 0;

# Comments and string literals become spaces, newlines kept, so offsets and
# line numbers stay those of the source.
sub blank { my ($s) = @_; $s =~ s/[^\n]/ /g; return $s; }
sub strip {
  my ($t) = @_;
  $t =~ s{(/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*')}{blank($1)}gse;
  return $t;
}
sub line_of { my ($t, $pos) = @_; return 1 + (substr($t, 0, $pos) =~ tr/\n//); }
# The offset just past the parenthesis that closes the one at $open.
sub close_paren {
  my ($t, $open) = @_;
  my $depth = 0;
  for (my $i = $open; $i < length $t; $i++) {
    my $c = substr($t, $i, 1);
    $depth++ if $c eq '(';
    if ($c eq ')') { $depth--; return $i + 1 if $depth == 0; }
  }
  return -1;
}

my @files = sort glob("$dir/cnc*.c");
push @errors, "no cnc*.c sources in $dir" unless @files;
for my $path (@files) {
  open(my $fh, '<', $path) or die "$path: $!";
  local $/;
  my $text = strip(<$fh>);
  close $fh;
  (my $file = $path) =~ s{.*/}{};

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

  while ($text =~ /\b(sdma_\w+)\s*\(/g) {
    my ($helper, $at, $open) = ($1, $-[0], $+[0] - 1);
    my $line = line_of($text, $at);
    next if $other{$helper};
    unless ($channel0{$helper}) {
      push @errors, "$file:$line: $helper is not classified (channel-0 helper or not)";
      next;
    }
    my ($func, $fstart, $fend) = $func_at->($at);
    next if $at == $fstart;   # a definition, not a call
    my $key = "$file:$func:$helper";
    my $want = $table{$key};
    $seen{$key}++;
    $checked++;
    unless (defined $want) {
      push @errors, "$file:$line: $helper in $func is a channel-0 call the table does not name";
      next;
    }
    next if $want eq 'probe';
    if ($want =~ /^result:(.*)$/) {
      my $kind = quotemeta $1;
      my $body = substr($text, $fstart, $fend - $fstart);
      push @errors, "$file:$line: $func does not note the error of $helper with $1"
        unless $body =~ /cnc_engine_note\s*\(\s*self\s*,\s*\(int\)\s*\w+\s*,\s*$kind\s*\)/;
      next;
    }
    unless (substr($text, 0, $at) =~ /cnc_engine_note\s*\(\s*self\s*,\s*\z/) {
      push @errors, "$file:$line: $helper in $func is not the first argument of cnc_engine_note";
      next;
    }
    my $after = close_paren($text, $open);
    my $rest = substr($text, $after);
    my $kind = '';
    if ($rest =~ /^\s*,\s*/) {
      my $from = $after + $+[0];
      my $depth = 0;
      for (my $i = $from; $i < length $text; $i++) {
        my $c = substr($text, $i, 1);
        $depth++ if $c eq '(';
        if ($c eq ')') { last if $depth == 0; $depth--; }
        $kind .= $c;
      }
    }
    $kind =~ s/\s+//g;
    (my $want_n = $want) =~ s/\s+//g;
    push @errors, "$file:$line: $helper in $func is noted as '$kind', the table says '$want'"
      unless $kind eq $want_n;
  }
}

for my $key (sort keys %table) {
  my $n = $seen{$key} // 0;
  push @errors, "table entry $key found $n times, not once" unless $n == 1;
}

if (@errors) {
  print STDERR "channel0_lint: $_\n" for @errors;
  printf STDERR "channel0_lint: %d problem(s)\n", scalar @errors;
  exit 1;
}
printf "channel0_lint: %d channel-0 calls checked, all noted with their kind\n", $checked;
exit 0;
