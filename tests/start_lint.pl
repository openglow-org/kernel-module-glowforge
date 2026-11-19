#!/usr/bin/perl
# Copyright 2026 514 LLC d/b/a OpenGlow
# Written by Scott Wiederhold
# SPDX-License-Identifier: GPL-2.0-or-later
#
# start_lint.pl
#
# The run start's claim and the stops that refuse it (struct cnc_start,
# src/cnc_backtrack.h) are host-tested as rules; this lint checks that the
# module calls them where the rules need them, and that a plain run start
# puts the laser PWM at zero duty in the register itself. It reads
# src/cnc*.c and fails when:
#
#   - a stop request (cnc_stop, cnc_halt, cnc_disable) does not move the stop
#     generation as its first act under status_lock, in every state;
#   - _driver_stop does not move it;
#   - the dead-man close does not halt in every state;
#   - a step frequency or ramp rate setter does not refuse while a start
#     holds the claim;
#   - the run start does not take the claim (once the reboot stop's refusal
#     passes), or does not give it back after the claimed start returns,
#     undo included, or can return any other way once it holds the claim;
#   - the commit does not decide under status_lock, taken just before it,
#     with the fault from cnc_start_faulted (latched, pending or on the
#     line, the lines read by _cnc_live_faults) and the stop from
#     cnc_start_stopped, or goes to the running state on any answer but 0;
#   - the driver goes to the running state anywhere but that commit, or the
#     claim is touched in a function this table does not name;
#   - the idle laser sample is not zero; a plain run start does not write it
#     to the sample register itself before the commit's lock, with no
#     channel priority set in between, or the probe does not write it; a
#     run keeps the duty, or a resume or a backward run resets it; or the
#     laser PWM's duty is set through the PWM framework anywhere (the
#     framework skips a request for the duty it last applied, which the
#     script's power bytes have left stale);
#   - the lint could be reading code the compiler does not: a source holds
#     "#if 0"; a rule's match, a file rule's included, lies anywhere from
#     an #if, #ifdef or #ifndef to its #endif (its #else and #elif branches
#     included); or a checked body holds a #define;
#   - a rule's function is missing, or its pattern is not found the number
#     of times the rule names (once, unless it names another count).
#
# Usage: perl start_lint.pl [src-dir]
#
# This program is free software; you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation; either version 2 of the License, or
# (at your option) any later version.

use strict;
use warnings;

my $dir = shift // '../src';

my $first_under_lock = qr/spin_lock_bh\(&self->status_lock\);\s*cnc_start_stop\(&self->start\);/;
my $rates = qr/ret\s*=\s*cnc_start_rates_errno\(&self->start,\s*self->status\.state\);\s*if\s*\(!ret\)\s*\{/;

# file:function => patterns its body (comments and strings blanked) must
# match, each exactly once, or [pattern, count] for another count.
my %rules = (
  'cnc.c:_driver_stop' => [ qr/cnc_start_stop\(&self->start\);/ ],
  'cnc.c:cnc_stop' => [ $first_under_lock ],
  'cnc.c:cnc_halt' => [ $first_under_lock ],
  'cnc.c:cnc_disable' => [ $first_under_lock ],
  'cnc_api.c:pulsedev_close' => [
    qr/if\s*\(\s*self->deadman_switch_active\s*\)\s*\{\s*if\s*\(\s*st\s*==\s*STATE_RUNNING\s*\)\s*\{[^{}]*\}\s*cnc_halt\(self\);/ ],
  'cnc.c:cnc_set_step_frequency' => [ $rates ],
  'cnc.c:cnc_set_ramp_rate_hz_per_s' => [ $rates ],
  'cnc.c:cnc_run_with_options' => [
    qr/spin_lock_bh\(&self->status_lock\);\s*ret\s*=\s*cnc_shutdown_errno\(self->status\.shut_down\);\s*if\s*\(!ret\)\s*\{\s*ret\s*=\s*cnc_start_claim\(&self->start,\s*self->status\.state,\s*&stop_gen\);/,
    qr/spin_unlock_bh\(&self->status_lock\);\s*if\s*\(ret\)\s*\{\s*return\s+ret;\s*\}\s*ret\s*=\s*cnc_run_claimed\(self,\s*opts,\s*stop_gen\);\s*spin_lock_bh\(&self->status_lock\);\s*cnc_start_release\(&self->start\);\s*spin_unlock_bh\(&self->status_lock\);\s*return\s+ret;\s*\}\s*$/,
    [ qr/\breturn\b/, 2 ] ],
  'cnc.c:cnc_run_claimed' => [
    qr/spin_lock_bh\(&self->status_lock\);\s*faulted\s*=\s*cnc_start_faulted\(self->status\.triggered_faults,\s*\(u32\)self->pending_faults,\s*_cnc_live_faults\(self\),\s*self->ignored_faults\);\s*ret\s*=\s*cnc_run_commit_errno\(faulted,\s*cnc_start_stopped\(&self->start,\s*stop_gen\),\s*self->status\.state,\s*self->status\.engine_unknown,\s*self->status\.shut_down\);/,
    qr/\}\s*else\s+if\s*\(!ret\)\s*\{\s*bool\s+waypoint_armed\s*=\s*\(num_steps\s*>\s*0\);\s*self->status\.state\s*=\s*STATE_RUNNING;/,
    qr/self->status\.state\s*=\s*STATE_RUNNING;/,
    qr/if\s*\(!opts\.preserve_power\)\s*\{\s*io_pwm_write_sample\(&self->laser_pwm,\s*LASER_PWM_IDLE_SAMPLE\);\s*\}(?:(?!sdma_set_channel_priority|spin_lock_bh|epit_start).)*spin_lock_bh\(&self->status_lock\);\s*faulted\s*=/s,
    qr/sdma_set_channel_priority\(/,
    qr/if\s*\(ret\s*&&\s*ret\s*!=\s*-ESHUTDOWN\s*&&\s*!was_powered\)\s*\{\s*stepper_power_off\(self\);\s*\}\s*return\s+ret;\s*\}\s*$/ ],
  'cnc.c:_cnc_live_faults' => [
    qr/u32\s+live\s*=\s*0;\s*int\s+i;\s*for\s*\(i\s*=\s*0;\s*i\s*<\s*NUM_STEPPER_FAULT_SIGNALS;\s*i\+\+\)\s*\{\s*if\s*\(gpio_get_value\(self->gpios\[stepper_fault_gpios\[i\]\]\)\s*==\s*0\)\s*\{\s*live\s*\|=\s*\(1\s*<<\s*i\);\s*\}\s*\}\s*return\s+live;\s*\}\s*$/ ],
  'cnc.c:cnc_run' => [ qr/\.preserve_power\s*=\s*false\s*\}/ ],
  'cnc.c:cnc_backtrack' => [ qr/\.preserve_power\s*=\s*true\s*\}/ ],
  'cnc.c:cnc_resume' => [ qr/\.preserve_power\s*=\s*true\s*\}/ ],
  'cnc.c:cnc_probe' => [
    qr/io_pwm_write_sample\(&self->laser_pwm,\s*LASER_PWM_IDLE_SAMPLE\);/ ],
);
# Patterns that may appear only in the functions named with them (none:
# nowhere at all).
my %only_in = (
  'self->status.state = STATE_RUNNING' => [ qr/self->status\.state\s*=\s*STATE_RUNNING\b/, 'cnc.c:cnc_run_claimed' ],
  'self->start' => [ qr/self->start\b/,
                     join(' ', map { "cnc.c:$_" } qw(_driver_stop cnc_stop cnc_halt cnc_disable
                          cnc_set_step_frequency cnc_set_ramp_rate_hz_per_s cnc_run_with_options
                          cnc_run_claimed)) ],
  'cnc_run_claimed(' => [ qr/\bcnc_run_claimed\s*\(/, 'cnc.c:cnc_run_with_options cnc.c:cnc_run_claimed' ],
  'the laser PWM through the framework' => [ qr/io_pwm_set_duty_cycle\s*\(\s*&self->laser_pwm/, '' ],
);
# file => patterns the file (comments and strings blanked) must match once.
my %file_rules = (
  'cnc.c' => [ qr/^#define\s+LASER_PWM_IDLE_SAMPLE\s+0\s*$/m ],
);

my @errors;

# Comments and string literals become spaces, newlines kept, so offsets and
# line numbers stay those of the source.
sub blank { my ($s) = @_; $s =~ s/[^\n]/ /g; return $s; }
sub strip {
  my ($t) = @_;
  $t =~ s{(/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*')}{blank($1)}gse;
  return $t;
}
sub line_of { my ($t, $pos) = @_; return 1 + (substr($t, 0, $pos) =~ tr/\n//); }

my %body;     # file:function => stripped body text
my %body_at;  # file:function => the body's offset in its file
my %regions;  # file => [start, end] of each #if/#ifdef/#ifndef ... #endif region

# Whether the span [$s, $e) of $file overlaps a preprocessor conditional.
sub in_region {
  my ($file, $s, $e) = @_;
  for my $r (@{$regions{$file} // []}) {
    return 1 if $s < $r->[1] && $e > $r->[0];
  }
  return 0;
}

my @files = sort glob("$dir/cnc*.c");
push @errors, "no cnc*.c sources in $dir" unless @files;
for my $path (@files) {
  open(my $fh, '<', $path) or die "$path: $!";
  local $/;
  my $text = strip(<$fh>);
  close $fh;
  (my $file = $path) =~ s{.*/}{};

  # Preprocessor conditionals, nested ones each their own region.
  my (@open, @closed);
  while ($text =~ /^[ \t]*#[ \t]*(if|ifdef|ifndef|endif)\b[^\n]*$/mg) {
    if ($1 eq 'endif') {
      my $s = pop @open;
      push @closed, [$s, $+[0]] if defined $s;
    } else {
      push @open, $-[0];
    }
  }
  push @errors, "$file: an #if with no #endif" if @open;
  $regions{$file} = \@closed;

  for my $re (@{$file_rules{$file} // []}) {
    my $n = 0;
    while ($text =~ /$re/g) {
      $n++;
      push @errors, "$file: a file rule's match lies inside a preprocessor conditional: $re"
        if in_region($file, $-[0], $+[0]);
    }
    push @errors, "$file: a file rule's pattern is found $n times, not once: $re" unless $n == 1;
  }
  delete $file_rules{$file};
  while ($text =~ /^[ \t]*#[ \t]*if[ \t]*\(?[ \t]*0[ \t]*\)?[ \t]*$/mg) {
    push @errors, sprintf("%s:%d: #if 0 hides code from the compiler that this lint would read",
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
  for my $i (0 .. $#funcs) {
    my ($at, $name) = @{$funcs[$i]};
    my $end = $i < $#funcs ? $funcs[$i + 1][0] : length $text;
    # The body ends at the function's closing brace, a "}" at column 0.
    my $chunk = substr($text, $at, $end - $at);
    $chunk =~ s/(^\}[^\n]*\n).*\z/$1/ms;
    $body{"$file:$name"} = $chunk;
    $body_at{"$file:$name"} = $at;
  }
  for my $what (sort keys %only_in) {
    my ($re, $allowed) = @{$only_in{$what}};
    my %ok = map { $_ => 1 } split ' ', $allowed;
    for my $i (0 .. $#funcs) {
      my ($at, $name) = @{$funcs[$i]};
      next if $ok{"$file:$name"};
      my $b = $body{"$file:$name"};
      while ($b =~ /$re/g) {
        push @errors, sprintf("%s:%d: %s in %s, which may hold it only in %s",
                              $file, line_of($text, $at + $-[0]), $what, $name, $allowed);
      }
    }
  }
}

push @errors, "$_: no such file for its file rules" for sort keys %file_rules;

my $checked = 0;
for my $key (sort keys %rules) {
  my $b = $body{$key};
  unless (defined $b) {
    push @errors, "$key: no such function";
    next;
  }
  my ($file) = split /:/, $key;
  push @errors, "$key: a checked body holds a #define" if $b =~ /^[ \t]*#[ \t]*define\b/m;
  for my $rule (@{$rules{$key}}) {
    my ($re, $want) = ref($rule) eq 'ARRAY' ? @$rule : ($rule, 1);
    my $n = 0;
    while ($b =~ /$re/g) {
      $n++;
      push @errors, "$key: a rule's match lies inside a preprocessor conditional: $re"
        if in_region($file, $body_at{$key} + $-[0], $body_at{$key} + $+[0]);
    }
    $checked++;
    push @errors, "$key: a rule's pattern is found $n times, not $want: $re" unless $n == $want;
  }
}

if (@errors) {
  print STDERR "start_lint: $_\n" for @errors;
  printf STDERR "start_lint: %d problem(s)\n", scalar @errors;
  exit 1;
}
printf "start_lint: %d call-site rules checked\n", $checked;
exit 0;
