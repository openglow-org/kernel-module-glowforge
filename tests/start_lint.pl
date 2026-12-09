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
#   - the stop, halt, disable or enable sequence (src/cnc_cmd.h, whose
#     steps backtrack_test.c records) or its ops table is reached anywhere
#     but the four commands, or an op is named anywhere but its own
#     definition (and the table);
#   - _driver_stop does not move the stop generation;
#   - a run start does not publish the ring's tail itself (the write index
#     forward, the dead stop backward, in one context write of scratch5 to
#     scratch7 under pulsebuf_lock, ahead of its commit, at the body's own
#     level with no condition around it and no goto in the function), or
#     a write to the
#     ring publishes it when no run plays;
#   - the 64-bit byte total is read outside pulsebuf_lock, or position
#     bytes 20 to 31 are not zeroed;
#   - the dead-man close does not halt in every state, or does not halt,
#     relock the latch and run the dead-man chain, in that order, before
#     its two log lines, or logs anywhere else (a console line ahead of the
#     halt is a lit run played on for the line's time), or prints anything
#     but the state and the switch it read before the halt;
#   - a step frequency or ramp rate setter does not refuse while a start
#     holds the claim;
#   - the run start does not take the claim (once the reboot stop's refusal
#     passes), or does not give it back after the claimed start returns,
#     or can return any other way once it holds the claim;
#   - the commit does not silence a playing sound (sound_gate_motion,
#     src/sound_gate.h) straight before it goes to the running state, a
#     sound's start does not ask the gate in one hold of status_lock with
#     the state and the claim it reads there, the sound's end does not go
#     through the gate under that lock, or the gate is reached anywhere
#     but the commit, the remove and those two calls; the remove does not
#     silence a playing sound and forget the engine;
#   - the sound driver (sound.c) starts its hardware anywhere but the gate's
#     start, asks for a start anywhere but a write that finds no sound on,
#     enables the PWM or its FIFO interrupt, turns the amplifier on or off,
#     or marks the sound on or off outside the functions that own each; its
#     stop does not turn the amplifier off, the interrupt off and the PWM
#     off; or a function the gate reaches, or the interrupt, names a call
#     that may sleep (the clock framework's, a mutex, a wait, an
#     allocation): each runs under the engine's status_lock;
#   - the commit does not decide under status_lock, taken just before it,
#     with the fault from cnc_start_faulted (latched, pending or on the
#     line, the lines read by _cnc_live_faults) and the stop from
#     cnc_start_stopped, or goes to the running state on any answer but 0;
#   - the driver goes to the running state anywhere but that commit, or the
#     claim is reached in a function this lint does not name, or written
#     (a stop request, the claim or its release, a store, its address to
#     anything but a reader) in one that may only read it;
#   - the idle laser sample is not zero; a plain run start does not write it
#     to the sample register itself before the commit's lock, with no
#     channel priority set in between, or the probe does not write it; a
#     run keeps the duty, or a resume or a backward run resets it; or the
#     laser PWM's duty is set through the PWM framework anywhere (the
#     framework skips a request for the duty it last applied, which the
#     script's power bytes have left stale);
#   - a Z step or a data clear does not take its answer from cnc_cmd_answer
#     with its own command (the state table, cnc_backtrack.h); the power-on
#     does not answer a rail that reads off; the rail comes on anywhere but
#     the enable's power-on op, or goes off anywhere but the disable's and
#     the refused enable's ops or the remove (no run start touches it);
#   - a Z step's pulse is not in the hold of status_lock that checks the
#     state; a motor setting (the microstep and decay modes, the motor lock)
#     does not refuse under a run or a run's start, or writes outside the
#     lock a run commits under; the motor lock takes a value its rule
#     refuses;
#   - a fresh open keeps the ignored faults, or keeps the streaming flag
#     with no run in flight, or resets it under one;
#   - free does not sync and count in one hold of pulsebuf_lock or hides a
#     failed sync; a write's admission or room skips its rule;
#   - an unlock restores the FIRE drive under a run or a ramp; the FIRE
#     drive is restored anywhere but the run start's commit (as
#     latch_run_fire_drive says) and the unlock's guarded branch, once
#     each, or a GPIO is driven as an output anywhere but those and the
#     decay pins; the resume's value or the fault tasklet's stop skips its
#     rule;
#   - FIRE's pin is named outside the functions its rules place it in, or
#     more often in cnc.c than they use it (a macro at file scope is in no
#     function's body), or a GPIO is reached through a descriptor call;
#   - a pin set is applied anywhere but where its rule is (the startup set
#     at the power-on, the stop set at the stop at once, the shutdown set at
#     that stop, the two refused commits, the power-off and a panic or an
#     oops), or a stepper driver's reset, sleep or enable line is named
#     outside the pin sets: idle keeps the drivers an enable gave it;
#   - the driver's state is written anywhere but the stop at once, the run
#     start's commit, the commands' idle and the load, or more than once in
#     the probe; the motor lock is written by anything but its attribute (a
#     fresh open keeps it); the ignored fault lines are written anywhere but
#     a fresh open and their attribute;
#   - a command (the run, the enable, the disable, the stop, the halt) is
#     named in cnc.c beyond its own definition, or at all in cnc_buffer.c or
#     cnc_interlock.c (no run start and no Z step reaches the 40 V rail);
#     the fault tasklet is disabled anywhere, or the fault IRQs' free is
#     named beyond its definition, the probe's unwind and the remove; a pin
#     set's own object is named in a driver source (its pointer's name is
#     what the rules above place);
#   - the register the script writes is not the one the tree check found;
#   - the lint could be reading code the compiler does not: a source holds
#     "#if 0"; a rule's match, a file rule's included, lies anywhere from
#     an #if, #ifdef or #ifndef to its #endif (its #else and #elif branches
#     included); or a checked body holds a #define;
#   - a rule's function is missing, or its pattern is not found the number
#     of times the rule names (once, unless it names another count), or a
#     counted name is found another number of times in its file.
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

my $rates = qr/ret\s*=\s*cnc_start_rates_errno\(&self->start,\s*self->status\.state\);\s*if\s*\(!ret\)\s*\{/;

# file:function => patterns its body (comments and strings blanked) must
# match, each exactly once, or [pattern, count] for another count.
my $answer = sub { my ($cmd) = @_; return qr/a\s*=\s*cnc_cmd_answer\(CNC_CMD_$cmd,\s*self->status\.state\);/; };
my $setting = qr/spin_lock_bh\(&self->status_lock\);\s*ret\s*=\s*cnc_motor_setting_errno\(&self->start,\s*self->status\.state\);/;
# Calls that may sleep: none under the engine's status_lock, where the
# gate's calls run, nor in the sound's interrupt.
my $sleeps = qr/\b(?:clk_\w+|mutex_\w+|down\w*|msleep\w*|usleep_range|schedule\w*|wait_event\w*|
                    wait_for_completion\w*|k[mzc]alloc|kvmalloc|vmalloc|copy_(?:from|to)_user|flush_\w+|
                    cancel_\w+_sync)\s*\(/x;
my %rules = (
  'cnc.c:_driver_stop' => [ qr/cnc_start_stop\(&self->start\);/ ],
  # The stop, the halt, the disable and the enable are cnc_cmd.h's
  # sequences, host-tested step by step; teardown_lint.pl holds the four
  # commands and their ops whole, and the only_in rules below keep the ops
  # and the commands' table to them.
  # The power-on answers a rail that does not read on.
  'cnc.c:stepper_power_on_unchecked' => [
    qr/if\s*\(!ret\s*&&\s*regulator_is_enabled\(self->supply_40v\)\s*<=\s*0\)\s*\{\s*ret\s*=\s*-EIO;\s*\}\s*return\s+ret;\s*\}\s*$/ ],
  # free: the head sync and the count in one hold of pulsebuf_lock, and a
  # failed sync answered as an error.
  'cnc_buffer.c:cnc_buffer_get_free_space' => [
    qr/mutex_lock\(&self->pulsebuf_lock\);\s*ret\s*=\s*cnc_buffer_sync_head\(self\);\s*avail\s*=\s*kfifo_avail\(&self->pulsebuf_fifo\);\s*mutex_unlock\(&self->pulsebuf_lock\);\s*if\s*\(ret\)\s*\{\s*return\s+ret;\s*\}/ ],
  'cnc_api.c:free_show' => [ qr/int\s+ret\s*=\s*cnc_buffer_get_free_space\(self,\s*&space\);\s*return\s+ret\s*\?\s*ret\s*:\s*scnprintf\(/ ],
  # A write's admission, its room and its tail's publish, through their
  # rules: the publish decided in the admission's hold of status_lock, and
  # skipped, with the bytes counted, when no run plays.
  'cnc_buffer.c:cnc_buffer_add_user_data' => [
    qr/spin_lock_bh\(&self->status_lock\);\s*ret\s*=\s*cnc_write_admit_errno\(self->status\.state,\s*self->status\.running_backward\);\s*publish\s*=\s*cnc_write_publishes_tail\(self->status\.state\);\s*spin_unlock_bh\(&self->status_lock\);\s*if\s*\(ret\)\s*\{\s*goto\s+out;\s*\}/,
    qr/ret\s*=\s*cnc_write_room_errno\(kfifo_avail\(&self->pulsebuf_fifo\),\s*count,\s*CNC_BUFFER_GAP_SIZE\);\s*if\s*\(ret\)\s*\{\s*goto\s+out;\s*\}/,
    qr/self->pulsebuf_total_bytes\s*\+=\s*count;\s*if\s*\(!publish\)\s*\{\s*mutex_unlock\(&self->pulsebuf_lock\);\s*return\s+count;\s*\}\s*ret\s*=\s*cnc_engine_note\(self,\s*sdma_set_reg\(self->sdmac,\s*&self->pulsebuf_fifo\.kfifo\.in,\s*scratch5\),\s*CNC_XFER_CHANGES_RING\);/,
    [ qr/\bpublish\s*=/, 1 ] ],
  # The 64-bit total read under the lock its writers hold.
  'cnc_buffer.c:cnc_buffer_total_bytes' => [
    qr/mutex_lock\(&self->pulsebuf_lock\);\s*total\s*=\s*self->pulsebuf_total_bytes;\s*mutex_unlock\(&self->pulsebuf_lock\);/ ],
  # Position bytes 20 to 31 are reserved, and read zero.
  'cnc.c:cnc_get_position' => [
    qr/pos->bytes_total\s*=\s*cnc_buffer_total_bytes\(self\);\s*memset\(pos->reserved,\s*0,\s*sizeof\(pos->reserved\)\);\s*return\s+0;\s*\}\s*$/ ],
  # The register the script writes is the one the tree check found.
  'cnc.c:load_sdma_script' => [ qr/\.mda\s*=\s*self->sdma_gpio_bank,/ ],
  'cnc.c:cnc_sdma_bank' => [
    qr/ret\s*=\s*cnc_sdma_slots_errno\(slots,\s*CNC_SDMA_NUM_PINS,\s*&self->sdma_gpio_bank,\s*&bad\);/,
    qr/slots\[i\]\.gpio_bit\s*=\s*PIN_FROM_GPIO\(self->gpios\[p->pid\]\);\s*slots\[i\]\.want\s*=\s*p->bit;/ ],
  # The state check and the pulse in one hold of status_lock.
  'cnc.c:cnc_single_z_step' => [
    qr/spin_lock_bh\(&self->status_lock\);\s*${\ $answer->('Z_STEP')}\s*if\s*\(a\.act\s*==\s*CNC_ACT_GO\)\s*\{[^{}]*gpio_set_value\(z_dir_gpio,\s*0\);\s*\}\s*spin_unlock_bh\(&self->status_lock\);\s*return\s+a\.ret;\s*\}\s*$/,
    [ qr/\bgpio_set_value\s*\(/, 4 ] ],
  'cnc.c:cnc_clear_pulse_data' => [
    qr/spin_lock_bh\(&self->status_lock\);\s*ret\s*=\s*cnc_cmd_answer\(CNC_CMD_CLEAR,\s*self->status\.state\)\.ret;\s*spin_unlock_bh/ ],
  # The motor settings refuse under a run or a run's start, and write
  # under the lock a run commits under.
  'cnc.c:cnc_set_microstep_mode' => [ qr/$setting\s*if\s*\(!ret\)\s*\{[^{}]*\}\s*spin_unlock_bh\(&self->status_lock\);\s*return\s+ret;\s*\}\s*$/ ],
  'cnc.c:cnc_set_decay_mode' => [ qr/$setting\s*if\s*\(!ret\)\s*\{\s*switch\s*\(mode\)\s*\{[^{}]*\}\s*self->decay_mode\[axis\]\s*=\s*mode;\s*\}\s*spin_unlock_bh\(&self->status_lock\);\s*return\s+ret;\s*\}\s*$/,
    [ qr/\bgpio_direction_output\s*\(\s*self->gpios\[pin\],\s*[01]\s*\)/, 2 ], [ qr/\bgpio_direction_output\s*\(/, 2 ] ],
  'cnc.c:cnc_set_motor_lock' => [ qr/^[^{]*\{[^{}]*?int\s+ret\s*=\s*cnc_motor_lock_errno\(motor_lock_bits\);\s*if\s*\(ret\)\s*\{\s*return\s+ret;\s*\}/,
    qr/mutex_lock\(&self->pulsebuf_lock\);\s*$setting\s*spin_unlock_bh\(&self->status_lock\);\s*if\s*\(!ret\)\s*\{\s*ret\s*=\s*cnc_engine_note\(self,\s*sdma_set_reg\(self->sdmac,\s*&lock_val,\s*ca\),\s*CNC_XFER_KEEPS_RING\);\s*\}\s*mutex_unlock\(&self->pulsebuf_lock\);\s*return\s+ret;\s*\}\s*$/ ],
  # A fresh open: no fault ignored, and, unless a run is in flight, no
  # streaming flag left from the last holder (the motor lock carries over).
  'cnc_api.c:pulsedev_open' => [
    qr/self->deadman_switch_active\s*=\s*false;\s*self->ignored_faults\s*=\s*0;\s*spin_lock_bh\(&self->status_lock\);\s*if\s*\(cnc_open_resets_run_settings\(self->status\.state,\s*self->start\.claimed\)\)\s*\{\s*self->status\.streaming\s*=\s*false;\s*\}\s*spin_unlock_bh\(&self->status_lock\);/ ],
  # An unlock never restores the FIRE drive while running or ramping, and
  # drives it in that one guarded place; the run start restores it once, in
  # its commit, as latch_run_fire_drive says (teardown_lint.pl holds the
  # controlled stop's FIRE park, _cnc_decel_start, whole).
  'cnc.c:_cnc_latch_drive' => [
    qr/if\s*\(latch_unlock_fire_drive\(self->status\.state\s*==\s*STATE_RUNNING,\s*self->status\.accelerating\s*\|\|\s*self->status\.decelerating\)\)\s*\{\s*gpio_direction_output\(self->gpios\[PIN_LASER_ON\],\s*0\);\s*\}/,
    [ qr/\bgpio_direction_output\s*\(/, 1 ] ],
  # The resume's value through its 28-bit rule, and the fault tasklet's
  # stop through its own.
  'cnc_api.c:resume_store' => [ qr/ret\s*=\s*cnc_resume_value\(raw_value,\s*&value\);\s*if\s*\(ret\)\s*\{\s*return\s+ret;\s*\}/ ],
  'cnc.c:fault_tasklet_fn' => [ qr/if\s*\(cnc_fault_halts\(t\.taken,\s*CNC_FATAL_FAULTS,\s*self->status\.state\)\)\s*\{\s*_driver_stop\(self,\s*STATE_FAULT\);\s*stopped\s*=\s*true;\s*\}/ ],
  'cnc_api.c:pulsedev_close' => [
    # After the remove (the data marked gone) the close gives back its
    # reference and touches nothing; otherwise the halt, the latch lock and
    # the dead-man chain, then the lines, then the reference.
    qr/^static\s+int\s+pulsedev_close\(struct\s+inode\s*\*inode,\s*struct\s+file\s*\*filp\)\s*\{\s*DEV_SELF_FROM_FILP\(filp\);\s*enum\s+cnc_state\s+st;\s*bool\s+armed;\s*if\s*\(pulsedev_enter\(self\)\)\s*\{\s*cnc_put\(self\);\s*return\s+0;\s*\}\s*st\s*=\s*cnc_state\(self\);\s*armed\s*=\s*self->deadman_switch_active;\s*if\s*\(armed\)\s*\{\s*cnc_halt\(self\);\s*\}\s*cnc_laser_latch_close\(self\);\s*if\s*\(armed\s*&&\s*st\s*==\s*STATE_RUNNING\)\s*\{\s*dms_notifier_call_chain\(&dms_notifier_list,\s*0,\s*NULL\);\s*\}\s*dev_info\(self->dev,\s*PULSE_DEVICE_PATH\s*,\s*cnc_string_for_state\(st\),\s*armed\s*\?\s*:\s*\);\s*if\s*\(armed\s*&&\s*st\s*==\s*STATE_RUNNING\)\s*\{\s*dev_warn\(self->dev,\s*PULSE_DEVICE_PATH\s*\);\s*\}\s*clear_bit\(0,\s*&self->pulsedev_in_use\);\s*pulsedev_leave\(self\);\s*cnc_put\(self\);\s*return\s+0;\s*\}\s*$/,
    [ qr/\b(?:dev_\w+|pr_\w+|printk\w*|WARN\w*)\s*\(/, 2 ] ],
  'cnc.c:cnc_set_step_frequency' => [ $rates ],
  'cnc.c:cnc_set_ramp_rate_hz_per_s' => [ $rates ],
  'cnc.c:cnc_run_with_options' => [
    qr/spin_lock_bh\(&self->status_lock\);\s*ret\s*=\s*cnc_shutdown_errno\(self->status\.shut_down\);\s*if\s*\(!ret\)\s*\{\s*ret\s*=\s*cnc_start_claim\(&self->start,\s*self->status\.state,\s*&stop_gen\);/,
    # The refusal's one line after the lock is given back, and nothing
    # between it and the return of a refusal but the lines.
    qr/st\s*=\s*self->status\.state;\s*claimed\s*=\s*self->start\.claimed;\s*spin_unlock_bh\(&self->status_lock\);\s*if\s*\(ret\s*==\s*-ESHUTDOWN\)\s*\{\s*cnc_say_shut_down\(self\);\s*\}\s*else\s+if\s*\(ret\s*&&\s*st\s*!=\s*STATE_RUNNING\)\s*\{\s*if\s*\(claimed\)\s*\{\s*dev_err\(self->dev,\s*\);\s*\}\s*else\s*\{\s*dev_err\(self->dev,\s*,\s*cnc_string_for_state\(st\)\);\s*\}\s*\}\s*if\s*\(ret\)\s*\{\s*return\s+ret;\s*\}\s*ret\s*=\s*cnc_run_claimed\(self,\s*opts,\s*stop_gen\);\s*spin_lock_bh\(&self->status_lock\);\s*cnc_start_release\(&self->start\);\s*spin_unlock_bh\(&self->status_lock\);\s*return\s+ret;\s*\}\s*$/,
    [ qr/\breturn\b/, 2 ] ],
  # Every run start publishes the ring's tail itself, under pulsebuf_lock
  # and ahead of its commit: the write index for a forward run, the dead
  # stop for a backward one, all three scratch words in one context write
  # (a write at idle publishes nothing, cnc_write_publishes_tail). The
  # publish stands at the body's own level, straight after the backtrack's
  # refusal and straight before its own failure's return: no condition
  # wraps it.
  'cnc.c:cnc_run_claimed' => [
    qr/uint32_t\s+regs\[3\];/,
    qr/\A[^{]*\{(?:[^{}]|(\{(?:[^{}]++|(?-1))*\}))*?mutex_lock\(&self->pulsebuf_lock\);\s*if\s*\(opts\.backward\)\s*\{[^{}]*\{[^{}]*return\s+-EPERM;\s*\}\s*\}\s*regs\[0\]\s*=\s*\(!opts\.backward\)\s*\?\s*self->pulsebuf_fifo\.kfifo\.in\s*:\s*cnc_buffer_backtrack_dead_stop\(self\);\s*regs\[1\]\s*=\s*\(!opts\.backward\)\s*\?\s*0x00000001\s*:\s*0xFFFFFFFF;\s*regs\[2\]\s*=\s*num_steps;\s*ret\s*=\s*cnc_engine_note\(self,\s*sdma_set_regs\(self->sdmac,\s*regs,\s*scratch5,\s*sizeof\(regs\)\),\s*CNC_XFER_CHANGES_RING\);\s*if\s*\(ret\)\s*\{[^{}]*mutex_unlock\(&self->pulsebuf_lock\);\s*return\s+ret;\s*\}(?:(?!spin_lock_bh).)*spin_lock_bh\(&self->status_lock\);\s*faulted\s*=/s,
    [ qr/\bsdma_set_regs\s*\(/, 1 ],
    # No goto: none can jump from above the lock past the publish.
    [ qr/\bgoto\b/, 0 ],
    qr/spin_lock_bh\(&self->status_lock\);\s*faulted\s*=\s*cnc_start_faulted\(self->status\.triggered_faults,\s*\(u32\)self->pending_faults,\s*_cnc_live_faults\(self\),\s*self->ignored_faults\);\s*ret\s*=\s*cnc_run_commit_errno\(faulted,\s*cnc_start_stopped\(&self->start,\s*stop_gen\),\s*self->status\.state,\s*self->status\.engine_unknown,\s*self->status\.shut_down\);/,
    qr/\}\s*else\s+if\s*\(!ret\)\s*\{\s*bool\s+waypoint_armed\s*=\s*\(num_steps\s*>\s*0\);\s*sound_gate_motion\(&self->sound\);\s*self->status\.state\s*=\s*STATE_RUNNING;/,
    qr/self->status\.state\s*=\s*STATE_RUNNING;/,
    qr/if\s*\(!opts\.preserve_power\)\s*\{\s*io_pwm_write_sample\(&self->laser_pwm,\s*LASER_PWM_IDLE_SAMPLE\);\s*\}(?:(?!sdma_set_channel_priority|spin_lock_bh|epit_start).)*spin_lock_bh\(&self->status_lock\);\s*faulted\s*=/s,
    qr/sdma_set_channel_priority\(/,
    qr/self->status\.running_backward\s*=\s*opts\.backward;\s*if\s*\(latch_run_fire_drive\(self->latch_holders,\s*gpio_get_value\(self->gpios\[PIN_LASER_LATCH_RESET\]\)\)\)\s*\{\s*gpio_direction_output\(self->gpios\[PIN_LASER_ON\],\s*0\);\s*\}/,
    [ qr/\bgpio_direction_output\s*\(/, 1 ],
    # Nothing to undo: the run start powers neither the steppers nor the
    # rail (the only_in rules below), and ends with both locks given back.
    qr/spin_unlock_bh\(&self->status_lock\);\s*mutex_unlock\(&self->pulsebuf_lock\);\s*return\s+ret;\s*\}\s*$/ ],
  'cnc.c:_cnc_live_faults' => [
    qr/u32\s+live\s*=\s*0;\s*int\s+i;\s*for\s*\(i\s*=\s*0;\s*i\s*<\s*NUM_STEPPER_FAULT_SIGNALS;\s*i\+\+\)\s*\{\s*if\s*\(gpio_get_value\(self->gpios\[stepper_fault_gpios\[i\]\]\)\s*==\s*0\)\s*\{\s*live\s*\|=\s*\(1\s*<<\s*i\);\s*\}\s*\}\s*return\s+live;\s*\}\s*$/ ],
  # A sound's start and end through the gate, in one hold of status_lock
  # each; the remove silences a playing sound under it before the engine
  # is forgotten.
  'cnc.c:cnc_sound_start' => [
    qr/spin_lock_bh\(&self->status_lock\);\s*ret\s*=\s*sound_gate_start\(&self->sound,\s*self->status\.state\s*==\s*STATE_RUNNING,\s*self->start\.claimed,\s*ops,\s*ctx\);\s*spin_unlock_bh\(&self->status_lock\);/ ],
  'cnc.c:cnc_sound_end' => [
    qr/spin_lock_bh\(&self->status_lock\);\s*sound_gate_end\(&self->sound,\s*ctx,\s*cut\);\s*spin_unlock_bh\(&self->status_lock\);/ ],
  'cnc.c:cnc_sound_engine_clear' => [
    qr/spin_lock_bh\(&self->status_lock\);\s*sound_gate_motion\(&self->sound\);\s*spin_unlock_bh\(&self->status_lock\);\s*sound_engine\s*=\s*NULL;/ ],
  'cnc.c:cnc_remove' => [ qr/\bcnc_sound_engine_clear\(self\);/ ],
  # The sound driver: the hardware started by the gate's start alone, from
  # a write that finds no sound on; stopped whole (the amplifier, the
  # interrupt, the PWM); and nothing the gate or the interrupt reaches may
  # sleep.
  'sound.c:sound_gate_op_start' => [
    qr/spin_lock_irqsave\(&self->lock,\s*flags\);\s*sound_hw_start\(self\);\s*spin_unlock_irqrestore\(&self->lock,\s*flags\);\s*\}\s*$/,
    [ $sleeps, 0 ] ],
  'sound.c:sound_hw_start' => [
    qr/writel\(cr\s*\|\s*PWMCR_EN,\s*self->base\s*\+\s*PWMCR\);\s*writel\(PWMIR_FIE,\s*self->base\s*\+\s*PWMIR\);\s*self->fed\s*=\s*true;\s*self->on\s*=\s*true;\s*\}\s*$/,
    [ $sleeps, 0 ] ],
  # The rate the start reads: the probe's own reading, no clock call.
  'sound.c:sound_rate' => [ qr/return\s+sound_rate_hz\(self->per_hz,\s*self->prescale\);/, [ $sleeps, 0 ] ],
  'sound.c:sound_hw_stop' => [
    qr/^static\s+void\s+sound_hw_stop\(struct\s+sound\s*\*self\)\s*\{\s*gpiod_set_value\(self->amp,\s*0\);\s*writel\(0,\s*self->base\s*\+\s*PWMIR\);\s*writel\(0,\s*self->base\s*\+\s*PWMCR\);\s*self->fed\s*=\s*false;\s*self->on\s*=\s*false;\s*\}\s*$/ ],
  'sound.c:sound_cut' => [
    qr/\{\s*sound_hw_stop\(self\);\s*kfifo_reset\(&self->queue\);\s*self->cut_gen\+\+;\s*\}\s*$/, [ $sleeps, 0 ] ],
  'sound.c:sound_gate_op_silence' => [
    qr/if\s*\(self->on\)\s*\{\s*sound_cut\(self\);\s*self->cuts\+\+;\s*\}/, [ $sleeps, 0 ] ],
  'sound.c:sound_gate_op_finish' => [ [ $sleeps, 0 ] ],
  'sound.c:sound_service' => [ [ $sleeps, 0 ] ],
  'sound.c:sound_irq' => [ [ $sleeps, 0 ] ],
  'sound.c:sound_feed_take' => [ [ $sleeps, 0 ] ],
  'sound.c:sound_feed_put' => [ [ $sleeps, 0 ] ],
  'sound.c:sound_feed_amp_on' => [ qr/\{[^{}]*gpiod_set_value\(self->amp,\s*1\);\s*\}\s*$/, [ $sleeps, 0 ] ],
  'sound.c:sound_write' => [
    qr/on\s*=\s*self->on;\s*if\s*\(on\s*&&\s*put\s*&&\s*!self->fed\)\s*\{\s*sound_service\(self\);\s*\}\s*spin_unlock_irqrestore\(&self->lock,\s*flags\);\s*if\s*\(!on\)\s*\{\s*ret\s*=\s*cnc_sound_start\(&sound_gate_ops,\s*self\);/ ],
  'cnc.c:cnc_run' => [ qr/\.preserve_power\s*=\s*false\s*\}/ ],
  'cnc.c:cnc_backtrack' => [ qr/\.preserve_power\s*=\s*true\s*\}/ ],
  'cnc.c:cnc_resume' => [ qr/\.preserve_power\s*=\s*true\s*\}/ ],
  'cnc.c:cnc_probe' => [
    qr/io_pwm_write_sample\(&self->laser_pwm,\s*LASER_PWM_IDLE_SAMPLE\);/,
    # The load's state: disabled, written once; the load's fault read
    # (cnc_register_fault_irqs, cnc_load_faults) then owns it.
    [ qr/\bstatus\s*\.\s*state\b\s*\)*\s*(?:[-+*\/|&^]?=(?!=)|\+\+|--)/, 1 ] ],
);
# Patterns that may appear only in the functions named with them (none:
# nowhere at all).
my %only_in = (
  'self->status.state = STATE_RUNNING' => [ qr/self->status\.state\s*=\s*STATE_RUNNING\b/, 'cnc.c:cnc_run_claimed' ],
  # The sound's gate: silenced by the commit and the remove, asked by a
  # sound's start and its end.
  'the sound gate' => [ qr/\bself->sound\b/,
                     'cnc.c:cnc_run_claimed cnc.c:cnc_sound_engine_clear cnc.c:cnc_sound_start cnc.c:cnc_sound_end' ],
  # The 40 V rail comes on at an enable's power-on and nowhere else; it goes
  # off at a disable, a refused enable and the remove (the enable's and
  # the disable's ops, cnc_cmd.h's sequences).
  'stepper_power_on_unchecked(' => [ qr/\bstepper_power_on_unchecked\s*\(/,
                     'cnc.c:cnc_op_power_on cnc.c:stepper_power_on_unchecked' ],
  'regulator_enable(' => [ qr/\bregulator_enable\s*\(/, 'cnc.c:stepper_power_on_unchecked' ],
  'stepper_supply_off(' => [ qr/\bstepper_supply_off\s*\(/,
                     'cnc.c:cnc_op_rail_off cnc.c:stepper_power_off cnc.c:stepper_supply_off' ],
  'regulator_disable(' => [ qr/\bregulator_disable\s*\(/, 'cnc.c:stepper_supply_off' ],
  'stepper_power_off(' => [ qr/\bstepper_power_off\s*\(/,
                     'cnc.c:cnc_op_power_off cnc.c:cnc_remove cnc.c:stepper_power_off' ],
  # The commands' table, and the commands that take it, reached by the four
  # commands alone.
  'the commands table' => [ qr/&\s*cnc_cmd_ops\b/, 'cnc.c:cnc_stop cnc.c:cnc_halt cnc.c:cnc_disable cnc.c:cnc_enable' ],
  'a command sequence' => [ qr/\bcnc_(?:cmd_(?:stop|halt|disable|enable)|disable_stop|disable_rail)\s*\(/,
                     'cnc.c:cnc_stop cnc.c:cnc_halt cnc.c:cnc_disable cnc.c:cnc_enable' ],
  # The FIRE drive restored only by the run start's commit and the unlock,
  # and no GPIO driven as an output anywhere else but the decay pins.
  'the FIRE drive restored' => [ qr/\bgpio_direction_output\s*\(\s*self->gpios\s*\[\s*PIN_LASER_ON\s*\]/,
                     'cnc.c:cnc_run_claimed cnc.c:_cnc_latch_drive' ],
  'a GPIO driven as an output' => [ qr/\bgpio_direction_output\s*\(/,
                     'cnc.c:cnc_run_claimed cnc.c:_cnc_latch_drive cnc.c:cnc_set_decay_mode' ],
  # FIRE's pin named only where the rules place it: the resume's inhibit
  # mask, the controlled stop's park, the run start's restore, the latch
  # line's drive and the two read-backs; and no GPIO reached through the
  # descriptor calls, which the rules above do not read.
  "FIRE's pin" => [ qr/\bPIN_LASER_ON\b/,
                     'cnc.c:laser_inhibit_bits cnc.c:_cnc_decel_start cnc.c:cnc_run_claimed cnc.c:_cnc_latch_drive ' .
                     'cnc.c:cnc_get_laser_enable cnc.c:cnc_get_interlock_circuit cnc_pins.c:DEFINE_PIN_CHANGE_SET' ],
  # The speaker amplifier's enable is the one descriptor: on once a sound's
  # lead is spent, off at the sound's stop, taken (off) by the probe.
  'a GPIO through its descriptor' => [ qr/\b(?:gpiod_\w+|gpio_to_desc)\s*\(/,
                     'sound.c:sound_feed_amp_on sound.c:sound_hw_stop sound.c:sound_probe' ],
  # The sound's hardware: started by the gate's start alone, asked for by a
  # write alone; the PWM enabled by the start, its FIFO interrupt by the
  # start and the feed; on and off written by the start and the stop.
  'sound_hw_start(' => [ qr/\bsound_hw_start\s*\(/, 'sound.c:sound_gate_op_start sound.c:sound_hw_start' ],
  'cnc_sound_start(' => [ qr/\bcnc_sound_start\s*\(/, 'sound.c:sound_write cnc.c:cnc_sound_start' ],
  'the sound PWM enabled' => [ qr/\bPWMCR_EN\b/, 'sound.c:sound_hw_start' ],
  "the sound's FIFO interrupt enabled" => [ qr/\bPWMIR_FIE\b/, 'sound.c:sound_hw_start sound.c:sound_service' ],
  'the sound marked on or off' => [ qr/\bself->on\s*=(?!=)/, 'sound.c:sound_hw_start sound.c:sound_hw_stop' ],
  # The pin sets, each applied only where its rule is: the startup set at
  # the power-on, the stop set at a stop at once, the shutdown set at a stop
  # to disabled or after the reboot stop, at the two commits it refuses, at
  # the power-off and at a panic or an oops. The lines that reset, wake and
  # enable the stepper drivers are driven through the sets alone.
  'the startup pin set' => [ qr/\bcnc_startup_pin_changes\b/,
                     'cnc.c:stepper_power_on_unchecked cnc_pins.c:DEFINE_PIN_CHANGE_SET' ],
  'the stop pin set' => [ qr/\bcnc_stop_pin_changes\b/, 'cnc.c:_driver_stop cnc_pins.c:DEFINE_PIN_CHANGE_SET' ],
  'the shutdown pin set' => [ qr/\bcnc_shutdown_pin_changes\b/,
                     'cnc.c:_driver_stop cnc.c:cnc_op_shutdown_pins cnc.c:cnc_run_claimed cnc.c:stepper_power_off ' .
                     'cnc.c:cnc_atomic_safe cnc_pins.c:DEFINE_PIN_CHANGE_SET' ],
  "a stepper driver's reset, sleep or enable line" => [ qr/\bPIN_(?:STEP_RESET|STEP_SLEEP|[XYZ][12]?_ENABLE)\b/,
                     'cnc_pins.c:DEFINE_PIN_CHANGE_SET' ],
  # The driver's state written only by the stop at once, the run start's
  # commit, the commands' idle, and the load.
  "the driver's state written" => [ qr/\bstatus\s*\.\s*state\s*\)*\s*(?:[-+*\/|&^]?=(?!=)|\+\+|--)/,
                     'cnc.c:_driver_stop cnc.c:cnc_run_claimed cnc.c:cnc_op_to_idle cnc.c:cnc_register_fault_irqs ' .
                     'cnc.c:cnc_probe' ],
  # The motor lock written by its attribute alone: a fresh open keeps it.
  'cnc_set_motor_lock(' => [ qr/\bcnc_set_motor_lock\s*\(/, 'cnc_api.c:motor_lock_store cnc.c:cnc_set_motor_lock' ],
  'cnc_run_claimed(' => [ qr/\bcnc_run_claimed\s*\(/, 'cnc.c:cnc_run_with_options cnc.c:cnc_run_claimed' ],
  # The ignored fault lines written by a fresh open (none) and their
  # attribute alone.
  'the ignored fault lines written' => [ qr/\bignored_faults\s*\)*\s*(?:[-+*\/|&^]?=(?!=)|\+\+|--)/,
                     'cnc_api.c:pulsedev_open cnc_api.c:ignored_faults_store' ],
  # A pin set's own object (DEFINE_PIN_CHANGE_SET's _<name>), which the rows
  # above do not read: the sets are reached by their pointers' names alone.
  "a pin set's own object" => [ qr/\b_cnc_\w+_pin_changes\b/, '' ],
  'the laser PWM through the framework' => [ qr/io_pwm_set_duty_cycle\s*\(\s*&self->laser_pwm/, '' ],
);
# The run start's claim (self->start): the functions that may write it (a
# stop request, the claim and its release, or the claim's address passed
# to anything but a reader), and those that may only read it (its address
# to cnc_start_rates_errno, cnc_motor_setting_errno, cnc_start_stopped or
# cnc_start_requests,
# or its claimed flag read).
my %start_writers = map { $_ => 1 } qw(cnc.c:_driver_stop cnc.c:cnc_op_stop_request
                                       cnc.c:cnc_run_with_options);
my %start_readers = map { $_ => 1 } (keys %start_writers, qw(cnc.c:cnc_set_step_frequency
                                     cnc.c:cnc_set_ramp_rate_hz_per_s cnc.c:cnc_run_claimed
                                     cnc.c:cnc_set_microstep_mode cnc.c:cnc_set_decay_mode
                                     cnc.c:cnc_set_motor_lock cnc_api.c:pulsedev_open
                                     cnc.c:cnc_get_stop_requests cnc.c:cnc_sound_start));
my $start_read_call = qr/\b(?:cnc_start_rates_errno|cnc_motor_setting_errno|cnc_start_stopped|cnc_start_requests)\s*\(\s*&\s*\z/;
my $assign = qr/\s*(?:[-+*\/|&^]?=(?!=)|\+\+|--)/;

# file => patterns the file (comments and strings blanked) must match once.
my %file_rules = (
  'cnc.c' => [ qr/^#define\s+LASER_PWM_IDLE_SAMPLE\s+0\s*$/m ],
);
# Names a file holds only so many times, anywhere in it: the uses the
# only_in rules place, and no macro at file scope (which is in no
# function's body) that names one for a function those rules keep out.
my %name_counts = (
  'cnc.c' => { PIN_LASER_ON => 7, cnc_startup_pin_changes => 1, cnc_stop_pin_changes => 1,
               cnc_shutdown_pin_changes => 5,
               # The stepper drivers' reset, sleep and enable lines: through
               # the pin sets (cnc_pins.c) alone.
               PIN_STEP_RESET => 0, PIN_STEP_SLEEP => 0, PIN_X_ENABLE => 0, PIN_Y1_ENABLE => 0,
               PIN_Y2_ENABLE => 0, PIN_Z_ENABLE => 0,
               # The commands: each named in its own definition alone, so no
               # run start, Z step or stop inside the driver reaches an
               # enable's power-on or a disable's rail-off (cnc_api.c's
               # callers are teardown_lint.pl's).
               cnc_run => 1, cnc_enable => 1, cnc_disable => 1, cnc_stop => 1, cnc_halt => 1,
               # The stepper faults' wiring: the tasklet never disabled, the
               # IRQs freed by the probe's unwind and the remove alone.
               tasklet_disable => 0, cnc_free_fault_irqs => 3 },
  'cnc_buffer.c' => { cnc_run => 0, cnc_enable => 0, cnc_disable => 0, cnc_stop => 0, cnc_halt => 0 },
  'cnc_interlock.c' => { cnc_run => 0, cnc_enable => 0, cnc_disable => 0, cnc_stop => 0, cnc_halt => 0 },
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
push @files, "$dir/sound.c";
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
  for my $name (sort keys %{$name_counts{$file} // {}}) {
    my $n = () = $text =~ /\b\Q$name\E\b/g;
    push @errors, "$file: $name is named $n times, not $name_counts{$file}{$name} (the uses its rules place)"
      unless $n == $name_counts{$file}{$name};
  }
  delete $name_counts{$file};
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
  for my $i (0 .. $#funcs) {
    my ($at, $name) = @{$funcs[$i]};
    my $key = "$file:$name";
    my $b = $body{$key};
    # The claim: read where a reader may, written only by a writer.
    while ($b =~ /self->start\b/g) {
      my ($s, $e) = ($-[0], $+[0]);
      my ($before, $after) = (substr($b, 0, $s), substr($b, $e));
      my $read = $before =~ $start_read_call
        || ($before !~ /(?:&|\+\+|--)\s*\z/ && $after =~ /^\s*\.\s*claimed\b(?!$assign)/);
      if (!$start_readers{$key}) {
        push @errors, sprintf("%s:%d: the run start's claim in %s, which may not reach it",
                              $file, line_of($text, $at + $s), $name);
      } elsif (!$read && !$start_writers{$key}) {
        push @errors, sprintf("%s:%d: the run start's claim written in %s, which may only read it",
                              $file, line_of($text, $at + $s), $name);
      }
    }
    # The commands' ops: each named in its own definition and the table
    # alone (the table stands outside every body).
    while ($b =~ /\b(cnc_op_\w+)\b/g) {
      push @errors, sprintf("%s:%d: %s reached in %s; the ops are the commands' table's alone",
                            $file, line_of($text, $at + $-[0]), $1, $name) unless $1 eq $name;
    }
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
push @errors, "$_: no such file for its name counts" for sort keys %name_counts;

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
