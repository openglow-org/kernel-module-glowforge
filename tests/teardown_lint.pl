#!/usr/bin/perl
# SPDX-License-Identifier: GPL-2.0-or-later
#
# teardown_lint.pl
#
# The module's outputs at a halt, power-off, reboot, panic or oops are set
# by rules the host tests own (src/thermal_safe.h, src/cnc_backtrack.h,
# src/head_format.h, src/head_safe.h, src/pic_bus.h); the lint checks that
# the drivers reach them, with the arguments, the branches and the op
# bodies that carry each rule. It reads the drivers' sources (comments and
# strings blanked, character constants kept, a %: digraph read as # and a
# backslash-newline as a space) and fails when:
#
#   - a source holds #if 0, or an if, while or for condition that starts
#     with a constant (0, 0U, 0x0, !1, -1 > 0, NULL, false, true), or
#     defines a function twice; or a #define in a driver source or in any
#     header under src/ (in either case, but for the name's one definition
#     in the header the lint's table says owns it), or a -D in the module's
#     Makefile or Kbuild, names a call the lint reads or any name a held
#     text holds; or those build files pass -include or -imacros;
#   - a driver in glowforge.c has no .shutdown, or names one that is not
#     its own (head_shutdown, pic_shutdown, cnc_shutdown, thermal_shutdown),
#     or does not set .suppress_bind_attrs = true once (no unbind by hand;
#     root's unbind of a supplier can still free a driver's data);
#   - the stepper driver's remove does not free the fault IRQs and kill
#     their tasklet, once, ahead of its hardware teardown; does not take
#     the marked stop (the engine stopped, FIRE parked) as its first act,
#     then deregister the pulse device and mark the driver data gone under
#     fops_lock held for writing; does not cancel the charge-pump, ramp
#     and sampler timers once each before the GPIOs' release; or does not
#     end by giving back the device's reference to the data; or the data is
#     allocated by devres; the probe's unwind does not free the fault IRQs
#     and kill their tasklet where a part-way registration lands, or does
#     not end by clearing the driver data and freeing it, once;
#   - the pulse device's table is not the open, write, lock, seek and
#     release (no read, no fsync);
#   - the smooth trigger's send, a store's wake-up and a fresh trigger's
#     reset are not their texts; the PIC's LED work does not write the
#     value the set stored, or its unregister does not drain the queue
#     after the four classdevs;
#   - a name of the stepper fault injection (cnc_fault_inject,
#     inject_fault) sits outside the part of an #ifdef GF_FAULT_INJECT
#     region before its #else, #elif or #endif; any other preprocessor
#     line of any .c or .h file under src/ (src/uapi/ included) names
#     GF_FAULT_INJECT in full (a #define, #undef, #ifndef or #if); the
#     Makefile, with every # to its line's end dropped (a recipe line's
#     too), names GF_FAULT_INJECT in full anywhere but its two lines
#     (ifeq ($(GF_FAULT_INJECT),1) and the -DGF_FAULT_INJECT under it), or
#     has an include directive at a line's start; or a Kbuild file exists.
#     The lint does not read a file outside src/ or one that is not a .c
#     or .h, a name assembled from pieces or split by a backslash-newline,
#     a name after a quoted # in a recipe line, or an include or a file
#     read inside an $(eval): the CI module job's check of the default
#     .ko (no inject_fault string, no cnc_fault_inject symbol) is what
#     holds the rule for every shape;
#   - a probe lacks its tree checks (the script's GPIO bank and bits, the
#     timer's SDMA event) or the PIC's settle hold, or the PIC's level
#     write or range write skips its 10-bit rule; the PIC settle's module
#     parameter is written other than through its clamping set callback;
#     the laser latch pair, the Z step or the
#     live-feed declaration is not on its own store; a macro's on/off store
#     (the head's bits, the pump) is not the one call to its function, or
#     that function or the latch pair's write is named beyond its callers;
#     a command attribute is not on the commands' one store, that store
#     does not read its text by the written file's name, or cnc_api.c
#     reaches a command (the run, the enable, the stop, the disable) any
#     other way, or the halt but for the dead man's close; a command
#     attribute's file is not named run, stop, halt, disable or enable as
#     its macro says (the names every feeder writes); the PIC settle's
#     parameter is named beyond its definition, its set callback and its
#     readers, in any source; the PIC's transaction does not read the
#     settle once, as stored, and spend it; the final close of the pulse
#     device does not lock the latch for every holder; cnc_api.c's
#     driver-data macro is not its text;
#   - a rule header the host tests compile (cnc_backtrack.h, cnc_cmd.h,
#     cnc_life.h, attr_parse.h, notifiers.h, and the dead-man chain's head_safe.h,
#     head_verify.h, thermal_safe.h, pic_bus.h, pic_frame.h) holds a
#     preprocessor conditional beyond its include guard and its
#     kernel-or-host includes, or one of those holding more than #include
#     lines (a rule that differed in the kernel build, a line for the
#     kernel's console among them, would pass every host case);
#   - a notifier's callback is set more often than its registrations use;
#   - a function the lint holds whole is not exactly its text, or sits in
#     an #if, #ifdef or #ifndef region (#else included): the shutdown
#     hooks; the stepper driver's reboot notifier, its stop with the mark,
#     and its panic and oops handlers with their safing; the thermal
#     driver's panic and oops handlers, its lock, unlock, stop-timer and pin
#     ops, its timer's edge and its TEC and heater writes; the head's safe
#     state, its shutdown, its dead man's switch handler, its safe-state
#     ops, its SMBus writes, its held writes with their refusal, the sysfs
#     writes that call them, and head/safe (a 1 only, failing when a step
#     did not hold); the run start, refused once shut down before it
#     takes the run start's claim, which it gives back on every way out;
#     the stop, halt, disable and enable, each its cnc_cmd.h sequence over
#     the commands' table, and every op of that table, one step each, with
#     its header (a parameter renamed over a file-scope name would leave
#     the body's text in place); what the ops end in: the power-on (the
#     rail, the startup pin set, the rail read back), the rail's off, the
#     power-off, and the stop at once with its pin set and the state asked
#     for; the stepper faults: the interrupt's handler through
#     cnc_fault_edge_pends, its cookie through cnc_fault_dev_id; the
#     tasklet through cnc_fault_take and cnc_fault_halts, the stop ahead of
#     every log line; and the load's read through cnc_load_faults, the
#     interrupts on the falling edge; the line that names a refusal for
#     the shut-down mark; the latch line's drive (a lock parks
#     FIRE) and the final close; a fresh open (the motor lock untouched);
#     the oops handler, which marks the driver shut down; the
#     controlled stop's start, FIRE parked as it starts; the stepper
#     driver's fault IRQ free; the latch pair's fail-safe write, and the Z
#     step's, the live-feed declaration's and the on/off stores' writes;
#     the PIC settle parameter's set callback; the dead man's close's state
#     read, and the dead-man chain's handlers with all they reach (no line
#     at the console's level but on a failed write's branch);
#   - a function the table names does not hold the text the table gives
#     it, or holds it other than as a statement of its own: after a ; { }
#     or a preprocessor line, in no block but plain ones (a block a
#     condition, a loop or an else opens is refused unless the row names
#     it), with no goto before it to a label after it (a probe's error
#     exits excepted), outside every #if region; and a probe's
#     registration before its return 0, with no return before it but a
#     negative errno or its driver's disabled guard. The rows: the reboot,
#     panic and oops notifiers registered, the reboot notifier
#     unregistered, the stop's pin set, the run start's commit with its
#     shutdown pin set; the head made safe at probe and at remove; the thermal
#     driver's safe state and remove through thermal_safe.h, its notifiers
#     registered; the dead-man chain's three handlers (the PIC's, the
#     head's, the thermal loop's) each set and registered on the chain at
#     its probe; the interlock's switch device from the device tree's
#     property; the PIC's zero, all zeros, as its bus's pre-close;
#   - an ops table names a member twice, or the thermal, head, PIC and
#     commands' tables do not name the ops the rules need;
#   - thermal.c calls a lease rule itself, writes the leases or a leased
#     level, takes the leases' address, names the TEC's or the heater's pin
#     anywhere but the places the rules allow, or gives a GPIO attribute
#     any pin but the pump's;
#   - a stepper driver source writes the shut-down mark anywhere but the
#     stop and the oops handler, takes its address, or writes the status that holds it whole or
#     takes that status's address; a head source writes the mark, or takes
#     its address anywhere but the shutdown's call; any source names the
#     mark in an offsetof; the head's SMBus writes, its writes with no
#     refusal or its io write ops are reached anywhere but the helpers the
#     rules allow;
#   - a crash or reboot notifier is unregistered anywhere but the stepper
#     driver's remove and the thermal driver's unregister op;
#   - the thermal driver's panic or oops priority is set other than once,
#     or not below the stepper driver's (FIRE and the engine are parked
#     first);
#   - the interlock finds a node by name or compares a device's name: its
#     switch device is the one the device tree's property names, or none.
#
# Usage: perl teardown_lint.pl [src-dir]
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
use File::Find;

my $dir = shift // '../src';
my @errors;

# Each driver's shutdown hook: driver struct name => hook.
my %hooks = (
  head       => 'head_shutdown',
  pic_driver => 'pic_shutdown',
  cnc        => 'cnc_shutdown',
  thermal    => 'thermal_shutdown',
  sound      => 'sound_shutdown',
);

# Every name a held text holds: none may be #defined in a driver source.
my %held_ids;

# Whitespace between tokens is free; S is any run of it (or none).
sub rx {
  my ($s) = @_;
  $held_ids{$1} = 1 while $s =~ /(?<![\\\w])([A-Za-z_]\w*)/g;
  $s =~ s/\s+/\\s*/g;
  return qr/$s/;
}
# One of the commands' ops: its context, then its one statement.
sub cnc_op { my ($stmt) = @_; return rx(q#struct cnc \*self = ctx ; # . $stmt . q# \}#); }

# The functions held whole: "file:function" => [body after its opening
# brace, the rule it carries].
my %hook_body = (
  'cnc.c:cnc_shutdown' => [rx(q#struct cnc \*self = platform_get_drvdata \( pdev \) ;
    if \( !cnc_enabled \|\| !self \) \{ return ; \}
    cnc_stop_for_shutdown \( self , \) ; \}#), "the stepper driver's shutdown hook takes the reboot stop"],
  'cnc.c:cnc_reboot_handler' => [rx(q#cnc_stop_for_shutdown \( container_of \( nb , struct cnc , reboot_notifier \) , \) ;
    return NOTIFY_DONE ; \}#), 'the reboot notifier stops the engine at every halt, power-off and reboot'],
  'cnc.c:cnc_stop_for_shutdown' => [rx(q#enum cnc_state was ;
    spin_lock_bh \( &self->status_lock \) ;
    was = self->status.state ;
    self->status.shut_down = 1 ;
    _driver_stop \( self , cnc_reboot_stop_state \( was \) \) ;
    spin_unlock_bh \( &self->status_lock \) ;
    dev_info \( self->dev , , why , cnc_string_for_state \( was \) \) ; \}#),
    'the shut-down mark and the stop to the reboot stop\'s state, in one hold of the lock'],
  'cnc.c:cnc_run_with_options' => [rx(q#int ret ;
    unsigned int stop_gen = 0 ;
    enum cnc_state st ;
    bool claimed ;
    spin_lock_bh \( &self->status_lock \) ;
    ret = cnc_shutdown_errno \( self->status.shut_down \) ;
    if \( !ret \) \{
      ret = cnc_start_claim \( &self->start , self->status.state , &stop_gen \) ;
    \}
    st = self->status.state ;
    claimed = self->start.claimed ;
    spin_unlock_bh \( &self->status_lock \) ;
    if \( ret == -ESHUTDOWN \) \{ cnc_say_shut_down \( self \) ; \}
    else if \( ret && st != STATE_RUNNING \) \{
      if \( claimed \) \{ dev_err \( self->dev , \) ; \} else \{ dev_err \( self->dev , , cnc_string_for_state \( st \) \) ; \}
    \}
    if \( ret \) \{ return ret ; \}
    ret = cnc_run_claimed \( self , opts , stop_gen \) ;
    spin_lock_bh \( &self->status_lock \) ;
    cnc_start_release \( &self->start \) ;
    spin_unlock_bh \( &self->status_lock \) ;
    return ret ; \}#),
    "a run start refused once shut down, and that refusal named, before it takes the run start's claim, the claim given back on every way out"],
  'cnc.c:cnc_say_shut_down' => [rx(q#dev_err_ratelimited \( self->dev , \) ; \}#),
    "a refusal for the shut-down mark named in the log, rate-limited"],
  'cnc.c:cnc_atomic_safe' => [rx(q#epit_stop \( self->epit \) ;
    io_change_pins \( self->gpios , NUM_GPIO_PINS , cnc_shutdown_pin_changes \) ; \}#),
    'the engine stopped and the shutdown pin set at a panic or an oops'],
  'cnc.c:cnc_panic_handler' => [rx(q#cnc_atomic_safe \( container_of \( nb , struct cnc , panic_notifier \) \) ;
    return NOTIFY_DONE ; \}#), 'the stepper driver parked at every panic'],
  'cnc.c:cnc_die_handler' => [rx(q#if \( action == DIE_OOPS \) \{
    struct cnc \*self = container_of \( nb , struct cnc , die_notifier \) ;
    cnc_atomic_safe \( self \) ;
    self->status.shut_down = 1 ; \}
    return NOTIFY_DONE ; \}#), 'the stepper driver parked at an oops, and marked shut down'],
  'thermal.c:thermal_shutdown' => [rx(q#struct thermal \*self = platform_get_drvdata \( pdev \) ;
    if \( !thermal_enabled \|\| !self \) \{ return ; \}
    dev_info \( &pdev->dev , , __func__ \) ;
    thermal_safe_shutdown \( &thermal_safe_ops , self , &self->leases \) ;
    dev_info \( &pdev->dev , , __func__ \) ; \}#), "the thermal driver's shutdown through thermal_safe.h"],
  'sound.c:sound_shutdown' => [rx(q#struct sound \*self = platform_get_drvdata \( pdev \) ;
    if \( !sound_enabled \|\| !self \) \{ return ; \}
    cnc_sound_end \( self , true \) ; \}#), "the sound driver's shutdown hook cuts the sound through the gate"],
  'thermal.c:thermal_panic_handler' => [rx(q#thermal_safe_panic \( &thermal_safe_ops , container_of \( nb , struct thermal , panic_notifier \) \) ;
    return NOTIFY_DONE ; \}#), 'the heat sources low at every panic'],
  'thermal.c:thermal_die_handler' => [rx(q#if \( action == DIE_OOPS \) \{
    thermal_safe_panic \( &thermal_safe_ops , container_of \( nb , struct thermal , die_notifier \) \) ; \}
    return NOTIFY_DONE ; \}#), 'the heat sources low at an oops'],
  'thermal.c:thermal_op_lock' => [rx(q#struct thermal \*self = ctx ;
    spin_lock_irqsave \( &self->heater_lock , self->heater_lock_flags \) ; \}#), "the rules' lock is the heater's lock"],
  'thermal.c:thermal_op_unlock' => [rx(q#struct thermal \*self = ctx ;
    spin_unlock_irqrestore \( &self->heater_lock , self->heater_lock_flags \) ; \}#), "the rules' unlock releases the heater's lock"],
  'thermal.c:thermal_op_stop_timer' => [rx(q#struct thermal \*self = ctx ;
    hrtimer_cancel \( &self->heater_pwm_timer \) ; \}#), "the heater's timer stopped at the shutdown and the remove"],
  'thermal.c:thermal_op_heater_pin_low' => [rx(q#struct thermal \*self = ctx ;
    gpio_set_value \( self->gpios \[ PIN_WATER_HEATER \] , 0 \) ; \}#), "the heater's pin low"],
  'thermal.c:thermal_op_tec_pin' => [rx(q#struct thermal \*self = ctx ;
    gpio_set_value \( self->gpios \[ PIN_TEC \] , level \) ; \}#), "the TEC's pin to the rules' level"],
  'thermal.c:thermal_op_pins_low' => [rx(q#struct thermal \*self = ctx ;
    io_change_pins \( self->gpios , THERMAL_NUM_GPIO_PINS , thermal_safe_pin_changes \) ;
    dev_info \( self->dev , \) ; \}#), "the heat sources' pins low, then an info line"],
  'thermal.c:heater_pwm_timer_cb' => [rx(q#struct thermal \*self = container_of \( timer , struct thermal , heater_pwm_timer \) ;
    int gpio = self->gpios \[ PIN_WATER_HEATER \] ;
    int new_gpio_level ;
    long long next_ns ;
    s64 now_ns = ktime_get_ns \( \) ;
    if \( thermal_lease_edge \( &thermal_safe_ops , self , &self->leases , now_ns ,
      &new_gpio_level , &next_ns \) \) \{
      schedule_work \( &self->heater_lapse_work \) ; \}
    gpio_set_value \( gpio , new_gpio_level \) ;
    hrtimer_forward_now \( timer , ns_to_ktime \( next_ns \) \) ;
    return HRTIMER_RESTART ; \}#), "the timer's edge drives the heater as its lease says, on the clock"],
  'thermal.c:tec_on_store' => [rx(q#struct thermal \*self = dev_get_drvdata \( dev \) ;
    int on , ret = attr_parse_bit \( buf , count , &on \) ;
    if \( ret \) \{ return ret ; \}
    ret = thermal_tec_store \( &thermal_safe_ops , self , &self->leases , on , ktime_get_ns \( \) ,
      self->heater_lease_ms \) ;
    return ret \? ret : count ; \}#), "the TEC's write takes the heater's lease and the stop rule"],
  'thermal.c:thermal_set_heater_duty_fraction' => [rx(q#return thermal_heater_store \( &thermal_safe_ops , self , &self->leases , duty_fraction ,
      ktime_get_ns \( \) , self->heater_lease_ms \) ; \}#), "the heater's write takes its lease"],
  'head.c:head_shutdown' => [rx(q#struct head_data \*self = i2c_get_clientdata \( client \) ;
    if \( !head_enabled \|\| !self \) return ;
    head_safe_shutdown \( &head_safe_ops , self , &self->shut_down \) ; \}#),
    "the head's mark and safe state in one hold, the mark first"],
  'head.c:head_make_safe' => [rx(q#return head_safe_make \( &head_safe_ops , self \) ; \}#), "the head's safe state, marked or not"],
  'head.c:head_dms_handler' => [rx(q#struct head_data \*self = container_of \( nb , struct head_data , dms_notifier \) ;
    head_make_safe \( self \) ;
    return 0 ; \}#), "the head made safe at the dead man's switch"],
  'head.c:head_op_lock' => [rx(q#struct head_data \*self = ctx ; mutex_lock \( &self->lock \) ; \}#), "the head's safe state holds the head's lock"],
  'head.c:head_op_unlock' => [rx(q#struct head_data \*self = ctx ; mutex_unlock \( &self->lock \) ; \}#), "the head's safe state releases the head's lock"],
  'head.c:head_op_lens_off' => [rx(q#struct head_data \*self = ctx ;
    int ret = head_write_bits_locked \( to_i2c_client \( self->dev \) , HEAD_REG_RW_GRP ,
      HEAD_REG_RW_Z_ENABLE \| HEAD_REG_RW_Z_CURRENT , 1 \) ;
    if \( ret < 0 \) dev_err \( self->dev , , ret \) ;
    return ret ; \}#), 'the lens driver disabled at its low current'],
  'head.c:head_op_laser_off' => [rx(q#struct head_data \*self = ctx ;
    int ret = head_write_word_locked \( to_i2c_client \( self->dev \) , HEAD_REG_MSR_LASER , 0 \) ;
    if \( ret < 0 \) dev_err \( self->dev , , ret \) ;
    return ret ; \}#), 'the measuring laser off'],
  'head.c:head_op_uv_off' => [rx(q#struct head_data \*self = ctx ;
    int ret = head_write_word_locked \( to_i2c_client \( self->dev \) , HEAD_REG_UV_LED , 0 \) ;
    if \( ret < 0 \) dev_err \( self->dev , , ret \) ;
    return ret ; \}#), 'the UV LED off'],
  'head.c:head_io_write_byte' => [rx(q#return i2c_smbus_write_byte_data \( ctx , reg , value \) ; \}#), "the head's byte write, its register and value as given"],
  'head.c:head_io_write_word' => [rx(q#return i2c_smbus_write_word_data \( ctx , reg , value \) ; \}#), "the head's word write, its register and value as given"],
  'head.c:head_write_word_locked' => [rx(q#const struct head_write_io io = \{
      head_io_write_word , head_io_read_word , head_io_pause , client , \} ;
    int got = 0 ;
    int ret = head_write_held \( &io , reg , value , reg , 0xffff , value , &got \) ;
    return head_write_report \( client , reg , value , ret , got \) ; \}#), 'a word write held to the value asked for'],
  'head.c:head_write_bits_locked' => [rx(q#const struct head_write_io io = \{
      head_io_write_byte , head_io_read_byte , head_io_pause , client , \} ;
    int wreg = grp \| \( set \? HEAD_REG_BITS_SET : HEAD_REG_BITS_CLEAR \) ;
    int got = 0 ;
    int ret = head_write_held \( &io , wreg , bits , grp , bits , set \? bits : 0 , &got \) ;
    return head_write_report \( client , wreg , bits , ret , got \) ; \}#), 'a bit write held to the bits asked for'],
  'head.c:head_write_word_held' => [rx(q#struct head_data \*self = i2c_get_clientdata \( client \) ;
    int ret ;
    mutex_lock \( &self->lock \) ;
    ret = head_write_refused \( self->shut_down , reg == HEAD_REG_UV_LED \|\| reg == HEAD_REG_MSR_LASER \) ;
    if \( !ret \) ret = head_write_word_locked \( client , reg , value \) ;
    mutex_unlock \( &self->lock \) ;
    return ret ; \}#), 'an emitter write refused once the head is shut down, in the hold that writes it'],
  'head.c:head_write_bits_held' => [rx(q#struct head_data \*self = i2c_get_clientdata \( client \) ;
    int ret ;
    mutex_lock \( &self->lock \) ;
    ret = head_write_refused \( self->shut_down , grp == HEAD_REG_RW_GRP &&
      \( bits & \( HEAD_REG_RW_Z_ENABLE \| HEAD_REG_RW_Z_CURRENT \| HEAD_REG_RW_Z_MODE \) \) \) ;
    if \( !ret \) ret = head_write_bits_locked \( client , grp , bits , set \) ;
    mutex_unlock \( &self->lock \) ;
    return ret ; \}#), 'a lens write refused once the head is shut down, in the hold that writes it'],
  'head_api.c:head_safe_store' => [rx(q#struct head_data \*self = i2c_get_clientdata \( to_i2c_client \( dev \) \) ;
    int ret ;
    if \( !head_safe_asked \( buf , count \) \) return -EINVAL ;
    ret = head_make_safe \( self \) ;
    return ret < 0 \? ret : count ; \}#), "head/safe takes only a 1, makes the head safe, and fails when a step did not hold"],
  'head_api.c:head_write_bit_ascii' => [rx(q#struct i2c_client \*client = to_i2c_client \( dev \) ;
    return head_write_bits_held \( client , reg , bit , value \) ; \}#), "the head's bit attributes write through the refusal"],
  'head_api.c:head_write_dword_ascii' => [rx(q#struct i2c_client \*client = to_i2c_client \( dev \) ;
    uint16_t new_value = 0 ;
    int ret ;
    if \( count >= PAGE_SIZE \) return -E2BIG ;
    ret = attr_parse_level \( buf , count , &new_value \) ;
    if \( ret \) return ret ;
    ret = head_write_word_held \( client , reg , new_value \) ;
    return \( ret >= 0 \) \? count : ret ; \}#), "the head's word attributes write through the refusal"],
  'head_api.c:head_write_bool_ascii' => [rx(q#int on ;
    ssize_t ret = attr_parse_bit \( buf , count , &on \) ;
    if \( ret \) \{ return ret ; \}
    ret = head_write_bit_ascii \( dev , reg , bit , on \) ;
    return \( ret < 0 \) \? ret : count ; \}#), "the head's on/off attributes take 0 or 1 alone, through the refusal"],
  'thermal.c:thermal_gpio_store' => [rx(q#struct thermal \*self = dev_get_drvdata \( dev \) ;
    int on ;
    if \( attr_parse_bit \( buf , count , &on \) \) \{ return -EINVAL ; \}
    gpio_set_value \( self->gpios \[ pin \] , on \) ;
    return count ; \}#), "the pump's attribute takes 0 or 1 alone"],
  # The stop, the halt, the disable and the enable: cnc_cmd.h's sequences
  # over the commands' table, whose ops are one step each.
  'cnc.c:cnc_stop' => [rx(q#return cnc_cmd_stop \( &cnc_cmd_ops , self \) ; \}#), "a stop is cnc_cmd_stop's sequence"],
  'cnc.c:cnc_halt' => [rx(q#return cnc_cmd_halt \( &cnc_cmd_ops , self \) ; \}#), "a halt is cnc_cmd_halt's sequence"],
  'cnc.c:cnc_disable' => [rx(q#return cnc_cmd_disable \( &cnc_cmd_ops , self \) ; \}#), "a disable is cnc_cmd_disable's sequence"],
  'cnc.c:cnc_enable' => [rx(q#return cnc_cmd_enable \( &cnc_cmd_ops , self \) ; \}#), "an enable is cnc_cmd_enable's sequence"],
  'cnc.c:cnc_op_lock' => [cnc_op(q#spin_lock_bh \( &self->status_lock \) ;#), "the commands' lock is status_lock"],
  'cnc.c:cnc_op_unlock' => [cnc_op(q#spin_unlock_bh \( &self->status_lock \) ;#), "the commands' unlock releases status_lock"],
  'cnc.c:cnc_op_mutex_lock' => [cnc_op(q#mutex_lock \( &self->pulsebuf_lock \) ;#), "the commands' mutex is pulsebuf_lock"],
  'cnc.c:cnc_op_mutex_unlock' => [cnc_op(q#mutex_unlock \( &self->pulsebuf_lock \) ;#), "the commands' mutex released"],
  'cnc.c:cnc_op_stop_request' => [cnc_op(q#cnc_start_stop_request \( &self->start \) ;#),
    "a stop request moves the stop generation and the count of stop requests"],
  'cnc.c:cnc_op_state' => [cnc_op(q#return self->status.state ;#), "the commands read the driver's state"],
  'cnc.c:cnc_op_decel' => [cnc_op(q#_cnc_decel_start \( self \) ;#), "a stop decelerates through the controlled stop's start"],
  'cnc.c:cnc_op_to_idle' => [cnc_op(q#self->status.state = STATE_IDLE ;#), "the state to idle"],
  'cnc.c:cnc_op_driver_stop' => [cnc_op(q#_driver_stop \( self , next \) ;#), "a stop at once is the driver stop"],
  'cnc.c:cnc_op_shutdown_pins' => [cnc_op(q#io_change_pins \( self->gpios , NUM_GPIO_PINS , cnc_shutdown_pin_changes \) ;#), "the shutdown pin set"],
  'cnc.c:cnc_op_rail_off' => [cnc_op(q#stepper_supply_off \( self \) ;#), "the 40 V rail off"],
  'cnc.c:cnc_op_power_on' => [cnc_op(q#return stepper_power_on_unchecked \( self \) ;#), "the steppers powered, the rail's answer returned"],
  'cnc.c:cnc_op_power_off' => [cnc_op(q#stepper_power_off \( self \) ;#), "the steppers powered off"],
  'cnc.c:cnc_op_live_faults' => [cnc_op(q#return _cnc_live_faults \( self \) ;#), "the fault lines as they read now"],
  'cnc.c:cnc_op_triggered_fatal' => [cnc_op(q#return self->status.triggered_faults & CNC_FATAL_FAULTS ;#), "the latched fatal faults"],
  'cnc.c:cnc_op_ignored' => [cnc_op(q#return self->ignored_faults ;#), "the ignored fault lines"],
  'cnc.c:cnc_op_reboot_stopped' => [cnc_op(q#return self->status.shut_down ;#), "the reboot stop's mark"],
  'cnc.c:cnc_op_clear_faults' => [cnc_op(q#self->status.triggered_faults = 0 ;#), "a recovery clears the latched faults"],
  'cnc.c:cnc_op_note' => [cnc_op(q#if \( what == CNC_NOTE_FAULT_LATCHED \) \{ dev_err \( self->dev , \) ; \}
    else if \( what == CNC_NOTE_LINE_ASSERTED \) \{ dev_err \( self->dev , \) ; \}
    else if \( what == CNC_NOTE_SHUT_DOWN \) \{ cnc_say_shut_down \( self \) ; \}
    else \{ dev_err \( self->dev , , err == -EPERM \? : \) ; \}#), "an enable's refusal named"],
  # What the ops end in: the rail on with the startup pin set and its
  # read-back, the rail off, the rail off with the shutdown pin set, and
  # the stop at once with the pin set its rule picks and the state asked for.
  'cnc.c:stepper_power_on_unchecked' => [rx(q#int ret = 0 ;
    if \( !regulator_is_enabled \( self->supply_40v \) \) \{
      ret = regulator_enable \( self->supply_40v \) ;
      if \( ret \) \{ dev_err \( self->dev , , ret \) ; \} else \{ dev_info \( self->dev , \) ; \}
    \}
    io_change_pins \( self->gpios , NUM_GPIO_PINS , cnc_startup_pin_changes \) ;
    if \( !ret && regulator_is_enabled \( self->supply_40v \) <= 0 \) \{ ret = -EIO ; \}
    return ret ; \}#), "the power-on: the rail on when it is off, the startup pin set, the rail read back"],
  'cnc.c:stepper_supply_off' => [rx(q#if \( regulator_is_enabled \( self->supply_40v \) \) \{
      if \( regulator_disable \( self->supply_40v \) \) \{ dev_err \( self->dev , \) ; \} else \{ dev_info \( self->dev , \) ; \}
    \} \}#), "the 40 V rail off whenever it reads on"],
  'cnc.c:stepper_power_off' => [rx(q#stepper_supply_off \( self \) ;
    io_change_pins \( self->gpios , NUM_GPIO_PINS , cnc_shutdown_pin_changes \) ; \}#),
    "the power-off: the rail off, then the shutdown pin set"],
  'cnc.c:_driver_stop' => [rx(q#dev_dbg \( self->dev , \) ;
    epit_stop \( self->epit \) ;
    sdma_event_disable \( self->sdmac , epit_sdma_event \( self->epit \) \) ;
    _cnc_ramp_stop \( self \) ;
    self->status.waypoint_armed = false ;
    self->status.decel_on_interrupt = false ;
    self->status.running_backward = false ;
    if \( cnc_stop_takes_shutdown_pins \( next_state , self->status.shut_down \) \) \{
      io_change_pins \( self->gpios , NUM_GPIO_PINS , cnc_shutdown_pin_changes \) ; \}
    else \{ io_change_pins \( self->gpios , NUM_GPIO_PINS , cnc_stop_pin_changes \) ; \}
    dev_dbg \( self->dev , \) ;
    self->status.state = next_state ;
    cnc_start_stop \( &self->start \) ; \}#),
    "the stop at once: the engine stopped, the pin set its rule picks, the state asked for, the stop generation moved"],
  # What the stop at once calls between the engine's stop and the pin set:
  # the ramp's end noted when one was under way (a clock read) and its
  # flags cleared, and nothing else (no cancel that could wait, no console
  # line ahead of FIRE's park).
  'cnc.c:_cnc_ramp_stop' => [rx(q#if \( self->status.decelerating \|\| self->status.accelerating \) \{
      _cnc_ramp_note_end \( self \) ; \}
    self->status.decelerating = false ;
    self->status.accelerating = false ; \}#), "the ramp stopped by its flags alone, its end noted"],
  # A ramp's end, noted by a clock read alone; the age read from the flags
  # and that note under the lock (a ramp under way reads 0, so a flag that
  # reads set when none is would make every crash-watch abort a bump).
  'cnc.c:_cnc_ramp_note_end' => [rx(q#self->ramp_end = ktime_get \( \) ;
    self->ramp_ended = true ; \}#), "a ramp's end noted by a clock read alone"],
  'cnc.c:cnc_get_ramp_age_ms' => [rx(q#bool in_progress , ended ;
    ktime_t end ;
    spin_lock_bh \( &self->status_lock \) ;
    in_progress = self->status.accelerating \|\| self->status.decelerating ;
    ended = self->ramp_ended ;
    end = self->ramp_end ;
    spin_unlock_bh \( &self->status_lock \) ;
    return cnc_ramp_age_ms \( in_progress , ended , ended \? ktime_ms_delta \( ktime_get \( \) , end \) : 0 \) ; \}#),
    "the ramp's age from its flags and its noted end, under the lock"],
  # The stepper faults, from the edge to the stop: the interrupt's take
  # through its rule, the tasklet's taking through its own, the stop into
  # the fault state; and the load, its faults and state through their rule,
  # the interrupts on the falling edge.
  'cnc.c:cnc_fault_pending_take' => [rx(q#struct cnc \*self = ctx ;
    return test_and_clear_bit \( bit , &self->pending_faults \) ; \}#), "a pending fault flag tested and cleared"],
  'cnc.c:fault_tasklet_fn' => [rx(q#struct cnc \*self = \( struct cnc \* \) data ;
    struct cnc_fault_taken t = cnc_fault_take \( NUM_FAULT_CONDITIONS , cnc_fault_pending_take , self ,
      self->status.triggered_faults \) ;
    bool stopped = false ;
    int bit ;
    self->status.triggered_faults = t.triggered ;
    if \( cnc_fault_halts \( t.taken , CNC_FATAL_FAULTS , self->status.state \) \) \{
      _driver_stop \( self , STATE_FAULT \) ;
      stopped = true ; \}
    for \( bit = 0 ; bit < NUM_FAULT_CONDITIONS ; bit\+\+ \) \{
      if \( t.fresh & \( 1 << bit \) \) \{ dev_err \( self->dev , , bit \) ; \}
    \}
    if \( stopped \) \{ dev_err \( self->dev , \) ; \} \}#),
    "the fault tasklet: every pending fault taken and latched, a fatal one stopping the driver into the fault state before any line is logged"],
  'cnc.c:cnc_assert_fault' => [rx(q#set_bit \( fault_num , &self->pending_faults \) ;
    tasklet_hi_schedule \( &self->fault_tasklet \) ; \}#), "a fault made pending for its tasklet"],
  'cnc.c:cnc_fault_irq_handler' => [rx(q#struct cnc \*self = \( struct cnc \* \) cnc_fault_dev_self \( \( uintptr_t \) dev_id \) ;
    u32 fault_num = cnc_fault_dev_line \( \( uintptr_t \) dev_id \) ;
    if \( fault_num >= NUM_STEPPER_FAULT_SIGNALS \) \{ return IRQ_HANDLED ; \}
    if \( cnc_fault_edge_pends \( gpio_get_value \( self->gpios \[ stepper_fault_gpios \[ fault_num \] \] \) ,
      self->ignored_faults , fault_num \) \) \{
      cnc_assert_fault \( self , fault_num \) ; \}
    return IRQ_HANDLED ; \}#), "the fault interrupt reads its cookie through its rule and takes an edge as cnc_fault_edge_pends says"],
  'cnc.c:cnc_register_fault_irqs' => [rx(q#int i ;
    int fault_irqs \[ NUM_STEPPER_FAULT_SIGNALS \] ;
    int initial_fault_state = 0 ;
    struct cnc_load load ;
    for \( i = 0 ; i < NUM_STEPPER_FAULT_SIGNALS ; i\+\+ \) \{
      int pin_id = stepper_fault_gpios \[ i \] ;
      int gpio = self->gpios \[ pin_id \] ;
      int irq = gpio_to_irq \( gpio \) ;
      if \( irq < 0 \) \{ dev_err \( self->dev , , gpio \) ; return irq ; \}
      fault_irqs \[ i \] = irq ;
      initial_fault_state \|= \( \( gpio_get_value \( self->gpios \[ pin_id \] \) == 0 \) << i \) ; \}
    spin_lock_bh \( &self->status_lock \) ;
    load = cnc_load_faults \( initial_fault_state , self->ignored_faults \) ;
    self->status.triggered_faults = load.triggered ;
    self->status.state = load.state ;
    spin_unlock_bh \( &self->status_lock \) ;
    for \( i = 0 ; i < NUM_STEPPER_FAULT_SIGNALS ; i\+\+ \) \{
      int pin_id = stepper_fault_gpios \[ i \] ;
      int irq = fault_irqs \[ i \] ;
      int ret = devm_request_irq \( self->dev , irq , cnc_fault_irq_handler , IRQF_TRIGGER_FALLING ,
        pin_configs \[ pin_id \] \.name , \( void \* \) cnc_fault_dev_id \( \( uintptr_t \) self , i \) \) ;
      if \( ret \) \{ dev_err \( self->dev , , irq , ret \) ; return ret ; \}
      self->fault_irqs \[ i \] = irq ; \}
    return 0 ; \}#),
    "the load's faults and state through cnc_load_faults, and each fault interrupt on its falling edge"],
  # The latch line's drive: a lock sets the latch and parks FIRE; an unlock
  # restores the FIRE drive only as latch_unlock_fire_drive says. The final
  # close locks for every holder and touches nothing else.
  'cnc.c:_cnc_latch_drive' => [rx(q#switch \( drive \) \{
    case LATCH_DRIVE_LOCK :
      gpio_set_value \( self->gpios \[ PIN_LASER_LATCH_RESET \] , 1 \) ;
      gpio_direction_input \( self->gpios \[ PIN_LASER_ON \] \) ;
      return 0 ;
    case LATCH_DRIVE_UNLOCK :
      gpio_set_value \( self->gpios \[ PIN_LASER_LATCH_RESET \] , 0 \) ;
      if \( latch_unlock_fire_drive \( self->status.state == STATE_RUNNING ,
        self->status.accelerating \|\| self->status.decelerating \) \) \{
        gpio_direction_output \( self->gpios \[ PIN_LASER_ON \] , 0 \) ; \}
      return 0 ;
    case LATCH_DRIVE_REFUSED : return -EBUSY ;
    case LATCH_DRIVE_NONE :
    default : return 0 ; \} \}#), "a latch lock parks FIRE, and an unlock restores its drive only at rest"],
  'cnc.c:cnc_laser_latch_close' => [rx(q#spin_lock_bh \( &self->status_lock \) ;
    self->latch_holders = latch_holders_closed \( \) ;
    _cnc_latch_drive \( self , LATCH_DRIVE_LOCK \) ;
    spin_unlock_bh \( &self->status_lock \) ; \}#), "the final close locks the latch for every holder, and nothing more"],
  # A fresh open: the dead man's switch disarmed, no fault ignored, the
  # streaming flag as its rule says; the motor lock is not touched.
  # The open answers -ENODEV once the remove has marked the data gone, and
  # takes the open file's reference to the data otherwise.
  'cnc_api.c:pulsedev_open' => [rx(q#DEV_SELF_FROM_FILP \( filp \) ;
    int ret = pulsedev_enter \( self \) ;
    if \( ret \) \{ return ret ; \}
    if \( test_and_set_bit \( 0 , &self->pulsedev_in_use \) \) \{
      dev_warn \( self->dev , PULSE_DEVICE_PATH \) ;
      pulsedev_leave \( self \) ;
      return -EBUSY ; \}
    ret = cnc_get_for_open \( self \) ;
    if \( ret \) \{
      clear_bit \( 0 , &self->pulsedev_in_use \) ;
      pulsedev_leave \( self \) ;
      return ret ; \}
    self->deadman_switch_active = false ;
    self->ignored_faults = 0 ;
    spin_lock_bh \( &self->status_lock \) ;
    if \( cnc_open_resets_run_settings \( self->status.state , self->start.claimed \) \) \{
      self->status.streaming = false ; \}
    spin_unlock_bh \( &self->status_lock \) ;
    dev_info \( self->dev , PULSE_DEVICE_PATH \) ;
    pulsedev_leave \( self \) ;
    return 0 ; \}#), "a fresh open's resets, the motor lock carried over, the data's reference taken"],
  # Every file operation between these: fops_lock for reading, and the gone
  # mark's -ENODEV before anything is touched.
  'cnc_api.c:pulsedev_enter' => [rx(q#int ret ;
    down_read \( &self->fops_lock \) ;
    ret = cnc_life_errno \( &self->life \) ;
    if \( ret \) \{ up_read \( &self->fops_lock \) ; \}
    return ret ; \}#), "a file operation enters under fops_lock, refused once the data is gone"],
  'cnc_api.c:pulsedev_leave' => [rx(q#up_read \( &self->fops_lock \) ; \}#), "a file operation leaves fops_lock"],
  'cnc_api.c:pulsedev_write' => [rx(q#DEV_SELF_FROM_FILP \( filp \) ;
    ssize_t ret = pulsedev_enter \( self \) ;
    if \( ret \) \{ return ret ; \}
    ret = cnc_buffer_add_user_data \( self , data , count \) ;
    pulsedev_leave \( self \) ;
    return ret ; \}#), "a write enters before it touches the ring"],
  'cnc_api.c:pulsedev_flock' => [rx(q#DEV_SELF_FROM_FILP \( filp \) ;
    int ret ;
    if \( cmd != F_SETLK && cmd != F_SETLKW \) \{ return -EINVAL ; \}
    if \( fl->c.flc_type == F_RDLCK \) \{ return -EINVAL ; \}
    ret = pulsedev_enter \( self \) ;
    if \( ret \) \{ return ret ; \}
    self->deadman_switch_active = \( fl->c.flc_type != F_UNLCK \) ;
    dev_info \( self->dev , , \( self->deadman_switch_active \) \? : \) ;
    pulsedev_leave \( self \) ;
    return 0 ; \}#), "a lock arms or disarms the dead man's switch only on an exclusive or an unlock, and enters first"],
  'cnc_api.c:pulsedev_llseek' => [rx(q#DEV_SELF_FROM_FILP \( filp \) ;
    loff_t ret ;
    if \( off < 0 \|\| off > PULSEDEV_LSEEK_MAX_VALID_OFFSET \|\| whence != SEEK_SET \) \{ return -EINVAL ; \}
    ret = pulsedev_enter \( self \) ;
    if \( ret \) \{ return ret ; \}
    ret = cnc_clear_pulse_data \( self , \( enum cnc_lseek_options \) off \) ;
    pulsedev_leave \( self \) ;
    return ret ; \}#), "a seek enters before it clears"],
  # The data's references through their rule, under life_lock; the last
  # frees the data.
  'cnc.c:cnc_get_for_open' => [rx(q#int ret ;
    spin_lock \( &self->life_lock \) ;
    ret = cnc_life_open \( &self->life \) ;
    spin_unlock \( &self->life_lock \) ;
    return ret ; \}#), "an open's reference through cnc_life_open"],
  'cnc.c:cnc_put' => [rx(q#bool last ;
    spin_lock \( &self->life_lock \) ;
    last = cnc_life_put \( &self->life \) ;
    spin_unlock \( &self->life_lock \) ;
    if \( last \) \{ kfree \( self \) ; \} \}#), "a reference given back; the last frees the data"],
  # A controlled stop: its start from the ramp's flags (cnc_decel_from), and
  # FIRE parked as it starts.
  'cnc.c:_cnc_decel_start' => [rx(q#enum cnc_decel_from from = cnc_decel_from \( self->status.accelerating ,
      self->status.decelerating \) ;
    if \( from == CNC_DECEL_UNDER_WAY \) \{ return ; \}
    dev_dbg \( self->dev , \) ;
    if \( from == CNC_DECEL_FROM_STEP \) \{ self->ramp_step_freq = self->step_freq ; \}
    self->status.accelerating = false ;
    self->status.decelerating = true ;
    gpio_direction_input \( self->gpios \[ PIN_LASER_ON \] \) ;
    _cnc_ramp_start \( self \) ; \}#), "a controlled stop starts as cnc_decel_from says and parks FIRE as it starts"],
  'cnc.c:cnc_free_fault_irqs' => [rx(q#int i ;
    for \( i = 0 ; i < NUM_STEPPER_FAULT_SIGNALS ; i\+\+ \) \{
      if \( self->fault_irqs \[ i \] > 0 \) \{
        devm_free_irq \( self->dev , self->fault_irqs \[ i \] , \( void \* \) cnc_fault_dev_id \( \( uintptr_t \) self , i \) \) ;
        self->fault_irqs \[ i \] = 0 ; \} \} \}#), "every fault IRQ a probe registered is freed"],
  # A write of the PIC settle's parameter, held to its bound as it lands.
  'glowforge.c:pic_settle_set' => [rx(q#unsigned int us ;
    int ret = pic_settle_parse \( val , &us \) ;
    if \( ret \) \{ return ret ; \}
    WRITE_ONCE \( pic_settle_us , us \) ;
    return 0 ; \}#), "a write of the PIC settle is read whole and held to its bound before it lands"],
  # The latch pair's writes, fail-safe; the Z step's and the live-feed
  # declaration's, 0 or 1 alone.
  'cnc_api.c:latch_store' => [rx(q#int lock , bad = attr_parse_latch \( buf , count , &lock \) ;
    int ret = set \( self , lock \) ;
    if \( bad \) \{ return bad ; \}
    return \( ret == 0 \) \? count : ret ; \}#), "a latch write locks on any text but 0, and the lock lands before a refusal"],
  'cnc_api.c:laser_latch_store' => [rx(q#return latch_store \( dev_get_drvdata \( dev \) , cnc_set_laser_latch , buf , count \) ; \}#),
    "the controller's latch through the fail-safe write"],
  'cnc_api.c:laser_latch_cooling_store' => [rx(q#return latch_store \( dev_get_drvdata \( dev \) , cnc_set_laser_latch_cooling , buf , count \) ; \}#),
    "the cooling engine's latch through the fail-safe write"],
  'cnc_api.c:z_step_store' => [rx(q#struct cnc \*self = dev_get_drvdata \( dev \) ;
    int up , ret = attr_parse_bit \( buf , count , &up \) ;
    if \( ret \) \{ return ret ; \}
    ret = cnc_single_z_step \( self , up \) ;
    return \( ret == 0 \) \? count : ret ; \}#), "a Z step takes 0 or 1 alone"],
  'cnc_api.c:streaming_store' => [rx(q#struct cnc \*self = dev_get_drvdata \( dev \) ;
    int on , ret = attr_parse_bit \( buf , count , &on \) ;
    if \( ret \) \{ return ret ; \}
    spin_lock_bh \( &self->status_lock \) ;
    self->status.streaming = on ;
    spin_unlock_bh \( &self->status_lock \) ;
    return count ; \}#), "the live-feed declaration takes 0 or 1 alone"],
);

# The header of a function held whole, from its line's start to its opening
# brace: its return type, its name and its parameters as its body names
# them. A body held whole says nothing of a parameter renamed over a
# file-scope name the body would then read instead.
my $op_void = sub { my ($name) = @_; return rx("static void cnc_op_$name " . q#\( void \*ctx \)#); };
my %hook_sig = (
  (map { ("cnc.c:cnc_op_$_" => $op_void->($_)) } qw(lock unlock mutex_lock mutex_unlock stop_request decel
     to_idle shutdown_pins rail_off power_off clear_faults)),
  'cnc.c:cnc_op_state' => rx(q#static enum cnc_state cnc_op_state \( void \*ctx \)#),
  'cnc.c:cnc_op_driver_stop' => rx(q#static void cnc_op_driver_stop \( void \*ctx , enum cnc_state next \)#),
  'cnc.c:cnc_op_power_on' => rx(q#static int cnc_op_power_on \( void \*ctx \)#),
  'cnc.c:cnc_op_live_faults' => rx(q#static uint32_t cnc_op_live_faults \( void \*ctx \)#),
  'cnc.c:cnc_op_triggered_fatal' => rx(q#static uint32_t cnc_op_triggered_fatal \( void \*ctx \)#),
  'cnc.c:cnc_op_ignored' => rx(q#static uint32_t cnc_op_ignored \( void \*ctx \)#),
  'cnc.c:cnc_op_reboot_stopped' => rx(q#static int cnc_op_reboot_stopped \( void \*ctx \)#),
  'cnc.c:cnc_op_note' => rx(q#static void cnc_op_note \( void \*ctx , enum cnc_note what , int err \)#),
  'cnc.c:stepper_power_on_unchecked' => rx(q#static int stepper_power_on_unchecked \( struct cnc \*self \)#),
  'cnc.c:stepper_supply_off' => rx(q#static void stepper_supply_off \( struct cnc \*self \)#),
  'cnc.c:stepper_power_off' => rx(q#static void stepper_power_off \( struct cnc \*self \)#),
  'cnc.c:_driver_stop' => rx(q#static void _driver_stop \( struct cnc \*self , enum cnc_state next_state \)#),
  'cnc.c:cnc_fault_pending_take' => rx(q#static bool cnc_fault_pending_take \( void \*ctx , unsigned int bit \)#),
  'cnc.c:fault_tasklet_fn' => rx(q#static void fault_tasklet_fn \( unsigned long data \)#),
  'cnc.c:cnc_assert_fault' => rx(q#static inline void cnc_assert_fault \( struct cnc \*self , int fault_num \)#),
  'cnc.c:cnc_fault_irq_handler' => rx(q#static irqreturn_t cnc_fault_irq_handler \( int irq , void \*dev_id \)#),
  'cnc.c:cnc_register_fault_irqs' => rx(q#static int cnc_register_fault_irqs \( struct cnc \*self \)#),
  'cnc.c:_cnc_latch_drive' => rx(q#static int _cnc_latch_drive \( struct cnc \*self , enum latch_drive drive \)#),
  'cnc.c:cnc_laser_latch_close' => rx(q#void cnc_laser_latch_close \( struct cnc \*self \)#),
  'cnc.c:cnc_die_handler' => rx(q#static int cnc_die_handler \( struct notifier_block \*nb , unsigned long action , void \*data \)#),
  'cnc.c:cnc_say_shut_down' => rx(q#static void cnc_say_shut_down \( struct cnc \*self \)#),
  'cnc_api.c:pulsedev_open' => rx(q#static int pulsedev_open \( struct inode \*inode , struct file \*filp \)#),
);

# Texts a file must hold once, at file scope, outside every #if region:
# [file, pattern, what it is].
my @file_texts = (
  ['glowforge.c', rx(q#module_param_cb \( pic_settle_us , &pic_settle_ops , &pic_settle_us , 0644 \) ;#),
    "the PIC settle's parameter written through its clamping set callback"],
  ['cnc_api.c', rx(q#DEFINE_DEVICE_ATTR \( ATTR_LASER_LATCH , S_IWUSR , NULL , laser_latch_store \) ;#),
    "the controller's latch attribute on its fail-safe write"],
  ['cnc_api.c', rx(q#DEFINE_DEVICE_ATTR \( ATTR_LASER_LATCH_COOLING , S_IWUSR , NULL , laser_latch_cooling_store \) ;#),
    "the cooling engine's latch attribute on its fail-safe write"],
  ['cnc_api.c', rx(q#DEFINE_DEVICE_ATTR \( ATTR_Z_STEP , S_IWUSR , NULL , z_step_store \) ;#),
    "the Z step attribute on its write"],
  ['cnc_api.c', rx(q#DEFINE_DEVICE_ATTR \( ATTR_STREAMING , S_IRUSR\|S_IWUSR , streaming_show , streaming_store \) ;#),
    "the live-feed declaration on its write"],
  # The five commands, each through the commands' one store: the name that
  # makes the file is the name its command (cnc_<name>) and its text rule
  # (attr_command, by the written file's name) go by.
  ['cnc_api.c', rx(q!# define DEFINE_COMMAND_ATTR \( cmd \) _DEFINE_COMMAND_ATTR \( cmd \)!),
    "the command attributes' macro as its one store"],
  ['cnc_api.c', rx(q#DEFINE_COMMAND_ATTR \( ATTR_RUN \) ;#), "the run attribute on the commands' store"],
  ['cnc_api.c', rx(q#DEFINE_COMMAND_ATTR \( ATTR_STOP \) ;#), "the stop attribute on the commands' store"],
  ['cnc_api.c', rx(q#DEFINE_COMMAND_ATTR \( ATTR_HALT \) ;#), "the halt attribute on the commands' store"],
  ['cnc_api.c', rx(q#DEFINE_COMMAND_ATTR \( ATTR_DISABLE \) ;#), "the disable attribute on the commands' store"],
  ['cnc_api.c', rx(q#DEFINE_COMMAND_ATTR \( ATTR_ENABLE \) ;#), "the enable attribute on the commands' store"],
);

# The macros whose store is one call: [file, macro, the store's text in
# its one #define, what it is].
my @define_texts = (
  ['head_api.c', 'DEFINE_HEAD_RW_BOOL_ATTR',
    rx(q!static ssize_t name##_store \( struct device \*dev , struct device_attribute \*attr , const char \*buf , size_t count \) \{
      return head_write_bool_ascii \( dev , reg , bit , buf , count \) ; \}!), "the head's on/off stores"],
  ['thermal.c', 'DEFINE_GPIO_ATTR',
    rx(q!static ssize_t name##_store \( struct device \*dev , struct device_attribute \*attr , const char \*buf , size_t count \) \{
      return thermal_gpio_store \( dev , pin , buf , count \) ; \}!), "the pump's store"],
  ['cnc_api.c', '_DEFINE_COMMAND_ATTR',
    rx(q!^ \( cmd \) static int cmd##_written \( void \*ctx \) \{ return cnc_##cmd \( ctx \) ; \}
      static ssize_t cmd##_store \( struct device \*dev , struct device_attribute \*attr , const char \*buf , size_t count \) \{
      int ret = attr_command \( attr->attr\.name , buf , count , cmd##_written , dev_get_drvdata \( dev \) \) ;
      return \( ret == 0 \) \? count : ret ; \}
      static DEVICE_ATTR \( cmd , S_IWUSR , NULL , cmd##_store \)$!),
    "a command's store: the command called only for a text the written file's name takes"],
);

# The macros held whole: [file, macro, its one #define's text after its
# name, what it is].
my @define_whole = (
  ['cnc_api.c', 'DEV_SELF_FROM_FILP',
    rx(q~^ \( filp \) struct cnc \*self = container_of \( \( struct miscdevice \* \) \( filp \)->private_data , struct cnc , pulsedev \)$~),
    "the fops' driver data: the open file's own, through its miscdevice"],
);

# Names a file holds only so many times: its definition and the callers
# the rules allow.
my %reach = (
  'thermal.c'  => { thermal_gpio_store => 2 },      # its definition and DEFINE_GPIO_ATTR's store
  'head_api.c' => { head_write_bool_ascii => 2 },   # its definition and DEFINE_HEAD_RW_BOOL_ATTR's store
  'cnc_api.c'  => { latch_store => 3,               # its definition and the two latch stores
                    attr_command => 1,              # the commands' one store
                    _DEFINE_COMMAND_ATTR => 2,      # its definition and DEFINE_COMMAND_ATTR's
                    DEFINE_COMMAND_ATTR => 6,       # its definition and the five commands
                    # The commands themselves: reached through the one
                    # store alone (cnc_<name>, pasted there), but for the
                    # dead man's close, which halts.
                    cnc_run => 0, cnc_enable => 0, cnc_stop => 0, cnc_disable => 0, cnc_halt => 1 },
  # The PIC settle's parameter: its definition, its set callback's store,
  # the parameter's two names and its description; in pic.c its
  # declaration, the transaction's read and the probe's hold.
  'glowforge.c' => { pic_settle_us => 5 },
  'pic.c'       => { pic_settle_us => 3 },
  # A notifier's callback set once per registration: the stepper driver's
  # panic, oops and reboot notifiers; the thermal driver's dead man's switch,
  # panic and oops notifiers; the head's dead man's switch notifier.
  # A ramp's end noted at both of its ends: its definition, the ramp stop,
  # and the acceleration reaching the step frequency in the ramp timer.
  'cnc.c'       => { notifier_call => 3, _cnc_ramp_note_end => 3 },
  'thermal.c'   => { notifier_call => 3 },
  'head.c'      => { notifier_call => 1 },
);
# Preprocessor conditionals (#if, #ifdef, #ifndef, #elif) a rule header may
# hold: its include guard, and its kernel-or-host includes where it has
# them. The host cases compile the host branch; nothing else may differ.
# The dead-man chain's rule headers are held so: their inline functions
# run between the close's start and the chain's last safing write.
my %header_ifs = ('cnc_backtrack.h' => 2, 'cnc_cmd.h' => 1, 'cnc_life.h' => 2, 'attr_parse.h' => 2, 'notifiers.h' => 1,
                  'head_safe.h' => 1, 'head_verify.h' => 2, 'thermal_safe.h' => 2,
                  'pic_bus.h' => 1, 'pic_frame.h' => 2);
# Names no other source may hold at all: a second writer would skip the rule.
my %reach_nowhere_else = (pic_settle_us => [qw(glowforge.c pic.c)]);

# Each text a function must hold: [file, function, pattern, what it is,
# before its last return 0, the one block header it may sit under].
my @must = (
  ['cnc.c', 'cnc_probe', rx(q#self->reboot_notifier.notifier_call = cnc_reboot_handler ;
     register_reboot_notifier \( &self->reboot_notifier \) ;#), 'the reboot notifier registered', 1],
  ['cnc.c', 'cnc_probe', rx(q#self->panic_notifier.notifier_call = cnc_panic_handler ;
     atomic_notifier_chain_register \( &panic_notifier_list , &self->panic_notifier \) ;#), "the stepper driver's panic notifier registered", 1],
  ['cnc.c', 'cnc_probe', rx(q#self->die_notifier.notifier_call = cnc_die_handler ;
     register_die_notifier \( &self->die_notifier \) ;#), "the stepper driver's oops notifier registered", 1],
  ['cnc.c', 'cnc_remove', rx(q#unregister_reboot_notifier \( &self->reboot_notifier \) ;#), 'the reboot notifier unregistered'],
  ['cnc.c', 'cnc_probe', rx(q#self->status.state = STATE_DISABLED ;#), 'the driver loaded disabled', 1],
  ['cnc.c', 'cnc_probe', rx(q#ret = cnc_register_fault_irqs \( self \) ;
     if \( ret \) \{ goto failed_register_fault_irqs ; \}#), "the load's faults read and the fault interrupts registered", 1],
  ['cnc.c', 'cnc_probe', rx(q#ret = cnc_sdma_bank \( self , pdev->dev.of_node \) ;
     if \( ret \) \{ goto failed_pwm_init ; \}#), "the script's GPIO bank checked against the device tree", 1],
  ['cnc.c', 'cnc_probe', rx(q#if \( epit_sdma_event \( self->epit \) < 0 \) \{
     ret = dev_err_probe \( &pdev->dev , -EINVAL , \) ;
     goto failed_epit_init ; \}#), "the timer's SDMA event checked", 1],
  ['pic.c', 'pic_probe', rx(q#pic_settle_take \( &pic_settle_us \) ;#), 'the PIC settle held to its bound', 1],
  ['pic.c', 'pic_probe', rx(q#ret = pic_write_data \( spi , initial_values , sizeof \( initial_values \) \) ;
     if \( ret < 0 \) \{ ret = pic_write_data \( spi , initial_values , sizeof \( initial_values \) \) ; \}
     if \( ret < 0 \) \{ dev_err \( &spi->dev , , ret \) ; \}#), 'the initial currents written once more when they fail, and named when neither lands', 1],
  ['head.c', 'head_probe', rx(q#int head_id = head_read_held \( &id_io , HEAD_REG_ID \) ;#), "the head's identity read again when the bus drops it", 1],
  ['pic_api.c', 'pic_write_register_ascii', rx(q#ret = attr_parse_level \( buf , count , &new_value \) ;
     if \( ret \) \{ return ret ; \}
     ret = pic_write_one_register \( spi , reg , new_value \) ;#), "a PIC level read whole and held to 10 bits"],
  ['pic.c', 'pic_write_register_range', rx(q#ret = attr_levels_errno \( \( const pic_value \* \) buf , num_regs \) ;
     if \( ret \) \{ return ret ; \}#), "the PIC's outputs held to 10 bits"],
  ['cnc.c', '_driver_stop', rx(q#if \( cnc_stop_takes_shutdown_pins \( next_state , self->status.shut_down \) \) \{
     io_change_pins \( self->gpios , NUM_GPIO_PINS , cnc_shutdown_pin_changes \) ;#), "the stop's pin set"],
  ['cnc.c', 'cnc_run_claimed', rx(q#ret = cnc_run_commit_errno \( [^;]* , self->status.shut_down \) ;
     if \( ret == -ESHUTDOWN \) \{
     io_change_pins \( self->gpios , NUM_GPIO_PINS , cnc_shutdown_pin_changes \) ;
     cnc_say_shut_down \( self \) ; \}#), "the run start's commit, its shutdown pin set and the refusal named"],
  ['cnc_api.c', 'pulsedev_close', rx(q#cnc_laser_latch_close \( self \) ;#), "the final close locks the latch for every holder"],
  ['pic.c', 'pic_spi_xfer', rx(q#unsigned int settle = READ_ONCE \( pic_settle_us \) ;#), "the PIC settle read once, as stored"],
  ['pic.c', 'pic_spi_xfer', rx(q#while \( settle \) \{
     unsigned int step = settle > 50 \? 50 : settle ;
     udelay \( step \) ;
     settle -= step ; \}
     return spi_sync_transfer \( spi , &x , 1 \) ; \}#), "the PIC settle spent as read, then the transfer"],
  ['cnc.c', 'cnc_probe', rx(q#struct device_node \*switches = of_parse_phandle \( pdev->dev.of_node , CNC_INTERLOCK_SWITCHES_PROP , 0 \) ;#), "the interlock's switch device from the device tree", 1],
  ['head.c', 'head_probe', rx(q#head_make_safe \( self \) ;#), 'the head made safe at probe', 1],
  ['head.c', 'head_remove', rx(q#head_make_safe \( self \) ;#), 'the head made safe at remove'],
  ['thermal.c', 'thermal_make_safe', rx(q#thermal_safe_state \( &thermal_safe_ops , self , &self->leases \) ;#), 'the safe state'],
  ['thermal.c', 'thermal_remove', rx(q#thermal_safe_remove \( &thermal_safe_ops , self , &self->leases \) ;#), "the thermal driver's remove"],
  ['thermal.c', 'thermal_probe', rx(q#self->panic_notifier.notifier_call = thermal_panic_handler ;
     self->panic_notifier.priority = -1 ;
     atomic_notifier_chain_register \( &panic_notifier_list , &self->panic_notifier \) ;#), 'the panic notifier registered', 1],
  ['thermal.c', 'thermal_probe', rx(q#self->die_notifier.notifier_call = thermal_die_handler ;
     self->die_notifier.priority = -1 ;
     register_die_notifier \( &self->die_notifier \) ;#), 'the oops notifier registered', 1],
  # The dead-man chain's members: each handler set and registered at its
  # driver's probe.
  ['pic.c', 'pic_probe', rx(q#self->dms_notifier.notifier_call = pic_dms_handler ;
     dms_notifier_chain_register \( &dms_notifier_list , &self->dms_notifier \) ;#),
    "the PIC's dead man's switch handler registered", 1],
  ['head.c', 'head_probe', rx(q#self->dms_notifier.notifier_call = head_dms_handler ;
     dms_notifier_chain_register \( &dms_notifier_list , &self->dms_notifier \) ;#),
    "the head's dead man's switch handler registered", 1],
  ['thermal.c', 'thermal_probe', rx(q#self->dms_notifier.notifier_call = thermal_dms_handler ;
     dms_notifier_chain_register \( &dms_notifier_list , &self->dms_notifier \) ;#),
    "the thermal loop's dead man's switch handler registered", 1],
  ['pic.c', 'pic_bus_op_zero', rx(q#static const pic_value zeros \[ PIC_NUM_OUTPUT_REGISTERS \] = \{ 0 \} ;
     return pic_write_range_locked \( spi_get_drvdata \( ctx \) , ctx , PIC_FIRST_OUTPUT_REGISTER ,
       PIC_NUM_OUTPUT_REGISTERS , zeros \) ;#), 'every output written zero'],
);

# The members an ops table must name: "file:table" => { member => op }.
my %tables = (
  'thermal.c:thermal_safe_ops' => { lock => 'thermal_op_lock', unlock => 'thermal_op_unlock',
                                    pins_low => 'thermal_op_pins_low', stop_timer => 'thermal_op_stop_timer',
                                    heater_pin_low => 'thermal_op_heater_pin_low', tec_pin => 'thermal_op_tec_pin',
                                    remove_attrs => 'thermal_op_remove_attrs',
                                    unregister_dms => 'thermal_op_unregister_dms',
                                    unregister_crash => 'thermal_op_unregister_crash',
                                    cancel_lapse_work => 'thermal_op_cancel_lapse_work' },
  'head.c:head_safe_ops' => { lock => 'head_op_lock', unlock => 'head_op_unlock', say => 'head_op_say',
                              lens_off => 'head_op_lens_off', laser_off => 'head_op_laser_off',
                              uv_off => 'head_op_uv_off' },
  'pic.c:pic_bus_ops' => { pre_close => 'pic_bus_op_zero' },
  'glowforge.c:pic_settle_ops' => { set => 'pic_settle_set', get => 'param_get_uint' },
  'cnc.c:cnc_cmd_ops' => { map { $_ => "cnc_op_$_" } qw(lock unlock mutex_lock mutex_unlock stop_request
                           state decel to_idle driver_stop shutdown_pins rail_off power_on power_off
                           live_faults triggered_fatal ignored reboot_stopped clear_faults note) },
);

# The calls no #define may name, besides every name a held text holds.
my @guarded_names = qw(
  register_reboot_notifier unregister_reboot_notifier register_die_notifier
  atomic_notifier_chain_register cnc_stop_for_shutdown _driver_stop cnc_reboot_stop_state
  cnc_stop_takes_shutdown_pins cnc_shutdown_errno cnc_enable_commit_errno cnc_run_commit_errno
  io_change_pins gpio_set_value of_parse_phandle head_make_safe head_write_refused head_write_held
  head_safe_make head_safe_shutdown head_write_word_locked head_write_bits_locked shut_down
  head_safe_asked thermal_tec_store thermal_heater_store thermal_lease_edge thermal_safe_state
  thermal_safe_remove thermal_safe_shutdown thermal_safe_panic pic_write_range_locked pic_bus_close
  i2c_smbus_write_byte_data i2c_smbus_write_word_data DEFINE_GPIO_ATTR
  unregister_die_notifier atomic_notifier_chain_unregister
  DIE_OOPS PIN_TEC PIN_WATER_HEATER PIN_WATER_PUMP
  cnc_run cnc_stop cnc_halt cnc_disable cnc_enable
  cnc_startup_pin_changes cnc_stop_pin_changes cnc_shutdown_pin_changes
);

# The dead man's close: what it calls ahead of its halt (cnc_state), and
# the dead-man chain's handlers with every function of the module they
# reach on their way to the safe state, held whole. Between the close's
# start and the chain's last safing write no line at the console's level
# is written unless a write fails: the handlers' own lines are info lines,
# and the lines at warning level and above sit on a failed write's branch.
# The chain's call is the blocking chain's own (notifiers.h, held below).
my %chain_body = (
  'cnc.c:cnc_state' => [rx(q#enum cnc_state ret ;
    spin_lock_bh \( &self->status_lock \) ;
    ret = self->status.state ;
    spin_unlock_bh \( &self->status_lock \) ;
    return ret ; \}#), "the dead man's close reads the state with no line ahead of its halt"],
  'pic.c:pic_dms_handler' => [rx(q#struct pic \*self = container_of \( nb , struct pic , dms_notifier \) ;
    struct spi_device \*spi = to_spi_device \( self->dev \) ;
    pic_make_safe \( spi \) ;
    return 0 ; \}#), "the PIC made safe at the dead man's switch"],
  'pic.c:pic_make_safe' => [rx(q#static pic_value zeros \[ PIC_NUM_OUTPUT_REGISTERS \] = \{ 0 \} ;
    int ret = pic_write_register_range \( spi , PIC_FIRST_OUTPUT_REGISTER , PIC_LAST_OUTPUT_REGISTER , \( char \* \) zeros , sizeof \( zeros \) \) ;
    if \( ret < 0 \) \{
      ret = pic_write_register_range \( spi , PIC_FIRST_OUTPUT_REGISTER , PIC_LAST_OUTPUT_REGISTER , \( char \* \) zeros , sizeof \( zeros \) \) ; \}
    if \( ret < 0 \) \{ dev_err \( &spi->dev , , ret \) ; \}
    else \{ dev_info \( &spi->dev , \) ; \} \}#),
    "every PIC output zero, written once more when it does not take; then an info line, or an error line on a failed write's branch only"],
  'pic.c:pic_write_register_range' => [rx(q#struct pic \*self = spi_get_drvdata \( spi \) ;
    int ret ;
    int num_regs ;
    if \( first_reg > last_reg \) \{ return -EINVAL ; \}
    num_regs = last_reg-first_reg\+1 ;
    if \( count != num_regs\*sizeof \( pic_value \) \) \{
      dev_err \( &spi->dev , , num_regs\*sizeof \( pic_value \) , num_regs , count \) ;
      return -EINVAL ; \}
    ret = attr_levels_errno \( \( const pic_value \* \) buf , num_regs \) ;
    if \( ret \) \{ return ret ; \}
    mutex_lock \( &self->lock \) ;
    ret = pic_write_range_locked \( self , spi , first_reg , num_regs , \( const pic_value \* \) buf \) ;
    mutex_unlock \( &self->lock \) ;
    return \( ret == 0 \) \? count : ret ; \}#), "a PIC range write: a line only for a wrong length"],
  'pic.c:pic_write_range_locked' => [rx(q~size_t len = sizeof \( struct pic_transaction \) \*num_regs ;
    void \*rx = NULL ;
    int ret ;
    int i ;
    # if \w+
    len \*= 2 ;
    rx = self->rxbuf ;
    # endif
    # if \w+
    pic_frame_verified_write \( self->txbuf , first_reg , values , num_regs \) ;
    # else
    for \( i = 0 ; i < num_regs ; i\+\+ \) \{
      pic_frame_write \( &self->txbuf \[ i \] , first_reg\+i , values \[ i \] \) ; \}
    # endif
    ret = pic_transfer \( self , spi , self->txbuf , rx , len \) ;
    # if \w+
    if \( ret == 0 \) \{
      for \( i = 0 ; i < num_regs ; i\+\+ \) \{
        pic_value expected = values \[ i \] ;
        pic_value actual = self->rxbuf \[ num_regs\+i \] \.value ;
        if \( actual != expected \) \{
          dev_err \( &spi->dev , , expected , first_reg\+i , actual \) ;
          ret = -EIO ;
          break ; \} \} \}
    # endif
    return ret ; \}~), "a PIC write read back: a line only for a register that reads back another value"],
  'pic.c:pic_transfer' => [rx(q#lockdep_assert_held \( &self->lock \) ;
    return pic_bus_transfer \( &self->bus , &pic_bus_ops , spi , tx , rx , len \) ; \}#), "a PIC transfer by the bus's rules"],
  'pic.c:pic_spi_xfer' => [rx(q#struct spi_device \*spi = ctx ;
    struct spi_transfer x = \{ 0 \} ;
    unsigned int settle = READ_ONCE \( pic_settle_us \) ;
    x\.tx_buf = tx ; x\.rx_buf = rx ; x\.len = len ;
    x\.word_delay\.value = \w+ ; x\.word_delay\.unit = SPI_DELAY_UNIT_USECS ;
    x\.delay\.value = \w+ ; x\.delay\.unit = SPI_DELAY_UNIT_USECS ;
    while \( settle \) \{
      unsigned int step = settle > 50 \? 50 : settle ;
      udelay \( step \) ;
      settle -= step ; \}
    return spi_sync_transfer \( spi , &x , 1 \) ; \}#), "the PIC's SPI transfer after its settle"],
  'head.c:head_op_say' => [rx(q#struct head_data \*self = ctx ;
    dev_info \( self->dev , \) ; \}#), "the head's safe state named in an info line"],
  'head.c:head_io_read_byte' => [rx(q#return i2c_smbus_read_byte_data \( ctx , reg \) ; \}#), "the head's byte read back"],
  'head.c:head_io_read_word' => [rx(q#return i2c_smbus_read_word_data \( ctx , reg \) ; \}#), "the head's word read back"],
  'head.c:head_io_pause' => [rx(q#msleep \( ms \) ; \}#), "the pause between a held write's tries"],
  'head.c:head_write_report' => [rx(q#if \( ret > 1 \) dev_notice_ratelimited \( &client->dev , , reg , value , ret \) ;
    else if \( ret < 0 \) dev_warn_ratelimited \( &client->dev , , reg , value , \w+ , got , ret \) ;
    return ret < 0 \? ret : 0 ; \}#), "a held write that took a retry named at notice level, one that never held at warning level"],
  'thermal.c:thermal_dms_handler' => [rx(q#struct thermal \*self = container_of \( nb , struct thermal , dms_notifier \) ;
    thermal_make_safe \( self \) ;
    return 0 ; \}#), "the heat sources made safe at the dead man's switch"],
  'thermal.c:thermal_make_safe' => [rx(q#thermal_safe_state \( &thermal_safe_ops , self , &self->leases \) ; \}#), "the thermal loop's safe state"],
  'io.c:io_change_pins' => [rx(q#int i ;
    const struct pin_change \*changes = change_set->changes ;
    for \( i = 0 ; i < change_set->len ; i\+\+ \) \{
      pin_id pid = changes \[ i \] \.pid ;
      if \( likely \( pid >= 0 && pid < ngpios \) \) \{
        u8 value = changes \[ i \] \.value ;
        if \( likely \( value != \w+ \) \) \{ gpio_direction_output \( gpios \[ pid \] , value \) ; \}
        else \{ gpio_direction_input \( gpios \[ pid \] \) ; \}
      \} else \{ pr_err \( , pid \) ; \} \} \}#), "a pin set applied entry by entry: a line only for an entry out of range"],
);
for my $key (sort keys %chain_body) {
  die "teardown_lint: $key is in two tables" if exists $hook_body{$key};
  $hook_body{$key} = $chain_body{$key};
}
# notifiers.h's three dms names, each the blocking chain's own call.
push @define_whole,
  ['notifiers.h', 'dms_notifier_chain_register', rx(q~^ blocking_notifier_chain_register$~),
    "the dead man's switch's handlers registered on the blocking chain"],
  ['notifiers.h', 'dms_notifier_chain_unregister', rx(q~^ blocking_notifier_chain_unregister$~),
    "the dead man's switch's handlers unregistered from the blocking chain"],
  ['notifiers.h', 'dms_notifier_call_chain', rx(q~^ blocking_notifier_call_chain$~),
    "the dead man's close calls every handler on the blocking chain"];
push @guarded_names, qw(dms_notifier_chain_register dms_notifier_chain_unregister dms_notifier_call_chain);

my %guarded = map { $_ => 1 } @guarded_names, keys %held_ids;
delete $guarded{DEFINE_GPIO_ATTR};     # its one definition, checked below
# The command attributes' two macros: each defined once, held below.
delete $guarded{$_} for qw(DEFINE_COMMAND_ATTR _DEFINE_COMMAND_ATTR);
# cnc_api.c's driver-data macro, which every fop starts with: defined once,
# held whole below.
delete $guarded{DEV_SELF_FROM_FILP};

# A guarded name a header may #define: the name's one definition, in the
# header that owns it. Any other #define of a guarded name in a header the
# drivers include, in either case, would change what a held text means
# with the text in place.
my %header_defines = (
  CNC_FATAL_FAULTS => 'cnc_backtrack.h',
  CNC_INTERLOCK_SWITCHES_PROP => 'cnc_interlock.h',
  NUM_STEPPER_FAULT_SIGNALS => 'cnc_pins.h',
  DEFINE_DEVICE_ATTR => 'device_attr.h',
  (map { $_ => 'head_private.h' } qw(HEAD_REG_ID HEAD_REG_BITS_SET HEAD_REG_BITS_CLEAR HEAD_REG_RW_GRP HEAD_REG_RW_Z_ENABLE
     HEAD_REG_RW_Z_CURRENT HEAD_REG_RW_Z_MODE HEAD_REG_UV_LED HEAD_REG_MSR_LASER)),
  (map { $_ => 'uapi/glowforge.h' } qw(PULSE_DEVICE_PATH ATTR_RUN ATTR_STOP ATTR_HALT ATTR_DISABLE ATTR_ENABLE
     ATTR_Z_STEP ATTR_LASER_LATCH ATTR_LASER_LATCH_COOLING ATTR_STREAMING)),
  (map { $_ => 'notifiers.h' } qw(dms_notifier_chain_register dms_notifier_chain_unregister dms_notifier_call_chain)),
);

# The lease rules thermal.c reaches only through thermal_safe.h.
my $lease_rule = qr/\b(heater_lease_write|heater_lease_store|heater_lease_tick|heater_pwm_edge|tec_lease_write|tec_store_level)\s*\(/;

# Comments and string literals become spaces, newlines kept, so offsets and
# line numbers stay those of the source; character constants are kept (a
# TEC write's '1' is part of its text).
sub blank { my ($s) = @_; return $s if $s =~ /^'/; $s =~ s/[^\n]/ /g; return $s; }
sub strip {
  my ($t) = @_;
  $t =~ s{(/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*')}{blank($1)}gse;
  return $t;
}
sub line_of { my ($t, $pos) = @_; return 1 + (substr($t, 0, $pos) =~ tr/\n//); }

sub read_src {
  my ($file) = @_;
  open(my $fh, '<', "$dir/$file") or die "$dir/$file: $!";
  local $/;
  my $text = strip(<$fh>);
  close $fh;
  # The preprocessor's other spellings, each kept the same length: a %:
  # digraph is a #, and a backslash-newline joins two lines.
  $text =~ s/%:/# /g;
  $text =~ s/\\\n/  /g;
  return $text;
}

# The [start, end] of every #if/#ifdef/#ifndef ... #endif region (its
# #elif and #else parts included).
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

# Function bodies: a line at column 0 naming a function, not ending in a
# semicolon; the body runs from its first opening brace to the brace that
# closes it. A name defined twice is an error.
sub functions {
  my ($text, $file) = @_;
  my (@at, %fn);
  while ($text =~ /^([A-Za-z_][\w \t\*]*?\b(\w+)\s*\([^\n]*)$/mg) {
    my ($line, $name, $pos) = ($1, $2, $-[0]);
    next if $line =~ /;\s*$/;
    push @at, [$pos, $name];
  }
  for my $i (0 .. $#at) {
    my $end = $i < $#at ? $at[$i + 1][0] : length($text);
    my $whole = substr($text, $at[$i][0], $end - $at[$i][0]);
    my $brace = index($whole, '{');
    next if $brace < 0;
    my ($depth, $close) = (0, length($whole) - 1);
    for my $j ($brace .. length($whole) - 1) {
      my $c = substr($whole, $j, 1);
      $depth++ if $c eq '{';
      if ($c eq '}' && --$depth == 0) {
        $close = $j;
        last;
      }
    }
    my $name = $at[$i][1];
    if (exists $fn{$name}) {
      push @errors, sprintf("%s:%d: %s is defined a second time", $file, line_of($text, $at[$i][0]), $name);
      next;
    }
    $fn{$name} = { def => $at[$i][0], start => $at[$i][0] + $brace,
                   body => substr($whole, $brace, $close - $brace + 1) };
  }
  return \%fn;
}
sub within {
  my ($f, $at) = @_;
  return $f && $at >= $f->{start} && $at < $f->{start} + length($f->{body});
}

# The text in front of a block's opening brace back to the last ; { or },
# preprocessor lines left out: empty for a plain block.
sub block_header {
  my ($body, $at) = @_;
  my $before = substr($body, 0, $at);
  $before =~ /([^;{}]*)\z/;
  my $h = $1;
  $h =~ s/^[ \t]*#[^\n]*$//mg;
  $h =~ s/^\s+|\s+$//g;
  return $h;
}
# The headers of the blocks around a body offset, outermost first (the
# function's own brace left out).
sub enclosing {
  my ($body, $pos) = @_;
  my @stack;
  for my $i (0 .. $pos - 1) {
    my $c = substr($body, $i, 1);
    push @stack, $i if $c eq '{';
    pop @stack if $c eq '}';
  }
  shift @stack;
  return map { block_header($body, $_) } @stack;
}

my @files = qw(glowforge.c cnc.c cnc_api.c cnc_buffer.c cnc_interlock.c cnc_pins.c
               head.c head_api.c pic.c pic_api.c thermal.c io.c sound.c);
my (%text, %funcs, %regions);
for my $file (@files) {
  $text{$file} = read_src($file);
  $funcs{$file} = functions($text{$file}, $file);
  $regions{$file} = [regions($text{$file}, $file)];
  my $t = $text{$file};
  while ($t =~ /^[ \t]*#[ \t]*if[ \t]*\(?[ \t]*0[ \t]*\)?[ \t]*$/mg) {
    push @errors, sprintf("%s:%d: #if 0 hides code from the compiler that this lint would read",
                          $file, line_of($t, $-[0]));
  }
  while ($t =~ /\b(if|while)\s*\(\s*[!~+(\s-]*(?:\d|NULL\b|false\b|true\b)/g) {
    push @errors, sprintf("%s:%d: an %s on a constant hides or forces code that this lint would read",
                          $file, line_of($t, $-[0]), $1);
  }
  while ($t =~ /\bfor\s*\([^;]*;\s*[!~+(\s-]*(?:\d|NULL\b|false\b|true\b)/g) {
    push @errors, sprintf("%s:%d: a for on a constant hides or forces code that this lint would read",
                          $file, line_of($t, $-[0]));
  }
  while ($t =~ /^[ \t]*#[ \t]*define[ \t]+(\w+)/mg) {
    my $name = $1;
    push @errors, sprintf("%s:%d: #define of %s, a name this lint reads", $file, line_of($t, $-[0]), $name)
      if $guarded{$name};
  }
  while ($t =~ /\boffsetof\s*\([^)]*\bshut_down\b/g) {
    push @errors, sprintf("%s:%d: the shut-down mark reached through offsetof", $file, line_of($t, $-[0]));
  }
}
{
  my %owned;
  for my $path (sort(glob("$dir/*.h"), glob("$dir/uapi/*.h"))) {
    (my $file = $path) =~ s{^\Q$dir\E/}{};
    my $t = read_src($file);
    while ($t =~ /^[ \t]*#[ \t]*define[ \t]+(\w+)/mg) {
      my $name = $1;
      next unless $guarded{$name};
      next if ($header_defines{$name} // '') eq $file && !$owned{$name}++;
      push @errors, sprintf("%s:%d: #define of %s, a name this lint reads", $file, line_of($t, $-[0]), $name);
    }
  }
  for my $name (sort keys %header_defines) {
    push @errors, "$header_defines{$name}: no #define of $name, which the lint's table says it owns"
      unless $owned{$name};
  }
  # The command attributes' file names are what every feeder writes, and
  # what the commands' store reads its rule by.
  my %attr_file = (ATTR_RUN => 'run', ATTR_STOP => 'stop', ATTR_HALT => 'halt', ATTR_DISABLE => 'disable',
                   ATTR_ENABLE => 'enable');
  my $uapi = read_src('uapi/glowforge.h');
  for my $name (sort keys %attr_file) {
    my @is = $uapi =~ /^[ \t]*#[ \t]*define[ \t]+\Q$name\E[ \t]+(\w+)[ \t]*$/mg;
    push @errors, "uapi/glowforge.h: $name is not the file name $attr_file{$name}"
      unless @is == 1 && $is[0] eq $attr_file{$name};
  }
}

# Every driver's shutdown hook, and the functions held whole.
my %seen;
while ($text{'glowforge.c'} =~ /\bstatic\s+struct\s+(?:platform|i2c|spi)_driver\s+(\w+)\s*=\s*\{(.*?)\};/gs) {
  my ($name, $init) = ($1, $2);
  $seen{$name} = 1;
  if (!exists $hooks{$name}) {
    push @errors, "glowforge.c: the driver $name is not in the lint's table";
    next;
  }
  my @hook = $init =~ /\.shutdown\s*=\s*(\w+)/g;
  push @errors, "glowforge.c: the driver $name has no .shutdown" unless @hook;
  push @errors, "glowforge.c: the driver $name names .shutdown more than once" if @hook > 1;
  push @errors, "glowforge.c: the driver ${name}'s .shutdown is $hook[0], not $hooks{$name}"
    if @hook && $hook[0] ne $hooks{$name};
  # No driver can be unbound through its own sysfs files.
  my @sba = $init =~ /\.suppress_bind_attrs\s*=\s*(\w+)/g;
  push @errors, "glowforge.c: the driver $name does not set .suppress_bind_attrs = true once"
    unless @sba == 1 && $sba[0] eq 'true';
}
# The stepper driver's remove frees the fault IRQs and kills their tasklet
# before it stops the engine or releases a GPIO or the channel.
{
  my $f = $funcs{'cnc.c'}{'cnc_remove'};
  if (!defined $f) {
    push @errors, 'cnc.c: no function cnc_remove';
  } else {
    my $rb = $f->{body};
    my $free = $rb =~ /\bcnc_free_fault_irqs\s*\(\s*self\s*\)\s*;\s*tasklet_kill\s*\(\s*&self->fault_tasklet\s*\)\s*;/ ? $-[0] : -1;
    my @first = map { $rb =~ /\b\Q$_\E\b/ ? $-[0] : length($rb) } qw(epit_stop io_release_gpios sdma_put_channel stepper_power_off);
    my ($min) = sort { $a <=> $b } @first;
    push @errors, 'cnc.c: cnc_remove does not free the fault IRQs, then kill their tasklet, before the hardware teardown'
      unless $free >= 0 && $free < $min;
    my $n = () = $rb =~ /\btasklet_kill\b/g;
    push @errors, "cnc.c: cnc_remove kills the fault tasklet $n times, not once" unless $n == 1;
    # The remove's first act is the marked stop (the engine stopped, FIRE
    # parked, the shut-down mark), right after its two guards; then the
    # pulse device's deregister and the gone mark under fops_lock held for
    # writing, ahead of every other teardown step; and its last statement
    # gives back the device's reference to the data.
    push @errors, "cnc.c: cnc_remove does not take the marked stop first, then the pulse device's deregister and the gone mark under fops_lock"
      unless $rb =~ /if\s*\(\s*!self\s*\)\s*\{\s*return\s*;\s*\}\s*cnc_stop_for_shutdown\s*\(\s*self\s*,\s*\)\s*;\s*misc_deregister\s*\(\s*&self->pulsedev\s*\)\s*;\s*down_write\s*\(\s*&self->fops_lock\s*\)\s*;\s*spin_lock\s*\(\s*&self->life_lock\s*\)\s*;\s*cnc_life_mark_gone\s*\(\s*&self->life\s*\)\s*;\s*spin_unlock\s*\(\s*&self->life_lock\s*\)\s*;\s*up_write\s*\(\s*&self->fops_lock\s*\)\s*;/;
    push @errors, "cnc.c: cnc_remove does not end by giving back the device's reference"
      unless $rb =~ /cnc_put\s*\(\s*self\s*\)\s*;\s*\}\s*$/;
    for my $call (qw(cnc_stop_for_shutdown cnc_put misc_deregister cnc_life_mark_gone)) {
      my $c = () = $rb =~ /\b$call\b/g;
      push @errors, "cnc.c: cnc_remove calls $call $c times, not once" unless $c == 1;
    }
    # The stop cancels no timer (its callers cannot wait), so the remove's
    # cancels are what leave no charge-pump or ramp callback to run on
    # released GPIOs or freed data: once each, before the GPIOs' release.
    my $rel = $rb =~ /\bio_release_gpios\s*\(/ ? $-[0] : -1;
    for my $timer (qw(charge_pump_timer ramp_timer laser_sample_timer)) {
      my $c = () = $rb =~ /\bhrtimer_cancel\s*\(\s*&self->$timer\s*\)\s*;/g;
      my $at = $rb =~ /\bhrtimer_cancel\s*\(\s*&self->$timer\s*\)\s*;/ ? $-[0] : -1;
      push @errors, "cnc.c: cnc_remove does not cancel $timer once, before the GPIOs' release"
        unless $c == 1 && $at >= 0 && $rel >= 0 && $at < $rel;
    }
  }
  # The probe's unwind: a fault interrupt registration that failed part way
  # lands where every registered line is freed and the tasklet killed, and
  # the unwind ends by clearing the driver-data pointer and freeing the data.
  my $p = $funcs{'cnc.c'}{'cnc_probe'};
  if (!defined $p) {
    push @errors, 'cnc.c: no function cnc_probe';
  } else {
    push @errors, "cnc.c: the probe's unwind does not free the fault IRQs and kill their tasklet at failed_register_fault_irqs"
      unless $p->{body} =~ /\bfailed_liveness_start\s*:\s*failed_register_fault_irqs\s*:\s*cnc_free_fault_irqs\s*\(\s*self\s*\)\s*;\s*tasklet_kill\s*\(\s*&self->fault_tasklet\s*\)\s*;/;
    push @errors, "cnc.c: the probe's unwind does not end by clearing the driver data and freeing it"
      unless $p->{body} =~ /\bfailed_mailbox_alloc\s*:\s*platform_set_drvdata\s*\(\s*pdev\s*,\s*NULL\s*\)\s*;\s*kfree\s*\(\s*self\s*\)\s*;\s*return\s+ret\s*;\s*\}\s*$/;
    my $k = () = $p->{body} =~ /\bkfree\s*\(/g;
    push @errors, "cnc.c: the probe frees the driver data $k times, not once" unless $k == 1;
  }
  # The pulse device's operations: these five and the owner, nothing else
  # (no read, no fsync), each held whole above.
  push @errors, "cnc_api.c: pulsedev_fops is not the open, write, lock, seek and release table"
    unless $text{'cnc_api.c'} =~ rx(q#const struct file_operations pulsedev_fops = \{
      \.owner = THIS_MODULE , \.open = pulsedev_open , \.write = pulsedev_write , \.flock = pulsedev_flock ,
      \.llseek = pulsedev_llseek , \.release = pulsedev_close , \} ;#);
  # The head's and the PIC's remove take every writer of an output away
  # before the safe state: the attributes, and for the PIC its LEDs and its
  # sampler, so nothing turns an output back on after it.
  for my $row (['head.c', 'head_remove', [qw(sysfs_remove_group head_make_safe)]],
               ['pic.c', 'pic_remove', [qw(sysfs_remove_group pic_unregister_leds pic_sampler_stop pic_make_safe)]]) {
    my ($file, $fn, $order) = @$row;
    my $f = $funcs{$file}{$fn};
    if (!defined $f) { push @errors, "$file: no function $fn"; next; }
    my @at = map { my $c = () = $f->{body} =~ /\b$_\s*\(/g; $c == 1 && $f->{body} =~ /\b$_\s*\(/ ? $-[0] : -1 } @$order;
    my $ok = !grep { $_ < 0 } @at;
    $ok &&= $at[$_ - 1] < $at[$_] for 1 .. $#at;
    push @errors, "$file: $fn does not call " . join(', then ', @$order) . ', once each, in that order' unless $ok;
  }
  # The data is never devres's: freed only through cnc_put (and the failed
  # probe's kfree), so an open file keeps it through a remove.
  for my $file (grep { /^cnc/ } @files) {
    push @errors, "$file: the stepper driver's data allocated by devres" if $text{$file} =~ /\bdevm_kzalloc\b/;
  }
}
for my $name (sort keys %hooks) {
  push @errors, "glowforge.c: no driver $name" unless $seen{$name};
}
for my $key (sort keys %hook_body) {
  my ($file, $func) = split /:/, $key;
  my ($pat, $rule) = @{$hook_body{$key}};
  my $f = $funcs{$file}{$func};
  if (!defined $f) {
    push @errors, "$file: no function $func ($rule)";
    next;
  }
  push @errors, "$file: ${func}'s body is not the text that carries its rule: $rule"
    unless $f->{body} =~ /^\{\s*$pat\s*$/;
  if (my $sig = $hook_sig{$key}) {
    push @errors, "$file: ${func}'s header is not the one its held body reads its parameters from: $rule"
      unless substr($text{$file}, $f->{def}, $f->{start} - $f->{def}) =~ /^\s*$sig\s*$/;
  }
  push @errors, sprintf("%s:%d: %s sits inside an #if region (%s)", $file, line_of($text{$file}, $f->{def}), $func, $rule)
    if in_regions($f->{def}, @{$regions{$file}}) || in_regions($f->{start}, @{$regions{$file}});
}

# The file-scope texts: each once, at file scope, outside every #if region.
for my $ft (@file_texts) {
  my ($file, $pat, $what) = @$ft;
  my $t = $text{$file};
  my $n = 0;
  while ($t =~ /$pat/g) {
    my $at = $-[0];
    $n++;
    push @errors, sprintf("%s:%d: %s sits inside an #if region", $file, line_of($t, $at), $what)
      if in_regions($at, @{$regions{$file}});
    push @errors, sprintf("%s:%d: %s sits inside a function", $file, line_of($t, $at), $what)
      if grep { within($_, $at) } values %{$funcs{$file}};
  }
  push @errors, "$file: $what is found $n times, not once" unless $n == 1;
}
# The one-call stores: each macro defined once, its store that one call.
for my $dt (@define_texts) {
  my ($file, $macro, $pat, $what) = @$dt;
  my $t = $text{$file};
  my @defs;
  while ($t =~ /^[ \t]*#[ \t]*define[ \t]+\Q$macro\E\b([^\n]*)$/mg) {
    push @defs, [$1, $-[0]];
  }
  if (@defs != 1) {
    push @errors, sprintf("%s: %s is defined %d times, not once", $file, $macro, scalar @defs);
    next;
  }
  my ($line, $at) = @{$defs[0]};
  my $n = () = $line =~ /$pat/g;
  push @errors, "$file: ${macro}'s store is not the one call that carries its rule: $what" unless $n == 1;
  my $stores = () = $line =~ /##\s*_store\b/g;
  push @errors, "$file: $macro defines a store besides its one call: $what" unless $stores == 2;
  push @errors, sprintf("%s:%d: %s sits inside an #if region", $file, line_of($t, $at), $macro)
    if in_regions($at, @{$regions{$file}});
}
for my $dw (@define_whole) {
  my ($file, $macro, $pat, $what) = @$dw;
  # A header's macro sits in its include guard; %header_ifs holds the
  # header's conditionals instead.
  my $t = $text{$file} // read_src($file);
  my @defs;
  while ($t =~ /^[ \t]*#[ \t]*define[ \t]+\Q$macro\E\b([^\n]*)$/mg) {
    push @defs, [$1, $-[0]];
  }
  if (@defs != 1) {
    push @errors, sprintf("%s: %s is defined %d times, not once", $file, $macro, scalar @defs);
    next;
  }
  my ($line, $at) = @{$defs[0]};
  push @errors, "$file: $macro is not the text that carries its rule: $what" unless $line =~ /$pat/;
  push @errors, sprintf("%s:%d: %s sits inside an #if region", $file, line_of($t, $at), $macro)
    if $regions{$file} && in_regions($at, @{$regions{$file}});
}
for my $file (sort keys %header_ifs) {
  my $t = read_src($file);
  my $n = () = $t =~ /^[ \t]*#[ \t]*(?:if|ifdef|ifndef|elif)\b/mg;
  push @errors, "$file: $n preprocessor conditionals, not $header_ifs{$file} (its include guard and its kernel-or-host includes)"
    unless $n == $header_ifs{$file};
  # Inside the include guard, a conditional holds #include lines only: a
  # macro defined one way for the kernel and another for the host would
  # differ with the count in place.
  my ($depth, $ln) = (0, 0);
  for my $line (split /\n/, $t, -1) {
    $ln++;
    if ($line =~ /^[ \t]*#[ \t]*(?:if|ifdef|ifndef)\b/) {
      $depth++;
      next;
    }
    if ($line =~ /^[ \t]*#[ \t]*endif\b/) {
      $depth--;
      next;
    }
    next if $depth < 2 || $line =~ /^[ \t]*(?:#[ \t]*(?:include|else)\b.*)?$/;
    push @errors, "$file:$ln: a kernel-or-host conditional holds more than #include lines";
  }
}
for my $file (sort keys %reach) {
  for my $name (sort keys %{$reach{$file}}) {
    my $n = () = $text{$file} =~ /\b\Q$name\E\b/g;
    push @errors, "$file: $name is named $n times, not $reach{$file}{$name} (its definition and its callers)"
      unless $n == $reach{$file}{$name};
  }
}
for my $name (sort keys %reach_nowhere_else) {
  my %ok = map { $_ => 1 } @{$reach_nowhere_else{$name}};
  for my $path (sort glob("$dir/*.c")) {
    (my $file = $path) =~ s{.*/}{};
    next if $ok{$file};
    my $t = $text{$file} // read_src($file);
    push @errors, sprintf("%s:%d: %s named outside %s", $file, line_of($t, $-[0]), $name,
                          join(' and ', @{$reach_nowhere_else{$name}}))
      while $t =~ /\b\Q$name\E\b/g;
  }
}
push @errors, "$_: a held header names no function the lint holds whole" for grep { !$hook_body{$_} } sort keys %hook_sig;

# Each text the table names: a statement of its own, in plain blocks only
# (or the one header its row names), no goto past it, outside every #if
# region, and a probe's registration before its return 0.
for my $m (@must) {
  my ($file, $func, $pat, $what, $before_success, $in) = @$m;
  my $f = $funcs{$file}{$func};
  if (!defined $f) {
    push @errors, "$file: no function $func ($what)";
    next;
  }
  my $body = $f->{body};
  if ($body !~ $pat) {
    push @errors, "$file: $func does not hold $what";
    next;
  }
  my $mpos = $-[0];
  my $at = $f->{start} + $mpos;
  push @errors, "$file: $what in $func is not a statement of its own"
    unless substr($body, 0, $mpos) =~ /(?:[;{}]|^[ \t]*#[^\n]*)\s*\z/m;
  my @hdr = enclosing($body, $mpos);
  for my $i (0 .. $#hdr) {
    next if $hdr[$i] eq '';
    next if $i == $#hdr && defined $in && $hdr[$i] =~ /^$in$/;
    push @errors, "$file: $what in $func sits in a block that \"$hdr[$i]\" opens";
  }
  push @errors, sprintf("%s:%d: %s in %s sits inside an #if region", $file, line_of($text{$file}, $at), $what, $func)
    if in_regions($at, @{$regions{$file}});
  my $ok = length($body);
  if ($before_success) {
    $ok = $-[0] while $body =~ /\breturn\s+0\s*;/g;    # the last: the success return
    push @errors, "$file: $what in $func comes after its return 0" unless $mpos < $ok;
    while ($body =~ /\breturn\b([^;]*);/g) {
      my ($rp, $val) = ($-[0], $1);
      last if $rp > $mpos;
      next if $val =~ /^\s*-\s*E[A-Z0-9_]+\s*$/;       # a failed probe: the driver does not bind
      my @h = enclosing($body, $rp);
      next if @h == 1 && $h[0] =~ /^if\s*\(\s*!\s*\w+_enabled\s*\)$/ && $val =~ /^\s*0\s*$/;
      push @errors, sprintf("%s:%d: a return in %s before %s", $file,
                            line_of($text{$file}, $f->{start} + $rp), $func, $what);
    }
  }
  while ($body =~ /\bgoto\s+(\w+)\s*;/g) {
    my ($g, $label) = ($-[0], $1);
    next if $g > $mpos;
    next unless $body =~ /^[ \t]*\Q$label\E[ \t]*:(?!:)/m;
    my $lp = $-[0];
    push @errors, "$file: a goto in $func jumps past $what"
      if $lp > $mpos && $lp < $ok;
  }
}

# The ops tables: no member named twice; the members the rules need.
for my $file (@files) {
  my $t = $text{$file};
  while ($t =~ /\bstatic\s+const\s+struct\s+\w+\s+(\w+)\s*=\s*\{(.*?)\};/gs) {
    my ($table, $init) = ($1, $2);
    my %n;
    $n{$1}++ while $init =~ /\.\s*(\w+)\s*=/g;
    for my $member (sort grep { $n{$_} > 1 } keys %n) {
      push @errors, "$file: $table names .$member more than once";
    }
    my $want = $tables{"$file:$table"} or next;
    for my $member (sort keys %$want) {
      push @errors, "$file: $table does not name .$member = $want->{$member}"
        unless $init =~ /\.\s*\Q$member\E\s*=\s*\Q$want->{$member}\E\s*,/;
    }
  }
}
for my $key (sort keys %tables) {
  my ($file, $table) = split /:/, $key;
  push @errors, "$file: no table $table" unless $text{$file} =~ /\bstruct\s+\w+\s+\Q$table\E\s*=\s*\{/;
}

# thermal.c reaches the leases and the heat sources' pins only where the
# rules allow, and gives a GPIO attribute the pump's pin alone.
{
  my $t = $text{'thermal.c'};
  my %fn = %{$funcs{'thermal.c'}};
  my $in_fn = sub {
    my ($at, @names) = @_;
    for my $name (@names) { return 1 if within($fn{$name}, $at); }
    return 0;
  };
  while ($t =~ /$lease_rule/g) {
    push @errors, sprintf("thermal.c:%d: %s called directly; thermal.c reaches the leases through thermal_safe.h",
                          line_of($t, $-[0]), $1);
  }
  while ($t =~ /\bleases\s*\.\s*(\w+)(?:\s*\[[^\]]*\])?\s*(?:[-+*\/|&^]?=(?!=)|\+\+|--)/g) {
    push @errors, sprintf("thermal.c:%d: the leases' %s written directly; only thermal_safe.h does",
                          line_of($t, $-[0]), $1);
  }
  while ($t =~ /\bleases\s*=(?!=)/g) {
    push @errors, sprintf("thermal.c:%d: the leases written whole; only thermal_safe.h writes them",
                          line_of($t, $-[0]));
  }
  while ($t =~ /&\s*self\s*->\s*leases\b/g) {
    my $at = $-[0];
    next if substr($t, 0, $at) =~ /\bthermal_(?:tec_store|heater_store|lease_edge|safe_state|safe_remove|safe_shutdown)\s*\(\s*&\s*thermal_safe_ops\s*,\s*self\s*,\s*\z/;
    push @errors, sprintf("thermal.c:%d: the leases' address taken outside a thermal_safe.h call", line_of($t, $at));
  }
  # Each pin: the functions that may index the GPIOs with it, and how many
  # of those each must hold.
  my %pins = (
    PIN_TEC          => [['thermal_op_tec_pin', 1], ['tec_on_show', 0]],
    PIN_WATER_HEATER => [['thermal_op_heater_pin_low', 1], ['heater_pwm_timer_cb', 1]],
  );
  for my $pin (sort keys %pins) {
    my %count;
    while ($t =~ /\b\Q$pin\E\b/g) {
      my ($at, $after) = ($-[0], $+[0]);
      my $indexed = substr($t, 0, $at) =~ /\bgpios\s*\[\s*\z/ && substr($t, $after) =~ /^\s*\]/;
      my ($where) = grep { $indexed && within($fn{$_->[0]}, $at) } @{$pins{$pin}};
      if ($where && ($where->[1] || substr($t, 0, $at) =~ /\bgpio_get_value\s*\(\s*self\s*->\s*gpios\s*\[\s*\z/)) {
        $count{$where->[0]}++;
        next;
      }
      push @errors, sprintf("thermal.c:%d: %s named outside the places the rules allow it", line_of($t, $at), $pin);
    }
    for my $w (grep { $_->[1] } @{$pins{$pin}}) {
      push @errors, "thermal.c: $w->[0] does not index the GPIOs with $pin once"
        unless ($count{$w->[0]} // 0) == $w->[1];
    }
  }
  my $defs = 0;
  while ($t =~ /^[ \t]*#[ \t]*define[ \t]+DEFINE_GPIO_ATTR\b/mg) { $defs++; }
  push @errors, "thermal.c: DEFINE_GPIO_ATTR is defined $defs times, not once" unless $defs == 1;
  while ($t =~ /^[ \t]*DEFINE_GPIO_ATTR\s*\(\s*(\w+)\s*,\s*(\w+)\s*\)/mg) {
    push @errors, sprintf("thermal.c:%d: the GPIO attribute %s drives %s; a GPIO attribute drives the pump alone",
                          line_of($t, $-[0]), $1, $2) unless $2 eq 'PIN_WATER_PUMP';
  }
}

# The shut-down marks: the stepper driver's written only by its stop, the
# head's only by head_safe.h (through the shutdown's call); the head's
# SMBus writes, its io write ops, its retrying write and its writes with
# no refusal reached only by the helpers the rules allow.
{
  my $stop = $funcs{'cnc.c'}{cnc_stop_for_shutdown};
  my $oops = $funcs{'cnc.c'}{cnc_die_handler};
  for my $file (grep { /^cnc/ } @files) {
    my $t = $text{$file};
    while ($t =~ /\bshut_down\s*\)*\s*(?:[-+*\/|&^]?=(?!=)|\+\+|--)/g) {
      my $at = $-[0];
      next if $file eq 'cnc.c' && (within($stop, $at) || within($oops, $at));
      push @errors, sprintf("%s:%d: the shut-down mark written outside cnc_stop_for_shutdown and the oops handler",
                            $file, line_of($t, $at));
    }
    while ($t =~ /&\s*[\w.>-]*\bshut_down\b/g) {
      push @errors, sprintf("%s:%d: the shut-down mark's address taken", $file, line_of($t, $-[0]));
    }
    while ($t =~ /(?:\bstatus\s*=(?!=)|&\s*(?:\w+\s*->\s*)?status\b(?!\s*\.))/g) {
      push @errors, sprintf("%s:%d: the status that holds the shut-down mark written whole or its address taken",
                            $file, line_of($t, $-[0]));
    }
  }
  for my $file (grep { /^head/ } @files) {
    my $h = $text{$file};
    while ($h =~ /\bshut_down\s*(?:[-+*\/|&^]?=(?!=)|\+\+|--)/g) {
      push @errors, sprintf("%s:%d: the head's shut-down mark written; only head_safe.h writes it",
                            $file, line_of($h, $-[0]));
    }
    while ($h =~ /&\s*[\w.>-]*\bshut_down\b/g) {
      my $at = $-[0];
      next if $file eq 'head.c'
        && substr($h, 0, $at) =~ /\bhead_safe_shutdown\s*\(\s*&\s*head_safe_ops\s*,\s*self\s*,\s*\z/;
      push @errors, sprintf("%s:%d: the head's shut-down mark's address taken outside the shutdown's call",
                            $file, line_of($h, $at));
    }
  }
  my %hf = %{$funcs{'head.c'}};
  my %fence = (
    'i2c_smbus_write_\w+'           => [qw(head_io_write_byte head_io_write_word)],
    'head_io_write_(?:byte|word)'   => [qw(head_write_word_locked head_write_bits_locked)],
    'head_write_held'               => [qw(head_write_word_locked head_write_bits_locked)],
    'head_write_(?:word|bits)_locked' => [qw(head_write_word_held head_write_bits_held head_op_lens_off
                                             head_op_laser_off head_op_uv_off)],
  );
  for my $call (sort keys %fence) {
    for my $file (grep { /^head/ } @files) {
      my $h = $text{$file};
      while ($h =~ /\b($call)\b/g) {
        my ($at, $name) = ($-[0], $1);
        next if $file eq 'head.c' && substr($h, 0, $at) =~ /^static\s+int\s+\z/m;     # its definition
        next if $file eq 'head.c' && grep { within($hf{$_}, $at) } @{$fence{$call}};
        push @errors, sprintf("%s:%d: %s reached outside %s", $file, line_of($h, $at), $name,
                              join(', ', @{$fence{$call}}));
      }
    }
  }
}

# A crash or reboot notifier unregistered only by the stepper driver's
# remove and the thermal driver's unregister op.
{
  my %allowed = ('cnc.c' => 'cnc_remove', 'thermal.c' => 'thermal_op_unregister_crash');
  for my $file (@files) {
    my $t = $text{$file};
    while ($t =~ /\b(unregister_die_notifier|unregister_reboot_notifier|atomic_notifier_chain_unregister\s*\(\s*&\s*panic_notifier_list)\b/g) {
      my ($at, $call) = ($-[0], $1);
      next if $allowed{$file} && within($funcs{$file}{$allowed{$file}}, $at);
      $call =~ s/\s*\(.*//s;
      push @errors, sprintf("%s:%d: %s outside the stepper driver's remove and the thermal driver's unregister op",
                            $file, line_of($t, $at), $call);
    }
  }
}

# The module's build files: no -D of a name the lint reads, no -include
# or -imacros.
for my $mk ("$dir/../Makefile", "$dir/../Kbuild", "$dir/Makefile", "$dir/Kbuild") {
  next unless -f $mk;
  open(my $fh, '<', $mk) or die "$mk: $!";
  local $/;
  my $t = <$fh>;
  close $fh;
  $t =~ s/\\\n/ /g;
  $t =~ s/(^|[^\\])#[^\n]*/$1/g;
  while ($t =~ /(?:^|[\s'"=])-D\s*['"]?([A-Za-z_]\w*)/g) {
    push @errors, "$mk: -D$1, a name this lint reads" if $guarded{$1};
  }
  while ($t =~ /(?:^|[\s'"=])-(include|imacros)\b/g) {
    push @errors, "$mk: -$1 brings in definitions this lint does not read";
  }
}

# The thermal driver's crash notifiers run after the stepper driver's: each
# priority set once in thermal.c, at most once in cnc.c.
sub priorities {
  my ($file, $nb) = @_;
  my @p;
  push @p, $1 while $text{$file} =~ /\bself->\Q$nb\E\s*\.\s*priority\s*=\s*([^;]*);/g;
  return @p;
}
for my $nb (qw(panic_notifier die_notifier)) {
  my @t = priorities('thermal.c', $nb);
  my @c = priorities('cnc.c', $nb);
  if (@t != 1 || $t[0] !~ /^\s*-?\d+\s*$/) {
    push @errors, sprintf("thermal.c: the %s's priority is set %d times (%s), not once to a number",
                          $nb, scalar @t, join(', ', @t));
    next;
  }
  if (@c > 1 || (@c && $c[0] !~ /^\s*-?\d+\s*$/)) {
    push @errors, "cnc.c: the ${nb}'s priority is set more than once, or not to a number";
    next;
  }
  my $c = @c ? $c[0] + 0 : 0;
  push @errors, "thermal.c: the ${nb}'s priority $t[0] is not below the stepper driver's $c"
    unless $t[0] + 0 < $c;
}

# The interlock's switch device is the one the property names, or none.
for my $file (qw(cnc.c cnc_interlock.c)) {
  my $t = $text{$file};
  while ($t =~ /\b(of_find_\w+|of_get_child_by_name|of_get_compatible_child|of_node_name_eq|of_device_is_compatible)\s*\(/g) {
    push @errors, sprintf("%s:%d: %s finds a node by its name or kind; the interlock takes the node %s names",
                          $file, line_of($t, $-[0]), $1, 'interlock-switches');
  }
}
{
  my $t = $text{'cnc_interlock.c'};
  while ($t =~ /\b(strcmp|strncmp|strcasecmp|strstr|dev_name|sysfs_streq)\s*\(/g) {
    push @errors, sprintf("cnc_interlock.c:%d: %s compares a name; the switch device is matched by its node",
                          line_of($t, $-[0]), $1);
  }
}

# The LED trigger sends a step only when its value changes, and a store's
# wake-up always sends; the PIC's LED writes keep one pending value per LED
# and allocate nothing, so no write is dropped.
{
  my $t = read_src('ledtrig_smooth.c');
  my $fn = functions($t, 'ledtrig_smooth.c');
  my %want = (
    timestep_locked => rx(q#if \( smooth_send_due \( &data->sent , smooth_correction \[ level \] \) \) \{
      led_set_brightness \( led_cdev , smooth_correction \[ level \] \) ; \}#),
    wake_locked => rx(q#smooth_sent_reset \( &data->sent \) ;
      timestep_locked \( led_cdev \) ; \}#),
    # A fresh trigger has sent nothing: its first step always sends.
    smooth_activate => rx(q#smooth_fade_rest \( &data->fade , level_from_raw_brightness \( led_cdev->brightness \) \) ;
      smooth_sent_reset \( &data->sent \) ;#),
  );
  for my $name (sort keys %want) {
    push @errors, "ledtrig_smooth.c: $name does not hold the text that carries its rule"
      unless $fn->{$name} && $fn->{$name}{body} =~ $want{$name};
  }
  my $sets = () = $t =~ /\bled_set_brightness\s*\(/g;
  my $steps = () = $t =~ /\btimestep_locked\s*\(\s*led_cdev\s*\)\s*;/g;
  push @errors, "ledtrig_smooth.c: led_set_brightness called $sets times, not once (the send rule's)" unless $sets == 1;
  push @errors, "ledtrig_smooth.c: timestep_locked called $steps times, not twice (the timer's step and the stores' wake-up)"
    unless $steps == 2;
  my $p = read_src('pic_leds.c');
  my $pf = functions($p, 'pic_leds.c');
  push @errors, 'pic_leds.c: an LED write allocates' if $p =~ /\b(?:kzalloc|kmalloc|kcalloc|kfree)\b/;
  push @errors, "pic_leds.c: pic_led_set does not store the latest value and queue the LED's one work item"
    unless $pf->{pic_led_set} && $pf->{pic_led_set}{body} =~ rx(q#atomic_set \( &w->value , brightness \) ;
      queue_work \( self->led_wq , &w->work \) ; \}#);
  push @errors, "pic_leds.c: pic_led_set_work does not write the latest value the set stored"
    unless $pf->{pic_led_set_work} && $pf->{pic_led_set_work}{body} =~ rx(q#^\{ struct pic_led_write \*w = container_of \( work , struct pic_led_write , work \) ;
      pic_write_one_register \( to_spi_device \( w->self->dev \) , w->reg , \( pic_value \) atomic_read \( &w->value \) \) ; \}$#);
  # The PIC's remove unregisters the LEDs before its make-safe; the queue's
  # drain after every classdev is gone is what leaves no LED write to land
  # after the make-safe.
  push @errors, "pic_leds.c: pic_unregister_leds does not drain and drop the LED queue after the four unregisters"
    unless $pf->{pic_unregister_leds} && $pf->{pic_unregister_leds}{body} =~ rx(q#UNREGISTER_LED_CLASSDEV \( self , button_led_3 \) ;
      if \( self->led_wq \) \{ destroy_workqueue \( self->led_wq \) ; self->led_wq = NULL ; \} \}#);
}

# The stepper fault injection is a debug build's alone: every name of it
# sits inside an #ifdef GF_FAULT_INJECT region, and the Makefile defines
# GF_FAULT_INJECT only for a build made with GF_FAULT_INJECT=1.
# A guarded span runs from an "#ifdef GF_FAULT_INJECT" line to the first
# #else, #elif or #endif at its own depth (an #else part is the build
# without the flag). The macro may appear in no other preprocessor line of
# any .c or .h file under src/, its subdirectories included: no #define or
# #undef of it, no #ifndef or #if on it (a name split by a backslash-newline
# is not seen; the CI module job's check of the default .ko holds that).
my @fi_sources;
find({ no_chdir => 1, wanted => sub { push @fi_sources, $_ if -f $_ && /\.[ch]\z/ } }, $dir);
for my $path (sort @fi_sources) {
  (my $file = $path) =~ s{^\Q$dir\E/+}{};
  my $t = read_src($file);
  my (@open, @ok);
  while ($t =~ /^[ \t]*#[ \t]*(if|ifdef|ifndef|elif|else|endif)\b([^\n]*)$/mg) {
    my ($kw, $rest, $start, $end) = ($1, $2, $-[0], $+[0]);
    my $guard = ($kw eq 'ifdef' && $rest =~ /^\s*GF_FAULT_INJECT\s*$/) ? 1 : 0;
    if ($kw eq 'if' || $kw eq 'ifdef' || $kw eq 'ifndef') {
      push @open, [$end, $guard];
    } elsif (@open) {
      my $top = $open[-1];
      if ($top->[1]) {
        push @ok, [$top->[0], $start];
        $top->[1] = 0;
      }
      pop @open if $kw eq 'endif';
    }
  }
  while ($t =~ /^[ \t]*#[ \t]*(\w+)[^\n]*\bGF_FAULT_INJECT\b[^\n]*$/mg) {
    my ($kw, $at, $line) = ($1, $-[0], $&);
    next if $kw eq 'ifdef' && $line =~ /^[ \t]*#[ \t]*ifdef[ \t]+GF_FAULT_INJECT[ \t]*$/;
    push @errors, sprintf("%s:%d: GF_FAULT_INJECT in a #%s line: only the Makefile defines it, only #ifdef reads it",
                          $file, line_of($t, $at), $kw);
  }
  while ($t =~ /\b(cnc_fault_inject|\w*inject_fault\w*)\b/g) {
    my ($at, $name) = ($-[0], $1);
    push @errors, sprintf("%s:%d: %s outside an #ifdef GF_FAULT_INJECT region", $file, line_of($t, $at), $name)
      unless in_regions($at, @ok);
  }
  # The injection takes an edge as the fault interrupt does (a masked line
  # refused), names it, then takes it. Held here as text: the function sits
  # in its #ifdef, where the whole-function table does not look.
  push @errors, "cnc.c: cnc_fault_inject is not the fault interrupt's rule with the line forced low, named, then taken"
    if $file eq 'cnc.c' && $t !~ rx(q#int cnc_fault_inject \( struct cnc \*self , unsigned long line \) \{
      if \( line >= NUM_STEPPER_FAULT_SIGNALS \) \{ return -EINVAL ; \}
      if \( !cnc_fault_edge_pends \( 0 , self->ignored_faults , line \) \) \{ return -EPERM ; \}
      dev_warn \( self->dev , , line \) ;
      cnc_assert_fault \( self , line \) ;
      return 0 ; \}#);
}
{
  open(my $fh, '<', "$dir/../Makefile") or die "$dir/../Makefile: $!";
  local $/;
  my $mk = <$fh>;
  close $fh;
  # Lines joined where make joins them and every # not escaped by a
  # backslash dropped to its line's end (a recipe line's too), the full
  # name may appear in exactly two places: the ifeq line and the -D line
  # under it. Any other literal mention (an assignment anywhere on a line,
  # an $(eval) or MAKEOVERRIDES naming it, an inner-make argument naming
  # it, a variable that holds it) is a third. A name built from pieces, or
  # one after a quoted # in a recipe, is not seen here; the CI module
  # job's check of the default .ko holds those.
  (my $code = $mk) =~ s/\\\n/ /g;
  $code =~ s/(?<!\\)#[^\n]*//g;
  my $guarded = () = $code =~ /^ifeq \(\$\(GF_FAULT_INJECT\),1\)[ \t]*\nccflags-y \+= -DGF_FAULT_INJECT[ \t]*\nendif\b/mg;
  my $names = () = $code =~ /GF_FAULT_INJECT/g;
  push @errors, "Makefile: GF_FAULT_INJECT is named $names times; only the ifeq (\$(GF_FAULT_INJECT),1) line and the -DGF_FAULT_INJECT line under it may name it"
    unless $guarded == 1 && $names == 2;
  # The lint reads this Makefile alone: no include directive starts a
  # line (one inside an $(eval) is not seen here).
  while ($code =~ /^[ \t]*-?s?include[ \t]/mg) {
    push @errors, sprintf("Makefile:%d: an include directive; the lint reads the Makefile alone", line_of($code, $-[0]));
  }
  push @errors, "Kbuild: the module has a Kbuild file, which this lint does not read" if -e "$dir/../Kbuild";
}

if (@errors) {
  print STDERR "teardown_lint: $_\n" for @errors;
  printf STDERR "teardown_lint: %d problem(s)\n", scalar @errors;
  exit 1;
}
printf "teardown_lint: %d shutdown hooks, %d functions whole, %d required texts, %d file texts, %d one-call stores, %d tables, the leases, the pins, the marks, the head's writes and the crash notifiers in order\n",
  scalar keys %hooks, scalar keys %hook_body, scalar @must, scalar @file_texts, scalar @define_texts,
  scalar keys %tables;
exit 0;
