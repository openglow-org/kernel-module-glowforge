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
#     defines a function twice; or a #define in a driver source, or a
#     lowercase one in a driver's private header, or a -D in the module's
#     Makefile or Kbuild, names a call the lint reads or any name a held
#     text holds; or those build files pass -include or -imacros;
#   - a driver in glowforge.c has no .shutdown, or names one that is not
#     its own (head_shutdown, pic_shutdown, cnc_shutdown, thermal_shutdown);
#   - a function the lint holds whole is not exactly its text, or sits in
#     an #if, #ifdef or #ifndef region (#else included): the shutdown
#     hooks; the stepper driver's reboot notifier, its stop with the mark,
#     and its panic and oops handlers with their safing; the thermal
#     driver's panic and oops handlers, its lock, unlock, stop-timer and pin
#     ops, its timer's edge and its TEC and heater writes; the head's safe
#     state, its shutdown, its dead man's switch handler, its safe-state
#     ops, its SMBus writes, its held writes with their refusal, the sysfs
#     writes that call them, and head/safe (a 1 only, failing when a step
#     did not hold); and the run start, refused once shut down before it
#     takes the run start's claim, which it gives back on every way out;
#   - a function the table names does not hold the text the table gives
#     it, or holds it other than as a statement of its own: after a ; { }
#     or a preprocessor line, in no block but plain ones (a block a
#     condition, a loop or an else opens is refused unless the row names
#     it), with no goto before it to a label after it (a probe's error
#     exits excepted), outside every #if region; and a probe's
#     registration before its return 0, with no return before it but a
#     negative errno or its driver's disabled guard. The rows: the reboot,
#     panic and oops notifiers registered, the reboot notifier
#     unregistered, the stop's pin set, the refusal of an enable with the
#     driver's own flag (the refusal's branch whole), the enable's and the
#     run start's commits with their shutdown pin set; the head made safe at probe and at remove; the thermal
#     driver's safe state and remove through thermal_safe.h, its notifiers
#     registered; the interlock's switch device from the device tree's
#     property; the PIC's zero, all zeros, as its bus's pre-close;
#   - an ops table names a member twice, or the thermal, head and PIC
#     tables do not name the ops the rules need;
#   - thermal.c calls a lease rule itself, writes the leases or a leased
#     level, takes the leases' address, names the TEC's or the heater's pin
#     anywhere but the places the rules allow, or gives a GPIO attribute
#     any pin but the pump's;
#   - a stepper driver source writes the shut-down mark anywhere but the
#     stop, takes its address, or writes the status that holds it whole or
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

my $dir = shift // '../src';
my @errors;

# Each driver's shutdown hook: driver struct name => hook.
my %hooks = (
  head       => 'head_shutdown',
  pic_driver => 'pic_shutdown',
  cnc        => 'cnc_shutdown',
  thermal    => 'thermal_shutdown',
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

# The functions held whole: "file:function" => [body after its opening
# brace, the rule it carries].
my %hook_body = (
  'cnc.c:cnc_shutdown' => [rx(q#struct cnc \*self = platform_get_drvdata \( pdev \) ;
    if \( !cnc_enabled \|\| !self \) \{ return ; \}
    cnc_stop_for_shutdown \( self \) ; \}#), "the stepper driver's shutdown hook takes the reboot stop"],
  'cnc.c:cnc_reboot_handler' => [rx(q#cnc_stop_for_shutdown \( container_of \( nb , struct cnc , reboot_notifier \) \) ;
    return NOTIFY_DONE ; \}#), 'the reboot notifier stops the engine at every halt, power-off and reboot'],
  'cnc.c:cnc_stop_for_shutdown' => [rx(q#enum cnc_state was ;
    spin_lock_bh \( &self->status_lock \) ;
    was = self->status.state ;
    self->status.shut_down = 1 ;
    _driver_stop \( self , cnc_reboot_stop_state \( was \) \) ;
    spin_unlock_bh \( &self->status_lock \) ;
    dev_info \( self->dev , , cnc_string_for_state \( was \) \) ; \}#),
    'the shut-down mark and the stop to the reboot stop\'s state, in one hold of the lock'],
  'cnc.c:cnc_run_with_options' => [rx(q#int ret ;
    unsigned int stop_gen = 0 ;
    spin_lock_bh \( &self->status_lock \) ;
    ret = cnc_shutdown_errno \( self->status.shut_down \) ;
    if \( !ret \) \{
      ret = cnc_start_claim \( &self->start , self->status.state , &stop_gen \) ;
      if \( ret && self->status.state != STATE_RUNNING \) \{
        if \( self->start.claimed \) \{ dev_err \( self->dev , \) ; \} else \{ dev_err \( self->dev , \) ; \}
      \}
    \}
    spin_unlock_bh \( &self->status_lock \) ;
    if \( ret \) \{ return ret ; \}
    ret = cnc_run_claimed \( self , opts , stop_gen \) ;
    spin_lock_bh \( &self->status_lock \) ;
    cnc_start_release \( &self->start \) ;
    spin_unlock_bh \( &self->status_lock \) ;
    return ret ; \}#),
    "a run start refused once shut down before it takes the run start's claim, the claim given back on every way out"],
  'cnc.c:cnc_atomic_safe' => [rx(q#epit_stop \( self->epit \) ;
    io_change_pins \( self->gpios , NUM_GPIO_PINS , cnc_shutdown_pin_changes \) ; \}#),
    'the engine stopped and the shutdown pin set at a panic or an oops'],
  'cnc.c:cnc_panic_handler' => [rx(q#cnc_atomic_safe \( container_of \( nb , struct cnc , panic_notifier \) \) ;
    return NOTIFY_DONE ; \}#), 'the stepper driver parked at every panic'],
  'cnc.c:cnc_die_handler' => [rx(q#if \( action == DIE_OOPS \) \{
    cnc_atomic_safe \( container_of \( nb , struct cnc , die_notifier \) \) ; \}
    return NOTIFY_DONE ; \}#), 'the stepper driver parked at an oops'],
  'thermal.c:thermal_shutdown' => [rx(q#struct thermal \*self = platform_get_drvdata \( pdev \) ;
    if \( !thermal_enabled \|\| !self \) \{ return ; \}
    dev_info \( &pdev->dev , , __func__ \) ;
    thermal_safe_shutdown \( &thermal_safe_ops , self , &self->leases \) ;
    dev_info \( &pdev->dev , , __func__ \) ; \}#), "the thermal driver's shutdown through thermal_safe.h"],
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
    dev_err \( self->dev , \) ; \}#), "the heat sources' pins low"],
  'thermal.c:heater_pwm_timer_cb' => [rx(q#struct thermal \*self = container_of \( timer , struct thermal , heater_pwm_timer \) ;
    int gpio = self->gpios \[ PIN_WATER_HEATER \] ;
    int level_now = gpio_get_value \( gpio \) ;
    int new_gpio_level ;
    long long next_ns ;
    s64 now_ns = ktime_get_ns \( \) ;
    if \( thermal_lease_edge \( &thermal_safe_ops , self , &self->leases , now_ns , level_now ,
      &new_gpio_level , &next_ns \) \) \{
      schedule_work \( &self->heater_lapse_work \) ; \}
    gpio_set_value \( gpio , new_gpio_level \) ;
    hrtimer_forward_now \( timer , ns_to_ktime \( next_ns \) \) ;
    return HRTIMER_RESTART ; \}#), "the timer's edge drives the heater as its lease says, on the clock"],
  'thermal.c:tec_on_store' => [rx(q#struct thermal \*self = dev_get_drvdata \( dev \) ;
    int ret ;
    if \( count < 1 \|\| \( \*buf != '0' && \*buf != '1' \) \) \{ return -EINVAL ; \}
    ret = thermal_tec_store \( &thermal_safe_ops , self , &self->leases , \*buf == '1' , ktime_get_ns \( \) ,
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
    if \( sscanf \( buf , , &new_value \) != 1 \) return -EINVAL ;
    if \( new_value > 0x03ff \) return -EINVAL ;
    ret = head_write_word_held \( client , reg , new_value \) ;
    return \( ret >= 0 \) \? count : ret ; \}#), "the head's word attributes write through the refusal"],
);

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
  ['cnc.c', '_driver_stop', rx(q#if \( cnc_stop_takes_shutdown_pins \( next_state , self->status.shut_down \) \) \{
     io_change_pins \( self->gpios , NUM_GPIO_PINS , cnc_shutdown_pin_changes \) ;#), "the stop's pin set"],
  ['cnc.c', 'cnc_enable', rx(q#ret = cnc_shutdown_errno \( self->status.shut_down \) ;
     if \( ret \) \{ \} else switch \( self->status.state \) \{#), 'an enable refused once shut down'],
  ['cnc.c', 'cnc_enable', rx(q#ret = cnc_enable_commit_errno \( [^;]* , self->status.shut_down \) ;
     if \( ret == -ESHUTDOWN \) \{
     io_change_pins \( self->gpios , NUM_GPIO_PINS , cnc_shutdown_pin_changes \) ;#), "the enable's commit and its shutdown pin set"],
  ['cnc.c', 'cnc_run_claimed', rx(q#ret = cnc_run_commit_errno \( [^;]* , self->status.shut_down \) ;
     if \( ret == -ESHUTDOWN \) \{
     io_change_pins \( self->gpios , NUM_GPIO_PINS , cnc_shutdown_pin_changes \) ;#), "the run start's commit and its shutdown pin set"],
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
);
my %guarded = map { $_ => 1 } @guarded_names, keys %held_ids;
delete $guarded{DEFINE_GPIO_ATTR};     # its one definition, checked below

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
               head.c head_api.c pic.c thermal.c);
my @private = qw(cnc_private.h head_private.h pic_private.h thermal_private.h);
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
for my $file (@private) {
  my $t = read_src($file);
  while ($t =~ /^[ \t]*#[ \t]*define[ \t]+([a-z_]\w*)/mg) {
    my $name = $1;
    push @errors, sprintf("%s:%d: #define of %s, a name this lint reads", $file, line_of($t, $-[0]), $name)
      if $guarded{$name};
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
  push @errors, sprintf("%s:%d: %s sits inside an #if region (%s)", $file, line_of($text{$file}, $f->{def}), $func, $rule)
    if in_regions($f->{def}, @{$regions{$file}}) || in_regions($f->{start}, @{$regions{$file}});
}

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
  for my $file (grep { /^cnc/ } @files) {
    my $t = $text{$file};
    while ($t =~ /\bshut_down\s*(?:[-+*\/|&^]?=(?!=)|\+\+|--)/g) {
      my $at = $-[0];
      next if $file eq 'cnc.c' && within($stop, $at);
      push @errors, sprintf("%s:%d: the shut-down mark written outside cnc_stop_for_shutdown", $file, line_of($t, $at));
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

if (@errors) {
  print STDERR "teardown_lint: $_\n" for @errors;
  printf STDERR "teardown_lint: %d problem(s)\n", scalar @errors;
  exit 1;
}
printf "teardown_lint: %d shutdown hooks, %d functions whole, %d required texts, %d tables, the leases, the pins, the marks, the head's writes and the crash notifiers in order\n",
  scalar keys %hooks, scalar keys %hook_body, scalar @must, scalar keys %tables;
exit 0;
