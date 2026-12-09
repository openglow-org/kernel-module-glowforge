/* SPDX-License-Identifier: GPL-2.0-or-later */
/**
 * cnc_private.h
 *
 * Private header for the stepper driver.
 *
 * Copyright (C) 2015-2021 Glowforge, Inc. <opensource@glowforge.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program; if not, write to the Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
 */

#ifndef KERNEL_SRC_CNC_PRIVATE_H_
#define KERNEL_SRC_CNC_PRIVATE_H_

#include "cnc.h"
#include "cnc_backtrack.h"
#include "cnc_feed.h"
#include "cnc_interlock.h"
#include "cnc_life.h"
#include "cnc_pins.h"
#include "sound_gate.h"
#include "uapi/glowforge.h"

#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/kfifo.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/regulator/consumer.h>
#include <linux/rwsem.h>
#include <linux/spinlock.h>
#include <linux/platform_device.h>
#include <linux/platform_data/dma-imx-sdma.h>
#include <linux/platform_data/epit-imx.h>

struct cnc;

/**
 * Runs the SDMA script and begins processing queued pulse data.
 *
 * @return 0 on success
 *         -ENODATA if there is no pulse data enqueued,
 *         -EIO if the engine's state is unknown (a channel-0 transfer
 *         failed since the last data clear that landed; cnc_engine_note)
 *         or its play position is unreadable,
 *         -EPERM if the driver is in neither the IDLE nor the DISABLED
 *         state (from DISABLED the start powers the steppers on), if
 *         another run start holds the claim (cnc_start_claim, nothing
 *         about the run changes), if a stop request lands while the start
 *         runs, or if a stepper fault is latched or pending, or a fault
 *         line that is not ignored reads asserted, at the commit
 *         (cnc_start_faulted),
 *         -ETIMEDOUT if a channel-0 transfer times out at the script
 *         check or reload, or at a context load (the SDMA driver's
 *         error, returned as is).
 *
 * Every run started this way resets the laser PWM to zero duty in the
 * register itself, before the run commits.
 *
 * @note No operation is performed if the driver is already running.
 */
int cnc_run(struct cnc *self);

/**
 * Every channel-0 transfer's answer @ret passes through here, with what the
 * transfer does to the ring (@kind, cnc_backtrack.h). A transfer that timed
 * out (-ETIMEDOUT) or found channel 0 still busy with one that did (-EIO),
 * and a transfer that changes the ring's state and fails any other way,
 * leave the engine's state unknown: a running engine is halted at once (the
 * halt takes no channel-0 transfer), and every run start is refused with
 * -EIO until a data clear lands. The rule is cnc_engine_after
 * (cnc_backtrack.h). Process context only; takes status_lock.
 *
 * @return @ret
 */
int cnc_engine_note(struct cnc *self, int ret, enum cnc_xfer kind);

/**
 * Begins a controlled deceleration. At the end of the deceleration period,
 * the SDMA script is stopped and the idle state is entered. In every state
 * it moves the stop generation, so a run start in flight is refused.
 *
 * @return 0 on success
 *         -EPERM if the driver is in the fault state.
 */
int cnc_stop(struct cnc *self);

/**
 * Immediately stops the SDMA script and returns to the idle state.
 * This will likely cause the motors to miss steps if they are running at
 * high speeds. In every state it moves the stop generation, so a run start
 * in flight is refused.
 *
 * @return 0 on success
 *         -EPERM if the driver is in the fault state.
 */
int cnc_halt(struct cnc *self);

/**
 * Performs a controlled acceleration, running backward through `num_steps`
 * bytes of pulse data, then performs a controlled deceleration.
 *
 * @param num_steps Number of steps to run before decelerating
 * @return          0 on success
 *                  -EPERM if the driver is in neither the IDLE nor the
 *                  DISABLED state (from DISABLED the start powers the
 *                  steppers on), on the refusals of cnc_run (another
 *                  start, a stop, a fault), or if num_steps exceeds what the ring
 *                  still holds played and genuine (max_backtrack): a
 *                  request is refused rather than quietly shortened. A
 *                  play position that is unreadable at that bound reads
 *                  as no history, so the request is refused with -EPERM
 *                  too
 *                  -EINVAL if num_steps == 0
 *                  -ENODATA if the ring holds nothing unplayed
 *                  -EIO if the engine's state is unknown
 *                  (cnc_engine_note) or the run gate cannot read its
 *                  play position
 *                  -ETIMEDOUT if a channel-0 transfer times out at the
 *                  script check or reload, or at a context load (the
 *                  SDMA driver's error, returned as is)
 */
int cnc_backtrack(struct cnc *self, uint32_t num_steps);

/**
 * Performs a controlled acceleration with the laser disabled,
 * re-enabling the laser after `laser_delay_steps` bytes of pulse data have been
 * processed, and continues processing pulse data normally.
 *
 * @param laser_delay_steps Number of steps to run before re-enabling laser
 * @return                  0 on success
 *                          -EPERM if the driver is in neither the IDLE
 *                          nor the DISABLED state (from DISABLED the
 *                          start powers the steppers on), or on the
 *                          refusals of cnc_run (another start, a stop, a
 *                          fault)
 *                          -ENODATA if there is no pulse data enqueued
 *                          -EIO if the engine's state is unknown
 *                          (cnc_engine_note) or its play position is
 *                          unreadable
 *                          -ETIMEDOUT if a channel-0 transfer times out
 *                          at the script check or reload, or at a context
 *                          load (the SDMA driver's error, returned as is)
 *
 * @note If num_steps is 0, a controlled acceleration is performed, but the
 *       laser is never re-enabled.
 */
int cnc_resume(struct cnc *self, uint32_t laser_delay_steps);

/**
 * Transitions to the disabled state from idle, running and an underrun,
 * and powers off the steppers; in disabled and in a fault it changes
 * nothing. In every state it moves the stop generation, so a run start in
 * flight is refused.
 *
 * @return always 0
 */
int cnc_disable(struct cnc *self);

/**
 * Transitions the driver from the fault or disabled state to the idle state.
 *
 * @return 0 on success
 *         -EPERM if the driver is not in the idle, disabled, or fault state
 */
int cnc_enable(struct cnc *self);

/**
 * Pulses the Z-axis stepper once.
 *
 * @param direction Desired state of the direction line
 * @return          0 on success
 *                  -EPERM if the driver is not in the idle or disabled state
 */
int cnc_single_z_step(struct cnc *self, bool direction);

/**
 * The controller's lock (value != 0) or unlock (value == 0) of the laser
 * latch (cnc/laser_latch). The latch reset line is high, and a button
 * press cannot enable the laser, while any holder holds
 * (latch_holders.h); it goes low, and a press can enable the laser, only
 * at this unlock with no other holder holding.
 *
 * @return 0 on success
 *         -EBUSY for an unlock while the cooling engine holds (nothing
 *         changes)
 */
int cnc_set_laser_latch(struct cnc *self, int value);

/**
 * The cooling engine's lock (value != 0) or release (value == 0) of the
 * laser latch (cnc/laser_latch_cooling). Its lock takes the controller's
 * hold with it; its release never moves the line.
 *
 * @return 0
 */
int cnc_set_laser_latch_cooling(struct cnc *self, int value);

/**
 * The final close of the pulse device: every holder holds again, and the
 * line is driven locked.
 */
void cnc_laser_latch_close(struct cnc *self);

/**
 * Clears all pulse data.
 *
 * @return 0 on success
 *         -EPERM if the driver is running
 */
int cnc_clear_pulse_data(struct cnc *self, enum cnc_lseek_options opts);

/**
 * Returns the current state.
 */
enum cnc_state cnc_state(struct cnc *self);

/**
 * Returns a string representation of the current state.
 */
const char *cnc_state_string(struct cnc *self);

/**
 * Returns a string representation of the given state.
 */
const char *cnc_string_for_state(enum cnc_state st);

/**
 * Returns a bitmask indicating drivers that have faulted since the last time
 * the fault condition was cleared by userspace.
 */
u32 cnc_triggered_faults(struct cnc *self);

/**
 * Retrieves the current position of the stepper driver and stores it in the
 * provided pos struct.
 */
int cnc_get_position(struct cnc *self, struct cnc_position *pos);

/**
 * Returns the step frequency in Hz.
 */
u32 cnc_get_step_frequency(struct cnc *self);

/**
 * Sets the step frequency in Hz.
 *
 * @param freq  Frequency in Hz
 * @return      0 on success
 *              -ERANGE if freq is not within the valid range
 *              -EBUSY while the driver is running or a run start holds
 *              the claim (cnc_start_rates_errno)
 */
int cnc_set_step_frequency(struct cnc *self, u32 freq);

/**
 * Returns the controlled acceleration/deceleration rate in Hz/s.
 */
u32 cnc_get_ramp_rate_hz_per_s(struct cnc *self);

/**
 * Sets the controlled acceleration/deceleration rate in Hz/s.
 *
 * @param hz_per_s  Ramp rate in Hz/s
 * @return          0 on success
 *                  -ERANGE if hz_per_s is not within the valid range
 *                  -EBUSY while the driver is running or a run start
 *                  holds the claim (cnc_start_rates_errno)
 */
int cnc_set_ramp_rate_hz_per_s(struct cnc *self, u32 hz_per_s);

/**
 * Laser-safety-chain readbacks (monitoring only).
 * LASER_ON is active low and LASER_PGOOD (the supply's power-good) is active
 * high; their getters return the logical (asserted) state. The *_sampled
 * getters return the per-window asserted-sample count; cnc_get_interlock_circuit
 * returns a raw bitmask of the safety GPIOs.
 */
int cnc_get_laser_enable(struct cnc *self);
int cnc_get_laser_on(struct cnc *self);
int cnc_get_laser_pgood(struct cnc *self);
int cnc_get_button_latch(struct cnc *self);
int cnc_get_charge_pump_alive(struct cnc *self);
int cnc_get_interlock_latch_reset(struct cnc *self);
int cnc_get_laser_on_sampled(struct cnc *self);
int cnc_get_laser_pgood_sampled(struct cnc *self);
unsigned int cnc_get_stop_requests(struct cnc *self);
u32 cnc_get_ramp_age_ms(struct cnc *self);
int cnc_get_interlock_circuit(struct cnc *self);

/**
 * Sets the microstepping mode for a given axis.
 */
int cnc_set_microstep_mode(struct cnc *self, enum cnc_axis axis, enum cnc_microstep_mode mode);

/**
 * Gets the microstepping mode for a given axis.
 * This value is determined directly from the state of the GPIOs.
 */
enum cnc_microstep_mode cnc_get_microstep_mode(struct cnc *self, enum cnc_axis axis);

/**
 * Sets the decay mode for a given axis.
 */
int cnc_set_decay_mode(struct cnc *self, enum cnc_axis axis, enum cnc_decay_mode mode);

/**
 * Sets the decay mode for a given axis.
 * This value is determined directly from the state of the GPIOs.
 */
enum cnc_decay_mode cnc_get_decay_mode(struct cnc *self, enum cnc_axis axis);

/**
 * Sets the motor lock mask, allowing motion on specific axes to be suppressed.
 * motor_lock_bits should be the bitwise OR of motor_lock_options enums.
 * (see uapi/glowforge.h). Set to 0 to unlock all motors. (default)
 */
int cnc_set_motor_lock(struct cnc *self, u32 motor_lock_bits);

/**
 * Returns the current motor lock mask.
 */
u32 cnc_get_motor_lock(struct cnc *self);

/**
 * Takes a reference to the driver data for an open file of the pulse
 * device: 0, or -ENODEV once remove has marked the data gone. Gives one
 * back (cnc_put); the last frees the data. Both under life_lock.
 */
int cnc_get_for_open(struct cnc *self);
void cnc_put(struct cnc *self);

#ifdef GF_FAULT_INJECT
/** Debug builds only: a stepper fault line's edge, injected (cnc.c). */
int cnc_fault_inject(struct cnc *self, unsigned long line);
#endif

/**
 * For debugging: dumps a human-readable printout of the SDMA context to
 * the supplied buffer, which must be at least PAGE_SIZE in length.
 *
 * @param buf   pointer to buffer to fill
 * @return      number of bytes written to buffer, or error code
 */
ssize_t cnc_print_sdma_context(struct cnc *self, char *buf);

/**
 * Allocates contiguous memory for the pulse data buffer.
 *
 * @return      0 on success, nonzero on error
 */
int cnc_buffer_init(struct cnc *self);

/**
 * Deallocates the pulse data buffer.
 */
void cnc_buffer_destroy(struct cnc *self);

/**
 * Enqueues a chunk of pulse data from userspace in the buffer.
 *
 * @param data  Pointer to userspace data buffer
 * @param count Number of bytes to enqueue
 * @return      On success, number of bytes enqueued; otherwise, < 0
 */
ssize_t cnc_buffer_add_user_data(struct cnc *self, const uint8_t __user *data,
  size_t count);

/**
 * Returns a bitmask indicating the size of the pulse data buffer.
 * Since the length of the pulse data buffer is a power of two, the returned
 * value is the buffer length minus 1.
 */
uint32_t cnc_buffer_fifo_bitmask(struct cnc *self);

/**
 * Returns the physical address of the start of the pulse data buffer.
 */
uint32_t cnc_buffer_fifo_start_phys(struct cnc *self);

/**
 * The run-start gate: 0 if the pulse data buffer holds unplayed data,
 * -ENODATA if it is empty, -EIO if the engine's state is unknown
 * (cnc_engine_note) or its play position is unreadable.
 * Any nonzero answer refuses a run.
 * May sleep; not safe to call from atomic context.
 */
int cnc_buffer_run_gate(struct cnc *self);

/**
 * Whether the engine's state is unknown (cnc_engine_note). Takes
 * status_lock.
 */
bool cnc_engine_unknown(struct cnc *self);

/**
 * The number of bytes a write may add to the pulse data buffer now, in
 * *@space: 0, or the head sync's error and nothing in *@space. Takes
 * pulsebuf_lock. May sleep; not safe to call from atomic context.
 */
int cnc_buffer_get_free_space(struct cnc *self, size_t *space);

/**
 * Returns the total number of bytes enqueued in the pulse data buffer since
 * the last clear. Does not sleep.
 */
uint32_t cnc_buffer_total_bytes(struct cnc *self);

/**
 * Returns the maximum number of valid, contiguous data bytes that can be
 * backtracked over: played, genuine and still resident, less the tail the
 * controlled deceleration plays out (cnc_backtrack.h). Fetches the play
 * position first, so it may sleep; call it under pulsebuf_lock, where a
 * writer cannot shrink the answer between the check and the run.
 */
uint32_t cnc_buffer_max_backtrack_length(struct cnc *self);

/**
 * Returns the buffer index a backward run must dead-stop at: the oldest byte
 * behind the write index that is still genuine job data.
 */
uint32_t cnc_buffer_backtrack_dead_stop(struct cnc *self);

/**
 * Clears the given pulse data buffer attributes.
 * flags should be a bitwise-OR of one or more cnc_buffer_clear_flags.
 *
 * If CNC_BUFFER_CLEAR_DATA is set, all enqueued pulse data is dropped,
 * and the total byte count is reset to zero.
 *
 * If CNC_BUFFER_CLEAR_POSITION is set, only the X, Y, and Z step counters are
 * reset. The enqueued data is not touched.
 *
 * A data clear that lands makes an unknown engine state known again
 * (cnc_engine_note).
 *
 * @param flags Flags indicating which attribute to clear
 *              (enum cnc_buffer_clear_flag, cnc_backtrack.h)
 * @return      0 on success, nonzero on error
 */
int cnc_buffer_clear(struct cnc *self, unsigned int flags);

struct cnc_status {
  enum cnc_state state:8;
  unsigned int triggered_faults:8;
  unsigned int decelerating:1; /* 1 if currently decelerating */
  unsigned int accelerating:1; /* 1 if currently accelerating */
  unsigned int decel_on_interrupt:1; /* if 1, start decel on SDMA waypoint interrupt */
  unsigned int waypoint_armed:1; /* if 1, a waypoint interrupt (scratch7) is outstanding */
  unsigned int running_backward:1; /* if 1, the current run consumes the ring backward */
  unsigned int streaming:1; /* if 1, a feeder declared live streaming: end-of-data is an underrun */
  unsigned int engine_unknown:1; /* if 1, a failed channel-0 transfer left the engine's state unknown (cnc_engine_note) */
  unsigned int shut_down:1; /* if 1, the reboot stop has run, or the kernel went on after an oops: enables and runs are refused (cnc_shutdown_errno) */
  unsigned int reserved:8;
} __attribute__((packed));


/**
 * Private data members.
 *
 * The locking is written for the uniprocessor i.MX6 Solo. Before a build
 * for more than one core, review: the SDMA, ramp and charge-pump
 * callbacks read and write status without status_lock; the fault
 * interrupt reads ignored_faults in hard IRQ context; the laser sampler's
 * counts are written and read without a lock; decay_mode[] is read without
 * the lock its writer holds; the thermal driver drives the heater's pin
 * after it releases heater_lock.
 */
struct cnc {
  /** Device that owns this data */
  struct device *dev;
  /** /dev/glowforge; device for receiving pulse data from userspace. */
  struct miscdevice pulsedev;
  /** The data's references and its gone mark (cnc_life.h): the counts
   *  under life_lock; the mark set under fops_lock held for writing, which
   *  every file operation holds for reading while it runs. The data is
   *  freed at the last reference, never by devres. */
  struct cnc_life life;
  spinlock_t life_lock;
  struct rw_semaphore fops_lock;
  /** Nonzero (bit 0) while /dev/glowforge is open. Not a mutex: the
   *  final close routinely runs in a task that did not open() (the
   *  broker hands the fd to inheriting children), and a mutex must be
   *  released by its owner. */
  unsigned long pulsedev_in_use;
  /** Hardware timer. */
  struct epit *epit;
  /** Pointer to the contiguous array of pulse data. */
  uint8_t *pulsebuf_virt;
  /** Physical address of the contiguous array of pulse data. */
  dma_addr_t pulsebuf_phys;
  /** Size in bytes of the contiguous array of pulse data. */
  uint32_t pulsebuf_size;
  /** Total bytes of pulse data enqueued since last clear. 64-bit: a live
   *  streaming feeder outgrows 4 GiB within a long soak. */
  uint64_t pulsebuf_total_bytes;
  /** Serializes the ring mutators (user writes, clears, and the run-start
   *  scratch-register publish): one-open exclusivity does not bound the
   *  number of WRITERS when the brokered fd is inherited. Same-task
   *  lock/unlock only. */
  struct mutex pulsebuf_lock;
  /** FIFO data structure (uses contiguous array as backing buffer) */
  struct kfifo pulsebuf_fifo;
  /** Step frequency (in Hz) for the current job. */
  u32 step_freq;
  /**
   * If true, halt the driver if /dev/glowforge is closed while in the
   * running state.
   */
  bool deadman_switch_active;
  /** SDMA script load address. (offset in bytes) */
  u32 sdma_script_origin;
  /** The GPIO data register the script writes (cnc_sdma_bank, at probe). */
  u32 sdma_gpio_bank;
  /** SDMA channel number. */
  u32 sdma_ch_num;
  /** Pointer to the SDMA engine. */
  struct sdma_engine *sdma;
  /** Pointer to the SDMA channel used by the driver. */
  struct sdma_channel *sdmac;
  /**
   * The end-of-data mailbox: one coherent word the script sets before it
   * raises its end-of-data interrupt, and run start clears. The waypoint
   * and end-of-data interrupts share one line, and the callback may not
   * sleep, so it cannot fetch the channel context; this word is how it
   * tells the two apart. The script holds the physical address in a
   * reserved context word.
   */
  u32 *sdma_mailbox;
  dma_addr_t sdma_mailbox_phys;
  /** The current state of the driver. */
  volatile struct cnc_status status;
  /** Number of streaming underruns since module load (see status.streaming). */
  uint32_t underrun_count;
  /**
   * Spinlock used to protect the state variable, which is shared between main
   * code (in kernel context) and the sdma channel and hrtimer callbacks (in
   * tasklet context). Must use spin_lock_bh()/spin_unlock_bh().
   */
  spinlock_t status_lock;
  /** GPIO pins. */
  int gpios[NUM_GPIO_PINS];
  /**
   * Commanded decay mode per axis. Mixed decay is the pin's high-impedance
   * state, so the mode is not recoverable from the pin value; cnc_set_decay_mode
   * is the only writer and probe seeds this from how the pins are requested.
   */
  enum cnc_decay_mode decay_mode[NUM_AXES];
  /** Laser power PWM channel. */
  struct pwm_channel laser_pwm;
  /** 40V power supply. */
  struct regulator *supply_40v;
  /**
   * A 1 bit in this field indicates that the associated fault should be
   * suppressed.
   */
  volatile u32 ignored_faults;
  /** Tasklet scheduled by fault interrupt handlers. */
  struct tasklet_struct fault_tasklet;
  /** The fault IRQ numbers, so a failed probe can free them before the
   *  GPIOs they belong to are released. */
  int fault_irqs[4];     /* NUM_STEPPER_FAULT_SIGNALS is 3; the dev_id carries two bits */
  /** The run start's claim and the stop generation every stop request
   *  moves (cnc_backtrack.h), under status_lock: one start at a time, and
   *  a start a stop landed on is refused at its commit. */
  struct cnc_start start;
  /** The gate between a run and the speaker's sound (sound_gate.h), under
   *  status_lock: a run's commit silences a playing sound. */
  struct sound_gate sound;
  /**
   * Atomic bitfield indicating faults that have not been handled.
   * If a fault needs to be asserted (esp. in hardirq context), use set_bit()
   * to set the appropriate bit in this field, and then schedule fault_tasklet.
   */
  volatile unsigned long pending_faults;
  /** Step frequency (in Hz) used during controlled accel/deceleration. */
  u32 ramp_step_freq;
  /**
   * Amount (in Hz) to reduce the step frequency at each step of controlled
   * acceleration/deceleration.
   */
  u32 ramp_step_freq_delta;
  /** Timer that drives acceleration/deceleration updates. */
  struct hrtimer ramp_timer;
  /** When the last ramp ended, and whether one has (cnc/ramp_age_ms).
   *  Written with status_lock held or in the ramp timer's softirq. */
  ktime_t ramp_end;
  bool ramp_ended;
  /** Toggles the charge pump input during a cut to keep the laser on. */
  struct hrtimer charge_pump_timer;
  /** The liveness token (cnc_feed.h) and the thread that stamps it. */
  struct cnc_liveness liveness;
  struct task_struct *liveness_task;
  /** Free-running timer that samples the LASER_ON / LASER_PGOOD inputs. */
  struct hrtimer laser_sample_timer;
  /** Drives INTERLOCK_LATCH_RESET from the remote-interlock switch state. */
  struct cnc_interlock interlock;
  /** The laser latch's holders (LATCH_HOLDER_* bits, latch_holders.h),
   *  under status_lock. */
  unsigned int latch_holders;
  /** Working counts for the in-progress sampling window: LASER_ON samples
   *  that read low (emitting), LASER_PGOOD samples that read high (good). */
  u32 laser_on_low_count;
  u32 laser_pgood_high_count;
  u32 laser_sample_count;
  /** Latched counts from the last window (laser_*_sampled attrs). */
  u32 laser_on_sampled;
  u32 laser_pgood_sampled;
  /** Stops the engine and parks the outputs at a panic: SDMA and EPIT run
   *  without the ARM core, so without it a panic mid-cut plays out the rest
   *  of the ring. */
  struct notifier_block panic_notifier;
  /** The same safing at an oops, after the oops header and before the rest */
  struct notifier_block die_notifier;
  /** Stops the engine at a halt, power-off or reboot, before any device's
   *  shutdown hook runs (cnc_reboot_handler). */
  struct notifier_block reboot_notifier;
};


/* defined in cnc_api.c */
extern const struct attribute_group cnc_attr_group;
extern const struct file_operations pulsedev_fops;

#endif
