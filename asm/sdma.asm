# arguments:
#   r4 - FIFO index bitmask
#   r5 - PWMSAR address
#   r6 - FIFO start physical address
#   r7 - channel context address
#   PDA - EPIT1_SR address
#   MDA - GPIO port address
#   MS - 0x00000000 (source and destination address frozen; start in read mode)
#   PS - 0x000c0400 (destination address frozen; 32-bit write size; start in write mode)
#   CA (r7, 18) - GPIO lock bitmask (see below)
#   (r7, 20) - laser inhibit bitmask (see below). A reserved context word on
#              the i.MX6 SDMA (no functional unit behind it): plain storage.
#   (r7, 21) - physical address of the end-of-data mailbox (see alldone).
#              Also a reserved context word.
#   scratch[5] (r7, 29) - FIFO "in" index (tail); for a backward run, the
#                         dead stop: the oldest byte it may play, which it
#                         plays before it stops
#   scratch[6] (r7, 30) - direction; 0x00000001=forward, 0xFFFFFFFF=backward.
#                         Also zeroed at end-of-data and reused as an
#                         "end-of-data interrupt already sent" sentinel (see
#                         alldone). While zero the script is PARKED: it forces
#                         the laser/step lines low each tick, ignores newly
#                         appended data, and periodically re-raises the
#                         end-of-data interrupt. The host must write a fresh
#                         non-zero direction before restarting a run.
#   scratch[7] (r7, 31) - waypoint interrupt counter (see below)

# register usage:
#   r0 - temporary
#   r1 - internal flags (see below)
#   r2 - current pulse data byte/temporary; while parked at end-of-data,
#        repurposed as the idle re-notify counter (see alldone)
#   r3 - GPIO pin values to be written
#   scratch[0] (r7, 24) - X position in steps (signed)
#   scratch[1] (r7, 25) - Y position in steps (signed)
#   scratch[2] (r7, 26) - Z position in steps (signed)
#   scratch[3] (r7, 27) - number of bytes processed
#   scratch[4] (r7, 28) - FIFO "out" index (head)
#
# r0-r7 only need to be set once, when the script is loaded.
# scratch0-scratch4 hold the script's current state
# scratch5 must be updated when more data is enqueued
#
# If scratch7 > 0, it is decremented once per byte (regardless of whether data
# is being processed forward or backward.)
# When the value reaches 0, the laser inhibit bitmask is cleared and a host
# interrupt is sent, but data continues to be processed. Can be used to signal
# the host at an arbitrary point in the cut.
# (similar to a scanline interrupt on old game consoles)
#
# If scratch7 is 0, a host interrupt is only generated when the entire FIFO
# has been consumed.
#
# Both interrupts share one line. The host tells them apart by the
# end-of-data mailbox: this script writes 1 to the mailbox word before it
# raises the end-of-data interrupt, and never touches it for a waypoint; the
# host clears the word before every run.
#
# GPIO lock bitmask:
#   The inverse of this 32-bit field is ANDed with the value to be written to
#   the GPIO port before each step. To lock certain motors, set the bits
#   corresponding to their STEP pins.
#   bit 20 set - Y1_STEP always low (Y1 motor locked)
#   bit 21 set - Z_STEP always low (Z motor locked)
#   bit 22 set - X_STEP always low (X motor locked)
#   bit 29 set - Y2_STEP always low (Y2 motor locked)
#   Setting bits other than these is undefined behavior.
#
# Laser inhibit bitmask:
#   ANDed out of the GPIO word the same way, and cleared by this script when
#   the waypoint counter reaches zero. The host sets it to the laser pins
#   (bits 30 and 31) at the start of a resume, whose lead must play with the
#   laser off, so the laser line is held low by the script's own writes up to
#   the waypoint byte and follows the pulse data from the next byte on. The
#   host never has to touch the GPIO data register while the script runs.
#   Setting bits other than 30 and 31 is undefined behavior.
#
# r1 flags:
#   bit 0 - always set, can be tested for unconditional jumps
#   bit 1 - set if last byte processed was a power level
#           (prevents processing multiple power levels in a row). Cleared
#           at every timer tick, so it holds within one tick and never
#           carries into the next one, or across a stop into the next run.
#   bit 2 - set if another byte should be processed immediately
#           (instead of waiting for the next timer interrupt)
#
# The GPIO word in r3 carries the laser bits (30 and 31) from one byte to
# the next. They are recomputed from the byte being played, and masked by
# the laser inhibit, before the byte's first GPIO write: every word written
# while a byte plays carries that byte's own laser state. A stop leaves r3
# as its last byte set it, and the next run's first byte writes its own
# laser state, never the stopped run's.
#
# Layout: branches are 8-bit displacements, so the main loop keeps only the
# per-byte path; the backward read, the waypoint action, the power-level path
# and the first end-of-data tick live past the loop, reached by short forward
# branches.

start:
  ldi r1, 1     # constant

  # initialize the GPIO output value
  ldi r3, 0

  # Do nothing the first time around.
  # Clear the timer interrupt and wait for another timer tick.
  # This ensures we perform exactly one iteration when the script starts.
  # (The very first time the script is loaded, execution starts when the channel
  # priority is set. If there is also a pending timer event, we could wind up
  # doing two ticks worth of work in one.)
  stf r1, 0xc8      # (PD) clear EPIT interrupt flag
  done 4


# Main loop iteration; executed every EPIT interrupt
fifo_consume_byte:
  stf r1, 0xc8      # (PD) clear EPIT interrupt flag
  bclri r1, 1       # a new tick: no power level applied in it yet

fifo_consume_byte_no_iflag_clear:
  # Parked guard: scratch6 == 0 means end-of-data has been signaled and the
  # host has not restarted us. Data appended by the host in this window must
  # NOT be consumed: the increment is 0, so the head would never advance and
  # the same byte (laser bit included) would re-execute on every timer tick.
  # Stay parked (alldone also re-forces the safe GPIO state) until the host
  # writes a fresh non-zero direction into scratch6 and restarts the run.
  ld r0, (r7, 30)
  cmpeqi r0, 0
  bt alldone

  # protect against null pointer deref; exit if buffer address is 0
  cmpeqi r6, 0
  bt alldone

  # if head == tail, FIFO is empty
  ld r0, (r7, 28)   # get head index
  and r0, r4        # apply bitmask
  ld r2, (r7, 29)   # get tail index
  and r2, r4        # apply bitmask
  cmpeq r0, r2
  bt alldone

  # Running backward, the byte to play is the one behind the head
  # (back_read, past the loop).
  ld r2, (r7, 30)   # get the increment
  btsti r2, 31      # check if negative
  bt back_read

  # read byte of pulse data from offset in r0
read_byte:
  add r0, r6
  stf r0, 0x10  # (MSA|FR) set source address, no autoincrement
  ldf r2, 0x09  # (MD|SZ8) read byte from source address

  # if high bit is set, it's a power level
  btsti r2, 7
  # This branch and the relay's bt start are near their range: the next instruction in the main loop needs another relay.
  bt do_power

  # if running through data backwards, invert direction bits
  ld r0, (r7, 30) # get increment
  btsti r0, 31    # check if negative
  bf do_x_dir
  xori r2, 0x4a   # increment is negative, invert X_DIR/Y_DIR/Z_DIR
  bclri r2, 4     # always keep laser off when running backwards

  # set X direction bit
do_x_dir:
  bseti r3, 19  # set X_DIR bit (pin 19 in GPIO bank)
  btsti r2, 1   # X_DIR: bit 1 in pulse byte
  bf do_y_dir
  bclri r3, 19  # clear X_DIR bit if bit in pulse byte was set

  # set Y direction bits
  # (note: Y1 and Y2 need to spin in opposite directions)
do_y_dir:
  bclri r3, 28  # clear Y2_DIR bit (pin 28 in GPIO bank)
  bseti r3, 18  # set Y1_DIR bit (pin 18 in GPIO bank) because it needs to be the inverse of Y2_DIR
  btsti r2, 3   # Y_DIR: bit 3 in pulse byte
  bf do_z_dir
  bseti r3, 28  # set Y2_DIR bit if bit in pulse byte was set
  bclri r3, 18  # clear Y1_DIR bit if bit in pulse byte was set

  # set Z direction bit
do_z_dir:
  bclri r3, 17  # clear Z_DIR bit (pin 17 in GPIO bank)
  btsti r2, 6   # Z_DIR: bit 6 in pulse byte
  bf do_laser
  bseti r3, 17  # set Z_DIR bit if bit in pulse byte was set

  # set the laser bits from this byte, before its first GPIO write: the
  # word in r3 still holds the previous byte's (or, at a run's first byte,
  # the stopped run's last byte's) laser bits
do_laser:
  bclri r3, 30  # clear LASER_ENABLE bit (pin 30 in GPIO bank)
  bclri r3, 31  # clear LASER_ON_HEAD bit (pin 31 in GPIO bank)
  btsti r2, 4   # LASER: bit 4 in pulse byte
  bf mask_laser
  bseti r3, 30  # LASER_ENABLE: pin 30 in GPIO bank
  bseti r3, 31  # LASER_ON_HEAD: pin 31 in GPIO bank
mask_laser:
  ld r0, (r7, 20) # apply the laser inhibit (a resume's laser-off lead)
  andn r3, r0

  # write direction and laser bits to GPIO register
set_dir:
  stf r3, 0x2b  # (MD|SZ32|FL) write to GPIO register

  # short delay before setting the step bits (min setup time is 650 ns)
  ldi r0, 13
  loop do_x_step, 0
  mov r1, r1
  mov r1, r1
  mov r1, r1

  # set X step bit (it's already cleared from the previous iteration)
do_x_step:
  btsti r2, 0   # X_STEP: bit 0 in pulse byte
  bf do_y_step
  bseti r3, 22  # X_STEP: pin 22 in GPIO bank

  # set Y step bits (they're already cleared from the previous iteration)
do_y_step:
  btsti r2, 2   # Y_STEP: bit 2 in pulse byte
  bf do_z_step
  bseti r3, 20  # Y1_STEP: pin 20 in GPIO bank
  bseti r3, 29  # Y2_STEP: pin 29 in GPIO bank

  # set Z step bit (it's already cleared from the previous iteration)
do_z_step:
  btsti r2, 5   # Z_STEP: bit 5 in pulse byte
  bf set_step_and_laser
  bseti r3, 21  # Z_STEP: pin 21 in GPIO bank

  # write step and laser enable bits to GPIO register (the laser bits are
  # this byte's, set and masked by the inhibit before the direction write;
  # nothing since has touched them)
set_step_and_laser:
  ld r0, (r7, 18) # apply motor lock
  andn r3, r0
  stf r3, 0x2b  # (MD|SZ32|FL) write to GPIO register

  # short delay to give the pulse some width (min pulse width is 1.9 microseconds)
  ldi r0, 50
  loop upd_x_pos, 0
  mov r1, r1
  mov r1, r1
  mov r1, r1

upd_x_pos:
  # update position counters
  btsti r2, 0     # X_STEP: bit 0 in pulse byte
  bf upd_y_pos    # if X_STEP not set, don't update x position
  ld r0, (r7, 24) # get x position
  btsti r2, 1     # X_DIR: bit 1 in pulse byte
  bf upd_x_pos2   # if X_DIR not set, add 1
  subi r0, 2      # otherwise subtract 1 (subtract 2, add 1)
upd_x_pos2:
  addi r0, 1
  st r0, (r7, 24) # save new x position

upd_y_pos:
  btsti r2, 2     # Y_STEP: bit 2 in pulse byte
  bf upd_z_pos    # if Y_STEP not set, don't update y position
  ld r0, (r7, 25) # get y position
  btsti r2, 3     # Y_DIR: bit 3 in pulse byte
  bt upd_y_pos2   # if Y_DIR set, add 1
  subi r0, 2      # otherwise subtract 1 (subtract 2, add 1)
upd_y_pos2:
  addi r0, 1
  st r0, (r7, 25) # save new y position

upd_z_pos:
  btsti r2, 5     # Z_STEP: bit 5 in pulse byte
  bf upd_pos_done # if Z_STEP not set, don't update z position
  ld r0, (r7, 26) # get z position
  btsti r2, 6     # Z_DIR: bit 6 in pulse byte
                  # Hardware-verified: bit 6 SET moves the lens UP, away
                  # from the bed = +Z, so this counter counts bit 6 as +1.
  bt upd_z_pos2   # if Z_DIR set, add 1
  subi r0, 2      # otherwise subtract 1 (subtract 2, add 1)
upd_z_pos2:
  addi r0, 1
  st r0, (r7, 26) # save new z position

upd_pos_done:
  # clear the "just processed a power level" flag
  bclri r1, 1

clear_step_bits:
  # clear step bits
  bclri r3, 22  # X_STEP: pin 22 in GPIO bank
  bclri r3, 20  # Y1_STEP: pin 20 in GPIO bank
  bclri r3, 29  # Y2_STEP: pin 29 in GPIO bank
  bclri r3, 21  # Z_STEP: pin 21 in GPIO bank

  # write cleared step bits to GPIO register
  stf r3, 0x2b  # (MD|SZ32|FL) write to GPIO register

endbyte:
  # increment/decrement the byte counter
  ld r2, (r7, 30) # get the increment value (+1 or -1)
  ld r0, (r7, 27)
  add r0, r2
  st r0, (r7, 27)

  # increment/decrement head index (add is sufficient, don't need bitmask)
  ld r0, (r7, 28)
  add r0, r2      # +1 or -1
  st r0, (r7, 28)

  # decrement waypoint counter if > 0
  ld r0, (r7, 31)
  cmpeqi r0, 0
  bt endbyte_done   # ignore if scratch7 == 0
  subi r0, 1        # always decrement, T flag set if result is zero
  st r0, (r7, 31)
  bt waypoint_hit   # reached zero: the waypoint action (past the loop)

endbyte_done:
  # if bit 2 in r1 was set, process another byte immediately
  btsti r1, 2   # updates T flag
  bclri r1, 2   # leaves T flag unchanged
  bt fifo_consume_byte_no_iflag_clear

  # done with this byte, clear event flag and wait for next event
  done 4
  btsti r1, 0   # always true
  bt fifo_consume_byte


restart_relay:
  # Relay hop: "start" is beyond 8-bit branch displacement from the script
  # tail, so the restart path branches here first. Reachable only by label
  # (the bt above is always taken).
  btsti r1, 0   # always true
  bt start


back_read:
  # Running backward, the byte to play is the one behind the head: the last
  # byte played forward. The head still moves at the end of the byte, so a
  # backward run plays, inverted, exactly the bytes the forward run played,
  # newest first, down to and including the byte at the dead stop (scratch5),
  # and the resume replays them onto the same path. Reachable only by label.
  subi r0, 1    # the byte behind the head
  and r0, r4    # apply bitmask
  btsti r1, 0   # always true
  bt read_byte


alldone:
  # SAFETY FIRST: force the laser and step lines low and write the GPIO
  # register on every idle tick, before any signaling. Without this, an
  # underrun mid-fire leaves the last byte's laser bits driven at a
  # standstill until the (softirq-scheduled) host stop path runs. Idempotent
  # and harmless on normal completion; the restart path re-inits r3.
  bclri r3, 30  # LASER_ENABLE: pin 30 in GPIO bank
  bclri r3, 31  # LASER_ON_HEAD: pin 31 in GPIO bank
  bclri r3, 22  # X_STEP: pin 22 in GPIO bank
  bclri r3, 20  # Y1_STEP: pin 20 in GPIO bank
  bclri r3, 29  # Y2_STEP: pin 29 in GPIO bank
  bclri r3, 21  # Z_STEP: pin 21 in GPIO bank
  stf r3, 0x2b  # (MD|SZ32|FL) write to GPIO register

  # Signal end-of-data to the host. scratch6 (direction) is set non-zero by
  # the host before every run; we reuse it as an "already signaled" sentinel.
  # If it is still non-zero, this is the first idle tick since the data ran
  # out (alldone_first, past the loop). Otherwise the signal is out already:
  # self-healing end-of-data signal. Two notifies raised before the ARM
  # services the first merge into a single host callback, so the end-of-data
  # notify can be lost by coalescing with a waypoint notify. Re-raise it
  # every 255 parked iterations until the host stops the EPIT: seldom enough
  # not to storm the host, often enough that a lost signal heals within a
  # few ms at the 200 kHz ceiling.
  ld r0, (r7, 30)   # get direction
  cmpeqi r0, 0
  bf alldone_first  # not yet signaled
  addi r2, 1
  cmpeqi r2, 255
  bf alldone_wait
  ldi r2, 0
  notify 3

alldone_wait:
  done 4

  # when script is restarted, jump back to beginning (via the relay)
  btsti r1, 0   # always true
  bt restart_relay



# sets the PWM duty cycle based on the lower 7 bits or r2,
# then processes another byte
# we ensure that we process at most one power level change per timer interrupt;
# if the previously-processed byte was a power level change, bit 1 of r1 will be set
do_power:
  btsti r1, 1   # don't process two power level changes in a row
  bt endbyte    # if so, this power byte is dropped (not applied)

  # if running backwards, ignore all power changes
  ld r0, (r7, 30) # get increment
  btsti r0, 31    # check if negative
  bt power_done

  # need to get PWMSAR address into PDA
  ldf r0, 0xd0  # (PDA) save previous value (EPIT_SR address)
  stf r5, 0xd3  # (PDA|SZ32|F) set PWMx_PWMSAR as destination address
  andi r2, 0x7f # mask high bit of r2
  stf r2, 0xc8  # (PD) write new PWM duty cycle value
  stf r0, 0xd3  # (PDA|SZ32|F) restore EPIT_SR address
  bseti r1, 1   # set bit 1 indicating we just processed a power level change

power_done:
  # immediately process another byte
  # (set bit 2 in r1 before jumping so we don't wait for another interrupt)
  bseti r1, 2
  btsti r1, 0   # always true
  bt endbyte    # unconditional jump


alldone_first:
  # The first idle tick since the data ran out: zero the direction
  # (sentinel: end-of-data signaled), disarm the waypoint counter (no
  # waypoint fires after the data ends), publish end-of-data in the
  # mailbox, reset the re-notify counter, and interrupt the host.
  ldi r0, 0
  st r0, (r7, 30)   # zero direction
  st r0, (r7, 31)   # zero the waypoint counter
  # The mailbox write goes through the burst DMA unit like the GPIO writes:
  # point its destination at the mailbox word, write 1, then point it back
  # at the GPIO register (r2 is free while parked; r0 is the temporary).
  ldf r2, 0x04      # (MDA) save the GPIO register address
  ld r0, (r7, 21)   # mailbox address
  stf r0, 0x14      # (MDA|frozen) destination = the mailbox word
  ldi r0, 1
  stf r0, 0x2b      # (MD|SZ32|FL) write 1, flushed to memory
  stf r2, 0x14      # (MDA|frozen) destination = the GPIO register again
  ldi r2, 0         # reset idle re-notify counter (r2 is free while parked)
  notify 3          # interrupt the host (notify, not done: no reschedule)
  btsti r1, 0       # always true
  bt alldone_wait


waypoint_hit:
  # The waypoint counter reached zero on this byte: the laser inhibit ends
  # here, at the byte boundary, so a resume's lead is exact and no host write
  # to the GPIO register is needed while the script runs; then interrupt the
  # host (notify, not done: raise the interrupt without rescheduling the
  # channel, so the cut keeps streaming without a scheduling hiccup).
  ldi r0, 0
  st r0, (r7, 20)
  notify 3
  btsti r1, 0       # always true
  bt endbyte_done
