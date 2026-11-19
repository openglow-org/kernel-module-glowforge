# Host-side tests for the kernel-independent parts of the module.
#
# These build with the host compiler against the source in ../src; nothing
# here needs a kernel tree. Run: make -C tests
#
# Each test is a standalone binary that returns nonzero on failure.

CC      ?= gcc
CFLAGS  ?= -O2
CFLAGS  += -std=gnu11 -Wall -Wextra -Werror -I../src

TESTS = interlock_test backtrack_test pic_stats_test heater_lease_test pic_reply_test head_format_test \
	ledtrig_smooth_test head_verify_test latch_holders_test ramp_test sdma_script_test pwm_duty_test feed_test \
	pin_tables_test

.PHONY: all check clean

# A failed assembly must not leave a truncated header behind.
.DELETE_ON_ERROR:

all: $(TESTS)

interlock_test: interlock_test.c ../src/cnc_interlock.c ../src/cnc_interlock.h
	$(CC) $(CFLAGS) -o $@ interlock_test.c ../src/cnc_interlock.c

backtrack_test: backtrack_test.c ../src/cnc_backtrack.h ../src/cnc_ramp.h ../src/uapi/glowforge.h
	$(CC) $(CFLAGS) -o $@ backtrack_test.c

ramp_test: ramp_test.c ../src/cnc_ramp.h
	$(CC) $(CFLAGS) -o $@ ramp_test.c

# The script as the module builds it: assembled by the module's assembler.
sdma.asm.h: ../asm/sdma.asm ../tools/sdma_asm.pl ../tools/mx51_sdma_set.pm
	PERL5LIB=../tools perl ../tools/sdma_asm.pl ../asm/sdma.asm > $@

sdma_script_test: sdma_script_test.c sdma.asm.h ../src/cnc_backtrack.h ../src/cnc_ramp.h ../src/uapi/glowforge.h
	$(CC) $(CFLAGS) -o $@ sdma_script_test.c

pic_stats_test: pic_stats_test.c ../src/pic_stats.c ../src/pic_stats.h ../src/pic_sampler_policy.h \
		../src/pic_sampler_core.h ../src/pic_bus.h ../src/pic_frame.h ../src/portable.h ../src/uapi/glowforge.h
	$(CC) $(CFLAGS) -o $@ pic_stats_test.c ../src/pic_stats.c

pwm_duty_test: pwm_duty_test.c ../src/pwm_duty.h ../src/portable.h
	$(CC) $(CFLAGS) -o $@ pwm_duty_test.c

heater_lease_test: heater_lease_test.c ../src/heater_lease.h ../src/thermal_safe.h
	$(CC) $(CFLAGS) -o $@ heater_lease_test.c

pic_reply_test: pic_reply_test.c ../src/pic_user_reply.h ../src/portable.h
	$(CC) $(CFLAGS) -o $@ pic_reply_test.c

head_format_test: head_format_test.c ../src/head_format.h ../src/head_safe.h ../src/portable.h
	$(CC) $(CFLAGS) -o $@ head_format_test.c

ledtrig_smooth_test: ledtrig_smooth_test.c ../src/ledtrig_smooth_fade.h ../src/portable.h
	$(CC) $(CFLAGS) -o $@ ledtrig_smooth_test.c

head_verify_test: head_verify_test.c ../src/head_verify.h
	$(CC) $(CFLAGS) -o $@ head_verify_test.c

latch_holders_test: latch_holders_test.c ../src/latch_holders.h
	$(CC) $(CFLAGS) -o $@ latch_holders_test.c

feed_test: feed_test.c ../src/cnc_feed.h ../src/uapi/glowforge.h
	$(CC) $(CFLAGS) -o $@ feed_test.c

# The pin tables, built against the host's stand-ins for the three kernel
# headers io.h includes (hostinc/); io.h's #pragma mark lines are the
# module's own (its Kbuild flags take -Wno-unknown-pragmas too).
PIN_TABLE_HOSTINC = hostinc/linux/gpio.h hostinc/linux/of.h hostinc/linux/pwm.h
pin_tables_test: pin_tables_test.c ../src/cnc_pins.c ../src/cnc_pins.h ../src/thermal_pins.c \
		../src/thermal_pins.h ../src/io.h $(PIN_TABLE_HOSTINC)
	$(CC) $(CFLAGS) -Ihostinc -Wno-unknown-pragmas -o $@ pin_tables_test.c ../src/cnc_pins.c ../src/thermal_pins.c

# channel0_lint.pl: every channel-0 transfer in src/cnc*.c reaches
# cnc_engine_note with its call site's kind. pic_bus_lint.pl: the PIC
# driver reaches its bus only through src/pic_bus.h's rules. start_lint.pl:
# the run start's claim, the stops that refuse it and the zero idle laser
# sample are where their rules need them.
# teardown_lint.pl: every driver's shutdown hook, the reboot stop, the
# thermal driver's leases and crash notifiers reached through the rules
# the tests own.
check: all
	@set -e; for t in $(TESTS); do ./$$t; done
	@perl channel0_lint.pl ../src
	@perl pic_bus_lint.pl ../src
	@perl start_lint.pl ../src
	@perl teardown_lint.pl ../src

clean:
	rm -f $(TESTS) sdma.asm.h
