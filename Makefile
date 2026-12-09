MODULE_NAME = glowforge
OUT = $(MODULE_NAME).ko
SRC_DIR = ./src
ASM_DIR = ./asm
TOOLS_DIR = ./tools

KERNEL_SRC ?= /usr/src/kernel

SRC = ledtrig_smooth.c io.c head.c head_api.c \
      pic.c pic_leds.c pic_api.c pic_sampler.c pic_stats.c thermal.c thermal_pins.c \
      cnc_buffer.c cnc.c cnc_api.c cnc_pins.c cnc_interlock.c sound.c \
      glowforge.c
ASM = sdma.asm

# The SDMA step-streaming script is maintained in asm/sdma.asm and assembled to
# src/sdma.asm.h at build time (cnc.c #includes it), so the .asm is the single
# source of truth. The assembler is a pure-Perl script (needs perl on PATH;
# the Yocto recipe pulls in perl-native).
SDMA_ASSEMBLER = PERL5LIB=$(TOOLS_DIR) perl $(TOOLS_DIR)/sdma_asm.pl

ccflags-y += -I$(PWD) -Wno-unknown-pragmas

# The module's version, as /sys/module/glowforge/version reads it. The
# image's recipe passes GF_MODULE_VERSION (the pin's PV and SRCREV); any
# other build reads "dev".
GF_MODULE_VERSION ?= dev
ccflags-y += -DGF_MODULE_VERSION=\"$(GF_MODULE_VERSION)\"

# A debug build's stepper fault injection (cnc/inject_fault): only a build
# made with GF_FAULT_INJECT=1 holds it; no recipe passes it to a release.
ifeq ($(GF_FAULT_INJECT),1)
ccflags-y += -DGF_FAULT_INJECT
endif

obj-m += $(MODULE_NAME).o
$(MODULE_NAME)-objs := $(foreach srcfile,$(SRC),$(SRC_DIR)/$(srcfile:.c=.o))

SDMA_SCRIPT_ASSEMBLED = $(addprefix $(SRC_DIR)/,$(ASM:.asm=.asm.h))
vpath %.asm $(ASM_DIR)

.PHONY: all clean modules_install

# A failed assembly leaves a truncated (or empty) .asm.h that make would
# otherwise treat as up to date on the next run, silently building a broken
# script into the module.
.DELETE_ON_ERROR:

all: $(SDMA_SCRIPT_ASSEMBLED)
	$(MAKE) -C $(KERNEL_SRC) M=$(PWD) modules

$(SRC_DIR)/%.asm.h: %.asm
	$(SDMA_ASSEMBLER) $< > $@

modules_install:
	$(MAKE) -C $(KERNEL_SRC) M=$(PWD) modules_install

clean:
	$(MAKE) -C $(KERNEL_SRC) M=$(PWD) clean
	rm -f $(SDMA_SCRIPT_ASSEMBLED)

