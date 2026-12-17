# Host simulation tests, and the firmware build for the ATmega328P.
#
#   make test        run the simulation tests and the host tool's tests
#   make trace       same, writing build/trace.csv for plotting
#   make simulate    build build/simulate, the scenario runner (sim/simulate.c)
#   make avr-check   compile the control core for the AVR and report its size
#   make fw          build the firmware image, build/fw/tumbller.hex
#   make seeds       run the simulation tests under each noise seed in SEEDS
#   make gate        test, avr-check, fw and seeds, with one summary line
#   make size-diff   the firmware's flash delta against BASE (default origin/mainline)
#   make avr-tools   print the AVR tool paths the build uses
#   make flash       write it to the board through the bootloader (PORT=...)
#   make clean
#
# `make flash` replaces whatever application is on the board. The stock one is
# restored with scripts/stock.sh restore.
#
# The image may be at most 30,720 bytes unless BOOT_512=1 says the board's high
# fuse is 0xDE (docs/hardware.md, "Boot section and fuses"): `make flash BOOT_512=1`.

BUILD ?= build
PORT ?= /dev/cu.usbserial-1420

CORE := core/control.c core/ctrl_pid.c core/est_complementary.c core/wander.c core/follow.c core/record.c core/link.c core/status.c core/button.c core/line.c core/app.c
CORE_H := core/control.h core/robot.h core/wander.h core/follow.h core/record.h core/link.h core/status.h core/button.h core/line.h core/app.h core/edge.h
FW := fw/main.c fw/uart.c fw/tick.c fw/imu.c fw/encoder.c fw/battery.c fw/motor.c fw/sensors.c fw/ultrasonic.c fw/ir.c fw/leds.c fw/button.c
WARN := -Wall -Wextra -Werror -Wpedantic -Wshadow
# Host only: on the AVR double is 32-bit and avr-libc's float functions are
# macros for the double ones, so these two would only report false positives.
HOST_WARN := -Wdouble-promotion -Wfloat-conversion

CFLAGS ?= -O2 -g
# `override` keeps the standard and warnings when CFLAGS is given on the
# command line.
override CFLAGS += -std=c11 $(WARN) $(HOST_WARN)
# The simulation's noise seed (sim/plant.h). A change of seed rebuilds the
# simulation programs (the flag stamps below), so `make seeds` gives each seed
# its own BUILD.
ifdef PLANT_SEED
override CFLAGS += -DPLANT_SEED=$(PLANT_SEED)
endif
SEEDS ?= 3 7 11 99

# AVR tools from PATH, else the copies bundled with the Arduino AVR core.
ARDUINO_TOOLS := $(HOME)/Library/Arduino15/packages/arduino/tools
AVR_GCC ?= $(or $(shell command -v avr-gcc 2>/dev/null),$(lastword $(sort $(wildcard \
	$(ARDUINO_TOOLS)/avr-gcc/*/bin/avr-gcc))))
AVR_SIZE = $(dir $(AVR_GCC))avr-size
AVR_OBJCOPY = $(dir $(AVR_GCC))avr-objcopy
AVR_NM = $(dir $(AVR_GCC))avr-nm
AVR_OBJS := $(CORE:core/%.c=$(BUILD)/avr/%.o)
# -mcall-prologues saves and restores registers through shared libgcc routines
# instead of inline in each function: about 600 bytes smaller under avr-gcc 7.3
# and 820 under 14, for about 12 cycles (under 1 us) a call (docs/development.md,
# "Flash budget"). -mrelax lets the linker turn each call and jump whose target
# is within reach into the 2-byte relative form: about 500 bytes under 7.3, and
# the same instructions in effect.
AVR_CFLAGS := -mmcu=atmega328p -Os -mcall-prologues -mrelax -std=c11 $(WARN)
FW_CFLAGS := -DF_CPU=16000000UL -ffunction-sections -fdata-sections -Wl,--gc-sections

AVRDUDE ?= $(shell command -v avrdude 2>/dev/null)
ifeq ($(AVRDUDE),)
AVRDUDE_DIR := $(lastword $(sort $(wildcard $(ARDUINO_TOOLS)/avrdude/*)))
AVRDUDE := $(AVRDUDE_DIR)/bin/avrdude -C $(AVRDUDE_DIR)/etc/avrdude.conf
endif

# Optiboot occupies 0x7E00-0x7FFF, but a reset starts at the boot section the
# high fuse selects, and Optiboot cannot read the fuses. A 2 KB boot section
# (high fuse 0xDA, as one Nano shipped) starts at 0x7800, so a longer image
# puts the reset in the middle of the application. That is the limit
# unless BOOT_512=1 confirms the 512-byte section of high fuse 0xDE.
APP_MAX_2K := 30720
APP_MAX_512 := 32256
ifeq ($(BOOT_512),1)
APP_MAX := $(APP_MAX_512)
BOOT_SECTION := 512-byte boot section, BOOT_512=1
else
APP_MAX := $(APP_MAX_2K)
BOOT_SECTION := boot section of up to 2 KB; BOOT_512=1 if the high fuse is 0xDE
endif

# Checks the image $(1).bin against APP_MAX. `make fw` and `make flash` run it
# each time, since an image built with BOOT_512=1 is not rebuilt for a later
# run without it.
define check_size
@size=$$(wc -c < $(1).bin | tr -d ' '); \
	echo "firmware: $$size of $(APP_MAX) bytes ($(BOOT_SECTION))"; \
	test $$size -le $(APP_MAX) || { \
		echo "image would overlap the boot section: $$size bytes, over $(APP_MAX)." >&2; \
		echo "A board whose high fuse is 0xDE (512-byte boot section) takes up to $(APP_MAX_512):" >&2; \
		echo "  make fw BOOT_512=1    make flash BOOT_512=1" >&2; \
		echo "Check or set the fuses with an ISP programmer first: docs/hardware.md, 'Boot section and fuses'." >&2; \
		exit 1; }
endef

.PHONY: test sim-test seeds gate trace simulate avr-check fw size-diff avr-tools flash clean FORCE

# Every sim/test_*.c is a test, so adding one needs no edit here. Each links
# the whole control core unless it has its own rule below.
TESTS := $(patsubst sim/%.c,$(BUILD)/%,$(sort $(wildcard sim/test_*.c)))

# Outputs do not record the flags they were built with, so BUILD keeps a stamp
# of the compiler and flags for each kind: .host-flags for the simulation
# programs, .avr-flags for the AVR objects and image. When the makefile is read,
# before make looks at any target, the outputs whose stamp is missing or
# differs (other flags, PLANT_SEED or compiler, or a tree from before the
# stamps) are deleted, so they are rebuilt; the stamp is rewritten when they
# are. A dependency on the stamp's timestamp would not do: make 3.81 has
# one-second timestamps and reads a target's before updating its
# prerequisites. BOOT_512 is not stamped: it changes the size limit, not the
# image, and the limit is checked on every run.
HOST_FLAGS := $(CC) $(CFLAGS)
AVR_FLAGS := $(AVR_GCC) $(AVR_CFLAGS) $(FW_CFLAGS)
HOST_OUT := $(TESTS) $(BUILD)/simulate
AVR_OUT := $(AVR_OBJS) $(addprefix $(BUILD)/fw/tumbller.,elf hex bin)

shell_quote = '$(subst ','\'',$(1))'
# $(call clear_stale,STAMP,FLAGS,OUTPUTS)
clear_stale = $(shell [ "$$(cat $(1) 2>/dev/null)" = $(call shell_quote,$(2)) ] || rm -f $(3))
# Not under -n, -q or -t, which must not change files; there a stale output
# can look up to date. MAKEFLAGS holds the single-letter options without
# arguments as one word (with or without a leading -), apart from long options,
# assignments and options with an argument attached, such as -Otarget.
MAKE_LETTERS := $(filter-out --% %=% -I% -O% -j% -l% -o% -W% -C% -f% -E%,$(MAKEFLAGS))
ifeq ($(findstring n,$(MAKE_LETTERS))$(findstring q,$(MAKE_LETTERS))$(findstring t,$(MAKE_LETTERS)),)
$(call clear_stale,$(BUILD)/.host-flags,$(HOST_FLAGS),$(HOST_OUT))
$(call clear_stale,$(BUILD)/.avr-flags,$(AVR_FLAGS),$(AVR_OUT))
endif

# The stamps' rules come first in the file; `make` alone still runs the tests.
.DEFAULT_GOAL := test

$(BUILD)/.host-flags: FORCE | $(BUILD)
	@printf '%s\n' $(call shell_quote,$(HOST_FLAGS)) > $@

$(BUILD)/.avr-flags: FORCE | $(BUILD)
	@printf '%s\n' $(call shell_quote,$(AVR_FLAGS)) > $@

FORCE:

test: sim-test $(BUILD)/simulate
	python3 -B -m unittest discover -s tools -p 'test_*.py'

# The simulation tests alone: the host tool's tests do not depend on the seed.
sim-test: $(TESTS)
	@set -e; for t in $(TESTS); do echo $$t; $$t; done

# The simulation tests under each seed in SEEDS, each in BUILD/seed-N. Every
# seed runs; the target fails if any of them did.
seeds: | $(BUILD)
	@fail=0; for n in $(SEEDS); do \
		dir=$(BUILD)/seed-$$n; mkdir -p $$dir; \
		if $(MAKE) --no-print-directory sim-test BUILD=$$dir PLANT_SEED=$$n \
			> $$dir/test.log 2>&1; then \
			echo "seed $$n: OK"; \
		else \
			echo "seed $$n: FAIL (end of $$dir/test.log follows)"; \
			tail -n 20 $$dir/test.log; fail=1; \
		fi; \
	done; exit $$fail

# Everything CI checks, each step's output in BUILD/gate/STEP.log. Every step
# runs; one summary line follows, and the target fails if any step did. The
# image is checked against the board docs/hardware.md requires (high fuse 0xDE), so
# the steps run with BOOT_512=1; `make flash` still needs it given.
GATE_STEPS := test avr-check fw seeds

gate: | $(BUILD)
	@logs=$(BUILD)/gate; mkdir -p $$logs; result=OK; steps=; fw=; \
	for s in $(GATE_STEPS); do \
		if $(MAKE) --no-print-directory $$s BOOT_512=1 > $$logs/$$s.log 2>&1; then r=OK; else \
			r=FAIL; result=FAIL; \
			echo "$$s failed; end of $$logs/$$s.log:"; tail -n 20 $$logs/$$s.log; \
		fi; \
		steps="$${steps:+$$steps, }$$s $$r"; [ $$s != fw ] || fw=$$r; \
	done; \
	if [ "$$fw" = OK ]; then \
		size="firmware: $$(wc -c < $(BUILD)/fw/tumbller.bin | tr -d ' ') of $(APP_MAX_512) bytes"; \
	else \
		size=$$(grep '^firmware: ' $$logs/fw.log 2>/dev/null || echo "firmware: not built"); \
	fi; \
	echo "gate: $$result ($$steps; $$size)"; [ $$result = OK ]

trace: $(BUILD)/test_balance
	$< $(BUILD)/trace.csv

$(BUILD)/test_%: sim/test_%.c sim/rig.h sim/plant.h $(CORE_H) $(CORE) | $(BUILD) $(BUILD)/.host-flags
	$(CC) $(CFLAGS) -o $@ $< $(CORE) -lm

# These two link only the module they test.
$(BUILD)/test_status: sim/test_status.c core/status.h core/status.c core/button.h core/button.c \
		| $(BUILD) $(BUILD)/.host-flags
	$(CC) $(CFLAGS) -o $@ sim/test_status.c core/status.c core/button.c

$(BUILD)/test_line: sim/test_line.c core/line.h core/line.c | $(BUILD) $(BUILD)/.host-flags
	$(CC) $(CFLAGS) -o $@ sim/test_line.c core/line.c

simulate: $(BUILD)/simulate

$(BUILD)/simulate: sim/simulate.c sim/rig.h sim/plant.h $(CORE_H) $(CORE) | $(BUILD) $(BUILD)/.host-flags
	$(CC) $(CFLAGS) -o $@ sim/simulate.c $(CORE) -lm

avr-check: $(AVR_OBJS)
	$(AVR_SIZE) $^

$(BUILD)/avr/%.o: core/%.c $(CORE_H) | $(BUILD) $(BUILD)/.avr-flags
	@test -x "$(AVR_GCC)" || { echo "avr-gcc not found; set AVR_GCC=" >&2; exit 1; }
	@mkdir -p $(@D)
	$(AVR_GCC) $(AVR_CFLAGS) -c -o $@ $<

# `fw` and `flash` check the image on every run, not only when it is built.
fw: $(BUILD)/fw/tumbller.hex
	$(call check_size,$(BUILD)/fw/tumbller)

$(BUILD)/fw/tumbller.elf: $(FW) $(CORE) fw/hal.h $(CORE_H) | $(BUILD) $(BUILD)/.avr-flags
	@test -x "$(AVR_GCC)" || { echo "avr-gcc not found; set AVR_GCC=" >&2; exit 1; }
	@mkdir -p $(@D)
	$(AVR_GCC) $(AVR_CFLAGS) $(FW_CFLAGS) -o $@ $(FW) $(CORE) -lm

$(BUILD)/fw/tumbller.hex: $(BUILD)/fw/tumbller.elf
	$(AVR_OBJCOPY) -O binary -R .eeprom $< $(@:.hex=.bin)
	$(AVR_OBJCOPY) -O ihex -R .eeprom $< $@

# The working tree's image against BASE's, built from BASE's own tree: total
# delta, per-symbol changes and headroom. Only the ELFs are built, so an image
# over the limit can still be compared.
BASE ?= origin/mainline

size-diff: $(BUILD)/fw/tumbller.elf
	@AVR_GCC="$(AVR_GCC)" AVR_NM="$(AVR_NM)" AVR_OBJCOPY="$(AVR_OBJCOPY)" \
		APP_MAX=$(APP_MAX) scripts/size-diff.sh "$(BASE)" $<

avr-tools:
	@echo "AVR_GCC     $(AVR_GCC)"; echo "AVR_SIZE    $(AVR_SIZE)"; \
	echo "AVR_OBJCOPY $(AVR_OBJCOPY)"; echo "AVR_NM      $(AVR_NM)"; \
	echo "AVRDUDE     $(AVRDUDE)"; \
	test -x "$(AVR_GCC)" || { echo "avr-gcc not found; set AVR_GCC=" >&2; exit 1; }

flash: $(BUILD)/fw/tumbller.hex
	$(call check_size,$(<:.hex=))
	$(AVRDUDE) -p atmega328p -c arduino -P $(PORT) -b 115200 -U flash:w:$<:i

# The build directory ignores itself, so no repository .gitignore is needed.
$(BUILD):
	mkdir -p $@
	echo '*' > $@/.gitignore

clean:
	rm -rf $(BUILD)
