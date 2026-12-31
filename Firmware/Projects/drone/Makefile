TARGET := main

# Define CPP_SOURCES as the list of all .cpp files in the current directory and
# its subdirectories
CPP_SOURCES := $(shell find . -type f -name "*.cpp")

# Library Locations
LIBDAISY_DIR := ../../libDaisy/
DAISYSP_DIR := ../../DaisySP/
DISPLAY_DRIVER_DIR := ../../st7789/

CPP_STANDARD := -std=gnu++17

DEBUG ?= 1

# Do not print the commands. Use "make VERBOSE=1" to print them.
ifndef VERBOSE
MAKEFLAGS += --silent
endif

# Core location and generic Makefile.
SYSTEM_FILES_DIR = $(LIBDAISY_DIR)/core

include $(DISPLAY_DRIVER_DIR)/st7789.mk
include $(SYSTEM_FILES_DIR)/Makefile

# Debug and release share the same build folder, and make does not notice when
# only the flags change. This file contains the mode of the last build, and is
# written only when the mode changes: this makes all the objects out of date.
BUILD_MODE := $(if $(DEBUG),debug,release)
BUILD_MODE_FILE := $(BUILD_DIR)/mode.txt

$(BUILD_MODE_FILE): FORCE | $(BUILD_DIR)
	@echo $(BUILD_MODE) | cmp -s - $@ || echo $(BUILD_MODE) > $@

$(OBJECTS): $(BUILD_MODE_FILE)

.PHONY: FORCE
FORCE:

.PHONY: release
# "DEBUG=" means that the DEBUG flag is NOT defined
# (it is defined by default)
release:
	$(MAKE) DEBUG=

# Shows how much flash each source file takes. After a release build, use
# "make flash-usage DEBUG=" to avoid building again in debug mode.
.PHONY: flash-usage
flash-usage: $(BUILD_DIR)/$(TARGET).elf
	@python3 scripts/flash_usage.py $(BUILD_DIR)/$(TARGET).map
