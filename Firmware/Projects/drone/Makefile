TARGET := main

# Define CPP_SOURCES as the list of all .cpp files in the current directory and
# its subdirectories
CPP_SOURCES := $(shell find . -type f -name "*.cpp")

# Library Locations
LIBDAISY_DIR := ../../libDaisy/
DAISYSP_DIR := ../../DaisySP/
GFX_DIR := ../../DaisySeedGFX2
CPP_SOURCES += $(shell find $(GFX_DIR) -type f -name "*.cpp")

CPP_STANDARD := -std=gnu++17

DEBUG ?= 0

# Core location and generic Makefile.
SYSTEM_FILES_DIR = $(LIBDAISY_DIR)/core
include $(SYSTEM_FILES_DIR)/Makefile

.PHONY: release
release:
	$(MAKE) DEBUG=
