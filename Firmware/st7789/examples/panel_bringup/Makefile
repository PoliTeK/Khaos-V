# Project Name
TARGET = panel_bringup

# Sources
CPP_SOURCES = main.cpp

# Library locations: adjust to your checkout.
# Defaults assume this example sits in Khaos-V at Firmware/st7789/examples/panel_bringup
LIBDAISY_DIR ?= ../../../libDaisy
DAISYSP_DIR  ?= ../../../DaisySP

# ST7789 driver sources and include path (after CPP_SOURCES is set)
include ../../st7789.mk

# Core location, and generic Makefile.
SYSTEM_FILES_DIR = $(LIBDAISY_DIR)/core
include $(SYSTEM_FILES_DIR)/Makefile
