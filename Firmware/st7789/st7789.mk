# Include from a libDaisy project Makefile, BEFORE including
# $(SYSTEM_FILES_DIR)/Makefile:
#
#   include path/to/st7789/st7789.mk
#
ST7789_DIR := $(patsubst %/,%,$(dir $(lastword $(MAKEFILE_LIST))))

CPP_SOURCES += \
  $(ST7789_DIR)/src/st7789_transport.cpp \
  $(ST7789_DIR)/src/st7789_panel.cpp

C_INCLUDES += -I$(ST7789_DIR)/include
