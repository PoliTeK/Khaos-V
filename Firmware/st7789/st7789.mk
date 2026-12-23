# Include from a libDaisy project Makefile, AFTER setting CPP_SOURCES and
# BEFORE including $(SYSTEM_FILES_DIR)/Makefile:
#
#   include path/to/st7789/st7789.mk
#
ST7789_DIR := $(patsubst %/,%,$(dir $(lastword $(MAKEFILE_LIST))))

CPP_SOURCES += \
  $(ST7789_DIR)/src/st7789_transport.cpp \
  $(ST7789_DIR)/src/spi_clock.cpp \
  $(ST7789_DIR)/src/st7789_backlight.cpp \
  $(ST7789_DIR)/src/st7789_panel.cpp \
  $(ST7789_DIR)/src/indexed_canvas.cpp \
  $(ST7789_DIR)/src/palette_expander.cpp \
  $(ST7789_DIR)/src/st7789_display.cpp

C_INCLUDES += -I$(ST7789_DIR)/include
