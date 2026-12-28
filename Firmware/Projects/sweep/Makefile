TARGET := sweep

BUILD_DIR := build

# The models and the oscillator come from drone, so that the limits always refer
# to the code that runs on the device.
DRONE_DIR := ../drone

SOURCES := sweep.cpp $(DRONE_DIR)/engine/oscillator.cpp
HEADERS := $(wildcard $(addprefix $(DRONE_DIR)/,engine/*.hpp math/*.hpp models/*.hpp))

CPP_FLAGS := -std=gnu++17 -Wall -Wextra -O2 -g -fopenmp

.PHONY: all map check clean

all: $(BUILD_DIR)/$(TARGET)

# Show where each model diverges, around its limits
map: all
	./$(BUILD_DIR)/$(TARGET) map

# Verify the allowed limits
check: all
	./$(BUILD_DIR)/$(TARGET) check

clean:
	rm -rf $(BUILD_DIR)

$(BUILD_DIR)/$(TARGET): $(SOURCES) $(HEADERS) Makefile
	mkdir -p $(BUILD_DIR)
	g++ $(CPP_FLAGS) $(SOURCES) -o $@
