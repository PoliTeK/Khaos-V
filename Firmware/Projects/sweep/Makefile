TARGET := sweep

BUILD_DIR := build

# The equations come from drone, so that the limits always refer to the code
# that runs on the device.
DRONE_DIR := ../drone

SOURCES := sweep.cpp $(DRONE_DIR)/math/models.cpp
HEADERS := $(wildcard *.hpp $(DRONE_DIR)/math/*.hpp)

CPP_FLAGS := -std=gnu++17 -Wall -Wextra -O2 -g -fopenmp

.PHONY: all map check clean

all: $(BUILD_DIR)/$(TARGET)

# Explore each model and show where it diverges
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
