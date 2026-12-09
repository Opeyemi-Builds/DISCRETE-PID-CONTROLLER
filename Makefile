CXX      ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -O2
CPPFLAGS ?= -Iinclude
BUILD    ?= build

LIB_SRC  := src/pid_controller.cpp
SIM_SRC  := src/main.cpp src/thermal_plant.cpp src/metrics.cpp src/csv_writer.cpp src/simulator.cpp
TEST_SRC := tests/test_pid_controller.cpp

.PHONY: all sim test run clean

all: sim test

sim: $(BUILD)/pid_sim
test: $(BUILD)/pid_tests

$(BUILD)/pid_sim: $(SIM_SRC) $(LIB_SRC) | $(BUILD)
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $^ -o $@

$(BUILD)/pid_tests: $(TEST_SRC) $(LIB_SRC) | $(BUILD)
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $^ -o $@

run: $(BUILD)/pid_sim
	./$(BUILD)/pid_sim

$(BUILD):
	mkdir -p $(BUILD)

clean:
	rm -rf $(BUILD)
