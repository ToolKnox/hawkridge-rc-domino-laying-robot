# Host unit tests for the RC Domino Laying Robot firmware logic (no hardware needed).
# Run from the repository root: make -C firmware/host-tests
CXX ?= g++
CXXFLAGS ?= -std=c++11 -Wall -Wextra -Werror -I../domino_robot
BUILD ?= ./build

all: test

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/test_domino_logic: test_domino_logic.cpp ../domino_robot/domino_logic.h ../domino_robot/config.h | $(BUILD)
	$(CXX) $(CXXFLAGS) $< -o $@

test: $(BUILD)/test_domino_logic
	$(BUILD)/test_domino_logic

clean:
	rm -rf $(BUILD)

.PHONY: all test clean
