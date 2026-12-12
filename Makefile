# Makefile for the wengine compiled core (thin wrapper around build.sh).
CXX ?= g++
CXXFLAGS ?= -std=c++17 -O3 -ffast-math -fno-trapping-math -Wall -Wextra -Wno-unused-parameter -fPIC
BUILD := build

.PHONY: all clean selftest verify

all: $(BUILD)/libwengine.so $(BUILD)/wengine_cli

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/libwengine.so: src/engine.cpp src/wengine.h | $(BUILD)
	$(CXX) $(CXXFLAGS) -shared src/engine.cpp -o $@

$(BUILD)/wengine_cli: src/cli.cpp src/engine.cpp src/wengine.h | $(BUILD)
	$(CXX) $(CXXFLAGS) src/cli.cpp src/engine.cpp -o $@

selftest: $(BUILD)/wengine_cli
	$(BUILD)/wengine_cli selftest

clean:
	rm -rf $(BUILD)

verify: all
	bash run_all.sh
