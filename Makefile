# ARDU_WS - робочий простір, де зібрано ardupilot_gz; BUILD - куди складати цей пакет.
SHELL    := /bin/bash
ARDU_WS  ?= $(firstword $(wildcard /opt/ardu_ws $(HOME)/ardu_ws $(HOME)/ros2_ws))
BUILD    ?= $(HOME)/labyrinth_ws
NAME     ?= flight
ARGS     ?=
export ROS_DOMAIN_ID ?= 45
SETUP    := source /opt/ros/humble/setup.bash && source $(ARDU_WS)/install/setup.bash

.PHONY: build fly obstacles study test figures clean

build:
	$(SETUP) && mkdir -p $(BUILD) && cd $(BUILD) && \
	colcon build --base-paths $(CURDIR) --packages-select labyrinth_drone

fly:
	$(SETUP) && source $(BUILD)/install/setup.bash && \
	ros2 launch labyrinth_drone flight.launch.py name:=$(NAME) results:=$(CURDIR)/results $(ARGS)

obstacles:
	$(MAKE) fly NAME=obstacles ARGS="scenario:=obstacles $(ARGS)"

study:
	for mode in off once full; do \
	  $(MAKE) fly NAME=smooth_$$mode ARGS="smoothing:=$$mode $(ARGS)"; done

test:
	PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -p pytest_cov -p no:cacheprovider \
	  --cov=labyrinth_drone --cov-config=.coveragerc --cov-report=term tests

figures:
	python3 tools/figures.py results docs

clean:
	rm -rf $(BUILD)
