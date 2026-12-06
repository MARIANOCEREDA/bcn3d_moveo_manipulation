# Workspace Makefile: build / clean colcon packages and install rosdep dependencies.
#
# Works from either location:
#   <ws>/Makefile      (workspace root, next to src/)
#   <ws>/src/Makefile  (inside src/)
# Use it from anywhere with:  make -C <dir-containing-this-Makefile> <target>

SHELL        := /bin/bash
.DEFAULT_GOAL := help

ROS_DISTRO   ?= lyrical
ROS_SETUP    := /opt/ros/$(ROS_DISTRO)/setup.bash

# ---- workspace paths ---------------------------------------------------------
MAKEFILE_DIR := $(patsubst %/,%,$(dir $(abspath $(lastword $(MAKEFILE_LIST)))))
WS_ROOT      := $(if $(wildcard $(MAKEFILE_DIR)/src/.),$(MAKEFILE_DIR),$(patsubst %/,%,$(dir $(MAKEFILE_DIR))))
SRC_DIR      := $(WS_ROOT)/src

# ---- build settings ----------------------------------------------------------
JOBS         ?= $(shell nproc)
BUILD_TYPE   ?= Release
PKG          ?=
CMAKE_ARGS   ?=
COLCON_ARGS  ?=

COLCON_BUILD := colcon build \
	--base-paths $(SRC_DIR) \
	--symlink-install \
	--parallel-workers $(JOBS) \
	--event-handlers console_cohesion+ \
	$(COLCON_ARGS) \
	--cmake-args -DCMAKE_BUILD_TYPE=$(BUILD_TYPE) -DCMAKE_EXPORT_COMPILE_COMMANDS=ON $(CMAKE_ARGS)

# $(call banner,text)
define banner
	@printf '\n==============================================================\n  %s\n==============================================================\n' "$(1)"
endef

# Fail early with a clear message when PKG is required but missing
define require_pkg
	@if [ -z "$(PKG)" ]; then echo "error: set PKG, e.g. make $@ PKG=bcn_description" >&2; exit 1; fi
endef

.PHONY: help check-ros build build-pkg build-upto rebuild clean clean-pkg \
        install-rosdeps check-rosdeps list

help:
	@echo ""
	@echo "Workspace: $(WS_ROOT)   (ROS 2 $(ROS_DISTRO))"
	@echo ""
	@echo "Build targets:"
	@echo "  build              Build every package in src/"
	@echo "  build-pkg PKG=x    Build only package x"
	@echo "  build-upto PKG=x   Build package x and the packages it depends on"
	@echo "  rebuild            clean + build"
	@echo ""
	@echo "Clean targets:"
	@echo "  clean              Remove build/, install/ and log/"
	@echo "  clean-pkg PKG=x    Remove build/x and install/x only"
	@echo ""
	@echo "Dependency targets:"
	@echo "  install-rosdeps    Install the system dependencies of all packages (uses sudo)"
	@echo "  check-rosdeps      Show which dependencies are missing, without installing"
	@echo ""
	@echo "Other:"
	@echo "  list               List the packages colcon finds in src/"
	@echo ""
	@echo "Options (make <target> OPTION=value):"
	@echo "  ROS_DISTRO=<distro>   ROS 2 distribution        (default: lyrical)"
	@echo "  JOBS=<n>              Parallel package builds   (default: nproc = $(JOBS))"
	@echo "  BUILD_TYPE=<type>     CMake build type          (default: Release)"
	@echo "  CMAKE_ARGS='...'      Extra CMake arguments"
	@echo "  COLCON_ARGS='...'     Extra colcon build arguments"
	@echo ""
	@echo "After building:  source $(WS_ROOT)/install/setup.bash"
	@echo ""

check-ros:
	@if [ ! -f "$(ROS_SETUP)" ]; then echo "error: $(ROS_SETUP) not found (is ROS 2 $(ROS_DISTRO) installed?)" >&2; exit 1; fi

# ---- build -------------------------------------------------------------------
build: check-ros
	$(call banner,Building all packages ($(BUILD_TYPE)))
	@source $(ROS_SETUP) && cd $(WS_ROOT) && $(COLCON_BUILD)
	$(call banner,Build finished - run: source $(WS_ROOT)/install/setup.bash)

build-pkg: check-ros
	$(call require_pkg)
	$(call banner,Building $(PKG) ($(BUILD_TYPE)))
	@source $(ROS_SETUP) && cd $(WS_ROOT) && $(COLCON_BUILD) --packages-select $(PKG)

build-upto: check-ros
	$(call require_pkg)
	$(call banner,Building $(PKG) and its dependencies ($(BUILD_TYPE)))
	@source $(ROS_SETUP) && cd $(WS_ROOT) && $(COLCON_BUILD) --packages-up-to $(PKG)

rebuild: clean build

# ---- clean -------------------------------------------------------------------
clean:
	$(call banner,Cleaning workspace build artifacts)
	rm -rf $(WS_ROOT)/build $(WS_ROOT)/install $(WS_ROOT)/log

clean-pkg:
	$(call require_pkg)
	rm -rf $(WS_ROOT)/build/$(PKG) $(WS_ROOT)/install/$(PKG)

# ---- dependencies ------------------------------------------------------------
install-rosdeps: check-ros
	$(call banner,Installing ROS 2 dependencies)
	@source $(ROS_SETUP) && cd $(WS_ROOT) && \
	if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then sudo rosdep init; fi && \
	sudo apt-get update && \
	rosdep update --rosdistro $(ROS_DISTRO) && \
	rosdep install --from-paths $(SRC_DIR) --ignore-src --rosdistro $(ROS_DISTRO) -r -y
	@echo "ROS 2 dependencies installed"

check-rosdeps: check-ros
	@source $(ROS_SETUP) && cd $(WS_ROOT) && \
	rosdep check --from-paths $(SRC_DIR) --ignore-src --rosdistro $(ROS_DISTRO)

list: check-ros
	@source $(ROS_SETUP) && cd $(WS_ROOT) && colcon list --base-paths $(SRC_DIR)
