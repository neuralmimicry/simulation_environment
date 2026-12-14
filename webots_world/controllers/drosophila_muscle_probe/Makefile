# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.
# Muscle probe for the DrosophilaMelanogaster body; shares the fleet controller's
# muscle layer (../nm_api_robot_controller/fly_*.hpp).
CXX_SOURCES = drosophila_muscle_probe.cpp
WEBOTS_HOME ?= /usr/local/webots
INCLUDE += -I"$(CURDIR)/../nm_api_robot_controller"
CXXFLAGS += -std=c++17 -O2
include $(WEBOTS_HOME)/resources/Makefile.include
