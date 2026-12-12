# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License. See LICENSE in the project root.
CXX_SOURCES = nm_api_robot_controller.cpp
WEBOTS_HOME ?= /usr/local/webots
AARNN_INCLUDE_ROOT ?= $(realpath $(CURDIR)/../../../../aarnn_rust/include)
INCLUDE += -I"$(AARNN_INCLUDE_ROOT)"
# NAO+ microphones have no C++ class in Webots R2027a: nao_audio_io.hpp uses
# the C API for them (libController is linked below anyway).
INCLUDE += -I"$(WEBOTS_HOME)/include/controller/c"
# libController exports an unversioned SHA1 that wb_robot_init calls; OpenSSL's
# libcrypto (pulled in by libcurl) exports SHA1 too. Link libController ahead
# of libcurl so the dynamic linker binds Webots' own SHA1; otherwise the
# controller can crash inside wb_robot_init before main() does any work.
LIBRARIES += -L"$(WEBOTS_HOME)/lib/controller" -Wl,--no-as-needed -lController -Wl,--as-needed
LIBRARIES += -lcurl
CXXFLAGS += -std=c++17
.DEFAULT_GOAL := all
# Pure-logic tests (no Webots needed): deferral contract, NAO senses,
# descending-command votes, posture and fall recovery, plus earlier bridges.
.PHONY: test
test:
	@controller_test="$$(mktemp)"; trap 'rm -f "$$controller_test"' EXIT; \
	$(CXX) -std=c++17 -Wall -Wextra -Werror -pedantic -I. -I"$(AARNN_INCLUDE_ROOT)" tests.cpp -o "$$controller_test" && "$$controller_test"
include $(WEBOTS_HOME)/resources/Makefile.include
