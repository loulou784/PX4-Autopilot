############################################################################
#
#   Copyright (c) 2026 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################
# The gateware is shared with ArduPilot. The driver has the bitstream, and writes it to the FPGA if
# that reports another VERSION or BUILD_ID.
px4_add_git_submodule(TARGET git_icepilot_gateware PATH gateware)
set(gateware_file ${CMAKE_CURRENT_SOURCE_DIR}/gateware/prebuilt/icepilot.bin)
set(gateware_id_file ${CMAKE_CURRENT_SOURCE_DIR}/gateware/prebuilt/icepilot.id)

if(NOT EXISTS ${gateware_id_file} OR NOT EXISTS ${gateware_file})
	message(FATAL_ERROR "${gateware_id_file} is missing, run: git submodule update --init boards/icepilot/hat/icepilot_fpga/gateware")
endif()

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${gateware_id_file})
file(READ ${gateware_id_file} gateware_id)

if(NOT gateware_id MATCHES "^([0-9A-Fa-f]+) ([0-9A-Fa-f]+)")
	message(FATAL_ERROR "${gateware_id_file}: expected VERSION and BUILD_ID in hex")
endif()

px4_add_module(
	MODULE drivers__icepilot_fpga
	MAIN icepilot_fpga
	COMPILE_FLAGS
		-DICEPILOT_GATEWARE_FILE="${gateware_file}"
		-DICEPILOT_GATEWARE_VERSION=0x${CMAKE_MATCH_1}
		-DICEPILOT_GATEWARE_BUILD_ID=0x${CMAKE_MATCH_2}
	SRCS
		IcePilotFlash.cpp
		IcePilotFlash.hpp
		IcePilotFpga.cpp
		IcePilotFpga.hpp
	MODULE_CONFIG
		module.yaml
	DEPENDS
		arch_tone_alarm
		drivers__device
		git_icepilot_gateware
		led
		mixer_module
		px4_work_queue
	)

set_source_files_properties(IcePilotFlash.cpp PROPERTIES OBJECT_DEPENDS ${gateware_file})
