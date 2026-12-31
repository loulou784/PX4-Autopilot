# QNX SDP 8 (aarch64le) toolchain. Source qnxsdp-env.sh before configuring.

if(NOT DEFINED ENV{QNX_HOST} OR NOT DEFINED ENV{QNX_TARGET})
	message(FATAL_ERROR "QNX_HOST/QNX_TARGET not set, source qnxsdp-env.sh first")
endif()

set(CMAKE_SYSTEM_NAME QNX)
set(CMAKE_SYSTEM_VERSION 8.0.0)
set(CMAKE_SYSTEM_PROCESSOR aarch64le)

set(TOOLCHAIN_PREFIX $ENV{QNX_HOST}/usr/bin/ntoaarch64)

set(CMAKE_C_COMPILER ${TOOLCHAIN_PREFIX}-gcc)
set(CMAKE_CXX_COMPILER ${TOOLCHAIN_PREFIX}-g++)
set(CMAKE_ASM_COMPILER ${TOOLCHAIN_PREFIX}-gcc)

# compiler tools
foreach(tool ar gdb ld nm objcopy objdump ranlib strip)
	string(TOUPPER ${tool} TOOL)
	find_program(CMAKE_${TOOL} ${TOOLCHAIN_PREFIX}-${tool})
endforeach()
set(CMAKE_LINKER ${CMAKE_LD})

set(CMAKE_FIND_ROOT_PATH $ENV{QNX_TARGET} $ENV{QNX_TARGET}/aarch64le)
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)

# os tools
foreach(tool grep make)
	string(TOUPPER ${tool} TOOL)
	find_program(${TOOL} ${tool})
	if(NOT ${TOOL})
		message(FATAL_ERROR "could not find ${tool}")
	endif()
endforeach()
