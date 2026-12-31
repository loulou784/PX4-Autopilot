px4_add_module(
	MODULE systemcmds__dyn
	MAIN dyn
	SRCS
		dyn.cpp
	)

if(NOT QNXNTO) # part of libc on QNX
	target_link_libraries(systemcmds__dyn PUBLIC dl)
endif()
