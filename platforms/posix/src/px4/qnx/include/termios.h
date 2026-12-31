/**
 * @file termios.h
 *
 * Add the Linux/BSD termios definitions that PX4 uses and QNX lacks.
 */

#pragma once
#pragma GCC system_header

#include_next <termios.h>

// hardware flow control, separate input and output flags on QNX
#ifndef CRTSCTS
// a literal because it is also used in #if, the QNX flags contain a cast
#define CRTSCTS 0x00000003 // IHFLOW | OHFLOW
#endif

// QNX baud rate constants are the plain rate
#ifndef B230400
#define B230400 230400
#endif
