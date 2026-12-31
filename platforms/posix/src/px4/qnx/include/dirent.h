/**
 * @file dirent.h
 *
 * struct dirent has no d_type on QNX. Provide the type constants for code that gets the type from stat().
 */

#pragma once
#pragma GCC system_header

#include_next <dirent.h>

#define DT_UNKNOWN 0
#define DT_DIR     4
#define DT_REG     8
#define DT_LNK     10
