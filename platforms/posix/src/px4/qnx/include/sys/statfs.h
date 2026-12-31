/**
 * @file statfs.h
 *
 * QNX only has the POSIX statvfs(). Provide the subset of the Linux statfs() API that PX4 uses.
 */

#pragma once
#pragma GCC system_header

#include <sys/statvfs.h>

struct statfs {
	unsigned long f_bsize;
	fsblkcnt_t f_blocks;
	fsblkcnt_t f_bfree;
	fsblkcnt_t f_bavail;
};

static inline int statfs(const char *path, struct statfs *buf)
{
	struct statvfs vfs;
	const int ret = statvfs(path, &vfs);

	if (ret == 0) {
		// statvfs() counts blocks in units of f_frsize, not f_bsize
		buf->f_bsize = vfs.f_frsize;
		buf->f_blocks = vfs.f_blocks;
		buf->f_bfree = vfs.f_bfree;
		buf->f_bavail = vfs.f_bavail;
	}

	return ret;
}
