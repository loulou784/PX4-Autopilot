/**
 * @file random.h
 *
 * getrandom() for QNX, on top of /dev/urandom.
 */

#pragma once
#pragma GCC system_header

#include <fcntl.h>
#include <sys/types.h>
#include <unistd.h>

#define GRND_NONBLOCK 0x1
#define GRND_RANDOM   0x2

static inline ssize_t getrandom(void *buf, size_t buflen, unsigned int flags)
{
	(void)flags;
	const int fd = open("/dev/urandom", O_RDONLY | O_CLOEXEC);

	if (fd < 0) {
		return -1;
	}

	const ssize_t ret = read(fd, buf, buflen);
	close(fd);
	return ret;
}
