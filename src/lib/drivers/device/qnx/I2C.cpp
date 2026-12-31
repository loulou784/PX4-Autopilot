/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file I2C.cpp
 *
 * Base class for devices connected via I2C, through the QNX i2c drivers (/dev/i2c<bus>).
 */

#include "I2C.hpp"

#if defined(CONFIG_I2C)

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <string.h>
#include <unistd.h>

#include <hw/i2c.h>
#include <sys/uio.h>

#include <px4_platform_common/i2c_spi_buses.h>

namespace device
{

static constexpr int MAX_BUS = 8;

struct I2CBusState {
	pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	uint32_t frequency{400000};	///< the i2c drivers are started with 400 kHz
};

static I2CBusState bus_state[MAX_BUS];

I2C::I2C(uint8_t device_type, const char *name, const int bus, const uint16_t address, const uint32_t frequency) :
	Device(name)
{
	// fill in _device_id fields for a I2C device
	_device_id.devid_s.devtype = device_type;
	_device_id.devid_s.bus_type = DeviceBusType_I2C;
	_device_id.devid_s.bus = bus;
	_device_id.devid_s.address = address;
	_frequency = frequency;
}

I2C::I2C(const I2CSPIDriverConfig &config)
	: I2C(config.devid_driver_index, config.module_name, config.bus, config.i2c_address, config.bus_frequency)
{
	set_external(config.external);
}

I2C::~I2C()
{
	if (_fd >= 0) {
		::close(_fd);
		_fd = -1;
	}
}

int
I2C::init()
{
	int ret = PX4_ERROR;

	if (_fd >= 0) {
		return PX4_OK;
	}

	if (get_device_bus() >= MAX_BUS) {
		return -EINVAL;
	}

	// Open the actual I2C device
	char dev_path[16] {};
	snprintf(dev_path, sizeof(dev_path), "/dev/i2c%i", get_device_bus());
	_fd = ::open(dev_path, O_RDWR | O_CLOEXEC);

	if (_fd < 0) {
		DEVICE_DEBUG("failed to init I2C");
		ret = -ENOENT;
		goto out;
	}

	{
		// The clock is a setting of the bus: run it at the speed of its slowest device.
		I2CBusState &bus = bus_state[get_device_bus()];
		pthread_mutex_lock(&bus.mutex);

		if (_frequency != 0 && _frequency < bus.frequency) {
			unsigned speed = _frequency;

			if (devctl(_fd, DCMD_I2C_SET_BUS_SPEED, &speed, sizeof(speed), nullptr) == EOK) {
				bus.frequency = _frequency;
			}
		}

		pthread_mutex_unlock(&bus.mutex);
	}

	// call the probe function to check whether the device is present
	ret = probe();

	if (ret != OK) {
		DEVICE_DEBUG("probe failed");
		goto out;
	}

	// do base class init, which will create device node, etc
	ret = Device::init();

	if (ret != OK) {
		DEVICE_DEBUG("init failed");
		goto out;
	}

	// tell the world where we are
	DEVICE_DEBUG("on I2C bus %d at 0x%02x", get_device_bus(), get_device_address());

out:

	if ((ret != OK) && !(_fd < 0)) {
		::close(_fd);
		_fd = -1;
	}

	return ret;
}

int
I2C::transfer(const uint8_t *send, const unsigned send_len, uint8_t *recv, const unsigned recv_len)
{
	if (_fd < 0) {
		PX4_ERR("I2C device not opened");
		return PX4_ERROR;
	}

	if ((send_len == 0 && recv_len == 0) || send_len > MAX_I2C_DATA_LEN || recv_len > MAX_I2C_DATA_LEN) {
		return -EINVAL;
	}

	const i2c_addr_t slave{get_device_address(), I2C_ADDRFMT_7BIT};
	unsigned retry_count = 0;
	int ret = EOK;

	do {
		iov_t send_iov[2];
		iov_t recv_iov[2];

		// devctlv() returns the error instead of setting errno
		if (send_len > 0 && recv_len > 0) {
			// a repeated start between the write and the read
			i2c_sendrecv_t header{};
			header.slave = slave;
			header.send_len = send_len;
			header.recv_len = recv_len;
			header.stop = 1;
			SETIOV(&send_iov[0], &header, sizeof(header));
			SETIOV(&send_iov[1], const_cast<uint8_t *>(send), send_len);
			SETIOV(&recv_iov[0], &header, sizeof(header));
			SETIOV(&recv_iov[1], recv, recv_len);
			ret = devctlv(_fd, DCMD_I2C_SENDRECV, 2, 2, send_iov, recv_iov, nullptr);

		} else if (send_len > 0) {
			i2c_send_t header{};
			header.slave = slave;
			header.len = send_len;
			header.stop = 1;
			SETIOV(&send_iov[0], &header, sizeof(header));
			SETIOV(&send_iov[1], const_cast<uint8_t *>(send), send_len);
			ret = devctlv(_fd, DCMD_I2C_SEND, 2, 0, send_iov, nullptr, nullptr);

		} else {
			i2c_recv_t header{};
			header.slave = slave;
			header.len = recv_len;
			header.stop = 1;
			SETIOV(&send_iov[0], &header, sizeof(header));
			SETIOV(&recv_iov[0], &header, sizeof(header));
			SETIOV(&recv_iov[1], recv, recv_len);
			ret = devctlv(_fd, DCMD_I2C_RECV, 1, 2, send_iov, recv_iov, nullptr);
		}

		if (ret != EOK) {
			DEVICE_DEBUG("I2C transfer failed (%s)", strerror(ret));
		}

	} while (ret != EOK && retry_count++ < _retries);

	return (ret == EOK) ? PX4_OK : PX4_ERROR;
}

} // namespace device

#endif // CONFIG_I2C
