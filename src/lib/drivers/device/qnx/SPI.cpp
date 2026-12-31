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
 * @file SPI.cpp
 *
 * Base class for devices connected via SPI, through the QNX io-spi drivers.
 *
 * io-spi has a node per chip select, /dev/io-spi/spi<bus>/<device name>. The device names are set in the configuration
 * file of the SPI driver, so a board gives the paths of its devices with BOARD_SPI_DEVICE_PATH(bus, chip_select).
 */

#include "SPI.hpp"

#if defined(CONFIG_SPI)

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <string.h>
#include <unistd.h>

#include <hw/io-spi.h>
#include <sys/uio.h>

#include <px4_platform_common/i2c_spi_buses.h>
#include <px4_platform_common/px4_config.h>

namespace device
{

// The longest exchange that is supported with only one of send and recv
static constexpr unsigned MAX_HALF_DUPLEX = 2048;

static constexpr int MAX_BUS = 8;

struct SPIBusState {
	pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	uint32_t frequency{0};			///< clock that this process set last on the bus, 0: not known
	uint8_t discard[MAX_HALF_DUPLEX] {};	///< received bytes that nobody wants
};

static SPIBusState bus_state[MAX_BUS];
static const uint8_t zeros[MAX_HALF_DUPLEX] {};

SPI::SPI(uint8_t device_type, const char *name, int bus, uint32_t device, enum spi_mode_e mode, uint32_t frequency) :
	Device(name),
	_device(device),
	_mode(mode),
	_frequency(frequency)
{
	_device_id.devid_s.devtype = device_type;
	// fill in _device_id fields for a SPI device
	_device_id.devid_s.bus_type = DeviceBusType_SPI;
	_device_id.devid_s.bus = bus;
	_device_id.devid_s.address = (uint8_t)device;
}

SPI::SPI(const I2CSPIDriverConfig &config)
	: SPI(config.devid_driver_index, config.module_name, config.bus, config.spi_devid, config.spi_mode,
	      config.bus_frequency)
{
	set_external(config.external);
}

SPI::~SPI()
{
	if (_fd >= 0) {
		::close(_fd);
		_fd = -1;
	}
}

int
SPI::init()
{
	if (get_device_bus() >= MAX_BUS) {
		return -EINVAL;
	}

	// Open the actual SPI device
	char dev_path[48];
#if defined(BOARD_SPI_DEVICE_PATH)
	const char *path = BOARD_SPI_DEVICE_PATH(get_device_bus(), PX4_SPI_DEV_ID(_device));

	if (path == nullptr) {
		PX4_ERR("no path for SPI bus %d device %d", get_device_bus(), (int)PX4_SPI_DEV_ID(_device));
		return PX4_ERROR;
	}

	snprintf(dev_path, sizeof(dev_path), "%s", path);
#else
	snprintf(dev_path, sizeof(dev_path), "/dev/io-spi/spi%i/dev%i", get_device_bus(), (int)PX4_SPI_DEV_ID(_device));
#endif
	DEVICE_DEBUG("%s", dev_path);

	if (_fd < 0) {
		_fd = ::open(dev_path, O_RDWR | O_CLOEXEC);
	}

	if (_fd < 0) {
		PX4_ERR("could not open %s (%s)", dev_path, strerror(errno));
		return PX4_ERROR;
	}

	/* call the probe function to check whether the device is present */
	int ret = probe();

	if (ret != OK) {
		DEVICE_DEBUG("probe failed");
		return ret;
	}

	/* do base class init, which will create the device node, etc. */
	ret = Device::init();

	if (ret != OK) {
		DEVICE_DEBUG("init failed");
		return ret;
	}

	/* tell the world where we are */
	DEVICE_DEBUG("on SPI bus %d at %d (%u KHz)", get_device_bus(), PX4_SPI_DEV_ID(_device), _frequency / 1000);

	return PX4_OK;
}

int
SPI::configure(uint32_t &bus_frequency)
{
	if (_configured_frequency == _frequency && _configured_mode == _mode && bus_frequency == _frequency) {
		return EOK;
	}

	spi_cfg_t cfg{};
	cfg.mode = SPI_MODE_WORD_WIDTH_8 | SPI_MODE_BODER_MSB;
	cfg.mode |= (_mode == SPIDEV_MODE1 || _mode == SPIDEV_MODE3) ? SPI_MODE_CPHA_1 : SPI_MODE_CPHA_0;
	cfg.mode |= (_mode == SPIDEV_MODE2 || _mode == SPIDEV_MODE3) ? SPI_MODE_CPOL_1 : SPI_MODE_CPOL_0;

	int ret = EOK;

	// All chip selects of a controller share one clock, and spi-bcm2711 only sets it if the rate of the configured
	// device changes. After another device changed the clock, set another rate first to have it set again.
	if (bus_frequency != _frequency && (_configured_frequency == 0 || _configured_frequency == _frequency)) {
		cfg.clock_rate = (_frequency > 1000000) ? _frequency / 2 : _frequency * 2;
		ret = devctl(_fd, DCMD_SPI_SET_CONFIG, &cfg, sizeof(cfg), nullptr);
	}

	if (ret == EOK) {
		cfg.clock_rate = _frequency;
		ret = devctl(_fd, DCMD_SPI_SET_CONFIG, &cfg, sizeof(cfg), nullptr);
	}

	if (ret == EOK) {
		_configured_mode = _mode;
		_configured_frequency = _frequency;
		bus_frequency = _frequency;

	} else {
		_configured_frequency = 0;
		bus_frequency = 0;
	}

	return ret;
}

int
SPI::exchange(const void *send, void *recv, unsigned nbytes)
{
	if (((send == nullptr) && (recv == nullptr)) || nbytes == 0 || nbytes > SPI_BUF_MAX_64K) {
		return -EINVAL;
	}

	if (((send == nullptr) || (recv == nullptr)) && nbytes > MAX_HALF_DUPLEX) {
		return -EINVAL;
	}

	if (_fd < 0) {
		return -ENODEV;
	}

	SPIBusState &bus = bus_state[get_device_bus()];

	spi_xchng_t header{};
	header.nbytes = nbytes;

	iov_t send_iov[2];
	iov_t recv_iov[2];
	SETIOV(&send_iov[0], &header, sizeof(header));
	SETIOV(&send_iov[1], (send != nullptr) ? const_cast<void *>(send) : const_cast<uint8_t *>(zeros), nbytes);
	SETIOV(&recv_iov[0], &header, sizeof(header));
	SETIOV(&recv_iov[1], (recv != nullptr) ? recv : bus.discard, nbytes);

	// Drivers of a bus run on one work queue, but the clock setting must also hold if one does not.
	pthread_mutex_lock(&bus.mutex);

	int ret = configure(bus.frequency);

	if (ret == EOK) {
		// the driver holds the chip select during the exchange. send and recv can be the same buffer: the driver
		// has copied all of the message before it replies.
		ret = devctlv(_fd, DCMD_SPI_DATA_XCHNG, 2, 2, send_iov, recv_iov, nullptr);
	}

	pthread_mutex_unlock(&bus.mutex);

	// devctl() returns the error instead of setting errno
	if (ret != EOK) {
		DEVICE_DEBUG("transfer failed (%s)", strerror(ret));
		return -ret;
	}

	return PX4_OK;
}

int
SPI::transfer(uint8_t *send, uint8_t *recv, unsigned len)
{
	return exchange(send, recv, len);
}

int
SPI::transferhword(uint16_t *send, uint16_t *recv, unsigned len)
{
	// Send the words as bytes, most significant byte first, as a 16 bit transfer does on the wire
	static constexpr unsigned MAX_WORDS = 64;
	uint8_t buffer[2 * MAX_WORDS] {};

	if (((send == nullptr) && (recv == nullptr)) || len > MAX_WORDS) {
		return -EINVAL;
	}

	for (unsigned i = 0; i < len; i++) {
		const uint16_t word = (send != nullptr) ? send[i] : 0;
		buffer[2 * i] = word >> 8;
		buffer[2 * i + 1] = word & 0xFF;
	}

	const int ret = exchange(buffer, buffer, 2 * len);

	if (ret == PX4_OK && recv != nullptr) {
		for (unsigned i = 0; i < len; i++) {
			recv[i] = (buffer[2 * i] << 8) | buffer[2 * i + 1];
		}
	}

	return ret;
}

} // namespace device

#endif // CONFIG_SPI
