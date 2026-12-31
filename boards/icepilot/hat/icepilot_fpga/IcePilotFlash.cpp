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

#include "IcePilotFlash.hpp"
#include "IcePilotFpga.hpp"

#include <errno.h>
#include <fcntl.h>
#include <initializer_list>
#include <string.h>
#include <sys/iomgr.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#include <unistd.h>

#include <px4_platform_common/log.h>
#include <px4_platform_common/time.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/actuator_armed.h>

// The gateware, from the shared repository. The symbols are global because the address of a local one would become
// that of the section.
asm(".pushsection .rodata\n"
    ".global icepilot_gateware_start, icepilot_gateware_end\n"
    ".hidden icepilot_gateware_start, icepilot_gateware_end\n"
    ".balign 8\n"
    "icepilot_gateware_start:\n"
    ".incbin \"" ICEPILOT_GATEWARE_FILE "\"\n"
    "icepilot_gateware_end:\n"
    ".byte 0\n"
    ".popsection\n");

extern "C" const uint8_t icepilot_gateware_start[];
extern "C" const uint8_t icepilot_gateware_end[];

// The CAN controller is on the same bus. Its driver sends whenever it wants, also while the flash is selected: the
// flash would take that as commands.
static constexpr const char *CAN_DRIVER_PATH = "/dev/can1";

// Messages of rpi_gpio, from rpi_gpio.h in the QNX hardware component samples, which is not part of the SDP
static constexpr const char *RPI_GPIO_PATH = "/dev/gpio/msg";
static constexpr uint16_t RPI_GPIO_IOMGR = _IOMGR_PRIVATE_BASE + 35;

enum RpiGpioSubtype : uint16_t {
	RPI_GPIO_SET_SELECT = 0,
	RPI_GPIO_WRITE      = 2,
	RPI_GPIO_READ       = 3,
};

struct rpi_gpio_msg_t {
	struct _io_msg hdr;
	unsigned gpio;
	unsigned value;
};

enum FlashCommand : uint8_t {
	FLASH_PAGE_PROGRAM = 0x02,
	FLASH_READ         = 0x03,
	FLASH_READ_STATUS  = 0x05,
	FLASH_WRITE_ENABLE = 0x06,
	FLASH_JEDEC_ID     = 0x9F,
	FLASH_WAKE_UP      = 0xAB,
	FLASH_BLOCK_ERASE  = 0xD8,
};

static constexpr uint8_t FLASH_STATUS_BUSY = 1 << 0;
static constexpr uint8_t FLASH_STATUS_WRITE_ENABLED = 1 << 1;

static constexpr unsigned ERASE_TIMEOUT_MS = 3000;	// 2 s at most for a block
static constexpr unsigned PROGRAM_TIMEOUT_MS = 20;	// 3 ms at most for a page
static constexpr unsigned LOAD_TIMEOUT_MS = 500;	// takes about 50 ms
static constexpr int ATTEMPTS = 3;

IcePilotFlash::~IcePilotFlash()
{
	if (_gpio_fd >= 0) {
		::close(_gpio_fd);
	}
}

bool IcePilotFlash::gpioMessage(uint16_t subtype, unsigned pin, unsigned &value)
{
	rpi_gpio_msg_t msg{};
	msg.hdr.type = _IO_MSG;
	msg.hdr.subtype = subtype;
	msg.hdr.mgrid = RPI_GPIO_IOMGR;
	msg.gpio = pin;
	msg.value = value;

	if (MsgSend(_gpio_fd, &msg, sizeof(msg), &msg, (subtype == RPI_GPIO_READ) ? sizeof(msg) : 0) == -1) {
		PX4_ERR("GPIO %u failed (%s)", pin, strerror(errno));
		return false;
	}

	value = msg.value;
	return true;
}

bool IcePilotFlash::gpioFunction(unsigned pin, unsigned function)
{
	return gpioMessage(RPI_GPIO_SET_SELECT, pin, function);
}

bool IcePilotFlash::gpioWrite(unsigned pin, bool high)
{
	unsigned value = high;
	return gpioMessage(RPI_GPIO_WRITE, pin, value);
}

bool IcePilotFlash::gpioRead(unsigned pin, bool &high)
{
	unsigned value = 0;
	const bool ok = gpioMessage(RPI_GPIO_READ, pin, value);
	high = value != 0;
	return ok;
}

bool IcePilotFlash::holdReset()
{
	// rpi_gpio only writes to pins that are outputs
	return gpioFunction(GPIO_CRESET, FUNCTION_OUTPUT) && gpioWrite(GPIO_CRESET, false);
}

bool IcePilotFlash::reload()
{
	// The FPGA reads the flash itself: release the bus and the chip select, which the board pulls up. If that was low, the
	// FPGA would wait to get its gateware from the Pi.
	bool ok = holdReset();

	for (unsigned pin : {GPIO_FLASH_CS, GPIO_MISO, GPIO_MOSI, GPIO_SCLK}) {
		ok = gpioFunction(pin, FUNCTION_INPUT) && ok;
	}

	px4_usleep(2000);

	bool in_reset = false;
	bool done = false;
	unsigned time_ms = 0;
	ok = ok && gpioFunction(GPIO_CDONE, FUNCTION_INPUT) && gpioRead(GPIO_CDONE, in_reset);

	if (ok && in_reset) {
		PX4_ERR("FPGA does not react to its reset");
		ok = false;
	}

	if (ok) {
		// pulled up by the board
		ok = gpioFunction(GPIO_CRESET, FUNCTION_INPUT);
		const hrt_abstime start = hrt_absolute_time();

		while (ok && !done && time_ms < LOAD_TIMEOUT_MS) {
			px4_usleep(1000);
			ok = gpioRead(GPIO_CDONE, done);
			time_ms = hrt_elapsed_time(&start) / 1000;
		}

		// the gateware starts a few clocks later
		px4_usleep(5000);
	}

	if (!done) {
		PX4_ERR("FPGA did not load its gateware");
		holdReset();
	}

	for (unsigned pin : {GPIO_MISO, GPIO_MOSI, GPIO_SCLK}) {
		ok = gpioFunction(pin, FUNCTION_ALT3) && ok;
	}

	if (done && ok) {
		PX4_INFO("FPGA loaded in %u ms", time_ms);
	}

	return done && ok;
}

bool IcePilotFlash::command(unsigned length)
{
	if (!gpioWrite(GPIO_FLASH_CS, false)) {
		return false;
	}

	const bool ok = _fpga.exchange(_buffer, length) == PX4_OK;
	return gpioWrite(GPIO_FLASH_CS, true) && ok;
}

bool IcePilotFlash::simpleCommand(uint8_t opcode)
{
	_buffer[0] = opcode;
	return command(1);
}

void IcePilotFlash::addressCommand(uint8_t opcode, uint32_t address)
{
	_buffer[0] = opcode;
	_buffer[1] = address >> 16;
	_buffer[2] = address >> 8;
	_buffer[3] = address;
}

bool IcePilotFlash::waitReady(unsigned timeout_ms)
{
	const hrt_abstime start = hrt_absolute_time();

	do {
		_buffer[0] = FLASH_READ_STATUS;
		_buffer[1] = 0;

		if (!command(2)) {
			return false;
		}

		if (!(_buffer[1] & FLASH_STATUS_BUSY)) {
			// this bit is still set if the flash has ignored the command
			return !(_buffer[1] & FLASH_STATUS_WRITE_ENABLED);
		}

		px4_usleep(200);
	} while (hrt_elapsed_time(&start) < timeout_ms * 1000ull);

	return false;
}

int IcePilotFlash::compare(uint32_t &address)
{
	const uint32_t size = icepilot_gateware_end - icepilot_gateware_start;

	for (address = 0; address < size; address += PAGE_SIZE) {
		const unsigned length = math::min(size - address, (uint32_t)PAGE_SIZE);
		addressCommand(FLASH_READ, address);
		memset(&_buffer[4], 0, length);

		if (!command(4 + length)) {
			return -EIO;
		}

		if (memcmp(&_buffer[4], &icepilot_gateware_start[address], length) != 0) {
			return 0;
		}
	}

	return 1;
}

int IcePilotFlash::writeFlash()
{
	const uint32_t size = icepilot_gateware_end - icepilot_gateware_start;

	if (size == 0) {
		PX4_ERR("no gateware in this PX4");
		return -EINVAL;
	}

	// The pins of the FPGA are high impedance during its reset
	if (!holdReset() || !gpioFunction(GPIO_FLASH_CS, FUNCTION_OUTPUT) || !gpioWrite(GPIO_FLASH_CS, true)) {
		return -EIO;
	}

	px4_usleep(1000);

	if (!simpleCommand(FLASH_WAKE_UP)) {
		return -EIO;
	}

	px4_usleep(100);

	memset(_buffer, 0, 4);
	_buffer[0] = FLASH_JEDEC_ID;

	if (!command(4)) {
		return -EIO;
	}

	// the last byte is the logarithm of the size
	const uint8_t id[3] {_buffer[1], _buffer[2], _buffer[3]};

	if (id[0] == 0x00 || id[0] == 0xFF || id[2] < 17 || id[2] > 24) {
		PX4_ERR("no usable flash (ID %02x %02x %02x)", id[0], id[1], id[2]);
		return -ENODEV;
	}

	uint32_t address = 0;
	int same = compare(address);

	if (same < 0) {
		return same;
	}

	if (same) {
		PX4_INFO("the flash already has this gateware");
		return PX4_OK;
	}

	PX4_INFO("writing %u bytes to the flash (ID %02x %02x %02x)", (unsigned)size, id[0], id[1], id[2]);

	for (address = 0; address < size; address += BLOCK_SIZE) {
		if (!simpleCommand(FLASH_WRITE_ENABLE)) {
			return -EIO;
		}

		addressCommand(FLASH_BLOCK_ERASE, address);

		if (!command(4) || !waitReady(ERASE_TIMEOUT_MS)) {
			PX4_ERR("flash erase failed at 0x%05x", (unsigned)address);
			return -EIO;
		}
	}

	for (address = 0; address < size; address += PAGE_SIZE) {
		const unsigned length = math::min(size - address, (uint32_t)PAGE_SIZE);

		if (!simpleCommand(FLASH_WRITE_ENABLE)) {
			return -EIO;
		}

		addressCommand(FLASH_PAGE_PROGRAM, address);
		memcpy(&_buffer[4], &icepilot_gateware_start[address], length);

		if (!command(4 + length) || !waitReady(PROGRAM_TIMEOUT_MS)) {
			PX4_ERR("flash write failed at 0x%05x", (unsigned)address);
			return -EIO;
		}
	}

	same = compare(address);

	if (same != 1) {
		PX4_ERR("flash verification failed at 0x%05x", (unsigned)address);
		return -EIO;
	}

	PX4_INFO("flash written and verified");
	return PX4_OK;
}

int IcePilotFlash::update()
{
	actuator_armed_s armed{};
	uORB::Subscription{ORB_ID(actuator_armed)}.copy(&armed);

	if (armed.armed) {
		PX4_ERR("not writing the FPGA flash while armed");
		return -EBUSY;
	}

	if (access(CAN_DRIVER_PATH, F_OK) == 0) {
		PX4_ERR("not writing the FPGA flash while the CAN driver uses the same bus. Stop it first: slay dev-can-mcp251xfd");
		return -EBUSY;
	}

	if (_gpio_fd < 0) {
		_gpio_fd = ::open(RPI_GPIO_PATH, O_RDWR | O_CLOEXEC);
	}

	if (_gpio_fd < 0) {
		PX4_ERR("could not open %s (%s)", RPI_GPIO_PATH, strerror(errno));
		return -ENODEV;
	}

	for (int attempt = 1; attempt <= ATTEMPTS; attempt++) {
		if (writeFlash() == PX4_OK && reload()) {
			return PX4_OK;
		}

		PX4_ERR("attempt %d of %d to update the FPGA failed", attempt, ATTEMPTS);
	}

	// no gateware that can be trusted: keep all outputs off
	holdReset();
	gpioFunction(GPIO_FLASH_CS, FUNCTION_INPUT);
	PX4_ERR("FPGA held in reset: no outputs, RC input, safety button or buzzer");
	return PX4_ERROR;
}
