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
 * @file IcePilotFlash.hpp
 *
 * Writes the gateware that is built into PX4 to the configuration flash of the FPGA (MX25L3233F), and reloads the FPGA.
 *
 * The flash is on the SPI bus of the FPGA, with a chip select of its own on a GPIO. It can only be used while the FPGA is
 * held in reset. When the reset ends, the FPGA reads its gateware from the flash, and then leaves it in deep power-down.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

class IcePilotFpgaRegisters;

class IcePilotFlash
{
public:
	IcePilotFlash(IcePilotFpgaRegisters &fpga) : _fpga(fpga) {}
	~IcePilotFlash();

	/**
	 * Write the gateware if the flash has another one, and reload the FPGA from the flash. Takes a few seconds.
	 * If this fails, the FPGA is held in reset, which disables all its outputs.
	 * @return PX4_OK if the FPGA has loaded the gateware
	 */
	int update();

private:
	enum Gpio : unsigned {
		GPIO_CRESET   = 6,	///< reset of the FPGA, active low
		GPIO_FLASH_CS = 16,
		GPIO_CDONE    = 17,	///< high when the FPGA has loaded its gateware
		GPIO_MISO     = 19,
		GPIO_MOSI     = 20,
		GPIO_SCLK     = 21,
	};

	enum GpioFunction : unsigned {	///< as the BCM2711 encodes them
		FUNCTION_INPUT  = 0,
		FUNCTION_OUTPUT = 1,
		FUNCTION_ALT3   = 7,	///< SPI6
	};

	static constexpr unsigned PAGE_SIZE = 256;
	static constexpr unsigned BLOCK_SIZE = 65536;

	bool gpioMessage(uint16_t subtype, unsigned pin, unsigned &value);
	bool gpioFunction(unsigned pin, unsigned function);
	bool gpioWrite(unsigned pin, bool high);
	bool gpioRead(unsigned pin, bool &high);

	bool holdReset();
	bool reload();
	int writeFlash();

	/// One command: the first length bytes of _buffer are sent and replaced by what was received
	bool command(unsigned length);
	bool simpleCommand(uint8_t opcode);
	void addressCommand(uint8_t opcode, uint32_t address);
	bool waitReady(unsigned timeout_ms);
	/// @return 1 if the flash has the gateware, 0 if not, or a negative error
	int compare(uint32_t &address);

	IcePilotFpgaRegisters &_fpga;
	int _gpio_fd{-1};
	uint8_t _buffer[4 + PAGE_SIZE] {};
};
