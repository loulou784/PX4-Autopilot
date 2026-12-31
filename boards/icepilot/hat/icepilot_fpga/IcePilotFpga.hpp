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
 * @file IcePilotFpga.hpp
 *
 * Driver for the FPGA of the IcePilot HAT: 16 PWM outputs, PPM RC input, safety button and LED, RGB LED and buzzer.
 *
 * The registers are described in gateware/docs/spi-protocol.md, protocol version 2.x.
 */

#pragma once

#include <drivers/device/spi.h>
#include <drivers/drv_hrt.h>
#include <lib/led/led.h>
#include <lib/mixer_module/mixer_module.hpp>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/module.h>
#include <uORB/PublicationMulti.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/input_rc.h>
#include <uORB/topics/parameter_update.h>

using namespace time_literals;

/**
 * Register access. All registers are 16 bits, little-endian on the bus, and the address increments by itself.
 */
class IcePilotFpgaRegisters : public device::SPI
{
public:
	enum Register : uint8_t {
		ID_LO       = 0x00,
		ID_HI       = 0x01,
		VERSION     = 0x02,
		SCRATCH     = 0x03,
		STATUS      = 0x04,
		CONTROL     = 0x05,
		LEDS        = 0x06,
		BUZZER      = 0x07,
		CLK_CNT_LO  = 0x08,
		BUILD_ID    = 0x0F,
		CH1         = 0x10,
		RCIN_STATUS = 0x20,
	};

	enum StatusBit : uint16_t {
		STATUS_SAFETY_SW      = 1 << 0,
		STATUS_WDT_TRIPPED    = 1 << 1,
		STATUS_SERVO_OE       = 1 << 2,
		STATUS_VALUES_WRITTEN = 1 << 3,
		STATUS_CLK_INTERNAL   = 1 << 4,
		STATUS_VALID_MASK     = 0x001F,
	};

	static constexpr unsigned MAX_REGISTERS = 32;

	IcePilotFpgaRegisters();

	int init() override { return SPI::init(); }

	int read(uint8_t reg, uint16_t *values, unsigned count);
	int write(uint8_t reg, const uint16_t *values, unsigned count);

	/// Transfer to the configuration flash, while the FPGA is in reset
	int exchange(uint8_t *buffer, unsigned length) { return transfer(buffer, buffer, length); }

	/// The SPI driver works, even if the FPGA does not answer
	bool available() const { return _available; }

	uint16_t version() const { return _version; }
	uint16_t buildId() const { return _build_id; }

protected:
	int probe() override;

private:
	bool _available{false};
	uint16_t _version{0};
	uint16_t _build_id{0};
};

class IcePilotFpga : public ModuleBase, public OutputModuleInterface
{
public:
	static Descriptor desc;

	IcePilotFpga();
	~IcePilotFpga() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	/** @see ModuleBase */
	int print_status() override;

	int init();

	bool updateOutputs(float outputs[MAX_ACTUATORS], unsigned num_outputs, unsigned num_control_groups_updated) override;

private:
	static constexpr unsigned NUM_CHANNELS = 16;
	static constexpr hrt_abstime RUN_INTERVAL{5_ms};
	static constexpr hrt_abstime RC_LOST_TIMEOUT{500_ms};

	// The FPGA counts its microseconds with this clock, but its internal oscillator is only accurate to a few percent
	static constexpr float NOMINAL_CLOCK_HZ = 48e6f;
	static constexpr hrt_abstime CLOCK_FIRST_WINDOW{1_s};
	static constexpr hrt_abstime CLOCK_WINDOW{10_s};

	void Run() override;

	bool gatewareMatches() const;
	void readStatus();
	void writeOutputs();
	void writeControls();
	void readRc(const hrt_abstime &now);
	void measureClock();
	void updateRgbLed();

	IcePilotFpgaRegisters _fpga{};

	MixingOutput _mixing_output{"HAT", NUM_CHANNELS, *this, MixingOutput::SchedulingPolicy::Disabled, false};

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::PublicationMulti<input_rc_s> _input_rc_pub{ORB_ID(input_rc)};

	LedController _led_controller{};
	uint16_t _rgb_leds{0};

	uint16_t _outputs[NUM_CHANNELS] {};	///< pulse widths [us], 0: no pulses

	uint16_t _status{0};
	uint16_t _written_controls[3] {};	///< CONTROL, LEDS and BUZZER as last written
	bool _controls_valid{false};		///< _written_controls are what the FPGA has
	bool _outputs_written{false};

	uint16_t _rc_values[NUM_CHANNELS] {};
	uint8_t _rc_channels{0};
	uint8_t _rc_counter{0};
	uint16_t _rc_frames{0};
	hrt_abstime _rc_last_frame{0};
	hrt_abstime _rc_last_publish{0};
	uint8_t _cycle{0};

	float _clock_scale{1.f};		///< FPGA microseconds per microsecond
	bool _clock_valid{false};
	uint32_t _clock_reference_count{0};
	hrt_abstime _clock_reference_time{0};
	hrt_abstime _clock_last_sample{0};

	perf_counter_t _cycle_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};
	perf_counter_t _interval_perf{perf_alloc(PC_INTERVAL, MODULE_NAME": interval")};
	perf_counter_t _comms_errors{perf_alloc(PC_COUNT, MODULE_NAME": comms errors")};
	perf_counter_t _fpga_resets{perf_alloc(PC_COUNT, MODULE_NAME": FPGA resets")};
};
