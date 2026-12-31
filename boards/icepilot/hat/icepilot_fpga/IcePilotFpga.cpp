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

#include "IcePilotFpga.hpp"
#include "IcePilotFlash.hpp"

#include <board_config.h>
#include <mathlib/mathlib.h>

// The protocol allows up to 8 MHz. 7.8125 MHz is the 500 MHz clock of the SPI controller / 64.
static constexpr uint32_t SPI_FREQUENCY = 7812500;
static constexpr int SPI_BUS = 6;
static constexpr int SPI_CHIP_SELECT = 0;

static constexpr uint8_t PROTOCOL_MAJOR = 2;

IcePilotFpgaRegisters::IcePilotFpgaRegisters() :
	SPI(DRV_DEVTYPE_UNUSED, "icepilot_fpga", SPI_BUS, PX4_SPIDEV_ID(PX4_SPI_DEVICE_ID, SPI_CHIP_SELECT), SPIDEV_MODE0,
	    SPI_FREQUENCY)
{
}

int IcePilotFpgaRegisters::read(uint8_t reg, uint16_t *values, unsigned count)
{
	uint8_t buffer[1 + 2 * MAX_REGISTERS] {};

	if (count > MAX_REGISTERS) {
		return -EINVAL;
	}

	buffer[0] = 0x80 | reg;
	const int ret = transfer(buffer, buffer, 1 + 2 * count);

	if (ret == PX4_OK) {
		for (unsigned i = 0; i < count; i++) {
			values[i] = buffer[1 + 2 * i] | (buffer[2 + 2 * i] << 8);
		}
	}

	return ret;
}

int IcePilotFpgaRegisters::write(uint8_t reg, const uint16_t *values, unsigned count)
{
	uint8_t buffer[1 + 2 * MAX_REGISTERS];

	if (count > MAX_REGISTERS) {
		return -EINVAL;
	}

	buffer[0] = reg;

	for (unsigned i = 0; i < count; i++) {
		buffer[1 + 2 * i] = values[i] & 0xFF;
		buffer[2 + 2 * i] = values[i] >> 8;
	}

	return transfer(buffer, nullptr, 1 + 2 * count);
}

int IcePilotFpgaRegisters::probe()
{
	uint16_t id[3] {};
	_version = 0;
	_build_id = 0;

	if (read(ID_LO, id, 3) != PX4_OK) {
		PX4_ERR("no answer from the SPI driver");
		return PX4_ERROR;
	}

	_available = true;

	// "ICEP"
	if (id[0] != 0x4349 || id[1] != 0x5045) {
		PX4_ERR("FPGA not found (ID %04x %04x), is it configured?", id[0], id[1]);
		return PX4_ERROR;
	}

	_version = id[2];

	if ((_version >> 8) != PROTOCOL_MAJOR) {
		PX4_ERR("FPGA protocol %u.%u, but this driver needs %u.x", _version >> 8, _version & 0xFF, PROTOCOL_MAJOR);
		return PX4_ERROR;
	}

	// check the other direction
	static constexpr uint16_t PATTERNS[] {0xA55A, 0x5AA5};

	for (const uint16_t pattern : PATTERNS) {
		uint16_t value = 0;

		if (write(SCRATCH, &pattern, 1) != PX4_OK || read(SCRATCH, &value, 1) != PX4_OK || value != pattern) {
			PX4_ERR("FPGA link test failed: wrote %04x, read %04x", pattern, value);
			return PX4_ERROR;
		}
	}

	return read(BUILD_ID, &_build_id, 1);
}

ModuleBase::Descriptor IcePilotFpga::desc{task_spawn, custom_command, print_usage};

IcePilotFpga::IcePilotFpga() :
	OutputModuleInterface(MODULE_NAME, px4::wq_configurations::hp_default)
{
}

IcePilotFpga::~IcePilotFpga()
{
	perf_free(_cycle_perf);
	perf_free(_interval_perf);
	perf_free(_comms_errors);
	perf_free(_fpga_resets);
}

bool IcePilotFpga::gatewareMatches() const
{
	return _fpga.version() == ICEPILOT_GATEWARE_VERSION && _fpga.buildId() == ICEPILOT_GATEWARE_BUILD_ID;
}

int IcePilotFpga::init()
{
	int ret = _fpga.init();

	if (_fpga.available() && (ret != PX4_OK || !gatewareMatches())) {
		if (ret == PX4_OK) {
			PX4_WARN("FPGA has gateware %04x build %04x, this PX4 has %04x build %04x", _fpga.version(), _fpga.buildId(),
				 ICEPILOT_GATEWARE_VERSION, ICEPILOT_GATEWARE_BUILD_ID);
		}

		IcePilotFlash flash{_fpga};
		const int update_ret = flash.update();

		if (update_ret == PX4_OK) {
			ret = _fpga.init();

		} else if (update_ret != -EBUSY) {
			// the FPGA is in reset
			return PX4_ERROR;
		}
	}

	if (ret != PX4_OK) {
		return ret;
	}

	PX4_INFO("FPGA protocol %u.%u, build %04x", _fpga.version() >> 8, _fpga.version() & 0xFF, _fpga.buildId());

	if (!gatewareMatches()) {
		PX4_WARN("the FPGA does not have the gateware of this PX4 (%04x build %04x)", ICEPILOT_GATEWARE_VERSION,
			 ICEPILOT_GATEWARE_BUILD_ID);
	}

	ChangeWorkQueue(px4::device_bus_to_wq(_fpga.get_device_id()));
	updateParams();
	ScheduleOnInterval(RUN_INTERVAL);
	return PX4_OK;
}

bool IcePilotFpga::updateOutputs(float outputs[MAX_ACTUATORS], unsigned num_outputs, unsigned num_control_groups_updated)
{
	// Written to the FPGA by Run()
	for (unsigned i = 0; i < NUM_CHANNELS; i++) {
		const bool used = (i < num_outputs) && _mixing_output.isFunctionSet(i);
		_outputs[i] = used ? math::constrain((int)lroundf(outputs[i]), 0, 2500) : 0;
	}

	return true;
}

void IcePilotFpga::Run()
{
	if (should_exit()) {
		ScheduleClear();
		_mixing_output.unregister();

		// no pulses, and the outputs high impedance
		const uint16_t off[NUM_CHANNELS] {};
		_fpga.write(IcePilotFpgaRegisters::CH1, off, NUM_CHANNELS);
		_fpga.write(IcePilotFpgaRegisters::CONTROL, off, 1);

		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_cycle_perf);
	perf_count(_interval_perf);

	if (_parameter_update_sub.updated()) {
		parameter_update_s update;
		_parameter_update_sub.copy(&update);
		updateParams();
	}

	_mixing_output.update();

	readStatus();
	writeOutputs();
	updateRgbLed();
	writeControls();

	if ((_cycle++ & 1) == 0) {
		readRc(hrt_absolute_time());
	}

	measureClock();

	_mixing_output.updateSubscriptions(false);

	perf_end(_cycle_perf);
}

void IcePilotFpga::readStatus()
{
	uint16_t status = 0;

	// The other bits are 0. An FPGA that is not configured leaves the line floating, which reads as all ones and must
	// not look like a pressed button.
	if (_fpga.read(IcePilotFpgaRegisters::STATUS, &status, 1) != PX4_OK
	    || (status & ~IcePilotFpgaRegisters::STATUS_VALID_MASK)) {
		perf_count(_comms_errors);
		icepilot_set_safety_button(false);
		return;
	}

	if (_outputs_written && !(status & IcePilotFpgaRegisters::STATUS_VALUES_WRITTEN)) {
		// The FPGA was reset: all registers have to be written again
		perf_count(_fpga_resets);
		_controls_valid = false;
		_clock_reference_time = 0;
	}

	_status = status;
	icepilot_set_safety_button(status & IcePilotFpgaRegisters::STATUS_SAFETY_SW);
}

void IcePilotFpga::writeOutputs()
{
	uint16_t values[NUM_CHANNELS];

	for (unsigned i = 0; i < NUM_CHANNELS; i++) {
		values[i] = (uint16_t)lroundf(_outputs[i] * _clock_scale);
	}

	// Always, as the FPGA stops the pulses if this is not written for 100 ms
	if (_fpga.write(IcePilotFpgaRegisters::CH1, values, NUM_CHANNELS) == PX4_OK) {
		_outputs_written = true;

	} else {
		perf_count(_comms_errors);
	}
}

void IcePilotFpga::updateRgbLed()
{
	LedControlData data{};

	if (_led_controller.update(data) != 1) {
		return;
	}

	static constexpr uint16_t RED = 1 << 1;
	static constexpr uint16_t GREEN = 1 << 2;
	static constexpr uint16_t BLUE = 1 << 3;

	// the LED is only on or off
	switch (data.leds[0].brightness > 0 ? data.leds[0].color : (uint8_t)led_control_s::COLOR_OFF) {
	case led_control_s::COLOR_RED: _rgb_leds = RED; break;

	case led_control_s::COLOR_GREEN: _rgb_leds = GREEN; break;

	case led_control_s::COLOR_BLUE: _rgb_leds = BLUE; break;

	case led_control_s::COLOR_AMBER:
	case led_control_s::COLOR_YELLOW: _rgb_leds = RED | GREEN; break;

	case led_control_s::COLOR_PURPLE: _rgb_leds = RED | BLUE; break;

	case led_control_s::COLOR_CYAN: _rgb_leds = GREEN | BLUE; break;

	case led_control_s::COLOR_WHITE: _rgb_leds = RED | GREEN | BLUE; break;

	default: _rgb_leds = 0; break;
	}
}

void IcePilotFpga::writeControls()
{
	uint16_t controls[3];

	// Output enable: the FPGA also waits for the first write of the channels
	controls[0] = 1;
	controls[1] = _rgb_leds | (icepilot_safety_led() ? 1 : 0);

	// Period of the tone. The FPGA is silent outside of 50 to 10000 us.
	const unsigned frequency = icepilot_buzzer_frequency();
	controls[2] = (frequency >= 100 && frequency <= 20000) ? (uint16_t)math::constrain(
			      lroundf(1e6f * _clock_scale / frequency), 50L, 10000L) : 0;

	if (_controls_valid && memcmp(controls, _written_controls, sizeof(controls)) == 0) {
		return;
	}

	if (_fpga.write(IcePilotFpgaRegisters::CONTROL, controls, 3) == PX4_OK) {
		memcpy(_written_controls, controls, sizeof(controls));
		_controls_valid = true;

	} else {
		_controls_valid = false;
		perf_count(_comms_errors);
	}
}

void IcePilotFpga::readRc(const hrt_abstime &now)
{
	uint16_t rc[1 + NUM_CHANNELS] {};

	if (_fpga.read(IcePilotFpgaRegisters::RCIN_STATUS, rc, 1 + NUM_CHANNELS) != PX4_OK || (rc[0] & 0x00E0)) {
		perf_count(_comms_errors);
		return;
	}

	const uint8_t channels = math::min((unsigned)(rc[0] & 0x1F), NUM_CHANNELS);
	const uint8_t counter = rc[0] >> 8;
	const bool new_frame = channels > 0 && (_rc_last_frame == 0 || counter != _rc_counter);

	if (new_frame) {
		_rc_frames += (_rc_last_frame == 0) ? 1 : (uint8_t)(counter - _rc_counter);
		_rc_counter = counter;
		_rc_channels = channels;
		_rc_last_frame = now;

		for (unsigned i = 0; i < channels; i++) {
			_rc_values[i] = (uint16_t)lroundf(rc[1 + i] / _clock_scale);
		}
	}

	if (_rc_last_frame == 0) {
		return; // no receiver so far
	}

	const bool lost = (now - _rc_last_frame) > RC_LOST_TIMEOUT;

	// keep publishing at a low rate after the signal is lost
	if (new_frame || (lost && (now - _rc_last_publish) > 100_ms)) {
		input_rc_s input_rc{};
		input_rc.timestamp_last_signal = _rc_last_frame;
		input_rc.channel_count = _rc_channels;
		input_rc.rssi = -1;
		input_rc.rc_lost = lost;
		input_rc.rc_total_frame_count = _rc_frames;
		input_rc.input_source = input_rc_s::RC_INPUT_SOURCE_PX4FMU_PPM;
		input_rc.link_quality = -1;
		input_rc.rssi_dbm = NAN;
		input_rc.link_snr = -1;
		memcpy(input_rc.values, _rc_values, _rc_channels * sizeof(_rc_values[0]));
		input_rc.timestamp = hrt_absolute_time();
		_input_rc_pub.publish(input_rc);
		_rc_last_publish = now;
	}
}

void IcePilotFpga::measureClock()
{
	const hrt_abstime start = hrt_absolute_time();

	if (_clock_reference_time != 0 && start - _clock_last_sample < 500_ms) {
		return;
	}

	_clock_last_sample = start;

	// the FPGA takes the value when the transfer starts
	uint16_t count_registers[2];

	if (_fpga.read(IcePilotFpgaRegisters::CLK_CNT_LO, count_registers, 2) != PX4_OK) {
		perf_count(_comms_errors);
		return;
	}

	const hrt_abstime end = hrt_absolute_time();

	if (end - start > 1_ms) {
		return; // interrupted: the time of the sample is not known well enough
	}

	const uint32_t count = count_registers[0] | ((uint32_t)count_registers[1] << 16);
	const hrt_abstime time = start + (end - start) / 2;

	if (_clock_reference_time != 0) {
		const hrt_abstime elapsed = time - _clock_reference_time;

		if (elapsed < (_clock_valid ? CLOCK_WINDOW : CLOCK_FIRST_WINDOW)) {
			return;
		}

		// the counter wraps after 89 s: such a long gap gives no measurement
		const float scale = (float)(count - _clock_reference_count) / (float)elapsed * 1e6f / NOMINAL_CLOCK_HZ;

		if (elapsed < 60_s && scale > 0.85f && scale < 1.15f) {
			_clock_scale = _clock_valid ? (_clock_scale + 0.3f * (scale - _clock_scale)) : scale;
			_clock_valid = true;

		} else {
			perf_count(_comms_errors);
		}
	}

	_clock_reference_count = count;
	_clock_reference_time = time;
}

int IcePilotFpga::print_status()
{
	PX4_INFO("FPGA protocol %u.%u, build %04x, clock %.3f MHz%s", _fpga.version() >> 8, _fpga.version() & 0xFF,
		 _fpga.buildId(), (double)(_clock_scale * NOMINAL_CLOCK_HZ * 1e-6f), _clock_valid ? "" : " (not measured yet)");
	PX4_INFO("gateware %s", gatewareMatches() ? "matches this PX4" : "differs from the one of this PX4");
	PX4_INFO("outputs %s%s, safety button %s", (_status & IcePilotFpgaRegisters::STATUS_SERVO_OE) ? "enabled" : "disabled",
		 (_status & IcePilotFpgaRegisters::STATUS_WDT_TRIPPED) ? " (watchdog)" : "",
		 (_status & IcePilotFpgaRegisters::STATUS_SAFETY_SW) ? "pressed" : "released");

	if (_rc_last_frame != 0) {
		PX4_INFO("RC: %u channels, last frame %.2f s ago", _rc_channels, (double)hrt_elapsed_time(&_rc_last_frame) * 1e-6);

	} else {
		PX4_INFO("RC: no signal");
	}

	perf_print_counter(_cycle_perf);
	perf_print_counter(_interval_perf);
	perf_print_counter(_comms_errors);
	perf_print_counter(_fpga_resets);
	_mixing_output.printStatus();
	return 0;
}

int IcePilotFpga::task_spawn(int argc, char *argv[])
{
	IcePilotFpga *instance = new IcePilotFpga();

	if (instance == nullptr) {
		PX4_ERR("alloc failed");
		return PX4_ERROR;
	}

	desc.object.store(instance);
	desc.task_id = task_id_is_work_queue;

	if (instance->init() == PX4_OK) {
		return PX4_OK;
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;
	return PX4_ERROR;
}

int IcePilotFpga::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int IcePilotFpga::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Driver for the FPGA of the IcePilot HAT: 16 PWM outputs at 50 Hz, PPM RC input, safety button and LED, RGB LED and buzzer.

At startup, it writes the gateware that is built into PX4 to the flash of the FPGA if the FPGA has another one.
This takes a few seconds, and needs the CAN driver to be stopped because that uses the same SPI bus. If it fails, the
FPGA is held in reset, and the driver does not start.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("icepilot_fpga", "driver");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int icepilot_fpga_main(int argc, char *argv[])
{
	return ModuleBase::main(IcePilotFpga::desc, argc, argv);
}
