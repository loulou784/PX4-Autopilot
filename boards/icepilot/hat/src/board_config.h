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
 * @file board_config.h
 *
 * IcePilot HAT (rev A) on a Raspberry Pi 4 with QNX
 */

#pragma once

#define BOARD_OVERRIDE_UUID "ICEPILOT00000000" // must be of length 16
#define PX4_SOC_ARCH_ID     PX4_SOC_ARCH_ID_RPI

// I2C
#define CONFIG_I2C 1
#define PX4_NUMBER_I2C_BUSES    2

// SPI
#define CONFIG_SPI 1
#define BOARD_SPI_DEVICE_PATH(bus, chip_select) icepilot_spi_device_path(bus, chip_select)

// ADS1115: AIN0 and AIN1 are the POWER connector, AIN2 is the 5V rail and AIN3 the servo rail, both divided by 2
#define ADC_BATTERY_VOLTAGE_CHANNEL	0
#define ADC_BATTERY_CURRENT_CHANNEL	1

// On the FPGA
#define BOARD_SAFETY_BUTTON()		icepilot_safety_button()
#define BOARD_SAFETY_LED(on_true)	icepilot_set_safety_led(on_true)

#include <stdbool.h>
#include <sys/cdefs.h>

__BEGIN_DECLS
const char *icepilot_spi_device_path(int bus, int chip_select);
bool icepilot_safety_button(void);
void icepilot_set_safety_button(bool pressed);
void icepilot_set_safety_led(bool on);
bool icepilot_safety_led(void);
unsigned icepilot_buzzer_frequency(void);
__END_DECLS

#include <system_config.h>
#include <px4_platform_common/board_common.h>
