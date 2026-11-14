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
 * @file SSD1306.hpp
 *
 * Status display driver for 128x64 SSD1306 / SSD1315 OLED modules on I2C.
 *
 * The screen holds 8 text lines of 21 characters. Text is rebuilt from uORB
 * twice a second, and at most one changed line (one display page) is sent per
 * 50 ms cycle, in transfers of 32 columns (39 bytes). PX4 buses run at
 * 100 kHz unless the board raises them, where a transfer takes about 3.6 ms:
 * well inside NuttX's per-transfer I2C timeout (10 ms on fmu-v3,
 * CONFIG_STM32_I2CTIMEOTICKS), which cut off whole-page transfers (136 bytes,
 * about 12 ms) and left the right edge of the screen unwritten. 32-column
 * blocks that did not change are not sent.
 */

#pragma once

#include <drivers/device/i2c.h>
#include <drivers/drv_hrt.h>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/i2c_spi_buses.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/cpuload.h>
#include <uORB/topics/estimator_status_flags.h>
#include <uORB/topics/register_ext_component_reply.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/vehicle_status.h>

#include "text_page.hpp"

using namespace time_literals;

class SSD1306 : public device::I2C, public I2CSPIDriver<SSD1306>
{
public:
	static constexpr uint8_t I2C_ADDRESS_DEFAULT = 0x3C;
	static constexpr uint8_t I2C_ADDRESS_ALTERNATE = 0x3D;

	explicit SSD1306(const I2CSPIDriverConfig &config);
	~SSD1306() override;

	static void print_usage();

	int init() override;
	void print_status() override;
	void RunImpl();

	int8_t get_i2c_address() override { return get_device_address(); }

private:
	struct Line {
		char text[ssd1306::COLS + 1];
		bool inverted;
	};

	int probe() override;

	int send_init_sequence();
	int write_page(int page, bool full);
	int write_columns(int page, int column, const uint8_t *data, int count);

	void update_text(hrt_abstime now);
	void update_external_mode_names();
	const char *mode_name(uint8_t nav_state);
	void set_line(int line, bool inverted, const char *fmt, ...) __attribute__((format(printf, 4, 5)));

	static constexpr hrt_abstime RUN_INTERVAL{50_ms};       ///< one page write at most per cycle
	static constexpr hrt_abstime TEXT_INTERVAL{500_ms};     ///< text refresh period
	static constexpr hrt_abstime REINIT_INTERVAL{10_s};     ///< recovers a display that lost power
	static constexpr hrt_abstime INIT_RETRY_INTERVAL{1_s};
	static constexpr int MAX_CONSECUTIVE_ERRORS{3};
	static constexpr int CHUNK_COLUMNS{32};                 ///< columns per I2C transfer
	static constexpr int NUM_EXTERNAL_MODES{vehicle_status_s::NAVIGATION_STATE_EXTERNAL8 - vehicle_status_s::NAVIGATION_STATE_EXTERNAL1 + 1};

	bool _flip{false};
	bool _display_ready{false};
	int _consecutive_errors{0};
	int _next_page{0};
	uint8_t _force_mask{0xFF};      ///< pages to resend regardless of content
	hrt_abstime _next_init{0};
	hrt_abstime _next_text{0};

	Line _wanted[ssd1306::PAGES] {};
	Line _shown[ssd1306::PAGES] {};

	// One page as wanted and as last shown, to send only the 32-column blocks that differ.
	uint8_t _page_wanted[ssd1306::WIDTH] {};
	uint8_t _page_shown[ssd1306::WIDTH] {};
	// Transfer buffer: 3 addressing commands (each with a control byte), a data control byte, one block.
	uint8_t _tx[7 + CHUNK_COLUMNS] {};
	char _mode_buf[ssd1306::COLS + 1] {};
	char _external_mode_names[NUM_EXTERNAL_MODES][sizeof(register_ext_component_reply_s::name)] {};

	// Kept as members, not stack locals: the I2C work queue stack is small and shared.
	uORB::SubscriptionData<vehicle_status_s> _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::SubscriptionData<battery_status_s> _battery_status_sub{ORB_ID(battery_status)};
	uORB::SubscriptionData<vehicle_local_position_s> _local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::SubscriptionData<estimator_status_flags_s> _estimator_flags_sub{ORB_ID(estimator_status_flags)};
	uORB::SubscriptionData<cpuload_s> _cpuload_sub{ORB_ID(cpuload)};
	uORB::SubscriptionData<vehicle_odometry_s> _visual_odometry_sub{ORB_ID(vehicle_visual_odometry)};
	uORB::Subscription _ext_component_reply_sub{ORB_ID(register_ext_component_reply)};

	bool _visual_odometry_seen{false};
	unsigned _visual_odometry_generation{0};
	hrt_abstime _visual_odometry_last_rx{0};
	hrt_abstime _visual_odometry_rate_start{0};
	unsigned _visual_odometry_count{0};
	float _visual_odometry_rate_hz{0.f};

	perf_counter_t _page_write_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": page write")};
	perf_counter_t _comms_errors{perf_alloc(PC_COUNT, MODULE_NAME": comms errors")};
	perf_counter_t _reinit_count{perf_alloc(PC_COUNT, MODULE_NAME": init sequences")};
};
