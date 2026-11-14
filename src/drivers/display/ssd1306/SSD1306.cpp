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

#include "SSD1306.hpp"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <parameters/param.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/log.h>

namespace
{
// Control bytes (SSD1306 datasheet 8.1.5.2): Co = bit 7, D/C# = bit 6.
constexpr uint8_t CONTROL_COMMAND_STREAM = 0x00;   ///< all following bytes are commands
constexpr uint8_t CONTROL_SINGLE_COMMAND = 0x80;   ///< one command byte, then another control byte
constexpr uint8_t CONTROL_DATA_STREAM = 0x40;      ///< all following bytes are display data

constexpr uint8_t CMD_NOP = 0xE3;
constexpr uint8_t CMD_SET_PAGE_START = 0xB0;       ///< | page (page addressing mode)
constexpr uint8_t CMD_SET_LOWER_COLUMN = 0x00;     ///< | low nibble of column
constexpr uint8_t CMD_SET_HIGHER_COLUMN = 0x10;    ///< | high nibble of column
constexpr uint8_t CMD_SEGMENT_REMAP_NORMAL = 0xA0;
constexpr uint8_t CMD_SEGMENT_REMAP_MIRROR = 0xA1;
constexpr uint8_t CMD_COM_SCAN_NORMAL = 0xC0;
constexpr uint8_t CMD_COM_SCAN_REMAPPED = 0xC8;

constexpr float RAD_TO_DEG = 57.2957795f;
} // namespace

SSD1306::SSD1306(const I2CSPIDriverConfig &config) :
	I2C(config),
	I2CSPIDriver(config)
{
}

SSD1306::~SSD1306()
{
	perf_free(_page_write_perf);
	perf_free(_comms_errors);
	perf_free(_reinit_count);
}

int SSD1306::probe()
{
	// The controller has no ID register; an ACKed no-op command is the presence test.
	_retries = 1;
	const uint8_t nop[] = {CONTROL_COMMAND_STREAM, CMD_NOP};
	int ret = transfer(nop, sizeof(nop), nullptr, 0);

	if (ret != PX4_OK && get_device_address() == I2C_ADDRESS_DEFAULT) {
		set_device_address(I2C_ADDRESS_ALTERNATE);
		ret = transfer(nop, sizeof(nop), nullptr, 0);
	}

	return ret;
}

int SSD1306::init()
{
	const int ret = I2C::init();

	if (ret != PX4_OK) {
		return ret;
	}

	int32_t flip = 0;
	param_get(param_find("OLED_FLIP"), &flip);
	_flip = (flip != 0);

	ScheduleOnInterval(RUN_INTERVAL);
	return PX4_OK;
}

int SSD1306::send_init_sequence()
{
	// 128x64, internal charge pump. Display RAM is not cleared, so this is safe
	// to resend periodically; every page is redrawn right after it.
	const uint8_t cmds[] = {
		CONTROL_COMMAND_STREAM,
		0xD5, 0x80,     // display clock divide ratio / oscillator frequency
		0xA8, 0x3F,     // multiplex ratio: 64 rows
		0xD3, 0x00,     // display offset: none
		0x40,           // display start line: 0
		0x8D, 0x14,     // charge pump: enabled
		0x20, 0x02,     // memory addressing: page mode
		_flip ? CMD_SEGMENT_REMAP_NORMAL : CMD_SEGMENT_REMAP_MIRROR,
		_flip ? CMD_COM_SCAN_NORMAL : CMD_COM_SCAN_REMAPPED,
		0xDA, 0x12,     // COM pins: alternative configuration (128x64)
		0x81, 0xCF,     // contrast
		0xD9, 0xF1,     // pre-charge period
		0xDB, 0x40,     // VCOMH deselect level
		0xA4,           // display follows RAM content
		0xA6,           // normal (not inverted) display
		0x2E,           // scrolling: off
		0xAF,           // display on
	};

	return transfer(cmds, sizeof(cmds), nullptr, 0);
}

int SSD1306::write_page(int page, bool full)
{
	ssd1306::render_text_page(_wanted[page].text, _wanted[page].inverted, _page_wanted);

	if (!full) {
		// _shown is only updated after a complete page write, so it is what the display holds.
		ssd1306::render_text_page(_shown[page].text, _shown[page].inverted, _page_shown);
	}

	perf_begin(_page_write_perf);
	int ret = PX4_OK;

	for (int column = 0; column < ssd1306::WIDTH && ret == PX4_OK; column += CHUNK_COLUMNS) {
		if (full || memcmp(&_page_wanted[column], &_page_shown[column], CHUNK_COLUMNS) != 0) {
			ret = write_columns(page, column, &_page_wanted[column], CHUNK_COLUMNS);
		}
	}

	perf_end(_page_write_perf);
	return ret;
}

int SSD1306::write_columns(int page, int column, const uint8_t *data, int count)
{
	_tx[0] = CONTROL_SINGLE_COMMAND;
	_tx[1] = CMD_SET_PAGE_START | (page & 0x07);
	_tx[2] = CONTROL_SINGLE_COMMAND;
	_tx[3] = CMD_SET_LOWER_COLUMN | (column & 0x0F);
	_tx[4] = CONTROL_SINGLE_COMMAND;
	_tx[5] = CMD_SET_HIGHER_COLUMN | ((column >> 4) & 0x0F);
	_tx[6] = CONTROL_DATA_STREAM;
	memcpy(&_tx[7], data, count);

	return transfer(_tx, 7 + count, nullptr, 0);
}

void SSD1306::RunImpl()
{
	const hrt_abstime now = hrt_absolute_time();

	// Registration replies are queued (length 2); drain them every cycle.
	update_external_mode_names();

	if (now >= _next_init) {
		perf_count(_reinit_count);

		if (send_init_sequence() == PX4_OK) {
			_display_ready = true;
			_consecutive_errors = 0;
			_force_mask = 0xFF;
			_next_init = now + REINIT_INTERVAL;

		} else {
			perf_count(_comms_errors);
			_display_ready = false;
			_next_init = now + INIT_RETRY_INTERVAL;
		}

		return;
	}

	if (!_display_ready) {
		return;
	}

	if (now >= _next_text) {
		update_text(now);
		_next_text = now + TEXT_INTERVAL;
	}

	// Send the next stale page, round robin, so no line starves.
	for (int i = 0; i < ssd1306::PAGES; i++) {
		const int page = (_next_page + i) % ssd1306::PAGES;
		const bool stale = (_force_mask & (1u << page))
				   || (_wanted[page].inverted != _shown[page].inverted)
				   || (strcmp(_wanted[page].text, _shown[page].text) != 0);

		if (!stale) {
			continue;
		}

		_next_page = (page + 1) % ssd1306::PAGES;

		if (write_page(page, (_force_mask & (1u << page)) != 0) == PX4_OK) {
			_shown[page] = _wanted[page];
			_force_mask &= ~(1u << page);
			_consecutive_errors = 0;

		} else {
			// Part of the page may hold a mix of old and new blocks: redraw all of it.
			_force_mask |= (1u << page);
			perf_count(_comms_errors);

			if (++_consecutive_errors >= MAX_CONSECUTIVE_ERRORS) {
				_display_ready = false;
				_next_init = now + INIT_RETRY_INTERVAL;
			}
		}

		break;
	}
}

void SSD1306::update_external_mode_names()
{
	register_ext_component_reply_s reply;

	while (_ext_component_reply_sub.update(&reply)) {
		const int index = reply.mode_id - vehicle_status_s::NAVIGATION_STATE_EXTERNAL1;

		if (reply.success && index >= 0 && index < NUM_EXTERNAL_MODES) {
			char *name = _external_mode_names[index];
			strncpy(name, reply.name, sizeof(_external_mode_names[index]) - 1);
			name[sizeof(_external_mode_names[index]) - 1] = '\0';
		}
	}
}

const char *SSD1306::mode_name(uint8_t nav_state)
{
	switch (nav_state) {
	case vehicle_status_s::NAVIGATION_STATE_MANUAL: return "Manual";

	case vehicle_status_s::NAVIGATION_STATE_ALTCTL: return "Altitude";

	case vehicle_status_s::NAVIGATION_STATE_POSCTL: return "Position";

	case vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION: return "Mission";

	case vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER: return "Hold";

	case vehicle_status_s::NAVIGATION_STATE_AUTO_RTL: return "Return";

	case vehicle_status_s::NAVIGATION_STATE_POSITION_SLOW: return "Position slow";

	case vehicle_status_s::NAVIGATION_STATE_ALTITUDE_CRUISE: return "Altitude cruise";

	case vehicle_status_s::NAVIGATION_STATE_ACRO: return "Acro";

	case vehicle_status_s::NAVIGATION_STATE_DESCEND: return "Descend";

	case vehicle_status_s::NAVIGATION_STATE_TERMINATION: return "Termination";

	case vehicle_status_s::NAVIGATION_STATE_OFFBOARD: return "Offboard";

	case vehicle_status_s::NAVIGATION_STATE_STAB: return "Stabilized";

	case vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF: return "Takeoff";

	case vehicle_status_s::NAVIGATION_STATE_AUTO_LAND: return "Land";

	case vehicle_status_s::NAVIGATION_STATE_AUTO_FOLLOW_TARGET: return "Follow target";

	case vehicle_status_s::NAVIGATION_STATE_AUTO_PRECLAND: return "Precision land";

	case vehicle_status_s::NAVIGATION_STATE_ORBIT: return "Orbit";

	case vehicle_status_s::NAVIGATION_STATE_AUTO_VTOL_TAKEOFF: return "VTOL takeoff";

	default:
		break;
	}

	const int index = nav_state - vehicle_status_s::NAVIGATION_STATE_EXTERNAL1;

	if (index >= 0 && index < NUM_EXTERNAL_MODES) {
		if (_external_mode_names[index][0] != '\0') {
			return _external_mode_names[index];
		}

		snprintf(_mode_buf, sizeof(_mode_buf), "External %d", index + 1);
		return _mode_buf;
	}

	snprintf(_mode_buf, sizeof(_mode_buf), "Mode %u", nav_state);
	return _mode_buf;
}

void SSD1306::set_line(int line, bool inverted, const char *fmt, ...)
{
	va_list args;
	va_start(args, fmt);
	vsnprintf(_wanted[line].text, sizeof(_wanted[line].text), fmt, args);
	va_end(args);
	_wanted[line].inverted = inverted;
}

void SSD1306::update_text(hrt_abstime now)
{
	_vehicle_status_sub.update();
	_battery_status_sub.update();
	_local_position_sub.update();
	_estimator_flags_sub.update();
	_cpuload_sub.update();

	// Line 0: arming state, inverted while armed.
	const vehicle_status_s &status = _vehicle_status_sub.get();

	if (status.timestamp == 0) {
		set_line(0, false, "NO VEHICLE STATUS");
		set_line(1, false, "%s", "");

	} else {
		const bool armed = (status.arming_state == vehicle_status_s::ARMING_STATE_ARMED);
		const char *tag = status.failsafe ? "FAILSAFE"
				  : armed ? ""
				  : status.pre_flight_checks_pass ? "READY" : "NOT READY";
		set_line(0, armed, "%-9s%12s", armed ? "ARMED" : "DISARMED", tag);

		// Line 1: active mode.
		set_line(1, false, "%s", mode_name(status.nav_state));
	}

	// Line 2: battery.
	const battery_status_s &battery = _battery_status_sub.get();

	if (battery.connected && battery.voltage_v > 0.f) {
		if (battery.remaining >= 0.f) {
			set_line(2, false, "BAT %5.2fV %3d%%", (double)battery.voltage_v, (int)roundf(battery.remaining * 100.f));

		} else {
			set_line(2, false, "BAT %5.2fV", (double)battery.voltage_v);
		}

	} else {
		set_line(2, false, "BAT not measured");
	}

	// Lines 3-4: local position (NED), heading, ground speed.
	const vehicle_local_position_s &lpos = _local_position_sub.get();
	const bool lpos_ok = (lpos.timestamp != 0);

	if (lpos_ok && lpos.xy_valid) {
		set_line(3, false, "POS x%7.2f y%7.2f", (double)lpos.x, (double)lpos.y);

	} else {
		set_line(3, false, "POS invalid");
	}

	const bool heading_ok = lpos_ok && PX4_ISFINITE(lpos.heading);
	const bool speed_ok = lpos_ok && lpos.v_xy_valid;
	float heading_deg = heading_ok ? lpos.heading * RAD_TO_DEG : 0.f;

	if (heading_deg < 0.f) {
		heading_deg += 360.f;
	}

	const float speed = speed_ok ? sqrtf(lpos.vx * lpos.vx + lpos.vy * lpos.vy) : 0.f;

	if (heading_ok && speed_ok) {
		set_line(4, false, "HDG %3d  SPD %4.2fm/s", (int)roundf(heading_deg) % 360, (double)speed);

	} else if (heading_ok) {
		set_line(4, false, "HDG %3d  SPD ---", (int)roundf(heading_deg) % 360);

	} else if (speed_ok) {
		set_line(4, false, "HDG ---  SPD %4.2fm/s", (double)speed);

	} else {
		set_line(4, false, "HDG ---  SPD ---");
	}

	// Line 5: visual odometry arriving from the companion (also proves the DDS link).
	if (_visual_odometry_sub.update()) {
		const unsigned generation = _visual_odometry_sub.get_last_generation();

		if (_visual_odometry_seen) {
			_visual_odometry_count += generation - _visual_odometry_generation;

		} else {
			_visual_odometry_seen = true;
			_visual_odometry_rate_start = now;
			_visual_odometry_count = 0;
		}

		_visual_odometry_generation = generation;
		_visual_odometry_last_rx = now;
	}

	if (_visual_odometry_seen && (now - _visual_odometry_rate_start) >= 1_s) {
		_visual_odometry_rate_hz = _visual_odometry_count * 1e6f / (now - _visual_odometry_rate_start);
		_visual_odometry_count = 0;
		_visual_odometry_rate_start = now;
	}

	if (!_visual_odometry_seen) {
		set_line(5, false, "VIO no data");

	} else if (now - _visual_odometry_last_rx > 1500_ms) {
		set_line(5, false, "VIO lost %us ago", (unsigned)((now - _visual_odometry_last_rx) / 1_s));

	} else {
		set_line(5, false, "VIO %4.1f Hz", (double)_visual_odometry_rate_hz);
	}

	// Line 6: which external-vision measurements EKF2 is fusing.
	const estimator_status_flags_s &flags = _estimator_flags_sub.get();

	if (flags.timestamp == 0) {
		set_line(6, false, "EKF no data");

	} else {
		set_line(6, false, "EV pos:%c vel:%c yaw:%c",
			 flags.cs_ev_pos ? 'Y' : 'N', flags.cs_ev_vel ? 'Y' : 'N', flags.cs_ev_yaw ? 'Y' : 'N');
	}

	// Line 7: CPU and RAM load, uptime (hh:mm).
	const cpuload_s &cpu = _cpuload_sub.get();
	const unsigned uptime_min = (unsigned)(now / 60_s);

	if (cpu.timestamp != 0) {
		set_line(7, false, "CPU%3d%% RAM%3d%% %02u:%02u",
			 (int)roundf(cpu.load * 100.f), (int)roundf(cpu.ram_usage * 100.f), uptime_min / 60, uptime_min % 60);

	} else {
		set_line(7, false, "UP %02u:%02u", uptime_min / 60, uptime_min % 60);
	}
}

void SSD1306::print_status()
{
	I2CSPIDriverBase::print_status();
	PX4_INFO("display %s, flip %s", _display_ready ? "ready" : "not responding", _flip ? "on" : "off");
	perf_print_counter(_page_write_perf);
	perf_print_counter(_comms_errors);
	perf_print_counter(_reinit_count);
}
