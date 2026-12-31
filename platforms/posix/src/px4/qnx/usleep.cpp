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
 * @file usleep.cpp
 *
 * High-resolution usleep() for QNX, linked in place of the one in libc.
 *
 * The libc version rounds up to the clock tick and adds one: with the default 1 ms tick a 4 ms sleep takes 5 ms.
 * PX4 runs all hrt callouts from a thread that sleeps with usleep(), so every scheduled work item would be late.
 * A timer with a tolerance below the tick fires on time instead.
 *
 * Processes that are not root need the PROCMGR_AID_HIGH_RESOLUTION_TIMER ability, without it this uses nanosleep().
 */

#include <errno.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>

#include <sys/neutrino.h>
#include <sys/siginfo.h>

namespace
{

constexpr long TIMER_TOLERANCE_NS = 1000;

// one per thread, a pulse must only wake the thread that armed the timer
class ThreadTimer
{
public:
	~ThreadTimer() { close(); }

	bool open()
	{
		if (_state == State::Untried) {
			_state = init() ? State::Open : State::Failed;

			if (_state == State::Failed) {
				close();
			}
		}

		return _state == State::Open;
	}

	// returns 0 or the errno
	int sleep(const struct timespec &duration)
	{
		struct itimerspec expiry {};
		expiry.it_value = duration;

		if (timer_settime(_timer, 0, &expiry, nullptr) != 0) {
			return errno;
		}

		struct _pulse pulse;

		if (MsgReceivePulse(_chid, &pulse, sizeof(pulse), nullptr) == 0) {
			return 0;
		}

		const int ret = errno;

		// interrupted by a signal: disarm, and drop the pulse if the timer expired in the meantime
		struct itimerspec disarm {};
		timer_settime(_timer, 0, &disarm, nullptr);
		const uint64_t no_wait = 0;
		TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, nullptr, &no_wait, nullptr);
		MsgReceivePulse(_chid, &pulse, sizeof(pulse), nullptr);

		return ret;
	}

private:
	enum class State { Untried, Open, Failed };

	bool init()
	{
		// fixed priority: the receiving thread would otherwise take on the priority of the pulse
		_chid = ChannelCreate(_NTO_CHF_PRIVATE | _NTO_CHF_FIXED_PRIORITY);

		if (_chid == -1) {
			return false;
		}

		_coid = ConnectAttach(0, 0, _chid, _NTO_SIDE_CHANNEL, 0);

		if (_coid == -1) {
			return false;
		}

		struct sigevent event;

		SIGEV_PULSE_INIT(&event, _coid, SIGEV_PULSE_PRIO_INHERIT, _PULSE_CODE_MINAVAIL, 0);

		if (timer_create(CLOCK_MONOTONIC, &event, &_timer) != 0) {
			return false;
		}

		_have_timer = true;

		struct itimerspec tolerance {};

		tolerance.it_value.tv_nsec = TIMER_TOLERANCE_NS;

		return timer_settime(_timer, TIMER_TOLERANCE, &tolerance, nullptr) == 0;
	}

	void close()
	{
		if (_have_timer) {
			timer_delete(_timer);
			_have_timer = false;
		}

		if (_coid != -1) {
			ConnectDetach(_coid);
			_coid = -1;
		}

		if (_chid != -1) {
			ChannelDestroy(_chid);
			_chid = -1;
		}
	}

	State _state{State::Untried};
	int _chid{-1};
	int _coid{-1};
	timer_t _timer{};
	bool _have_timer{false};
};

thread_local ThreadTimer thread_timer;

} // namespace

extern "C" int usleep(useconds_t usec)
{
	if (usec == 0) {
		return 0;
	}

	struct timespec duration;

	duration.tv_sec = usec / 1000000;
	duration.tv_nsec = (usec % 1000000) * 1000;

	if (!thread_timer.open()) {
		return nanosleep(&duration, nullptr);
	}

	const int ret = thread_timer.sleep(duration);

	if (ret != 0) {
		errno = ret;
		return -1;
	}

	return 0;
}
