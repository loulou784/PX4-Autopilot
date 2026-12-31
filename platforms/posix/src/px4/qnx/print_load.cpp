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
 * @file print_load.cpp
 *
 * CPU load of the system and of each PX4 thread, for the top command and the logger.
 */

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include <devctl.h>
#include <sys/debug.h>
#include <sys/neutrino.h>
#include <sys/procfs.h>
#include <sys/stat.h>
#include <sys/states.h>
#include <sys/syspage.h>

#include <drivers/drv_hrt.h>
#include <px4_platform/qnx_system_load.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/printload.h>

static constexpr int THREAD_NAME_LEN = 24;

/*
 * Wall clock time: with lockstep hrt_absolute_time() is the simulated time, while the kernel counts real CPU time.
 */
static uint64_t wall_time_us()
{
	uint64_t now_ns = 0;
	ClockTime(CLOCK_MONOTONIC, nullptr, &now_ns);
	return now_ns / 1000;
}

unsigned qnx_num_cpus()
{
	return _syspage_ptr->num_cpu;
}

bool qnx_idle_time(uint64_t *idle_us)
{
	uint64_t sum_ns = 0;

	// Threads 1..n of process 1 (procnto) are the idle threads of the n CPUs
	for (unsigned cpu = 0; cpu < qnx_num_cpus(); ++cpu) {
		const int clock_id = ClockId(1, cpu + 1);
		uint64_t idle_ns = 0;

		if (clock_id == -1 || ClockTime(clock_id, nullptr, &idle_ns) == -1) {
			return false;
		}

		sum_ns += idle_ns;
	}

	*idle_us = sum_ns / 1000;
	return true;
}

bool qnx_ram(uint64_t *used, uint64_t *total)
{
	// the size of /proc is the amount of free memory
	struct stat st;

	if (stat("/proc", &st) != 0) {
		return false;
	}

	const char *strings = SYSPAGE_ENTRY(strings)->data;
	const struct asinfo_entry *as = SYSPAGE_ENTRY(asinfo);
	const unsigned count = _syspage_ptr->asinfo.entry_size / sizeof(*as);

	uint64_t sum = 0;

	for (unsigned i = 0; i < count; ++i) {
		if (strcmp(&strings[as[i].name], "ram") == 0) {
			sum += as[i].end - as[i].start + 1;
		}
	}

	const uint64_t available = st.st_size;

	if (sum == 0 || available > sum) {
		return false;
	}

	*used = sum - available;
	*total = sum;
	return true;
}

static const char *state_name(unsigned state)
{
	switch (state) {
	case STATE_RUNNING: return "RUN";

	case STATE_READY: return "READY";

	case STATE_MUTEX: return "w:mtx";

	case STATE_CONDVAR: return "w:cnd";

	case STATE_SEM: return "w:sem";

	case STATE_NANOSLEEP: return "sleep";

	case STATE_RECEIVE: return "w:rcv";

	case STATE_SEND:
	case STATE_REPLY: return "w:msg";

	case STATE_SIGSUSPEND:
	case STATE_SIGWAITINFO: return "w:sig";

	case STATE_JOIN: return "w:thr";

	case STATE_STOPPED: return "stop";

	default: return "other";
	}
}

struct ThreadStatus {
	int tid;
	uint64_t runtime_us;
	unsigned priority;
	unsigned base_priority;
	const char *state; ///< "-" if unknown
	bool running;
	uint64_t stack_used;
	uint64_t stack_size; ///< 0 if unknown
	unsigned cpu;
};

/*
 * Call callback(ThreadStatus) for each thread of this process.
 */
template<typename Callback>
static void for_each_thread(Callback callback)
{
	const int fd = open("/proc/self/ctl", O_RDONLY | O_CLOEXEC);

	if (fd != -1) {
		procfs_status status{};
		status.tid = 1;

		// returns the status of the thread with this or the next higher id
		while (devctl(fd, DCMD_PROC_TIDSTATUS, &status, sizeof(status), nullptr) == EOK) {
			// The stack pointer gives the current usage, not the peak that NuttX prints
			const uint64_t stack_top = status.stkbase + status.stksize;
			const bool sp_valid = status.sp >= status.stkbase && status.sp <= stack_top;

			ThreadStatus thread{};
			thread.tid = status.tid;
			thread.runtime_us = status.sutime / 1000;
			thread.priority = status.priority;
			thread.base_priority = status.real_priority;
			thread.state = state_name(status.state);
			thread.running = (status.state == STATE_RUNNING || status.state == STATE_READY);
			thread.stack_used = sp_valid ? stack_top - status.sp : 0;
			thread.stack_size = status.stksize;
			thread.cpu = status.last_cpu;
			callback(thread);

			const int next_tid = status.tid + 1;
			status = {};
			status.tid = next_tid;
		}

		close(fd);
		return;
	}

	// The image can restrict /proc/<pid> to root. The CPU time and priority are still available.
	for (int tid = 1; tid < CONFIG_FS_PROCFS_MAX_TASKS; ++tid) {
		const int clock_id = ClockId(0, tid);
		uint64_t runtime_ns = 0;

		if (clock_id == -1 || ClockTime(clock_id, nullptr, &runtime_ns) == -1) {
			continue; // no such thread
		}

		ThreadStatus thread{};
		thread.tid = tid;
		thread.runtime_us = runtime_ns / 1000;
		thread.state = "-";

		int policy;
		struct sched_param param {};

		if (pthread_getschedparam(tid, &policy, &param) == EOK) {
			thread.priority = param.sched_curpriority;
			thread.base_priority = param.sched_priority;
		}

		callback(thread);
	}
}

void init_print_load(struct print_load_s *s)
{
	*s = {};

	for_each_thread([s](const ThreadStatus & thread) {
		if (thread.tid < CONFIG_FS_PROCFS_MAX_TASKS) {
			s->last_times[thread.tid] = thread.runtime_us;
		}
	});

	// slot 0 is the idle time, there is no thread 0
	qnx_idle_time(&s->last_times[0]);

	s->new_time = wall_time_us();
	s->interval_start_time = s->new_time;
}

void print_load_buffer(char *buffer, int buffer_length, print_load_callback_f cb, void *user,
		       struct print_load_s *print_state)
{
	print_state->new_time = wall_time_us();
	print_state->interval_time_us = print_state->new_time - print_state->interval_start_time;

	if (print_state->new_time <= print_state->interval_start_time) {
		return; // not enough data yet
	}

	uint64_t idle_time = 0;
	const bool idle_time_valid = qnx_idle_time(&idle_time);

	print_state->running_count = 0;
	print_state->blocked_count = 0;
	print_state->total_user_time = 0;

	snprintf(buffer, buffer_length, "%4s %-*s %8s %6s %11s %10s %-5s %3s", "TID", THREAD_NAME_LEN, "COMMAND", "CPU(ms)", "CPU(%)",
		 "STACK NOW", "PRIO(BASE)", "STATE", "CPU");
	cb(user);

	for_each_thread([&](const ThreadStatus & thread) {
		uint64_t interval_runtime = 0;

		if (thread.tid < CONFIG_FS_PROCFS_MAX_TASKS) {
			uint64_t &last_time = print_state->last_times[thread.tid];

			// thread ids are reused: a lower time than before is a new thread
			interval_runtime = (thread.runtime_us >= last_time) ? thread.runtime_us - last_time : thread.runtime_us;
			last_time = thread.runtime_us;
		}

		print_state->total_user_time += interval_runtime;

		if (thread.running) {
			print_state->running_count++;

		} else {
			print_state->blocked_count++;
		}

		char name[THREAD_NAME_LEN + 1] {};

		if (pthread_getname_np(thread.tid, name, sizeof(name)) != EOK || name[0] == '\0') {
			snprintf(name, sizeof(name), "-");
		}

		snprintf(buffer, buffer_length, "%4d %-*s %8llu %6.3f %5llu/%5llu %3u (%3u)  %-5s %3u", thread.tid,
			 THREAD_NAME_LEN, name, (unsigned long long)(thread.runtime_us / 1000),
			 (double)(100.f * (float)interval_runtime / print_state->interval_time_us), (unsigned long long)thread.stack_used,
			 (unsigned long long)thread.stack_size, thread.priority, thread.base_priority, thread.state, thread.cpu);
		cb(user);
	});

	buffer[0] = 0;
	cb(user);

	snprintf(buffer, buffer_length, "Threads: %d total, %d running, %d sleeping",
		 print_state->running_count + print_state->blocked_count, print_state->running_count, print_state->blocked_count);
	cb(user);

	// thread loads above are relative to one CPU, these to all of them
	const float all_cpus_us = print_state->interval_time_us * qnx_num_cpus();
	const float px4_load = (float)print_state->total_user_time / all_cpus_us;

	if (idle_time_valid) {
		float idle_load = (float)(idle_time - print_state->last_times[0]) / all_cpus_us;
		idle_load = (idle_load > 1.f) ? 1.f : idle_load;
		float other_load = 1.f - idle_load - px4_load;
		other_load = (other_load < 0.f) ? 0.f : other_load;
		snprintf(buffer, buffer_length, "CPU usage (%u CPUs): %.2f%% PX4, %.2f%% other, %.2f%% idle", qnx_num_cpus(),
			 (double)(px4_load * 100.f), (double)(other_load * 100.f), (double)(idle_load * 100.f));

	} else {
		snprintf(buffer, buffer_length, "CPU usage (%u CPUs): %.2f%% PX4", qnx_num_cpus(), (double)(px4_load * 100.f));
	}

	cb(user);
	print_state->last_times[0] = idle_time;

	uint64_t ram_used = 0;
	uint64_t ram_total = 0;

	if (qnx_ram(&ram_used, &ram_total)) {
		snprintf(buffer, buffer_length, "Memory: %llu MB used, %llu MB total", (unsigned long long)(ram_used >> 20),
			 (unsigned long long)(ram_total >> 20));
		cb(user);
	}

	snprintf(buffer, buffer_length, "Uptime: %.3fs", (double)print_state->new_time / 1e6);
	cb(user);

	print_state->interval_start_time = print_state->new_time;
}

struct print_load_callback_data_s {
	int fd;
	char buffer[140];
};

static void print_load_callback(void *user)
{
	print_load_callback_data_s *data = (print_load_callback_data_s *)user;

	if (data->fd == STDOUT_FILENO) {
		// also reaches the terminal of a px4-top client, and clears the rest of the line
		PX4_INFO_RAW("%s\033[K\n", data->buffer);

	} else {
		dprintf(data->fd, "%s\n", data->buffer);
	}
}

void print_load(int fd, struct print_load_s *print_state)
{
	if (fd == STDOUT_FILENO) {
		PX4_INFO_RAW("\033[H"); // move cursor home
	}

	print_load_callback_data_s data{};
	data.fd = fd;

	print_load_buffer(data.buffer, sizeof(data.buffer), print_load_callback, &data, print_state);
}
