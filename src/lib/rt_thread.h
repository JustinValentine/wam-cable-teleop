#pragma once

/* Real-time setup of the control thread, done by the control loop itself.
 *
 * libbarrett's execution manager owns the 500 Hz thread. The CANopen library
 * (the wam8g) starts it SCHED_FIFO 50 with its memory locked; the legacy
 * library the follower uses does neither outside Xenomai (its
 * PeriodicLoopTimer ignores the priority), so the follower's loop ran as an
 * ordinary thread, competing with roscore, rosbag, the desktop and its own
 * helper threads: late whenever the machine was busy. The arm systems call
 * configureThisThread() first thing in their first cycle, from the control
 * thread: it becomes SCHED_FIFO if it is not real-time already, and is pinned
 * to one CPU if asked (on a CPU with performance and efficiency cores, a
 * control thread that the scheduler moves between them changes speed).
 *
 * The report is read later by a normal thread: nothing here prints. */

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>

#include <atomic>
#include <cstdio>
#include <string>

namespace rt_thread {

struct Report {
	std::atomic<int> done;
	int policyBefore, priorityBefore, policyAfter, priorityAfter;
	int cpuAsked, cpuNow, schedError, affinityError;
	Report() : done(0), policyBefore(0), priorityBefore(0), policyAfter(0), priorityAfter(0),
	           cpuAsked(-1), cpuNow(-1), schedError(0), affinityError(0) {}
};

inline const char* policyName(int policy) {
	switch (policy) {
	case SCHED_FIFO: return "SCHED_FIFO";
	case SCHED_RR: return "SCHED_RR";
	case SCHED_OTHER: return "SCHED_OTHER (not real-time)";
	default: return "another policy";
	}
}

/* fifoPriority: the priority to take if the thread is not real-time yet
 * (0: leave the scheduling alone). cpu: the CPU to pin to (-1: none). */
inline void configureThisThread(int fifoPriority, int cpu, Report* r) {
	struct sched_param sp = {};
	int policy = SCHED_OTHER;
	pthread_getschedparam(pthread_self(), &policy, &sp);
	r->policyBefore = policy;
	r->priorityBefore = sp.sched_priority;
	if (fifoPriority > 0 && policy != SCHED_FIFO && policy != SCHED_RR) {
		struct sched_param want = {};
		want.sched_priority = fifoPriority;
		r->schedError = pthread_setschedparam(pthread_self(), SCHED_FIFO, &want);
	}
	r->cpuAsked = cpu;
	if (cpu >= 0) {
		cpu_set_t set;
		CPU_ZERO(&set);
		CPU_SET(cpu, &set);
		r->affinityError = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
	}
	pthread_getschedparam(pthread_self(), &policy, &sp);
	r->policyAfter = policy;
	r->priorityAfter = sp.sched_priority;
	r->cpuNow = sched_getcpu();
	r->done = 1;
}

/* Keeps the program's pages in memory (no page fault in the loop). From the
 * main thread, before the teleop. False if the system refuses. */
inline bool lockMemory() {
	return mlockall(MCL_CURRENT | MCL_FUTURE) == 0;
}

/* What the control thread is, in one line ending with a newline. */
inline std::string describe(const char* who, const Report& r) {
	char part[200];
	if (!r.done) {
		std::snprintf(part, sizeof(part), "%s control thread: not configured yet (the loop has not run).\n", who);
		return part;
	}
	std::snprintf(part, sizeof(part), "%s control thread: %s priority %d", who, policyName(r.policyAfter), r.priorityAfter);
	std::string out = part;
	if (r.policyBefore != r.policyAfter) {
		std::snprintf(part, sizeof(part), " (the library started it as %s)", policyName(r.policyBefore));
		out += part;
	}
	if (r.schedError != 0) {
		std::snprintf(part, sizeof(part), "; COULD NOT make it real-time (error %d: needs rtprio, e.g. the wam_ros container)", r.schedError);
		out += part;
	}
	if (r.cpuAsked >= 0) {
		if (r.affinityError != 0) {
			std::snprintf(part, sizeof(part), "; could not pin it to CPU %d (error %d)", r.cpuAsked, r.affinityError);
		} else {
			std::snprintf(part, sizeof(part), "; pinned to CPU %d", r.cpuAsked);
		}
	} else {
		std::snprintf(part, sizeof(part), "; not pinned (was on CPU %d)", r.cpuNow);
	}
	out += part;
	return out + ".\n";
}
/* It is real-time, and pinned if that was asked: nothing an operator has to read. */
inline bool asAsked(const Report& r) {
	return r.done && r.schedError == 0 && (r.policyAfter == SCHED_FIFO || r.policyAfter == SCHED_RR) &&
	       (r.cpuAsked < 0 || r.affinityError == 0);
}
inline void print(const char* who, const Report& r) {
	printf("%s", describe(who, r).c_str());
}

}  // namespace rt_thread
