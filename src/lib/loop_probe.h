#pragma once

/* follower --align-loop: what the control loop does each cycle while its
 * phase is measured (lib/loop_align.h), without the Barrett library so that
 * it runs in the offline checks too.
 *
 * The probe listens where the follower will (the follower's own link does
 * not exist yet) and notes, for each cycle that gets a packet, how old the
 * leader's sample was at the cycle start: the same measurement as the
 * follower's rx_age once it is linked. It sends nothing, so the leader does
 * not see a follower yet. cycle() is called by the loop; clear() and take()
 * by another thread that holds the loop's lock. */

#include <time.h>

#include <string>

#include "loop_align.h"
#include "teleop_link.h"

template <size_t DOF>
class LoopProbe {
public:
	LoopProbe(const std::string& remoteHost, int sendPort, int recvPort)
		: link(remoteHost, sendPort, recvPort), count(0), untimed(0) {}

	/* The leader's sample times are on this computer's clock. */
	bool sharedClock() const { return link.sharedClock(); }

	/* First thing in a cycle. Nothing here waits or allocates. */
	void cycle() {
		const double now = teleop_link::now();
		if (!link.poll(now)) {
			return;
		}
		const typename teleop_link::Link<DOF>::Received& rx = link.latest();
		if (!rx.timed) {
			++untimed;
			return;
		}
		if (count < CAPACITY) {
			samples[count].age = now - rx.sampleTime;
			samples[count].stamp = rx.sampleTime;
			samples[count].sequence = static_cast<double>(rx.sequence);
			++count;
		}
	}

	void clear() {
		count = 0;
		untimed = 0;
	}

	/* The packets since clear(), oldest first (the first CAPACITY of them). */
	int take(loop_align::Sample* out, int capacity, int* untimedOut) const {
		*untimedOut = untimed;
		const int n = count < capacity ? count : capacity;
		for (int i = 0; i < n; ++i) {
			out[i] = samples[i];
		}
		return n;
	}

	static const int CAPACITY = 1024;  // two seconds of cycles

private:
	teleop_link::Link<DOF> link;
	loop_align::Sample samples[CAPACITY];
	int count, untimed;
};

namespace loop_align {

/* Returns at time t on teleop_link::now()'s clock, to a few microseconds:
 * sleeps to shortly before it, then watches the clock. For a normal thread. */
inline void sleepUntil(double t) {
	for (;;) {
		const double left = t - teleop_link::now();
		if (left <= 0.0) {
			return;
		}
		if (left > 300e-6) {
			const double nap = left - 200e-6;
			struct timespec ts;
			ts.tv_sec = static_cast<time_t>(nap);
			ts.tv_nsec = static_cast<long>((nap - static_cast<double>(ts.tv_sec)) * 1e9);
			nanosleep(&ts, NULL);
		}
	}
}

}  // namespace loop_align
