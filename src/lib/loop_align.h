#pragma once

/* follower --align-loop: starts the follower's control loop at a chosen phase
 * after the leader's, so that the link delay is one period on every start
 * (lib/link_phase.h says why the phase decides it).
 *
 * The loop's timer is armed when its thread starts and cannot be moved
 * afterwards, so the phase is set by when the loop is started. align() starts
 * the loop as the program would have and measures its phase against the
 * leader's packets. If that is not the phase wanted it stops the loop and
 * starts it again at the right instant, and measures again: how long a new
 * thread takes to arm its timer is only known afterwards (the first start
 * shows it), and is not the same every time. It gives up after a few
 * restarts and says where the loop then is.
 *
 * This is the procedure only. Loop is the control loop as it needs it:
 *
 *   void start(), void stop()        a new thread and timer at each start
 *   double now()                     s, the clock of the packets' sample times
 *   void sleepUntil(double t)
 *   void clear()                     forget the packets seen so far
 *   int take(Sample* out, int capacity, int* untimed)
 *                                    those seen since clear(), one per cycle
 *                                    that got one; *untimed: packets without
 *                                    a usable sample time
 *   bool skipRequested()             the operator does not want to wait
 *
 * follower.cpp gives it the execution manager with nothing but a probe in it,
 * before the arm's systems exist: no loop that talks to the arm is stopped.
 * test/test_link_phase.cpp gives it a simulated loop. */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

#include "link_phase.h"

namespace loop_align {

struct Sample {
	double age;       // s: the loop's cycle start minus the packet's sample time
	double stamp;     // s: the packet's sample time
	double sequence;  // the sender's cycle counter
};

struct Settings {
	double period;     // s, this loop's
	double target;     // s: this loop's cycle start after the leader's
	double tolerance;  // s: nearer than this is taken. From the best phase, 0.15 ms either way leaves
	                   //    0.47 ms to both edges; the leader woke later than that in 6 cycles of 3.9 million
	int restarts;      // at most
	double measure;    // s of cycles in each measurement
	int enough;        // packets a measurement needs
	Settings(double period, double target)
		: period(period), target(target), tolerance(0.15e-3), restarts(10), measure(0.3), enough(50) {}
};

struct Result {
	enum What {
		ALIGNED,      // restarted, and now within the tolerance
		ALREADY,      // it was within the tolerance as started: nothing done
		NOT_REACHED,  // restarted `restarts` times and still outside it (after: where it is)
		SKIPPED,      // no packets, and the operator did not wait
		UNTIMED,      // the packets carry no sample time on this clock
		OTHER_PERIOD, // the leader's cycle is not this loop's
		LOST          // the packets stopped
	} what;
	double before;        // s: the phase as first started (NaN: not measured)
	double after;         // s: the phase now (NaN: not measured)
	int restarts;
	double leaderPeriod;  // s (NaN: not measured)
	Result()
		: what(SKIPPED), before(std::numeric_limits<double>::quiet_NaN()),
		  after(std::numeric_limits<double>::quiet_NaN()), restarts(0),
		  leaderPeriod(std::numeric_limits<double>::quiet_NaN()) {}
};

struct Measurement {
	int packets, untimed;
	double phase;         // s: the loop's cycle start after the leader's
	double leaderStamp;   // s: where the leader's sample times sit in the period
	double leaderPeriod;  // s
};

/* The loop's phase over s.measure seconds of its cycles. */
template <typename Loop>
Measurement measure(Loop& loop, const Settings& s) {
	Measurement m;
	std::vector<Sample> samples(1024);
	loop.clear();
	loop.sleepUntil(loop.now() + s.measure);
	m.untimed = 0;
	m.packets = loop.take(samples.data(), static_cast<int>(samples.size()), &m.untimed);
	m.phase = m.leaderStamp = m.leaderPeriod = std::numeric_limits<double>::quiet_NaN();
	if (m.packets < 2) {
		return m;
	}
	std::vector<double> x(m.packets);
	for (int i = 0; i < m.packets; ++i) {
		x[i] = samples[i].age;
	}
	m.phase = link_phase::center(x.data(), m.packets, s.period);
	for (int i = 0; i < m.packets; ++i) {
		x[i] = samples[i].stamp;
	}
	m.leaderStamp = link_phase::center(x.data(), m.packets, s.period);
	// The leader's period: the median over neighbouring packets, so that one
	// late cycle does not count.
	std::vector<double> periods;
	for (int i = 1; i < m.packets; ++i) {
		const double cycles = samples[i].sequence - samples[i - 1].sequence;
		if (cycles >= 1.0) {
			periods.push_back((samples[i].stamp - samples[i - 1].stamp) / cycles);
		}
	}
	if (!periods.empty()) {
		std::nth_element(periods.begin(), periods.begin() + periods.size() / 2, periods.end());
		m.leaderPeriod = periods[periods.size() / 2];
	}
	return m;
}

/* True once the leader's packets arrive; false if the operator skipped the
 * wait. The loop must be running. */
template <typename Loop>
bool waitForLeader(Loop& loop) {
	Sample one;
	loop.clear();
	for (;;) {
		int untimed = 0;
		if (loop.take(&one, 1, &untimed) > 0 || untimed > 0) {
			return true;
		}
		if (loop.skipRequested()) {
			return false;
		}
		loop.sleepUntil(loop.now() + 0.05);
	}
}

/* Leaves the loop running in every case: at the phase wanted (ALIGNED,
 * ALREADY), or wherever its last start put it. */
template <typename Loop>
Result align(Loop& loop, const Settings& s) {
	Result r;
	const double asked = loop.now();
	loop.start();
	if (!waitForLeader(loop)) {
		r.what = Result::SKIPPED;
		return r;
	}
	Measurement m = measure(loop, s);
	if (m.packets < s.enough) {
		r.what = m.untimed > 0 ? Result::UNTIMED : Result::LOST;
		return r;
	}
	r.leaderPeriod = m.leaderPeriod;
	if (!(std::fabs(m.leaderPeriod - s.period) <= 0.01 * s.period)) {
		r.what = Result::OTHER_PERIOD;
		return r;
	}
	r.before = r.after = m.phase;
	if (std::fabs(link_phase::wrapSigned(m.phase - s.target, s.period)) <= s.tolerance) {
		r.what = Result::ALREADY;
		return r;
	}
	// From asking for a start to the timer being armed, as each start so far
	// showed it (whole periods aside, which do not matter). The next start
	// allows for the middle one of them: the time varies, and following the
	// last one alone would double its scatter.
	std::vector<double> leads(1, link_phase::wrap(m.leaderStamp + m.phase - asked, s.period));
	double leaderStamp = m.leaderStamp;
	for (int i = 0; i < s.restarts; ++i) {
		const double lead = link_phase::center(leads.data(), static_cast<int>(leads.size()), s.period);
		loop.stop();
		// A few periods ahead, so that the sleep below has something to wait for.
		loop.sleepUntil(link_phase::startInstant(loop.now(), leaderStamp, s.target, lead, s.period, 2.0 * s.period));
		loop.start();
		++r.restarts;
		m = measure(loop, s);
		if (m.packets < s.enough) {
			r.what = Result::LOST;
			r.after = std::numeric_limits<double>::quiet_NaN();
			return r;
		}
		r.after = m.phase;
		leaderStamp = m.leaderStamp;
		const double late = link_phase::wrapSigned(m.phase - s.target, s.period);
		if (std::fabs(late) <= s.tolerance) {
			r.what = Result::ALIGNED;
			return r;
		}
		leads.push_back(link_phase::wrap(lead + late, s.period));  // this start took that much longer
	}
	r.what = Result::NOT_REACHED;
	return r;
}

/* "2 ms both ways" and the two ages, for a phase. */
inline std::string delayText(double phase, double period) {
	const link_phase::Expected e = link_phase::expected(phase, period);
	char text[320];
	std::snprintf(text, sizeof(text),
	              "%.0f ms both ways (the leader's packets %.2f ms old here, this arm's %.2f ms old there)",
	              1e3 * e.periods * period, 1e3 * e.followerAge, 1e3 * e.leaderAge);
	std::string out(text);
	if (e.nearEdge) {
		std::snprintf(text, sizeof(text), "; only %.2f ms from the phase where that changes: single cycles will differ",
		              1e3 * e.margin);
		out += text;
	}
	return out;
}

/* What happened, for the operator: one or two lines, each ending with \n. */
inline std::string report(const Result& r, const Settings& s) {
	char text[640];
	std::string out;
	switch (r.what) {
	case Result::SKIPPED:
		return "Loop phase: not set (no packets from the leader); the link delay will be 2 or 4 ms, as it comes.\n";
	case Result::UNTIMED:
		return "Loop phase: not set: the leader's packets carry no sample time on this computer's clock (another\n"
		       "       computer, or an older leader program).\n";
	case Result::LOST:
		return "Loop phase: not set: the leader's packets stopped while it was measured.\n";
	case Result::OTHER_PERIOD:
		std::snprintf(text, sizeof(text), "Loop phase: not set: the leader's cycle is %.3f ms, this loop's %.3f ms.\n",
		              1e3 * r.leaderPeriod, 1e3 * s.period);
		return text;
	case Result::ALREADY:
		std::snprintf(text, sizeof(text),
		              "Loop phase: this loop started %.2f ms after the leader's (wanted %.2f): left as it is.\n",
		              1e3 * r.before, 1e3 * s.target);
		out = text;
		break;
	case Result::ALIGNED:
	case Result::NOT_REACHED:
		std::snprintf(text, sizeof(text),
		              "Loop phase: this loop started %.2f ms after the leader's, which gives %s.\n",
		              1e3 * r.before, delayText(r.before, s.period).c_str());
		out = text;
		std::snprintf(text, sizeof(text), "       Started again %d time(s): now %.2f ms after it (wanted %.2f)%s.\n",
		              r.restarts, 1e3 * r.after, 1e3 * s.target,
		              r.what == Result::ALIGNED ? "" : ", NOT within the tolerance");
		out += text;
		break;
	}
	const link_phase::Expected e = link_phase::expected(r.after, s.period);
	std::snprintf(text, sizeof(text),
	              "       Expected link delay: %s.\n"
	              "       Before the first link the two ages read %.2f and %.2f ms.\n",
	              delayText(r.after, s.period).c_str(), 1e3 * e.followerAgeBefore, 1e3 * e.leaderAgeBefore);
	return out + text;
}

/* The same for a terminal that is kept brief: one line when the loop is where
 * it should be, report()'s own lines when it is not set. */
inline std::string brief(const Result& r, const Settings& s) {
	if (r.what != Result::ALREADY && r.what != Result::ALIGNED && r.what != Result::NOT_REACHED) {
		return report(r, s);
	}
	const link_phase::Expected e = link_phase::expected(r.after, s.period);
	char text[160];
	std::snprintf(text, sizeof(text), "Loop phase set: the link delay will be %.0f ms both ways%s.\n", 1e3 * e.periods * s.period,
	              r.what == Result::NOT_REACHED ? " (NOT within the tolerance)" : "");
	return text;
}

}  // namespace loop_align
