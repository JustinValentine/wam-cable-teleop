#pragma once

/* The phase between the two arms' control loops and the link delay it gives.
 * Arithmetic only: no library, no clock.
 *
 * Each program's loop runs off its own periodic timer, armed when the loop's
 * thread starts. The two periods are equal, so the phase between the loops is
 * whatever the two starts made it and stays there. Each arm reads the other's
 * newest packet at its cycle start and stamps its own packet with that time,
 * so the two packet ages (rx_age in the recordings) sum to a whole number of
 * periods: one (2 ms) or two (4 ms).
 *
 *   leader    |Rs------------------|Rs------------------|     R: reads, stamps
 *   follower         |R=======s----------|R=======s------     =: its joint read
 *             <phase->                                        s: sends
 *
 * The leader sends LEADER_SEND after its cycle start. The follower's joints
 * come over its bus first, so it sends FOLLOWER_SEND after its own. With the
 * follower's cycle start `phase` after the leader's:
 *   - the follower reads the leader's packet of that cycle when
 *     phase >= LEADER_SEND, otherwise the one before;
 *   - the leader reads, at its next cycle start, the follower's packet of
 *     that cycle when phase + FOLLOWER_SEND <= period, otherwise the one
 *     before.
 * Both hold from LEADER_SEND to period - FOLLOWER_SEND: one period both ways.
 * At any other phase one of the two packets is a cycle late: two periods.
 *
 * Before its first link the follower reads the leader's packet later in its
 * cycle: the arm's own systems run first and pull the joints, BUS_READ on the
 * bus, before the follower's system runs. At the link the follower's torque
 * becomes the first thing the arm pulls, and from then on it reads the packet
 * (and takes its stamp) at the cycle start. So before the first link the
 * follower's age reads BUS_READ more than it will, the leader's that much
 * less, and their sum says little about the sum once linked. */

#include <algorithm>
#include <cmath>
#include <vector>

namespace link_phase {

/* Measured on the arms, in ten recorded runs (a 7-DOF WAM with the sensor as follower): */
const double BUS_READ = 0.65e-3;       // s: the follower's joint read (0.64 to 0.66)
const double LEADER_SEND = 0.05e-3;    // s: the leader's stamp to its packet at the follower (0.01 to 0.06)
const double FOLLOWER_SEND = 0.70e-3;  // s: the follower's cycle start to its packet at the leader, linked
                                       //    (0.67 in the one run that shows it; a little more with the sensor)
/* Nearer than this to a phase where the delay changes, single late cycles
 * change it: the leader woke 0.02 to 0.05 ms late in one cycle of a hundred. */
const double GUARD = 0.10e-3;  // s

/* x in [0, period). */
inline double wrap(double x, double period) {
	double r = std::fmod(x, period);
	if (r < 0.0) {
		r += period;
	}
	return r < period ? r : 0.0;
}

/* x in [-period/2, period/2). */
inline double wrapSigned(double x, double period) {
	return wrap(x + 0.5 * period, period) - 0.5 * period;
}

/* The age of the newest packet a reader holds at readPoint, from a sender
 * that stamps at 0 (and every period) and whose packet arrives sendDelay
 * later. */
inline double ageAt(double readPoint, double sendDelay, double period) {
	return sendDelay + wrap(readPoint - sendDelay, period);
}

/* The follower's cycle start for the widest room on both sides: the middle
 * of the phases that give one period. */
inline double bestPhase(double period) {
	return 0.5 * (LEADER_SEND + period - FOLLOWER_SEND);
}

struct Expected {
	int periods;         // the two ages' sum once linked, in periods: 1 or 2
	double margin;       // s to the nearest phase where that changes
	bool nearEdge;       // within GUARD of it
	double followerAge;  // s: the leader's packet when the follower uses it, once linked
	double leaderAge;    // s: the follower's packet when the leader uses it, once linked
	double followerAgeBefore;  // s: the same two before the follower's first link
	double leaderAgeBefore;
};

/* phase: the follower's cycle start after the leader's, s. */
inline Expected expected(double phase, double period) {
	Expected e;
	const double p = wrap(phase, period);
	e.followerAge = ageAt(p, LEADER_SEND, period);
	e.leaderAge = ageAt(-p, FOLLOWER_SEND, period);
	e.periods = static_cast<int>(std::floor((e.followerAge + e.leaderAge) / period + 0.5));
	const double lo = LEADER_SEND, hi = period - FOLLOWER_SEND;
	if (p >= lo && p <= hi) {
		e.margin = std::min(p - lo, hi - p);
	} else {
		e.margin = std::min(wrap(lo - p, period), wrap(p - hi, period));
	}
	e.nearEdge = e.margin < GUARD;
	e.followerAgeBefore = ageAt(p + BUS_READ, LEADER_SEND, period);
	e.leaderAgeBefore = ageAt(-(p + BUS_READ), FOLLOWER_SEND - BUS_READ, period);
	return e;
}

/* The phase, from the age of the leader's packets at the follower before its
 * first link (the median of rx_age there). */
inline double phaseBeforeLink(double followerAge, double period) {
	return wrap(followerAge - BUS_READ, period);
}

/* ... and from its age once the follower has linked (also after an unlink:
 * the follower goes on reading at its cycle start). */
inline double phaseLinked(double followerAge, double period) {
	return wrap(followerAge, period);
}

/* Where n values that repeat with `period` sit: their circular mean, then the
 * median about it, so that a few late cycles do not move it. In [0, period).
 * n >= 1. */
inline double center(const double* x, int n, double period) {
	const double w = 2.0 * M_PI / period;
	double s = 0.0, c = 0.0;
	for (int i = 0; i < n; ++i) {
		s += std::sin(w * x[i]);
		c += std::cos(w * x[i]);
	}
	const double mean = std::atan2(s, c) / w;
	std::vector<double> d(n);
	for (int i = 0; i < n; ++i) {
		d[i] = wrapSigned(x[i] - mean, period);
	}
	std::nth_element(d.begin(), d.begin() + n / 2, d.end());
	return wrap(mean + d[n / 2], period);
}

/* When to start a loop for its cycle start to fall `target` after the
 * leader's: the first such instant at least `ahead` after now. The loop's
 * timer is armed `lead` after it is asked to start (a new thread first).
 * leaderStamp: any of the leader's sample times, or their center(). */
inline double startInstant(double now, double leaderStamp, double target, double lead, double period, double ahead) {
	const double earliest = now + ahead;
	return earliest + wrap(leaderStamp + target - lead - earliest, period);
}

}  // namespace link_phase
