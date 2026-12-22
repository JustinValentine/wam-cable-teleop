/* Offline checks of follower --align-loop, without libbarrett or a robot:
 * the phase arithmetic and the delay it predicts (lib/link_phase.h) against a
 * cycle-by-cycle simulation of the two loops and against the ten recorded
 * runs the numbers come from; the alignment procedure (lib/loop_align.h)
 * on a simulated control loop whose timer, like the real one, is armed some
 * unknown time after it is started; and the probe (lib/loop_probe.h) on real
 * packets.
 * Run: devel/lib/wam_teleop/link_phase_tests
 *      link_phase_tests --live [n]   n starts (default 5) of a real 500 Hz
 *          loop thread against a real 500 Hz sender on this computer, each
 *          aligned by the same procedure: shows how long this computer takes
 *          to start a loop thread and how near the phase lands. No robot. */

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#ifdef __linux__
#include <sys/timerfd.h>
#endif

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "link_phase.h"
#include "loop_align.h"
#include "loop_probe.h"
#include "teleop_link.h"

namespace {

int failures = 0;
int checks = 0;

void check(bool ok, const char* what) {
	++checks;
	if (!ok) {
		++failures;
		printf("FAIL: %s\n", what);
	}
}

bool near(double a, double b, double tolerance) { return std::fabs(a - b) <= tolerance; }

const double P = 2e-3;

/* Numbers in [0, 1), the same every run. */
struct Random {
	unsigned long long state;
	explicit Random(unsigned long long seed) : state(seed * 2862933555777941757ULL + 3037000493ULL) {}
	double next() {
		state = state * 6364136223846793005ULL + 1442695040888963407ULL;
		return static_cast<double>(state >> 11) / 9007199254740992.0;
	}
};

void testWrap() {
	check(near(link_phase::wrap(0.5e-3, P), 0.5e-3, 1e-12), "wrap: inside");
	check(near(link_phase::wrap(-0.5e-3, P), 1.5e-3, 1e-12), "wrap: negative");
	check(near(link_phase::wrap(4.5e-3, P), 0.5e-3, 1e-12), "wrap: two periods up");
	check(link_phase::wrap(-1e-20, P) < P, "wrap: never the period itself");
	check(near(link_phase::wrapSigned(1.9e-3, P), -0.1e-3, 1e-12), "wrapSigned: just under a period is just under zero");
	check(near(link_phase::wrapSigned(-0.9e-3, P), -0.9e-3, 1e-12), "wrapSigned: inside");
	check(near(link_phase::wrapSigned(1.0e-3, P), -1.0e-3, 1e-12), "wrapSigned: half a period is the lower end");

	// center(): values either side of the wrap, and a few far out.
	const double a[] = {1.98e-3, 0.02e-3, 1.99e-3, 0.01e-3, 0.0, 0.9e-3};
	const double c = link_phase::center(a, 6, P);
	check(std::fabs(link_phase::wrapSigned(c, P)) < 0.03e-3, "center: around the wrap, one outlier ignored");
	// On times as large as the clock's, a known phase comes back.
	std::vector<double> t;
	for (int i = 0; i < 200; ++i) {
		t.push_back(250000.0 + 0.7e-3 + i * P + ((i % 50) == 7 ? 0.4e-3 : 0.0));
	}
	check(near(link_phase::center(t.data(), 200, P), link_phase::wrap(250000.0 + 0.7e-3, P), 1e-9),
	      "center: the phase of sample times a few days into the clock");
}

/* The two loops cycle by cycle: who holds which packet when. Returns the two
 * ages in the last of many cycles. linked: the follower reads and stamps at
 * its cycle start; otherwise after its joint read. */
void simulate(double phase, bool linked, double* followerAge, double* leaderAge) {
	const int n = 40;
	const double read = linked ? 0.0 : link_phase::BUS_READ;
	const double send = link_phase::FOLLOWER_SEND - read;  // from the stamp
	double fAge = 0.0, lAge = 0.0;
	for (int k = 20; k < n; ++k) {
		// The follower's cycle k: the newest leader packet that has arrived.
		const double fRead = phase + k * P + read;
		for (int j = k + 2; j >= 0; --j) {
			if (j * P + link_phase::LEADER_SEND <= fRead) {
				fAge = fRead - j * P;
				break;
			}
		}
		// The leader's cycle k: the newest follower packet that has arrived.
		const double lRead = k * P;
		for (int j = k + 2; j >= 0; --j) {
			const double stamp = phase + j * P + read;
			if (stamp + send <= lRead) {
				lAge = lRead - stamp;
				break;
			}
		}
	}
	*followerAge = fAge;
	*leaderAge = lAge;
}

void testExpectedAgainstSimulation() {
	int one = 0, two = 0;
	for (int i = 0; i < 2000; ++i) {
		const double phase = (i + 0.5) * P / 2000.0;
		const link_phase::Expected e = link_phase::expected(phase, P);
		double f, l;
		simulate(phase, true, &f, &l);
		check(near(e.followerAge, f, 1e-9) && near(e.leaderAge, l, 1e-9), "expected(): the linked ages are the simulation's");
		check(near(f + l, e.periods * P, 1e-9), "expected(): the linked ages sum to its whole number of periods");
		check(e.periods == 1 || e.periods == 2, "expected(): one or two periods");
		(e.periods == 1 ? one : two)++;
		simulate(phase, false, &f, &l);
		check(near(e.followerAgeBefore, f, 1e-9) && near(e.leaderAgeBefore, l, 1e-9),
		      "expected(): the ages before the first link are the simulation's");
		check(near(link_phase::phaseBeforeLink(e.followerAgeBefore, P), phase, 1e-9) &&
		      near(link_phase::phaseLinked(e.followerAge, P), phase, 1e-9), "the phase comes back from either age");
		// The margin: moving the phase by less than it does not change the sum.
		if (e.margin > 2e-6) {
			const link_phase::Expected a = link_phase::expected(phase + 0.99 * e.margin, P);
			const link_phase::Expected b = link_phase::expected(phase - 0.99 * e.margin, P);
			check(a.periods == e.periods && b.periods == e.periods, "expected(): within the margin the sum stays");
			const link_phase::Expected c = link_phase::expected(phase + 1.01 * e.margin, P);
			const link_phase::Expected d = link_phase::expected(phase - 1.01 * e.margin, P);
			check(c.periods != e.periods || d.periods != e.periods, "expected(): just beyond the margin it changes");
		}
	}
	// One period for the phases from LEADER_SEND to period - FOLLOWER_SEND.
	const double share = (P - link_phase::FOLLOWER_SEND - link_phase::LEADER_SEND) / P;
	check(near(one / 2000.0, share, 0.002) && one + two == 2000, "one period for 62.5 % of the phases");
	const link_phase::Expected best = link_phase::expected(link_phase::bestPhase(P), P);
	check(best.periods == 1 && near(best.margin, 0.625e-3, 1e-9) && !best.nearEdge,
	      "bestPhase(): one period, 0.625 ms from either edge");
}

/* The ten sessions, by their recordings' names: the medians of rx_age (ms) at
 * the follower and at the leader, before the follower's link and after
 * (scripts/teleop_log.py prints them). */
void testRecordedSessions() {
	struct Session {
		const char* name;
		double followerBefore, leaderBefore, followerLinked, leaderLinked;
	};
	const Session sessions[] = {
		{"teleop_20261111_143556", 1.317, 0.683, 0.679, 1.321}, {"teleop_20261111_144218", 1.007, 0.993, 0.369, 1.631},
		{"teleop_20261111_145511", 1.095, 0.904, 0.452, 1.548}, {"teleop_20261111_150724", 0.062, 1.960, 1.386, 2.614},
		{"teleop_20261111_151553", 0.273, 1.727, 1.635, 2.365}, {"teleop_20261111_160807", 1.284, 0.715, 0.663, 1.337},
		{"teleop_20261111_163659", 0.772, 1.227, 0.128, 1.872}, {"teleop_20261119_130740", 1.182, 0.817, 0.534, 1.466},
		{"teleop_20261119_184855", 1.025, 0.975, 0.382, 1.618}, {"teleop_20261119_190502", 1.375, 0.626, 0.714, 1.286},
	};
	for (size_t i = 0; i < sizeof(sessions) / sizeof(sessions[0]); ++i) {
		const Session& s = sessions[i];
		const int recorded = static_cast<int>(std::floor((s.followerLinked + s.leaderLinked) / 2.0 + 0.5));
		// From the age before the link alone, as the follower judges it at 'l'.
		const link_phase::Expected e = link_phase::expected(link_phase::phaseBeforeLink(1e-3 * s.followerBefore, P), P);
		const bool ok = e.periods == recorded && near(1e3 * e.followerAge, s.followerLinked, 0.04) &&
		                near(1e3 * e.leaderAge, s.leaderLinked, 0.04) && near(1e3 * e.leaderAgeBefore, s.leaderBefore, 0.04);
		if (!ok) {
			printf("  %s: expected %d periods, %.3f and %.3f ms linked, %.3f at the leader before\n", s.name, e.periods,
			       1e3 * e.followerAge, 1e3 * e.leaderAge, 1e3 * e.leaderAgeBefore);
		}
		check(ok, "a recorded session's link delay and ages follow from its age before the link");
		// ... and from the linked age, as at a later link.
		check(link_phase::expected(link_phase::phaseLinked(1e-3 * s.followerLinked, P), P).periods == recorded,
		      "a recorded session's link delay follows from its linked age");
	}
	// The one session within GUARD of an edge (the seventh, 0.13 ms) is
	// flagged; it had 145 cycles in 686 000 without a new packet.
	check(link_phase::expected(0.128e-3, P).nearEdge && !link_phase::expected(0.369e-3, P).nearEdge,
	      "nearEdge: 0.13 ms is, 0.37 ms is not");
}

void testStartInstant() {
	Random random(7);
	for (int i = 0; i < 1000; ++i) {
		const double now = 1000.0 + 300000.0 * random.next();
		const double stamp = now - 5.0 * random.next();
		const double target = P * random.next();
		const double lead = 1e-3 * (random.next() - 0.3);
		const double t = link_phase::startInstant(now, stamp, target, lead, P, 2.0 * P);
		check(t >= now + 2.0 * P - 1e-12 && t < now + 3.0 * P + 1e-12, "startInstant: within a period after the earliest");
		// A timer armed `lead` after t ticks `target` after the leader's stamps.
		check(std::fabs(link_phase::wrapSigned(t + lead - stamp - target, P)) < 1e-9,
		      "startInstant: the timer armed then has the phase wanted");
	}
}

/* A control loop for loop_align::align(), on a clock of its own: each start
 * arms a timer `latency` later (not known to the procedure, and a little
 * different each time); every cycle, a short wake-up after the tick, it holds
 * the newest packet of a leader whose cycles start at leaderOffset and which
 * now and then wakes late. */
struct SimulatedLoop {
	double clock;
	double leaderOffset, leaderFrom;  // its first cycle start at or after leaderFrom
	double leaderPeriod;
	bool timed;
	double latency, latencyNoise, wake;
	bool running;
	double grid;      // a tick, while running
	double lastTick;  // the last one handled
	long lastSequence;
	std::vector<loop_align::Sample> seen;
	int untimed;
	int starts, stops;
	double skipAfter;  // skipRequested() from this time on
	Random random;

	explicit SimulatedLoop(unsigned long long seed)
		: clock(250000.0 + seed), leaderOffset(0.0), leaderFrom(0.0), leaderPeriod(P), timed(true), latency(0.2e-3),
		  latencyNoise(0.03e-3), wake(0.02e-3), running(false), grid(0.0), lastTick(0.0), lastSequence(-1),
		  untimed(0), starts(0), stops(0), skipAfter(1e300), random(seed) {}

	// The leader's cycle start number k, and how late it woke (the same at
	// every call; unrelated from one cycle to the next).
	double leaderStamp(long k) const {
		unsigned long long z = (static_cast<unsigned long long>(k) + 99) * 0x9E3779B97F4A7C15ULL;
		z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
		z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
		const double x = static_cast<double>((z ^ (z >> 31)) >> 11) / 9007199254740992.0;
		const double late = x > 0.995 ? 0.3e-3 : 0.03e-3 * x * x;
		return leaderOffset + k * leaderPeriod + late;
	}

	void start() {
		if (running) {
			return;
		}
		grid = clock + latency + latencyNoise * (2.0 * random.next() - 1.0);
		lastTick = grid - 0.5 * P;
		running = true;
		++starts;
	}
	void stop() {
		advance(clock + 1.3e-3);  // the cycle in progress
		running = false;
		++stops;
	}
	double now() { return clock; }
	void sleepUntil(double t) { advance(t + 5e-6 * random.next()); }
	void clear() {
		seen.clear();
		untimed = 0;
	}
	int take(loop_align::Sample* out, int capacity, int* untimedOut) {
		*untimedOut = untimed;
		int n = 0;
		for (; n < capacity && n < static_cast<int>(seen.size()); ++n) {
			out[n] = seen[n];
		}
		return n;
	}
	bool skipRequested() { return clock >= skipAfter; }

	// The true phase of the timer now running.
	double phase() const { return link_phase::wrap(grid - leaderOffset, P); }

private:
	void advance(double to) {
		if (running) {
			const long first = static_cast<long>(std::floor((lastTick - grid) / P)) + 1;
			for (long i = first; grid + i * P <= to; ++i) {
				const double tick = grid + i * P;
				lastTick = tick;
				const double read = tick + wake * (0.5 + random.next());
				// The newest packet that has arrived.
				long k = static_cast<long>(std::floor((read - leaderOffset) / leaderPeriod)) + 1;
				while (k >= 0 && (leaderStamp(k) + link_phase::LEADER_SEND > read)) {
					--k;
				}
				if (k < 0 || leaderStamp(k) < leaderFrom || k == lastSequence) {
					continue;
				}
				lastSequence = k;
				if (!timed) {
					++untimed;
					continue;
				}
				loop_align::Sample s;
				s.stamp = leaderStamp(k);
				s.age = read - s.stamp;
				s.sequence = static_cast<double>(k);
				seen.push_back(s);
			}
		}
		clock = to;
	}
};

void testAlign() {
	int aligned = 0, already = 0, restarts = 0, most = 0;
	for (int i = 0; i < 400; ++i) {
		SimulatedLoop loop(i + 1);
		Random random(1000 + i);
		loop.leaderOffset = P * random.next();
		loop.latency = 0.05e-3 + 2.4e-3 * random.next();  // more than a period too
		loop.clock += P * random.next();
		loop_align::Settings s(P, link_phase::bestPhase(P));
		if (i % 4 == 1) {
			s.target = P * random.next();  // any phase can be asked for
		}
		if (i % 5 == 2) {
			loop.leaderFrom = loop.clock + 0.7;  // the leader starts later: waited for
		}
		const loop_align::Result r = loop_align::align(loop, s);
		const double error = link_phase::wrapSigned(loop.phase() - s.target, P);
		const bool ok = (r.what == loop_align::Result::ALIGNED || r.what == loop_align::Result::ALREADY) &&
		                std::fabs(error) <= s.tolerance + loop.wake && loop.running &&
		                near(link_phase::wrapSigned(r.after - loop.phase(), P), loop.wake, 0.02e-3);
		if (!ok) {
			printf("  case %d: result %d, restarts %d, before %.3f after %.3f ms, true phase %.3f, wanted %.3f\n", i,
			       static_cast<int>(r.what), r.restarts, 1e3 * r.before, 1e3 * r.after, 1e3 * loop.phase(), 1e3 * s.target);
		}
		check(ok, "align(): the loop ends within the tolerance of the phase asked for, and running");
		check(loop.starts == r.restarts + 1 && loop.stops == r.restarts, "align(): one start more than restarts, a stop for each");
		check(r.what != loop_align::Result::ALREADY || r.restarts == 0, "align(): a loop that started right is not restarted");
		check(near(r.leaderPeriod, P, 2e-6), "align(): the leader's period is measured");
		if (r.what == loop_align::Result::ALIGNED && s.target == link_phase::bestPhase(P)) {
			const std::string text = loop_align::report(r, s);
			check(text.find("Expected link delay: 2 ms both ways") != std::string::npos &&
			      text.find("NOT") == std::string::npos, "report(): an aligned loop is expected to give 2 ms");
			check(loop_align::brief(r, s) == "Loop phase set: the link delay will be 2 ms both ways.\n",
			      "brief(): the same in one line, for a terminal that is kept brief");
		}
		aligned += r.what == loop_align::Result::ALIGNED;
		already += r.what == loop_align::Result::ALREADY;
		restarts += r.restarts;
		most = std::max(most, r.restarts);
	}
	printf("align(): 400 simulated starts: %d restarted (%.2f restarts each, at most %d), %d already in place\n", aligned,
	       aligned ? static_cast<double>(restarts) / aligned : 0.0, most, already);
	check(most <= 2 && restarts < 1.1 * aligned, "align(): one restart, seldom two, when the start latency repeats to 0.03 ms");
	check(already > 30 && already < 90, "align(): about one start in seven is within 0.15 ms by itself");

	{  // No leader, and the operator does not wait: the loop is left as started.
		SimulatedLoop loop(5);
		loop.leaderFrom = 1e300;
		loop.skipAfter = loop.clock + 2.0;
		const loop_align::Settings s(P, link_phase::bestPhase(P));
		const loop_align::Result r = loop_align::align(loop, s);
		check(r.what == loop_align::Result::SKIPPED && r.restarts == 0 && loop.starts == 1 && loop.stops == 0 && loop.running,
		      "align(): skipped without a leader, the loop left running as started");
		check(loop_align::report(r, s).find("not set") != std::string::npos, "report(): says so");
	}
	{  // An older leader program: packets, but no sample times.
		SimulatedLoop loop(6);
		loop.timed = false;
		const loop_align::Settings s(P, link_phase::bestPhase(P));
		const loop_align::Result r = loop_align::align(loop, s);
		check(r.what == loop_align::Result::UNTIMED && loop.stops == 0 && loop.running, "align(): untimed packets: nothing done");
	}
	{  // A leader with another period: the phase would not stay.
		SimulatedLoop loop(7);
		loop.leaderPeriod = 2.5e-3;
		const loop_align::Settings s(P, link_phase::bestPhase(P));
		const loop_align::Result r = loop_align::align(loop, s);
		check(r.what == loop_align::Result::OTHER_PERIOD && loop.stops == 0 && near(r.leaderPeriod, 2.5e-3, 1e-5),
		      "align(): another period: nothing done");
		check(loop_align::report(r, s).find("2.500 ms") != std::string::npos, "report(): names the leader's period");
	}
	{  // A start latency that does not repeat: it gives up and says where it is.
		SimulatedLoop loop(8);
		loop.leaderOffset = 0.3e-3;
		loop.latencyNoise = 0.9e-3;
		loop_align::Settings s(P, link_phase::bestPhase(P));
		s.tolerance = 0.0005e-3;
		const loop_align::Result r = loop_align::align(loop, s);
		check(r.what == loop_align::Result::NOT_REACHED && r.restarts == s.restarts && loop.running &&
		      near(link_phase::wrapSigned(r.after - loop.phase(), P), loop.wake, 0.02e-3),
		      "align(): not reached: stops after its restarts and reports the phase it has");
		const std::string text = loop_align::report(r, s);
		check(text.find("NOT within the tolerance") != std::string::npos && text.find("Expected link delay") != std::string::npos,
		      "report(): not reached, with the delay to expect all the same");
	}
	{  // The report of a restart that turned 4 ms into 2 ms.
		loop_align::Result r;
		r.what = loop_align::Result::ALIGNED;
		r.before = 1.52e-3;
		r.after = 0.68e-3;
		r.restarts = 1;
		const loop_align::Settings s(P, link_phase::bestPhase(P));
		const std::string text = loop_align::report(r, s);
		printf("%s", text.c_str());
		check(text.find("started 1.52 ms after the leader's, which gives 4 ms both ways") != std::string::npos &&
		      text.find("now 0.68 ms after it") != std::string::npos &&
		      text.find("Expected link delay: 2 ms both ways (the leader's packets 0.68 ms old here, this arm's 1.32 ms old there)") != std::string::npos &&
		      text.find("read 1.33 and 0.67 ms") != std::string::npos, "report(): before, after, the delay and the ages");
		check(loop_align::delayText(0.1e-3, P).find("only 0.05 ms from the phase where that changes") != std::string::npos,
		      "delayText(): near an edge it says so");
	}
}

typedef teleop_link::Link<7> Link;
typedef Link::vec vec7;

/* The probe on real packets, called by hand as the loop would call it. */
void testProbe(int port) {
	printf("probe on ports %d/%d\n", port, port + 1);
	LoopProbe<7> probe("127.0.0.1", port, port + 1);
	Link leader("127.0.0.1", port + 1, port);
	loop_align::Sample out[8];
	int untimed = -1;
	probe.cycle();
	check(probe.sharedClock() && probe.take(out, 8, &untimed) == 0 && untimed == 0, "probe: nothing before the first packet");

	const vec7 zero = vec7::Zero();
	const double t0 = teleop_link::now();
	for (int i = 0; i < 3; ++i) {
		leader.send(zero, zero, zero, t0 + i * P, 0, 0);
		usleep(2000);
		probe.cycle();
		probe.cycle();  // a cycle without a new packet notes nothing
	}
	const double t1 = teleop_link::now();
	check(probe.take(out, 8, &untimed) == 3 && untimed == 0, "probe: one note per cycle that got a packet");
	check(out[0].stamp == t0 && out[2].stamp == t0 + 2 * P && out[0].sequence == 1.0 && out[2].sequence == 3.0,
	      "probe: the packets' sample times and counters");
	// The first packet was noted at least the 2 ms sleep after its sample time.
	check(out[0].age >= 2e-3 && out[0].age <= t1 - t0 && out[2].age > 0.0 && out[2].age <= t1 - out[2].stamp,
	      "probe: the age is the cycle's time minus the sample time");
	check(probe.take(out, 2, &untimed) == 2, "probe: take() is limited to the room given, and takes nothing away");

	// Two packets before one cycle: the newer one's age.
	leader.send(zero, zero, zero, t0 + 3 * P, 0, 0);
	leader.send(zero, zero, zero, t0 + 4 * P, 0, 0);
	usleep(2000);
	probe.cycle();
	check(probe.take(out, 8, &untimed) == 4 && out[3].stamp == t0 + 4 * P && out[3].sequence == 5.0, "probe: the newest of two");

	probe.clear();
	check(probe.take(out, 8, &untimed) == 0 && untimed == 0, "probe: clear()");

	// A udp_handler.h leader: three vectors, no sample time.
	const int raw = socket(AF_INET, SOCK_DGRAM, 0);
	struct sockaddr_in to;
	std::memset(&to, 0, sizeof(to));
	to.sin_family = AF_INET;
	to.sin_port = htons(port + 1);  // the probe listens here
	inet_pton(AF_INET, "127.0.0.1", &to.sin_addr);
	double legacy[21];
	for (int i = 0; i < 21; ++i) legacy[i] = 1.0 + i;
	sendto(raw, legacy, sizeof(legacy), 0, reinterpret_cast<struct sockaddr*>(&to), sizeof(to));
	usleep(2000);
	probe.cycle();
	check(probe.take(out, 8, &untimed) == 0 && untimed == 1, "probe: a packet without a sample time is counted, not noted");
	close(raw);
}

/* One period on the clock of the sample times: a timer as the Barrett
 * libraries arm theirs (a timerfd, first due one period after it is armed);
 * elsewhere the same instants by sleeping. */
class PeriodicTimer {
public:
	PeriodicTimer() : armed(teleop_link::now()), ticks(0), fd(-1) {
#ifdef __linux__
		fd = timerfd_create(CLOCK_MONOTONIC, 0);
		struct itimerspec it;
		it.it_interval.tv_sec = 0;
		it.it_interval.tv_nsec = static_cast<long>(P * 1e9);
		it.it_value = it.it_interval;
		timerfd_settime(fd, 0, &it, NULL);
#endif
	}
	~PeriodicTimer() {
		if (fd >= 0) {
			close(fd);
		}
	}
	void wait() {
		++ticks;
		unsigned long long expirations = 0;
		if (fd < 0 || read(fd, &expirations, sizeof(expirations)) != static_cast<ssize_t>(sizeof(expirations))) {
			loop_align::sleepUntil(armed + ticks * P);
		}
	}

private:
	double armed;
	long ticks;
	int fd;
};

/* A stand-in leader: a packet stamped with its cycle start, every period. */
class LiveLeader {
public:
	explicit LiveLeader(int port) : link("127.0.0.1", port + 1, port), stopping(false), thread(&LiveLeader::run, this) {}
	~LiveLeader() {
		stopping = true;
		thread.join();
	}

private:
	void run() {
		PeriodicTimer timer;
		const vec7 zero = vec7::Zero();
		while (!stopping) {
			timer.wait();
			link.send(zero, zero, zero, teleop_link::now(), 0, 0);
		}
	}
	Link link;
	std::atomic<bool> stopping;
	std::thread thread;
};

/* A control loop with only the probe in it, for loop_align::align(): as the
 * execution manager in follower.cpp, on a plain thread. */
class LiveLoop {
public:
	explicit LiveLoop(int port) : probe("127.0.0.1", port, port + 1), stopping(false), running(false) {}
	~LiveLoop() { stop(); }
	void start() {
		if (running) {
			return;
		}
		stopping = false;
		thread = std::thread(&LiveLoop::run, this);
		running = true;
	}
	void stop() {
		if (!running) {
			return;
		}
		stopping = true;
		thread.join();
		running = false;
	}
	double now() { return teleop_link::now(); }
	void sleepUntil(double t) { loop_align::sleepUntil(t); }
	void clear() {
		std::lock_guard<std::mutex> guard(lock);
		probe.clear();
	}
	int take(loop_align::Sample* out, int capacity, int* untimed) {
		std::lock_guard<std::mutex> guard(lock);
		return probe.take(out, capacity, untimed);
	}
	bool skipRequested() { return false; }

private:
	void run() {
		PeriodicTimer timer;
		while (!stopping) {
			timer.wait();
			std::lock_guard<std::mutex> guard(lock);
			probe.cycle();
		}
	}
	LoopProbe<7> probe;
	std::mutex lock;
	std::atomic<bool> stopping;
	bool running;
	std::thread thread;
};

/* link_phase_tests --live: real threads, timers and packets. */
int live(int runs, int port) {
	LiveLeader leader(port);
	int bad = 0;
	for (int i = 0; i < runs; ++i) {
		LiveLoop loop(port);
		usleep(1000 * (37 * i % 11));  // a different phase to begin with
		const loop_align::Settings s(P, link_phase::bestPhase(P));
		const loop_align::Result r = loop_align::align(loop, s);
		// Once more, a little later: where the loop is now.
		const loop_align::Measurement again = loop_align::measure(loop, s);
		const double off = link_phase::wrapSigned(again.phase - s.target, P);
		const bool ok = (r.what == loop_align::Result::ALIGNED || r.what == loop_align::Result::ALREADY) &&
		                std::fabs(off) <= s.tolerance + 0.05e-3;
		printf("start %d: %s       measured again: %.3f ms after the leader's, %+.3f ms from the phase wanted: %s\n", i + 1,
		       loop_align::report(r, s).c_str(), 1e3 * again.phase, 1e3 * off, ok ? "ok" : "NOT ALIGNED");
		bad += !ok;
	}
	printf("%d of %d starts ended at the phase wanted\n", runs - bad, runs);
	return bad == 0 ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
	if (argc >= 2 && std::string(argv[1]) == "--live") {
		return live(argc >= 3 ? std::atoi(argv[2]) : 5, 26574);
	}
	testWrap();
	testExpectedAgainstSimulation();
	testRecordedSessions();
	testStartInstant();
	testAlign();
	testProbe(26564);
	printf("%d checks, %d failed\n", checks, failures);
	return failures == 0 ? 0 : 1;
}
