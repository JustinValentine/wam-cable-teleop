/* follower --j7-stick without arms or a controller: lib/joint_jog.h by itself,
 * then a leader and a follower exchanging packets on this computer, as in
 * test_wam8g_loopback.cpp.
 *
 *   1. The stick's rate: nothing inside the deadband, proportional beyond it.
 *   2. The reference: it starts and stops at the set acceleration, stays
 *      within its range and the joint's limits, slows before an end, and
 *      holds while the arms are not linked.
 *   3. In the follower: J7's reference starts at J7's own angle at the link
 *      and moves with the rate, whatever the leader's J8 does; J5 and J6 still
 *      follow the leader; the leader's J8 reference is its sync angle,
 *      whatever the follower's J7 does. Unlinked, J7 holds; a new link starts
 *      from J7's angle again.
 *   4. Without the option J7 follows the leader's J8, as before.
 *   5. A joint that is held back: the stick takes the reference a lead ahead
 *      of it and no further, at any speed (a run into J7's stop at
 *      2 rad/s), and it comes back to the joint when the stick is let
 *      go; a joint that follows is not slowed, and a reference at rest is not
 *      moved by a push from outside.
 *   6. The speed buttons (lib/speed_buttons.h): a step per press, more while
 *      held, the ends exact, the start one of the steps.
 */

#include <unistd.h>
#include <cmath>
#include <cstdio>

#include <barrett/systems.h>
#include <barrett/systems/manual_execution_manager.h>
#include <barrett/units.h>

#include "follower.h"
#include "joint_jog.h"
#include "leader_wam8g.h"
#include "speed_buttons.h"

using namespace barrett;

namespace {

int failures = 0;
int checks = 0;

void check(bool ok, const char* what) {
	++checks;
	if (!ok) {
		++failures;
	}
	printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
}

bool near(double a, double b, double tolerance = 1e-9) { return std::fabs(a - b) < tolerance; }

void testStickRate() {
	printf("the stick's rate\n");
	using joint_jog::stickRate;
	check(stickRate(0.0, 0.15, 1.0) == 0.0 && stickRate(0.15, 0.15, 1.0) == 0.0 && stickRate(-0.1, 0.15, 1.0) == 0.0,
			"inside the deadband: nothing");
	check(near(stickRate(1.0, 0.15, 1.2), 1.2) && near(stickRate(-1.0, 0.15, 1.2), -1.2), "full stick: the set speed, either way");
	check(near(stickRate(0.575, 0.15, 1.0), 0.5), "halfway beyond the deadband: half the speed");
	check(near(stickRate(1.0, 0.15, -0.8), -0.8), "a negative speed turns it the other way");
	check(stickRate(3.0, 0.15, 1.0) == 1.0, "a deflection beyond 1 counts as 1");
	check(stickRate(std::nan(""), 0.15, 1.0) == 0.0, "not a number: nothing");
}

void testJog() {
	printf("the reference\n");
	const double dt = 0.002, a = 10.0;
	joint_jog::Jog jog;
	jog.step(1.0, dt, true, a);
	check(!jog.isBased() && jog.velocity() == 0.0, "before the first link: nothing");

	jog.rebase(1.571, 1.5, -2.8, 2.8);
	check(near(jog.position(), 1.571) && jog.velocity() == 0.0, "at the link: the joint's angle, at rest");
	check(near(jog.lowest(), 0.071) && near(jog.highest(), 2.8), "its ends: the range one way, the joint's limit the other");

	double biggestStep = 0.0, biggestChange = 0.0, before = jog.position(), rateBefore = 0.0;
	for (int i = 0; i < 25; ++i) {
		jog.step(-0.5, dt, true, a);
		biggestStep = std::max(biggestStep, std::fabs(jog.position() - before));
		biggestChange = std::max(biggestChange, std::fabs(jog.velocity() - rateBefore));
		before = jog.position();
		rateBefore = jog.velocity();
	}
	check(near(jog.velocity(), -0.5, 1e-6), "50 ms at 10 rad/s^2: 0.5 rad/s");
	check(biggestChange < a * dt + 1e-9 && biggestStep < 0.5 * dt + 1e-9, "the rate changes by the acceleration at most");
	for (int i = 0; i < 30; ++i) {
		jog.step(0.0, dt, true, a);
	}
	check(jog.velocity() == 0.0 && near(jog.position(), 1.571 - 0.025, 1e-3), "stick let go: at rest 60 ms later, 25 mrad from the start");

	// Held towards the upper end, 1.229 rad away: it arrives, at rest, and stays.
	bool beyond = false, backwards = false;
	double fastestNearEnd = 0.0;
	before = jog.position();
	for (int i = 0; i < 2000; ++i) {
		jog.step(1.0, dt, true, a);
		beyond = beyond || jog.position() > 2.8 + 1e-12;
		backwards = backwards || jog.position() < before - 1e-12;
		if (jog.position() > 2.8 - 0.005) {
			fastestNearEnd = std::max(fastestNearEnd, jog.velocity());
		}
		before = jog.position();
	}
	check(!beyond && !backwards && near(jog.position(), 2.8) && jog.velocity() == 0.0,
			"held towards the joint's limit: it stops there and never passes it");
	check(fastestNearEnd < 0.4, "... slowing down before it (under 0.4 rad/s in the last 5 mrad)");
	for (int i = 0; i < 2500; ++i) {
		jog.step(-2.0, dt, true, a);
	}
	check(near(jog.position(), 0.071) && jog.velocity() == 0.0, "held the other way: it stops at the range's end");

	jog.rebase(0.5, 1.0, -2.8, 2.8);
	for (int i = 0; i < 50; ++i) {
		jog.step(1.0, dt, true, a);
	}
	const double moving = jog.position();
	for (int i = 0; i < 100; ++i) {
		jog.step(1.0, dt, false, a);
	}
	const double rested = jog.position();
	for (int i = 0; i < 100; ++i) {
		jog.step(1.0, dt, false, a);
	}
	check(jog.velocity() == 0.0 && jog.position() == rested && rested - moving < 0.06 && rested > moving,
			"the arms unlink with the stick held: it comes to rest within 60 mrad and holds");
	for (int i = 0; i < 10; ++i) {
		jog.step(1.0, dt, true, a);
	}
	jog.stop();
	check(jog.velocity() == 0.0, "stop(): at rest at once");
	jog.step(std::nan(""), dt, true, a);
	check(jog.velocity() == 0.0, "a rate that is not a number: nothing");

	jog.rebase(2.9, 1.0, -2.8, 2.8);  // beyond the limit already
	for (int i = 0; i < 500; ++i) {
		jog.step(1.0, dt, true, a);
	}
	check(near(jog.position(), 2.9), "a link beyond the joint's limit: not further");
	for (int i = 0; i < 500; ++i) {
		jog.step(-1.0, dt, true, a);
	}
	check(jog.position() < 2.9 - 0.5, "... but back");
}

void testLead() {
	using joint_jog::Jog;
	const double dt = 0.002, a = 10.0, lead = 0.06;
	Jog jog;
	jog.rebase(0.5, 6.0, -2.8, 2.8);
	check(near(jog.lowest(), -2.8) && near(jog.highest(), 2.8), "a range of 6 rad: the whole joint, limit to limit");
	// The joint does not move at all (held): the stick at 1 rad/s for 2 s.
	double most = 0.0;
	for (int i = 0; i < 1000; ++i) {
		jog.step(1.0, dt, true, a, 0.5, lead);
		most = std::max(most, jog.position() - 0.5);
	}
	check(jog.velocity() == 0.0 && most >= lead && most < lead + 1.0 * dt + 1e-9,
			"a held joint: the reference stops a lead ahead, within one cycle's travel");
	check(jog.heldBack() == 1 && jog.atEnd() == 0, "... and says it is held back, that way");
	double least = 1.0;
	for (int i = 0; i < 250; ++i) {
		jog.step(0.0, dt, true, a, 0.5, lead);
		least = std::min(least, jog.position() - 0.5);
	}
	check(std::fabs(jog.position() - 0.5) < 0.004 && jog.velocity() == 0.0 && least > -0.001 && jog.heldBack() == 0,
			"stick let go: within half a second the reference is back at the joint, without passing it, and stays");
	for (int i = 0; i < 1000; ++i) {
		jog.step(-1.0, dt, true, a, 0.5, lead);
	}
	check(jog.velocity() == 0.0 && 0.5 - jog.position() >= lead && 0.5 - jog.position() < lead + 1.0 * dt + 1e-9 &&
			jog.heldBack() == -1, "the other way: a lead behind it, and no further");
	jog.step(1.0, dt, true, a, 0.5, lead);
	check(jog.velocity() > 0.0 && jog.heldBack() == 0, "the stick turned back: the reference moves off at once");

	// As once on the arms: J7 turned at 2 rad/s, 8 mrad behind its
	// reference, into its stop at -1.38 rad. The first version's reference
	// went 0.2 rad past the stop, which at 24 Nm/rad is the controller's limit.
	jog.rebase(0.16, 6.0, -2.8, 2.8);
	const double stop = -1.38;
	double q = 0.16, worst = 0.0;
	for (int i = 0; i < 1500; ++i) {
		jog.step(-2.0, dt, true, a, q, lead);
		q = std::max(stop, jog.position() + 0.008);
		worst = std::max(worst, q - jog.position());
	}
	printf("       into a stop at 2 rad/s: the reference gets %.1f mrad past the joint at most (%.2f Nm at 24 Nm/rad)\n",
			1000.0 * worst, 24.0 * worst);
	check(q == stop && worst < lead + 2.0 * dt + 1e-9 && jog.velocity() == 0.0 && jog.heldBack() == -1,
			"into a stop at 2 rad/s: the reference stops a lead past it, within one cycle's travel");
	for (int i = 0; i < 250; ++i) {
		jog.step(0.0, dt, true, a, q, lead);
	}
	check(std::fabs(jog.position() - stop) < 0.004 && jog.heldBack() == 0, "... and comes back to the stop when the stick is let go");

	// Held, and then let go by what held it while the stick still points: it goes on.
	jog.rebase(0.0, 6.0, -2.8, 2.8);
	for (int i = 0; i < 250; ++i) {
		jog.step(1.0, dt, true, a, 0.0, lead);
	}
	for (int i = 0; i < 500; ++i) {
		jog.step(1.0, dt, true, a, jog.position() - 0.01, lead);
	}
	check(near(jog.velocity(), 1.0, 1e-6) && jog.heldBack() == 0, "the joint comes free with the stick still held: it goes on");

	// A push from outside with the stick at rest moves nothing: the reference
	// stays, and the controller holds with all it has.
	jog.rebase(1.0, 6.0, -2.8, 2.8);
	for (int i = 0; i < 500; ++i) {
		jog.step(0.0, dt, true, a, 0.8, lead);
	}
	check(jog.position() == 1.0 && jog.heldBack() == 0, "pushed 0.2 rad away from outside, stick at rest: the reference stays");

	// At an end of the range, with the stick pointing past it.
	jog.rebase(2.7, 6.0, -2.8, 2.8);
	for (int i = 0; i < 500; ++i) {
		jog.step(1.0, dt, true, a, jog.position(), lead);
	}
	check(near(jog.position(), 2.8) && jog.atEnd() == 1 && jog.heldBack() == 0, "at the end of the range with the stick still pointing: it says so");
	jog.step(0.0, dt, true, a, jog.position(), lead);
	check(jog.atEnd() == 0, "... and no longer once the stick is let go");

	// A joint that follows 20 mrad behind is not slowed.
	jog.rebase(0.0, 6.0, -2.8, 2.8);
	for (int i = 0; i < 500; ++i) {
		jog.step(1.0, dt, true, a, jog.position() - 0.02, lead);
	}
	check(near(jog.velocity(), 1.0, 1e-6) && near(jog.position(), 0.95, 5e-3), "a joint that follows: the full rate");
	// Without a measurement, or without a lead: as before.
	jog.rebase(0.0, 6.0, -2.8, 2.8);
	for (int i = 0; i < 500; ++i) {
		jog.step(1.0, dt, true, a, std::nan(""), lead);
	}
	check(near(jog.position(), 0.95, 5e-3), "no measured angle: no lead");
}

void testTrim() {
	using namespace joint_jog;
	printf("the leader's joint on top of the stick\n");
	const double dt = 0.002;
	Trim t;
	check(t.wantedShare() == 0.0 && t.corner() == 15.0, "unless set: no share, 15 Hz");
	for (int i = 0; i < 1000; ++i) t.step(0.3, dt, true, -1.0, 1.0);
	check(t.offset() == 0.0 && t.rate() == 0.0 && t.shareNow() == 0.0, "share 0: nothing, whatever the leader's joint does");
	t.set(1.0);
	for (int i = 0; i < 250; ++i) t.step(0.3, dt, true, -1.0, 1.0);
	check(near(t.shareNow(), 0.5, 1e-6) && near(t.offset(), 0.15, 2e-3), "share 1: half in after 0.5 s");
	for (int i = 0; i < 350; ++i) t.step(0.3, dt, true, -1.0, 1.0);
	check(t.shareNow() == 1.0 && near(t.offset(), 0.3, 1e-6) && std::fabs(t.rate()) < 1e-6, "all in after a second: the leader's angle");
	// what the wrist motors play there: 16 mrad at 100 Hz
	double biggest = 0.0, fastest = 0.0;
	for (int i = 0; i < 1000; ++i) {
		t.step(0.3 + 0.016 * std::sin(2.0 * M_PI * 100.0 * dt * i), dt, true, -1.0, 1.0);
		if (i > 500) {
			biggest = std::max(biggest, std::fabs(t.offset() - 0.3));
			fastest = std::max(fastest, std::fabs(t.rate()));
		}
	}
	printf("       16 mrad at 100 Hz on the leader's joint: %.2f mrad and %.2f rad/s in the reference (10 rad/s unfiltered)\n", 1000.0 * biggest, fastest);
	check(biggest < 0.0005 && fastest < 0.3, "a vibration of the leader's joint: a thirtieth of it or less reaches the reference");
	// the hand: 0.2 rad at 1 Hz
	biggest = 0.0;
	for (int i = 0; i < 2000; ++i) {
		t.step(0.2 * std::sin(2.0 * M_PI * 1.0 * dt * i), dt, true, -1.0, 1.0);
		if (i > 1000) biggest = std::max(biggest, std::fabs(t.offset()));
	}
	check(biggest > 0.19 && biggest < 0.2001, "a hand's turn at 1 Hz: all of it");
	// a jump of the whole range: no faster than the slew
	for (int i = 0; i < 1000; ++i) t.step(-0.35, dt, true, -1.0, 1.0);
	fastest = 0.0;
	for (int i = 0; i < 500; ++i) {
		t.step(0.35, dt, true, -1.0, 1.0);
		fastest = std::max(fastest, std::fabs(t.rate()));
	}
	check(fastest <= Trim::SLEW + 1e-9 && fastest > 2.0 && near(t.offset(), 0.35, 1e-4), "a jump through the whole range: 3 rad/s at most, and it gets there");
	// the stick's ends
	for (int i = 0; i < 500; ++i) t.step(0.35, dt, true, -1.0, 0.1);
	check(near(t.offset(), 0.1, 1e-9), "no further than the room above the stick's reference");
	for (int i = 0; i < 500; ++i) t.step(-0.35, dt, true, -0.05, 0.1);
	check(near(t.offset(), -0.05, 1e-9), "... or below it");
	for (int i = 0; i < 500; ++i) t.step(-0.35, dt, true, 0.0, 0.0);
	check(t.offset() == 0.0, "the stick at its end: none of it that way");
	// not linked: out over a second; a new link: from nothing
	for (int i = 0; i < 500; ++i) t.step(0.3, dt, true, -1.0, 1.0);
	for (int i = 0; i < 250; ++i) t.step(0.3, dt, false, -1.0, 1.0);
	check(near(t.shareNow(), 0.5, 1e-6) && near(t.offset(), 0.15, 1e-3), "not linked: half out after 0.5 s");
	for (int i = 0; i < 300; ++i) t.step(0.3, dt, false, -1.0, 1.0);
	check(t.shareNow() == 0.0 && near(t.offset(), 0.0, 1e-9), "... and gone after a second");
	for (int i = 0; i < 600; ++i) t.step(0.3, dt, true, -1.0, 1.0);
	t.reset();
	check(t.offset() == 0.0 && t.shareNow() == 0.0 && t.wantedShare() == 1.0, "reset(): from nothing, the share asked for kept");
	t.step(std::nan(""), dt, true, -1.0, 1.0);
	check(t.offset() == 0.0, "an angle that is not a number: nothing");
	t.set(3.0, 100.0);
	check(t.wantedShare() == 1.0 && t.corner() == Trim::HZ_MOST, "the share and the low-pass are kept to their ranges");
	t.set(-1.0, 1.0);
	check(t.wantedShare() == 0.0 && t.corner() == Trim::HZ_LEAST, "... both ways");
}

void testPress() {
	using namespace speed_buttons;
	printf("a button's own action\n");
	Press p(0.3);
	// update() every 10 ms: down from `from` to `to` s, another button down from a to b; how often it fires, and when first
	auto run = [&p](double from, double to, double a, double b, double* first) {
		int fired = 0;
		*first = -1.0;
		for (int i = 0; i < 300; ++i) {
			const double t = 0.01 * i;
			if (p.update(t, t >= from - 1e-9 && t < to - 1e-9, t >= a - 1e-9 && t < b - 1e-9)) {
				++fired;
				if (*first < 0.0) *first = t;
			}
		}
		return fired;
	};
	double at;
	check(run(0.5, 0.7, 9.0, 9.0, &at) == 0, "a brush of 0.2 s: nothing");
	check(run(0.5, 2.5, 9.0, 9.0, &at) == 1 && std::fabs(at - 0.8) < 0.011, "held: once, 0.3 s in, however long it is held");
	check(run(0.5, 1.5, 0.0, 3.0, &at) == 0, "with another button down all the while (the gripper's trigger): nothing");
	check(run(0.5, 1.5, 0.6, 0.65, &at) == 0, "the other one down for a moment during the press: nothing for that press");
	check(run(0.5, 1.5, 0.0, 0.4, &at) == 1, "the other one let go before the press began: it counts");
	check(run(0.5, 1.0, 9.0, 9.0, &at) == 1 && run(0.5, 1.0, 9.0, 9.0, &at) == 1, "a second press: again once");
	// the messages stop while it is held: still down when they come back is not a press
	p.update(10.0, true, false);
	p.release();
	bool fired = false;
	for (int i = 1; i < 100; ++i) fired = fired || p.update(10.0 + 0.01 * i, true, false);
	check(!fired, "held across a gap in the messages: nothing");
	p.update(12.0, false, false);
	for (int i = 1; i < 100; ++i) fired = fired || p.update(12.0 + 0.01 * i, true, false);
	check(fired, "let go and pressed again: it counts");
}

void testSpeedButtons() {
	using namespace speed_buttons;
	Stepper s(1.0, 0.1, 2.0);
	check(s.value() == 1.0 && !s.atHighest() && !s.atLowest(), "the start");
	double t = 0.0;
	check(s.update(t, false, false) == NONE && s.value() == 1.0, "no button: nothing");
	check(s.update(t += 0.01, true, false) == CHANGED && near(s.value(), 1.41421356, 1e-6), "faster pressed: one step, 1.41");
	int events = 0;
	for (int i = 0; i < 40; ++i) {
		events += s.update(t += 0.01, true, false) != NONE;
	}
	check(events == 0 && near(s.value(), 1.41421356, 1e-6), "held 0.4 s: still that step");
	check(s.update(t += 0.11, true, false) == CHANGED && s.value() == 2.0 && s.atHighest(), "held 0.5 s: the next step, 2.0, the highest");
	events = 0;
	for (int i = 0; i < 200; ++i) {
		events += s.update(t += 0.01, true, false) != NONE;
	}
	check(events == 0 && s.value() == 2.0, "held on at the top: nothing more");
	s.update(t += 0.01, false, false);
	check(s.update(t += 0.01, true, false) == AT_END && s.value() == 2.0, "a new press at the top: it says so");
	s.update(t += 0.01, false, false);
	check(s.update(t += 0.01, false, true) == CHANGED && near(s.value(), 1.41421356, 1e-6), "slower: back one step");
	s.update(t += 0.01, false, false);
	check(s.update(t += 0.01, false, true) == CHANGED && near(s.value(), 1.0, 1e-9), "and again: the start, exactly");
	// Held: a step at once, one after 0.5 s, then one every 0.25 s.
	s.update(t += 0.01, false, false);
	int steps = 0;
	for (int i = 0; i < 135; ++i) {  // 1.35 s
		steps += s.update(t += 0.01, false, true) == CHANGED;
	}
	check(steps == 5 && near(s.value(), std::pow(1.41421356, -5.0), 1e-6), "slower held 1.35 s: five steps");
	for (int i = 0; i < 300; ++i) {
		s.update(t += 0.01, false, true);
	}
	check(s.value() == 0.1 && s.atLowest(), "held on: the lowest, 0.1, exactly");
	s.update(t += 0.01, false, false);
	check(s.update(t += 0.01, true, true) == NONE && s.value() == 0.1, "both buttons: neither");
	s.update(t += 0.01, true, false);
	s.release();
	check(s.update(t += 1.0, false, false) == NONE, "release(): the held button is forgotten");
	Stepper fixed(0.8, 0.0, 0.0);
	check(fixed.update(0.0, true, false) == AT_END && fixed.value() == 0.8, "no room either way: the speed stays");
	Stepper top(250.0, 20.0, 250.0);
	check(top.atHighest() && top.update(0.0, true, false) == AT_END && top.update(1.0, false, false) == NONE &&
			top.update(1.1, false, true) == CHANGED && near(top.value(), 176.78, 0.01), "starting at the top: up does nothing, down steps");
}

typedef units::JointPositions<8>::type jp8;
typedef units::JointVelocities<8>::type jv8;
typedef units::JointTorques<8>::type jt8;
typedef units::JointPositions<7>::type jp7;
typedef units::JointVelocities<7>::type jv7;
typedef units::JointTorques<7>::type jt7;

/* Reads a signal each execution cycle. */
template <typename T>
class Probe : public systems::System, public systems::SingleInput<T> {
public:
	explicit Probe(systems::ExecutionManager* em)
		: System("Probe"), systems::SingleInput<T>(this), defined(false) {
		em->startManaging(*this);
	}
	virtual ~Probe() { this->mandatoryCleanUp(); }
	T value;
	bool defined;

protected:
	virtual void operate() {
		value = this->input.getValue();
		defined = true;
	}
};

void cycles(systems::ManualExecutionManager* a, systems::ManualExecutionManager* b, int n) {
	for (int i = 0; i < n; ++i) {
		a->runExecutionCycle();
		b->runExecutionCycle();
		usleep(2000);
	}
}

/* A leader whose J8 is turned 0.3 rad from its sync angle and a follower whose
 * J7 sits 0.12 rad from its own. */
void testPair(bool stick, int port) {
	using wam8g_teleop::FOLLOWER_SYNC_POSE;
	using wam8g_teleop::SYNC_POSE;
	printf("%s, ports %d/%d\n", stick ? "a leader and a follower with the J7 stick" : "the same pair without it", port, port + 1);
	systems::ManualExecutionManager lem(0.002), fem(0.002);
	jp8 ljp;
	for (int i = 0; i < 8; ++i) ljp[i] = SYNC_POSE[i];
	ljp[5] += 0.10;  // J6 -> the follower's J5
	ljp[6] += 0.20;  // J7 -> its J6, reversed
	ljp[7] += 0.30;  // J8 -> its J7
	systems::Constant<jp8> lJp(ljp);
	systems::Constant<jv8> lJv(jv8(0.0));
	systems::Constant<jt8> lZero(jt8(0.0));
	LeaderWam8g leader(&lem, "127.0.0.1", port, port + 1, teleop_law::U4, wam8g_teleop::WristMap::coupled(), true);
	systems::connect(lJp.output, leader.wamJPIn);
	systems::connect(lJv.output, leader.wamJVIn);
	systems::connect(lZero.output, leader.extTorqueIn);
	systems::connect(lZero.output, leader.wamGravIn);
	systems::connect(lZero.output, leader.wamDynIn);
	Probe<jp8> leaderRef(&lem);
	systems::connect(leader.theirJPOutput, leaderRef.input);

	jp7 fjp;
	for (int i = 0; i < 7; ++i) fjp[i] = FOLLOWER_SYNC_POSE[i];
	fjp[6] -= 0.12;
	systems::Constant<jp7> fJp(fjp);
	systems::Constant<jv7> fJv(jv7(0.0));
	systems::Constant<jt7> fZero(jt7(0.0));
	Follower<7> follower(&fem, "127.0.0.1", port + 1, port);
	systems::connect(fJp.output, follower.wamJPIn);
	systems::connect(fJv.output, follower.wamJVIn);
	systems::connect(fZero.output, follower.extTorqueIn);
	systems::connect(fZero.output, follower.wamGravIn);
	systems::connect(fZero.output, follower.wamDynIn);
	Probe<jp7> followerRef(&fem);
	systems::connect(follower.theirJPOutput, followerRef.input);
	if (stick) {
		follower.setJ7Stick(true, 1.5, -2.8, 2.8, FOLLOWER_SYNC_POSE[6]);
	}
	check(follower.getJ7Stick() == stick, stick ? "the option is on" : "the option is off");

	cycles(&lem, &fem, 100);
	leader.tryLink();
	follower.tryLink();
	cycles(&lem, &fem, 50);
	check(leader.isLinked() && follower.isLinked(), "both linked");
	check(near(followerRef.value[4], FOLLOWER_SYNC_POSE[4] + 0.10) && near(followerRef.value[5], FOLLOWER_SYNC_POSE[5] - 0.20),
			"the follower's J5 and J6 follow the leader's J6 and J7");

	if (!stick) {
		check(near(followerRef.value[6], FOLLOWER_SYNC_POSE[6] + 0.30), "the follower's J7 follows the leader's J8");
		check(near(leaderRef.value[7], SYNC_POSE[7] - 0.12), "the leader's J8 follows the follower's J7");
		follower.setJ7Rate(1.0);
		cycles(&lem, &fem, 50);
		check(near(followerRef.value[6], FOLLOWER_SYNC_POSE[6] + 0.30), "a rate without the option: nothing");
		return;
	}

	check(near(followerRef.value[6], fjp[6]), "the follower's J7 reference is its own angle at the link, not the leader's J8");
	check(near(leaderRef.value[7], SYNC_POSE[7]), "the leader's J8 reference is its sync angle, whatever the follower's J7");
	check(near(leaderRef.value[5], SYNC_POSE[5]) && near(leaderRef.value[6], SYNC_POSE[6]),
			"the leader's J6 and J7 still follow the follower's J5 and J6");

	follower.setJ7Rate(0.5);
	cycles(&lem, &fem, 250);
	// 25 cycles to 0.5 rad/s cover 13 mrad, the other 225 a mrad each.
	check(near(followerRef.value[6], fjp[6] + 0.238, 0.01), "0.5 s at 0.5 rad/s: J7's reference 0.238 rad on");
	check(near(leaderRef.value[7], SYNC_POSE[7]), "... and the leader's J8 reference where it was");
	check(near(followerRef.value[4], FOLLOWER_SYNC_POSE[4] + 0.10), "... and the follower's J5 too");

	follower.setJ7Rate(0.0);
	cycles(&lem, &fem, 50);
	const double held = followerRef.value[6];
	cycles(&lem, &fem, 50);
	check(followerRef.value[6] == held && near(held, fjp[6] + 0.25, 0.012), "rate zero: at rest 0.1 s later, and it stays");

	follower.unlink();
	follower.setJ7Rate(-1.0);
	cycles(&lem, &fem, 100);
	check(!follower.isLinked() && followerRef.value[6] == held, "unlinked: the rate does nothing, J7's reference holds");

	follower.setJ7Rate(0.0);
	follower.tryLink();
	cycles(&lem, &fem, 20);
	check(follower.isLinked() && near(followerRef.value[6], fjp[6]), "linked again: from J7's own angle again");

	follower.setJ7Rate(-2.0);
	cycles(&lem, &fem, 1000);
	check(near(followerRef.value[6], fjp[6] - 1.5), "held one way for 2 s: it stops at the range's end, 1.5 rad from the link");
	follower.setJ7Rate(2.0);
	cycles(&lem, &fem, 1500);
	check(near(followerRef.value[6], 2.8), "held the other way: it stops at the joint's limit, 2.8 rad");

	follower.halt();
	cycles(&lem, &fem, 30);
	check(near(followerRef.value[6], fjp[6]), "the follower stopped for good: its reference is its own position");
}

/* The stick and the leader's J8 together: the leader's J8 is 0.3 rad from its
 * sync angle, the follower's J7 stays 0.12 rad from its own. */
void testPairWrist(int port) {
	using wam8g_teleop::FOLLOWER_SYNC_POSE;
	using wam8g_teleop::SYNC_POSE;
	printf("the J7 stick with the leader's J8 on top, ports %d/%d\n", port, port + 1);
	systems::ManualExecutionManager lem(0.002), fem(0.002);
	jp8 ljp;
	for (int i = 0; i < 8; ++i) ljp[i] = SYNC_POSE[i];
	ljp[7] += 0.30;
	systems::Constant<jp8> lJp(ljp);
	systems::Constant<jv8> lJv(jv8(0.0));
	systems::Constant<jt8> lZero(jt8(0.0));
	LeaderWam8g leader(&lem, "127.0.0.1", port, port + 1, teleop_law::U4, wam8g_teleop::WristMap::coupled(), true);
	systems::connect(lJp.output, leader.wamJPIn);
	systems::connect(lJv.output, leader.wamJVIn);
	systems::connect(lZero.output, leader.extTorqueIn);
	systems::connect(lZero.output, leader.wamGravIn);
	systems::connect(lZero.output, leader.wamDynIn);
	Probe<jp8> leaderRef(&lem);
	systems::connect(leader.theirJPOutput, leaderRef.input);
	jp7 fjp;
	for (int i = 0; i < 7; ++i) fjp[i] = FOLLOWER_SYNC_POSE[i];
	fjp[6] -= 0.12;
	systems::Constant<jp7> fJp(fjp);
	systems::Constant<jv7> fJv(jv7(0.0));
	systems::Constant<jt7> fZero(jt7(0.0));
	Follower<7> follower(&fem, "127.0.0.1", port + 1, port);
	systems::connect(fJp.output, follower.wamJPIn);
	systems::connect(fJv.output, follower.wamJVIn);
	systems::connect(fZero.output, follower.extTorqueIn);
	systems::connect(fZero.output, follower.wamGravIn);
	systems::connect(fZero.output, follower.wamDynIn);
	Probe<jp7> followerRef(&fem);
	systems::connect(follower.theirJPOutput, followerRef.input);
	follower.setJ7Stick(true, 1.5, -2.8, 2.8, FOLLOWER_SYNC_POSE[6]);
	check(follower.getJ7Wrist() == 0.0, "unless set: the stick alone");
	follower.setJ7Wrist(1.0);
	check(follower.getJ7Wrist() == 1.0 && follower.getJ7WristHz() == 15.0, "set: share 1, 15 Hz");

	cycles(&lem, &fem, 100);
	leader.tryLink();
	follower.tryLink();
	cycles(&lem, &fem, 30);
	check(leader.isLinked() && follower.isLinked(), "both linked");
	check(near(followerRef.value[6], fjp[6], 0.03), "at the link J7's reference is its own angle: the leader's J8 comes in from nothing");
	cycles(&lem, &fem, 600);
	check(near(followerRef.value[6], fjp[6] + 0.30, 1e-3), "a second later: the stick's reference plus the leader's J8 angle (0.3 rad)");
	// The follower's J7 does not move in this pair: it is where the stick's reference is, so the leader's J8 is told its sync angle.
	check(near(leaderRef.value[7], SYNC_POSE[7], 1e-3), "the leader's J8 reference: how far J7 is from the stick's reference (nothing here)");

	follower.setJ7Rate(0.5);
	cycles(&lem, &fem, 250);
	check(near(followerRef.value[6], fjp[6] + 0.238 + 0.30, 0.01), "0.5 s of stick at 0.5 rad/s: 0.238 rad more, the leader's part still on top");
	// J7 (which stays put) is now 0.238 rad behind the stick's reference: the leader's J8 follows it there.
	check(near(leaderRef.value[7], SYNC_POSE[7] - 0.238, 0.01), "... and the leader's J8 follows J7: 0.238 rad the other way");
	follower.setJ7Rate(0.0);
	cycles(&lem, &fem, 100);

	follower.setJ7Wrist(0.0);
	cycles(&lem, &fem, 600);
	check(near(followerRef.value[6], fjp[6] + 0.25, 0.012), "share 0 again: a second later the stick's reference alone");
	check(near(leaderRef.value[7], SYNC_POSE[7], 1e-6), "... and the leader's J8 holds its sync angle");

	follower.setJ7Wrist(1.0);
	follower.setJ7Rate(2.0);
	cycles(&lem, &fem, 1500);
	check(near(followerRef.value[6], 2.8, 1e-6), "the stick at the joint's limit (2.8 rad): the leader's J8 takes it no further");
	check(near(leaderRef.value[7], SYNC_POSE[7] - 0.33, 1e-6), "a J7 far from the stick's reference: the leader's J8 is asked 0.33 rad at most");
	follower.setJ7Rate(-0.5);
	cycles(&lem, &fem, 500);
	follower.setJ7Rate(0.0);
	cycles(&lem, &fem, 600);
	check(near(followerRef.value[6], 2.8 - 0.5 + 0.30, 0.03), "0.5 rad back from the limit: the leader's 0.3 rad is on top again");

	follower.unlink();
	cycles(&lem, &fem, 100);
	follower.tryLink();
	cycles(&lem, &fem, 20);
	check(follower.isLinked() && near(followerRef.value[6], fjp[6], 0.03), "linked again: from J7's own angle, the leader's part from nothing");
	follower.halt();
	cycles(&lem, &fem, 30);
	check(near(followerRef.value[6], fjp[6]), "the follower stopped for good: its reference is its own position");
}

}  // namespace

int main() {
	testStickRate();
	testJog();
	testLead();
	testTrim();
	testSpeedButtons();
	testPress();
	const int port = 47000 + (getpid() % 500) * 4;
	testPair(true, port);
	testPair(false, port + 2);
	testPairWrist(port + 4);
	printf("\n%d checks, %d failed\n", checks, failures);
	return failures == 0 ? 0 : 1;
}
