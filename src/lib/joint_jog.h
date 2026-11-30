#pragma once

/* A joint of the follower turned from a joystick instead of by the leader
 * (follower --j7-stick): the stick gives a rate, and the control loop
 * integrates it into the joint's position reference, starting from where the
 * joint was when the arms linked.
 *
 *   stickRate()  the stick's deflection as rad/s: nothing inside the deadband,
 *                then proportional, `speed` at full deflection.
 *   Jog          the reference. rebase() at each link, step() every control
 *                cycle. The rate changes at `acceleration` at most, so the
 *                joint starts and stops smoothly; the reference stays within
 *                `range` of the link angle and inside the joint's own limits,
 *                and slows down before either end. Given the joint's measured
 *                angle and a `lead`, the stick does not take the reference
 *                further ahead of the joint than that: a joint that is held
 *                back (a stop, an obstacle, something grasped) is then pushed
 *                with the controller's stiffness times the lead and no more.
 *                The reference stops there at once, whatever its rate was,
 *                and when the stick is let go it comes back to the joint, so
 *                the push ends with the stick. A reference at rest is never
 *                moved by this: a joint pushed away from it from outside is
 *                held with the controller's whole stiffness.
 *
 * The first version let the reference come to rest at `acceleration` after the
 * lead was reached. At 2 rad/s that is 0.2 rad more: once the follower's J7
 * ran into its stop at that speed, the reference went 0.2 rad past it, the
 * controller reached its 5 Nm limit and the safety board's torque fault
 * stopped the arm.
 *
 * No library, no ROS: test/test_j7_stick.cpp. */

#include <algorithm>
#include <cmath>

namespace joint_jog {

inline double stickRate(double axis, double deadband, double speed) {
	if (!std::isfinite(axis) || !(deadband < 1.0)) {
		return 0.0;
	}
	const double a = std::max(-1.0, std::min(1.0, axis));
	const double beyond = std::fabs(a) - std::max(0.0, deadband);
	if (beyond <= 0.0) {
		return 0.0;
	}
	return (a > 0.0 ? 1.0 : -1.0) * speed * beyond / (1.0 - std::max(0.0, deadband));
}

class Jog {
public:
	Jog() : base(0.0), offset(0.0), rate(0.0), lo(0.0), hi(0.0), based(false), held(0), ended(0) {}

	static constexpr double RELAX_SPEED = 1.0;  // rad/s at most, a held-back reference on its way back to the joint
	static constexpr double RELAXED = 0.002;    // rad from the joint: it is back

	/* The reference starts at `position`, at rest. It may go `range` either
	 * way from there, and never beyond [jointLo, jointHi]. */
	void rebase(double position, double range, double jointLo, double jointHi) {
		base = position;
		offset = 0.0;
		rate = 0.0;
		lo = std::min(0.0, std::max(-range, jointLo - position));
		hi = std::max(0.0, std::min(range, jointHi - position));
		based = true;
		held = ended = 0;
	}

	/* One control cycle of dt seconds towards `wanted` rad/s. moving false
	 * (the arms are not linked): it comes to rest and holds. With lead > 0
	 * and the joint's measured angle: a reference that is `lead` or more
	 * ahead of the joint, and going or asked to go further, stops in this
	 * cycle (it gets at most one cycle's travel past the lead). It is then
	 * held back: while the stick still points that way it waits for the
	 * joint, and once the stick is let go it returns to the joint at
	 * RELAX_SPEED at most. */
	void step(double wanted, double dt, bool moving, double acceleration, double measured = std::nan(""),
			double lead = 0.0) {
		if (!based) {
			return;
		}
		if (!moving || !std::isfinite(wanted)) {
			wanted = 0.0;
		}
		const int way = wanted > 0.0 ? 1 : (wanted < 0.0 ? -1 : 0);  // the stick's
		if (lead > 0.0 && std::isfinite(measured)) {
			const double ahead = base + offset - measured;
			if (ahead >= lead && (way > 0 || rate > 0.0)) {
				wanted = std::min(wanted, 0.0);
				rate = std::min(rate, 0.0);
				held = 1;
			} else if (-ahead >= lead && (way < 0 || rate < 0.0)) {
				wanted = std::max(wanted, 0.0);
				rate = std::max(rate, 0.0);
				held = -1;
			} else if (held != 0 && way != 0) {
				held = 0;  // the joint came on, or the stick turned back
			}
			if (held != 0 && way == 0 && moving) {
				const double left = held * ahead - RELAXED;  // rad still to give back
				if (left > 0.0) {
					wanted = -held * std::min(RELAX_SPEED, std::sqrt(2.0 * acceleration * left));
				} else {
					held = 0;
				}
			}
		} else {
			held = 0;
		}
		// No faster than it can still stop before the end it is heading for.
		if (wanted > 0.0) {
			wanted = std::min(wanted, std::sqrt(2.0 * acceleration * std::max(0.0, hi - offset)));
		} else if (wanted < 0.0) {
			wanted = std::max(wanted, -std::sqrt(2.0 * acceleration * std::max(0.0, offset - lo)));
		}
		const double dv = acceleration * dt;
		rate += std::max(-dv, std::min(dv, wanted - rate));
		offset += rate * dt;
		if (offset >= hi) {
			offset = hi;
			rate = std::min(rate, 0.0);
		}
		if (offset <= lo) {
			offset = lo;
			rate = std::max(rate, 0.0);
		}
		// The stick points past an end the reference is at.
		ended = (way > 0 && offset >= hi) ? 1 : ((way < 0 && offset <= lo) ? -1 : 0);
	}

	/* At rest where it is, at once (the link is gone). */
	void stop() {
		rate = 0.0;
		held = ended = 0;
	}

	/* What keeps the reference from going the stick's way, and which way that
	 * is (+1, -1; 0: nothing): the joint is held back, or the reference is at
	 * the end of its range. */
	int heldBack() const { return held; }
	int atEnd() const { return ended; }

	bool isBased() const { return based; }
	double position() const { return base + offset; }
	double velocity() const { return rate; }
	double start() const { return base; }
	double lowest() const { return base + lo; }
	double highest() const { return base + hi; }

private:
	double base;    // rad, the joint's angle at the link
	double offset;  // rad from it
	double rate;    // rad/s
	double lo, hi;  // the offset's ends
	bool based;
	int held;       // +1, -1: the lead stopped it that way and it has not come free or back since
	int ended;      // +1, -1: at that end with the stick pointing past it
};

/* The leader's own joint on top of the stick (follower --j7-wrist): the
 * joint's reference is the stick's plus `share` of the leader's joint angle
 * from its rest. The leader's part goes through two low-pass poles and a
 * limit on its rate before it is used:
 *   - what the leader's wrist motors play there (the contact's vibration:
 *     above 80 Hz the wam8g's J8 turns 7 to 10 mrad for a Nm) would otherwise
 *     be this joint's reference and velocity, and its controller would buzz
 *     the gripper with Nm of it; at 15 Hz the two poles leave a fortieth at
 *     100 Hz;
 *   - a hand can turn that joint through its whole range in a tenth of a
 *     second.
 * The sum stays inside the ends the stick has (step()'s room). The share comes
 * in and goes out over FADE, and starts from nothing at each link. */
class Trim {
public:
	static constexpr double FADE = 1.0;        // s for the share to come in or go out
	static constexpr double SLEW = 3.0;        // rad/s at most
	static constexpr double HZ_DEFAULT = 15.0;
	static constexpr double HZ_LEAST = 3.0;
	static constexpr double HZ_MOST = 40.0;

	Trim() : wanted(0.0), share(0.0), hz(HZ_DEFAULT), y1(0.0), y2(0.0), out(0.0), vel(0.0) {}

	/* shareWanted 0 to 1 (0: the stick alone); cornerHz inside HZ_LEAST to HZ_MOST, or 0: as it is. */
	void set(double shareWanted, double cornerHz = 0.0) {
		wanted = !(shareWanted > 0.0) ? 0.0 : (shareWanted > 1.0 ? 1.0 : shareWanted);
		if (cornerHz > 0.0) {
			const double least = HZ_LEAST, most = HZ_MOST;
			hz = cornerHz < least ? least : (cornerHz > most ? most : cornerHz);
		}
	}
	double wantedShare() const { return wanted; }
	double corner() const { return hz; }

	/* A new link: nothing of the leader's joint is in yet. */
	void reset() {
		share = y1 = y2 = out = vel = 0.0;
	}

	/* One control cycle of dt seconds. angle: the leader's joint from its
	 * rest, in rad as this joint counts it. active false (not linked): the
	 * share goes out. roomBelow (<= 0) and roomAbove (>= 0): how far the
	 * stick's reference is from its lowest and highest. */
	void step(double angle, double dt, bool active, double roomBelow, double roomAbove) {
		const double ds = dt / FADE;
		share += std::max(-ds, std::min(ds, (active ? wanted : 0.0) - share));
		if (std::isfinite(angle)) {
			const double a = 1.0 - std::exp(-2.0 * 3.14159265358979323846 * hz * dt);
			y1 += a * (angle - y1);
			y2 += a * (y1 - y2);
		}
		const double want = std::max(std::min(0.0, roomBelow), std::min(std::max(0.0, roomAbove), share * y2));
		const double most = SLEW * dt;
		const double next = out + std::max(-most, std::min(most, want - out));
		vel = dt > 0.0 ? (next - out) / dt : 0.0;
		out = next;
	}

	double offset() const { return out; }   // rad added to the stick's reference
	double rate() const { return vel; }     // rad/s
	double shareNow() const { return share; }

private:
	double wanted, share;  // the share asked for, and as it is now
	double hz;
	double y1, y2;         // the two poles
	double out, vel;
};

}  // namespace joint_jog
