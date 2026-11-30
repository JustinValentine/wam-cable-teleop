#pragma once

/* A speed set with two buttons (the navigation controller's arrows): a press
 * of one moves it one step up a scale, a press of the other one step down,
 * and holding a button goes on stepping. The scale is the starting speed
 * times a fixed factor per step, kept between a lowest and a highest speed,
 * so the starting speed is always one of its steps and the two ends are
 * reached exactly.
 *
 * No library, no ROS. Used by lib/j7_stick_ros.h (the follower's J7) and
 * lib/robotiq_teleop_core.h (the gripper); test/test_j7_stick.cpp. */

#include <algorithm>
#include <cmath>

namespace speed_buttons {

enum Event {
	NONE,
	CHANGED,  // the speed is another one now
	AT_END,   // a new press, and the speed is at that end of the scale already
};

class Stepper {
public:
	/* start is the speed until a button is pressed; lowest and highest are
	 * moved to include it. factor > 1 is one step. A held button steps again
	 * after holdAfter seconds and then every repeatEvery. */
	explicit Stepper(double start = 1.0, double lowest = 1.0, double highest = 1.0, double factor = 1.4142135623730951,
			double holdAfter = 0.5, double repeatEvery = 0.25)
		: start(start > 0.0 ? start : 1.0), lo(std::min(lowest, this->start)), hi(std::max(highest, this->start)),
		  factor(factor > 1.001 ? factor : 1.4142135623730951), holdAfter(holdAfter), repeatEvery(repeatEvery), n(0), held(0),
		  nextRepeat(0.0) {
		if (!(lo > 0.0)) {
			lo = this->start;
		}
		// The steps it takes to get to each end; the last one may be shorter.
		up = static_cast<int>(std::ceil(std::log(hi / this->start) / std::log(this->factor) - 1e-6));
		down = static_cast<int>(std::ceil(std::log(this->start / lo) / std::log(this->factor) - 1e-6));
	}

	/* now in seconds on any steady clock, and the two buttons as they are.
	 * Both pressed counts as neither. */
	Event update(double now, bool faster, bool slower) {
		const int dir = faster == slower ? 0 : (faster ? 1 : -1);
		if (dir == 0) {
			held = 0;
			return NONE;
		}
		if (dir != held) {
			held = dir;
			nextRepeat = now + holdAfter;
			return step(dir) ? CHANGED : AT_END;
		}
		if (now >= nextRepeat) {
			nextRepeat = now + repeatEvery;
			return step(dir) ? CHANGED : NONE;
		}
		return NONE;
	}

	/* The buttons cannot be read any more (the controller is gone): a held
	 * one is not held. The speed stays. */
	void release() { held = 0; }

	double value() const {
		if (n >= up) {
			return hi;
		}
		if (n <= -down) {
			return lo;
		}
		return n == 0 ? start : start * std::pow(factor, n);
	}
	bool atHighest() const { return n >= up; }
	bool atLowest() const { return n <= -down; }
	double lowest() const { return lo; }
	double highest() const { return hi; }

private:
	bool step(int dir) {
		const int to = std::max(-down, std::min(up, n + dir));
		const bool changed = to != n;
		n = to;
		return changed;
	}

	double start, lo, hi, factor, holdAfter, repeatEvery;
	int n;          // steps from the start
	int up, down;   // steps to the ends
	int held;       // +1, -1: the button held; 0: none
	double nextRepeat;
};

/* One action for a press of a button, once it has been held for `hold`
 * seconds: a thumb brushing it does nothing. None at all if one of the
 * buttons that give it another meaning was down at any time during the press
 * (the navigation controller's cross with a trigger held is the gripper's),
 * and none for a button already down when it was last released from here
 * (release(): the messages stopped). */
class Press {
public:
	explicit Press(double hold = 0.3) : hold(hold), since(-1.0), spoiled(false), fired(false) {}

	/* now: s, any steady clock. down: the button. other: one of the others is
	 * down. True once a press, when it has been held long enough. */
	bool update(double now, bool down, bool other) {
		if (!down) {
			since = -1.0;
			spoiled = fired = false;
			return false;
		}
		if (since < 0.0) {
			since = now;
		}
		if (other) {
			spoiled = true;
		}
		if (!spoiled && !fired && now - since >= hold) {
			fired = true;
			return true;
		}
		return false;
	}
	/* The messages stopped: a button still down when they come back is not a new press. */
	void release() {
		if (since >= 0.0) {
			spoiled = true;
		}
	}

private:
	double hold;
	double since;  // s: when the press began; below 0: the button is up
	bool spoiled, fired;
};

}  // namespace speed_buttons
