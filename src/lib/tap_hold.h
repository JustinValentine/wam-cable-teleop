#pragma once

/* Two actions on one button: a tap, and a hold. A tap is a press let go
 * before `hold` seconds, said when it is let go; a press that lasts `hold`
 * seconds is a hold, said then, once, and its letting go is not a tap. A
 * press shorter than `least` (a thumb brushing the button) is neither.
 *
 * As with speed_buttons::Press: nothing for a press during which one of the
 * buttons that give it another meaning was down (the navigation controller's
 * circle with a trigger held is the gripper's), and nothing for a button
 * still down across a gap in the messages (release()).
 *
 * No library, no ROS. Used by lib/joy_button_ros.h (the leader's arm
 * support); test/test_low_latency.cpp. */

namespace tap_hold {

enum Tap {
	NO_TAP,
	TAP,
	HELD,
};

class TapHold {
public:
	explicit TapHold(double hold = 0.6, double least = 0.04) : hold(hold), least(least), since(-1.0), last(-1.0), spoiled(false), fired(false) {}

	/* now: s, any steady clock. down: the button. other: one of the others is down. */
	Tap update(double now, bool down, bool other) {
		if (!down) {
			const bool tap = since >= 0.0 && !spoiled && !fired && last - since >= least;
			since = -1.0;
			spoiled = fired = false;
			return tap ? TAP : NO_TAP;
		}
		if (since < 0.0) {
			since = now;
		}
		last = now;
		if (other) {
			spoiled = true;
		}
		if (!spoiled && !fired && now - since >= hold) {
			fired = true;
			return HELD;
		}
		return NO_TAP;
	}
	/* The messages stopped: a button down then is neither a tap nor a hold. */
	void release() {
		if (since >= 0.0) {
			spoiled = true;
		}
	}

private:
	double hold, least;
	double since;  // s: when the press began; below 0: the button is up
	double last;   // s: when it was last seen down
	bool spoiled, fired;
};

}  // namespace tap_hold
