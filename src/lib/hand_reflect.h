#pragma once

/* Wrist load scaling for unequal hand points.
 *
 * The wrists are coupled joint to joint. The follower's grasp point is `grasp`
 * metres out from its wrist centre along the tool axis, the axis of its J7,
 * and the leader's handle only `hand` metres out from its own. A force at the
 * grasp point loads the follower's J6 over the whole lever, its J5 over the
 * lever times the sine of J6, and its J7 not at all; the handle sits the same
 * way on the leader's J7 and J6. So a force on the gripper should reach each
 * of those two as scale = hand / grasp of its partner's torque, and J8, whose
 * partner is the follower's J7, is left alone. The position coupling delivers
 * something else: whatever the follower's position controller pushes with.
 * On this follower that is about 0.65 of the sensor's torque, more or less a
 * friction band of about 0.3 Nm depending on the direction the load was
 * last moved in. The 0.65 looks like a difference between the arm's torque
 * unit and the sensor's; which of the two is off is not settled.
 *
 * So at low frequency the leader's wrist torque is steered to the measured
 * torque, scaled:
 *
 *     add = gain * lowpass( scale * sensed - delivered )
 *
 * sensed: the follower's measured wrist torque, mapped to this joint.
 * delivered: what this wrist's position controller and wrist force channel
 * apply. With gain 1 the wrist settles on scale * sensed. Above the filter's
 * corner the coupling acts as before, so a contact starts as stiff as it did.
 *
 * Two things keep the slow part from acting on what the sensor does not
 * measure. Below 1 Hz the leader's wrist no longer feels the position error,
 * so: (1) the sensed torque passes a deadzone (deadzone()), or a small offset
 * of the sensor would push a wrist that nobody holds, with only this wrist's
 * own friction against it; (2) the correction is limited to a slack for the
 * follower's friction plus the size of the sensed torque (allowed()), so that
 * when the follower's wrist is stopped by something the sensor does not see
 * (a joint stop, the wrist housing), the position error is felt again beyond
 * that slack. Both from a closed-loop simulation of the wrist pair; the
 * replay on recordings shows neither.
 *
 * `grasp` is the lever as the follower's sensor sees it
 * (scripts/grasp_lever.py). A moment about the grasp point is scaled with the
 * rest: telling it from the force's share needs the sensor's measuring origin
 * along the tool axis, which is not calibrated, and an error there would turn
 * part of a carried weight into a moment passed in full.
 *
 * No libbarrett: tested offline (test/test_hand_reflect.cpp). */

#include <cmath>

namespace hand_reflect {

const double DEADZONE = 0.15;  // Nm of sensed torque that is not passed on
const double SLACK = 0.5;      // Nm the correction may take out beyond what the sensor explains

/* The sensed torque the scaling acts on: what is beyond the deadzone. */
inline double deadzone(double sensed) {
	return sensed > DEADZONE ? sensed - DEADZONE : (sensed < -DEADZONE ? sensed + DEADZONE : 0.0);
}

/* The most the correction may be on a joint whose partner's sensed torque is
 * `sensed`, never more than `most`. */
inline double allowed(double sensed, double most) {
	const double l = SLACK + std::fabs(sensed);
	return l < most ? l : most;
}

struct Correction {
	double filtered[3];

	Correction() { reset(); }

	void reset() {
		filtered[0] = filtered[1] = filtered[2] = 0.0;
	}

	// One cycle. out = gain * filtered, with the filter itself held within
	// limit[i] Nm on joint i: when the limit widens (a load arrives) the
	// output follows at the filter's pace, not at once.
	void step(const double* want, const double* delivered, double gain, double cutoffHz, double period,
	          const double* limit, double* out) {
		const double k = cutoffHz > 0.0 ? 1.0 - std::exp(-2.0 * 3.14159265358979323846 * cutoffHz * period) : 1.0;
		for (int i = 0; i < 3; ++i) {
			filtered[i] += k * ((want[i] - delivered[i]) - filtered[i]);
			if (filtered[i] > limit[i]) filtered[i] = limit[i];
			if (filtered[i] < -limit[i]) filtered[i] = -limit[i];
			out[i] = gain * filtered[i];
		}
	}
};

}  // namespace hand_reflect
