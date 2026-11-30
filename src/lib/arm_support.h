#pragma once

/* The operator's own arm carried by the leader (leader --arm-support, key s).
 * No libbarrett in here: test/test_low_latency.cpp.
 *
 * Why. The operator's forearm is strapped along the leader's forearm link, and
 * the task is done with the arm held out at
 * shoulder height (in testing the handle was 0.6 to 0.8 m out, within 0.2 m of
 * the WAM's shoulder's height): a few minutes of that tire the shoulder.
 *
 * What. One upward force F on a point of the operator's forearm, `along` metres
 * from their elbow, as torques on J1-J4: torque_j = F x (how far the point
 * rises per radian of joint j). With the shoulder held still, a human arm's
 * weight asks of the elbow and of the shoulder exactly what one such force
 * gives, whatever the pose and wherever the shoulder is:
 *     F = g (forearm and hand + 0.44 x upper arm),  along = g x forearm and hand x its centre / F
 * 20 to 30 N at about 0.16 m for 60 to 90 kg of body mass. The operator sets
 * F by feel. A vertical force never loads J1 (the base stands upright).
 * Checked against the leader's own gravity compensation on 5345 recorded
 * poses: the same sign on J2, J3 and J4 in every one.
 *
 * It is a weight taken off, not a push: what the operator does with the arm
 * is on top of it. The leader keeps it out of what its external-torque
 * estimate reads (lib/leader_wam8g.h, setArmSupport()), so the follower is
 * not told that the operator presses down.
 *
 * The geometry is the WAM's own (Barrett's DH rows for J1-J4). */

#include <cmath>

namespace arm_support {

const double UPPER_ARM = 0.55;      // m: the shoulder to the elbow
const double ELBOW_OFFSET = 0.045;  // m: the elbow's two offsets
inline double alongDefault() { return 0.16; }  // m from the operator's elbow
inline double alongLeast() { return 0.0; }
inline double alongMost() { return 0.30; }
inline double elbowMost() { return 0.30; }     // m: the operator's elbow out along the forearm link from the WAM's
inline double forceMost() { return 40.0; }     // N
inline double firstDefault() { return 12.0; }  // N: what the first tap of the button sets
inline double stepDefault() { return 4.0; }    // N more per tap after it

/* The button (leader --arm-support-button; lib/joy_button_ros.h): from off a
 * tap sets `first` newtons, each tap after it `step` more, up to the most.
 * Whatever is set now counts, the key's value too. */
inline double stepUp(double now, double first, double step) {
	const double next = now > 0.0 ? now + step : first;
	return next > forceMost() ? forceMost() : next;
}

/* q: J1-J4, rad. The operator's forearm lies on the forearm link's line, their
 * elbow `elbow` m out along it from the WAM's elbow (their shoulder sits in
 * front of the WAM's, so the two elbows do not meet); the point is `along` m
 * further out. lift[j]: how far that point rises per radian of joint j, m/rad:
 * the torque on joint j per newton of upward force there. height: its height
 * above the shoulder, m. */
inline void liftPerNewton(const double* q, double along, double* lift, double* height = NULL, double elbow = 0.0) {
	static const double A[4] = {0.0, 0.0, ELBOW_OFFSET, -ELBOW_OFFSET};
	static const double ALPHA[4] = {-M_PI / 2.0, M_PI / 2.0, -M_PI / 2.0, M_PI / 2.0};
	static const double D[4] = {0.0, 0.0, UPPER_ARM, 0.0};
	double R[3][3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
	double o[3] = {0.0, 0.0, 0.0};
	double axis[4][3], origin[4][3];
	for (int j = 0; j < 4; ++j) {
		for (int i = 0; i < 3; ++i) {
			axis[j][i] = R[i][2];
			origin[j][i] = o[i];
		}
		// this joint's frame: Rz(q) Tz(d) Tx(a) Rx(alpha)
		const double c = std::cos(q[j]), s = std::sin(q[j]), ca = std::cos(ALPHA[j]), sa = std::sin(ALPHA[j]);
		const double L[3][3] = {{c, -s * ca, s * sa}, {s, c * ca, -c * sa}, {0.0, sa, ca}};
		const double t[3] = {A[j] * c, A[j] * s, D[j]};
		double next[3][3];
		for (int i = 0; i < 3; ++i) {
			o[i] += R[i][0] * t[0] + R[i][1] * t[1] + R[i][2] * t[2];
			for (int k = 0; k < 3; ++k) {
				next[i][k] = R[i][0] * L[0][k] + R[i][1] * L[1][k] + R[i][2] * L[2][k];
			}
		}
		for (int i = 0; i < 3; ++i) {
			for (int k = 0; k < 3; ++k) {
				R[i][k] = next[i][k];
			}
		}
	}
	const double out = elbow + along;
	const double p[3] = {o[0] + out * R[0][2], o[1] + out * R[1][2], o[2] + out * R[2][2]};
	for (int j = 0; j < 4; ++j) {
		// (axis x (p - origin)) . up
		lift[j] = axis[j][0] * (p[1] - origin[j][1]) - axis[j][1] * (p[0] - origin[j][0]);
	}
	if (height != NULL) {
		*height = p[2];
	}
}

/* The force itself, cycle by cycle: it comes in and goes out gradually, and
 * fades when the point rises faster than an arm is moved. It never turns
 * itself off: only the operator (key s, the button's hold) or the end of the
 * link does.
 *
 * With no arm on it the force lifts both arms (they are balanced and
 * coupled). Above FAST_FROM m/s of rise the force fades, to nothing at
 * FAST_TO, so a rise it drives itself goes no faster than that; it does not
 * stop. In a model of the two arms as 4 to 6 kg at the point with 2 to 4 N of
 * friction: the arm taken away with
 * 12 to 40 N on, it rises at 0.50 to 0.58 m/s, about 1 m in 2 s, to J2's
 * limit unless it is switched off. Switch it off before the arm comes out.
 *
 * step(): want, N (0: off); live (linked, the link alive, not halted); rise,
 * m/s, the point's upward speed. Returns the upward force this cycle, N. */
struct Support {
	static constexpr double RAMP = 10.0;       // N/s coming in
	static constexpr double RAMP_OUT = 40.0;   // N/s going out when it is set lower or the link goes
	static constexpr double FAST_FROM = 0.30;  // m/s of rise from which it fades
	static constexpr double FAST_TO = 0.60;    // ... and is gone

	Support() : now(0.0), applied(0.0) {}

	double step(double want, bool live, double rise, double dt) {
		const double target = (live && want > 0.0) ? (want > forceMost() ? forceMost() : want) : 0.0;
		if (target > now) {
			now = (target - now < RAMP * dt) ? target : now + RAMP * dt;
		} else {
			now = (now - target < RAMP_OUT * dt) ? target : now - RAMP_OUT * dt;
		}
		const double fade = rise <= FAST_FROM ? 1.0 : (rise >= FAST_TO ? 0.0 : (FAST_TO - rise) / (FAST_TO - FAST_FROM));
		applied = now * fade;
		return applied;
	}

	double now;        // N: the force as it is set now, before the fade
	double applied;    // N: what the last cycle got
};

}  // namespace arm_support
