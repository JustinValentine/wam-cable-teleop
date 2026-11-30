#pragma once

/* Position gains raised while the follower's gripper is in contact (either
 * arm's --contact-gain, key k).
 *
 * Why. The pair is soft in a press because the position gains are what free
 * motion allows: raised everywhere they cost stability and the feel of free
 * motion (damping in free motion makes a wall feel softer, damping inside the
 * contact harder: van Beek et al. 2016). So kp and kd are scaled together by
 *
 *     1 + level (factor - 1)
 *
 * with the follower's contact level (0 in free motion, 1 in a firm contact:
 * ft_core::ContactLevel, sent to the leader in the link's packets). Statics:
 * raised on the follower alone the pair is stiffer and the hand holds less
 * than the contact force (x2: 1.7 times stiffer, 0.75 of the force); raised
 * on both arms alike the force scale stays and the stiffness goes with the
 * factor. In the pair model.
 *
 * This scales the library's own position controller, so its limits and its
 * derivative stay what they are. step() runs in the control thread every
 * cycle; factor 1 (the default) never touches the controller. The scale moves
 * by at most its whole range in 0.1 s, so a link that drops lets go smoothly.
 *
 * kd's own factor (either arm's --contact-gain-kd, the third number of key k).
 * With kp and kd both doubled the two arms' J1 (J2, J3) hum against each
 * other at 50-57 Hz in a firm contact, up to 4 Nm of motor torque on a third
 * of a milliradian (none at a factor of 1). The
 * coupling's torque is 2.4 to 3 ms late, and the mode's frequency rises with
 * the gains to where that has turned the D-term from a damper into a spring:
 * in a model of the two motor inertias, kp and kd x2 leaves no damping at 52
 * Hz, kp x2 with kd x1.2 to x1.4 a damping ratio of 0.1 at about 40 Hz
 * The stiffness, kp's, is not touched. Unless set kd
 * goes with kp, as before. The wrist's kd is never scaled (below).
 *
 * PID: barrett::systems::PIDController<jp_type, jt_type>; V: its gain vector. */

#include <atomic>
#include <cmath>
#include <cstddef>

template <typename PID, typename V>
class ContactGains {
public:
	static double most() { return 2.0; }

	ContactGains() : pid(NULL), factor(1.0), applied(1.0), haveBase(false), wristFactor(1.0), appliedWrist(1.0), wristFirst(0),
	                 wristCount(0), kdFactor(0.0), appliedKd(1.0) {}

	/* The wrist beside it (either arm's --contact-gain-wrist, the second number
	 * of key k): kp alone of `count` joints from `first` on, times
	 * 1 + wristLevel (factor - 1). Not kd: with kp and kd of the follower's J5
	 * and J6 both doubled its wrist rang at 53 Hz. Why at all: a
	 * hit knocks the follower's wrist 29 mrad off its reference (6 mm at the
	 * fingertips) with its controller at a third of its limit, so it is the
	 * gain that gives, and the 30 and 25 Nm/rad there are under the WAM's own
	 * 50. The wrist's level is given apart from the arm's (the caller holds it
	 * at 1 for a moment after a contact is marked: the arm's level takes 0.2 s
	 * to come in, the knock is over in 60 ms), and its scale moves over its
	 * whole range in WRIST_SLEW, not 0.1 s. At a mark the error is small, so
	 * the step in kp is no step in torque. */
	static double wristMost() { return 2.0; }
	static constexpr double WRIST_SLEW = 0.02;  // s over the whole range
	void setWristJoints(size_t first, size_t count) {
		wristFirst = first;
		wristCount = count;
	}
	void setWristFactor(double f) { wristFactor = f < 1.0 ? 1.0 : (f > wristMost() ? wristMost() : f); }
	double getWristFactor() const { return wristFactor; }
	double wristScale() const { return appliedWrist; }

	/* Before the loop uses it. */
	void attach(PID* controller) { pid = controller; }
	bool attached() const { return pid != NULL; }
	/* From any thread: 1 is off, up to most(). The gains the controller has
	 * when this first leaves 1 are the ones scaled; change them (key t) only
	 * while it is 1. */
	void setFactor(double f) { factor = f < 1.0 ? 1.0 : (f > most() ? most() : f); }
	double getFactor() const { return factor; }
	double scale() const { return applied; }
	/* kd's own factor at a full contact level: 1 (kd left as it is) to most();
	 * 0 or less: kd goes with kp's factor, as it always did. It acts only
	 * while kp's factor is above 1. From any thread. */
	void setKdFactor(double f) { kdFactor = !(f > 0.0) ? 0.0 : (f < 1.0 ? 1.0 : (f > most() ? most() : f)); }
	double getKdFactor() const { return kdFactor; }
	double kdScale() const { return appliedKd; }

	/* Control thread. level 0..1; the first `joints` joints are scaled.
	 * wristLevel 0..1 for setWristFactor()'s joints (below 0: the same level). */
	void step(double level, size_t joints, double period, double wristLevel = -1.0) {
		if (pid == NULL) {
			return;
		}
		const double f = factor, fw = wristCount > 0 ? wristFactor.load() : 1.0;
		if (f <= 1.0 && fw <= 1.0 && !haveBase) {
			return;  // off, and nothing to undo
		}
		if (!haveBase) {
			baseKp = pid->getKp();
			baseKd = pid->getKd();
			haveBase = true;
			applied = 1.0;
			appliedWrist = 1.0;
			appliedKd = 1.0;
		}
		const double l = level < 0.0 ? 0.0 : (level > 1.0 ? 1.0 : level);
		const double want = f > 1.0 ? 1.0 + l * (f - 1.0) : 1.0;
		const double step = (most() - 1.0) * period / 0.1;
		const double next = want > applied ? (want - applied < step ? want : applied + step)
		                                   : (applied - want < step ? want : applied - step);
		// setKdFactor(): unless set, kd's scale is kp's, cycle by cycle
		const double fd = kdFactor;
		const double wantKd = (f > 1.0 && fd > 0.0) ? 1.0 + l * (fd - 1.0) : want;
		const double nextKd = wantKd > appliedKd ? (wantKd - appliedKd < step ? wantKd : appliedKd + step)
		                                         : (appliedKd - wantKd < step ? wantKd : appliedKd - step);
		const double lw = wristLevel < 0.0 ? l : (wristLevel > 1.0 ? 1.0 : wristLevel);
		const double wantWrist = fw > 1.0 ? 1.0 + lw * (fw - 1.0) : 1.0;
		const double stepWrist = (wristMost() - 1.0) * period / WRIST_SLEW;
		const double nextWrist = wantWrist > appliedWrist ? (wantWrist - appliedWrist < stepWrist ? wantWrist : appliedWrist + stepWrist)
		                                                  : (appliedWrist - wantWrist < stepWrist ? wantWrist : appliedWrist - stepWrist);
		if (next != applied || nextWrist != appliedWrist || nextKd != appliedKd) {
			V kp = baseKp, kd = baseKd;
			for (size_t j = 0; j < joints; ++j) {
				kp[j] *= next;
				kd[j] *= nextKd;
			}
			for (size_t j = wristFirst; j < wristFirst + wristCount; ++j) {
				kp[j] *= nextWrist;
			}
			pid->setKp(kp);
			pid->setKd(kd);
			applied = next;
			appliedWrist = nextWrist;
			appliedKd = nextKd;
		}
		if (f <= 1.0 && fw <= 1.0 && applied == 1.0 && appliedWrist == 1.0 && appliedKd == 1.0) {
			haveBase = false;  // off again: the controller's gains are its own
		}
	}

private:
	PID* pid;
	std::atomic<double> factor;
	double applied;
	bool haveBase;
	V baseKp, baseKd;
	std::atomic<double> wristFactor;
	double appliedWrist;
	size_t wristFirst, wristCount;
	std::atomic<double> kdFactor;  // setKdFactor(): 0: with kp
	double appliedKd;
};
