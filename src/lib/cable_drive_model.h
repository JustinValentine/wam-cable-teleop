#pragma once

/* The WAM's J1-J4 inverse dynamics with cable-drive friction, for the
 * external-torque estimate of the sensorless teleop (no libbarrett; Eigen and
 * regressor_W.h only, so it is tested offline against the identification).
 *
 *   tau = W(q, dq, ddq) beta                   rigid body (physically consistent)
 *       + TM^T diag(I) TM ddq                  motor rotors
 *       + TM^T f(x)  +  f_J2,J3(q)             cable-drive friction (below)
 *       + TM^T diag(v) TM dq                   viscous, at the motors
 *       + offset
 *
 * x = TM q is the motor angle (TM: j2mp's J1-J4 block; motors 2 and 3 drive
 * J2 and J3 through the cable differential). The WAM's cables have no
 * backlash, so a motor encoder sees the joint's micro-motion amplified 18-42
 * times, and the friction after a reversal rises with how far the motor has
 * turned, not how fast: a cable stretching against friction until it slips.
 * Each element is that: a spring of slip displacement delta in series with a
 * Coulomb slider of force w (a Jenkins / Maxwell-slip element),
 *
 *     z <- clamp(z + dx, -delta, delta),    f = sum_i w_i z_i / delta_i,
 *
 * driven by position increments, so it does not chatter with velocity noise
 * at rest the way w tanh(100 dq) did. With w >= 0 every element is passive.
 * The identification (ident/) fits beta, w, I, v and the offsets in one convex
 * program; its parameter headers are cable_params_*.h. */

#include <cmath>

#include <Eigen/Core>

#include "regressor_W.h"

namespace cable_model {

const int KM = 6;  // elements per motor
const int KJ = 6;  // elements on J2 and J3 (joint side of the differential)

struct Params {
	double beta[30];            // regressor_W.h base parameters; its fv/fc slots are 0
	double TM[4][4];            // motor angle = TM q (rad)
	double motorDelta[KM];      // slip displacements, motor rad
	double motorW[4][KM];       // slip forces, Nm at the motor
	double jointDelta[KJ];      // slip displacements, joint rad (J2, J3)
	double jointW[2][KJ];       // slip forces, Nm at J2 and J3
	double motorViscous[4];     // Nm s/rad at the motor
	double rotor[4];            // kg m^2 at the motor
	double offset[4];           // Nm at the joint
	double tilt[2];             // base tilt, rad (arm_gravity::Model::tiltTorque; headers without it: 0)
};

typedef Eigen::Matrix<double, 4, 1> Vec4;

/* The feedforward's share of the friction elements by how fast a joint turns
 * (CableDriveDynamics; --ff-friction-rest). Friction is what keeps an arm
 * where it was left: with most of it fed forward, a small steady push (a
 * sensor's offset through the force channel, a gravity error) moves the arm
 * once the hand is off, and easing the feedforward off at rest does not help,
 * since it comes back with the first motion. So a joint that is nearly still
 * gets the smaller share `rest`, and keeps that much more of its friction to
 * stand on; one that moves gets `moving`. Between REST_SPEED and MOVING_SPEED
 * the share goes smoothly from one to the other, on the joint's speed
 * low-passed at SPEED_FILTER_HZ (libbarrett's velocity reads 2 to 8 mrad/s at
 * rest after that filter). rest negative, or not below moving: `moving` at
 * every speed. */
const double REST_SPEED = 0.020;     // rad/s
const double MOVING_SPEED = 0.080;   // rad/s
const double SPEED_FILTER_HZ = 10.0;
inline double speedShare(double speed, double rest, double moving) {
	if (!(rest >= 0.0) || rest >= moving) {
		return moving;
	}
	double x = (speed - REST_SPEED) / (MOVING_SPEED - REST_SPEED);
	x = x < 0.0 ? 0.0 : (x > 1.0 ? 1.0 : x);
	return rest + (moving - rest) * x * x * (3.0 - 2.0 * x);
}

/* The feedforward's friction elements on a joint that stands still
 * (Model::relaxFeedforward(); CableDriveDynamics). Still: the joint has stayed
 * within STILL_BAND of where it was for STILL_TIME (2 mrad/s and slower moves
 * that little in that time; the encoders step 0.04 to 0.1 mrad). Its elements
 * then lose their stretch with the time constant RELAX_TIME, so the steady
 * push the way the arm last went is gone within a second or two of the arm
 * coming to rest. A joint that moves at all, even slowly, stretches them
 * again within its slip displacements (0.3 to 15 mrad at the joint): the help
 * for a slow move is as before. The estimate's elements do not relax. */
const double STILL_BAND = 0.0005;  // rad
const double STILL_TIME = 0.25;    // s
const double RELAX_TIME = 0.5;     // s

/* The friction share in contact (CableDriveDynamics::setFeedforwardContact;
 * --ff-friction-contact). In a held press the leader swings against the
 * follower at 2 to 3 Hz: the contact force comes back to the leader late, so
 * the force channel feeds the swing, and the arms' friction is what takes its
 * energy. The share fed forward is that much of the friction given away (in
 * recorded presses the feedforward returned 9 to 11 of the 15 to 21
 * N m s/rad that the leader's J2 friction took). So with the contact level
 * (ft_core::ContactLevel: 0 in free motion, 1 in a firm contact) the share
 * goes from its free-motion value to `keep` times that; free motion stays as
 * light as it is. keep 1, or not a number from 0 to 1: no change.
 *
 * ContactFade is the level as the feedforward uses it: it moves by at most
 * its whole range in CONTACT_FADE_TIME, so a link that drops, or a level
 * that is switched off, never steps the feedforward torque. */
const double CONTACT_FADE_TIME = 0.1;  // s
inline double contactShare(double share, double level, double keep) {
	if (!(keep >= 0.0) || keep >= 1.0) {
		return share;
	}
	const double l = level > 0.0 ? (level < 1.0 ? level : 1.0) : 0.0;  // not a number: 0
	return share * (1.0 - l * (1.0 - keep));
}
struct ContactFade {
	double level;  // 0..1, as applied
	ContactFade() : level(0.0) {}
	double step(double wanted, double period) {
		const double w = wanted > 0.0 ? (wanted < 1.0 ? wanted : 1.0) : 0.0;  // not a number: 0
		const double most = period / CONTACT_FADE_TIME;
		level = w > level ? (w - level < most ? w : level + most) : (level - w < most ? w : level - most);
		return level;
	}
};

class Model {
public:
	explicit Model(const Params& p) : p(p), started(false) {
		for (int r = 0; r < 4; ++r) {
			for (int c = 0; c < 4; ++c) {
				TM(r, c) = p.TM[r][c];
			}
		}
		for (int i = 0; i < 30; ++i) {
			beta[i] = p.beta[i];
		}
		zero();
	}

	// Zero the friction states (the next update() starts from q).
	void reset() {
		started = false;
	}

	/* One control cycle. q, dq: libbarrett's joint position and velocity;
	 * ddq: the controller's acceleration (the same filter as in the
	 * identification: dq high-passed at 25 rad/s, low-passed at 50 rad/s). */
	void update(const Vec4& q, const Vec4& dq, const Vec4& ddq) {
		if (!started) {
			zero();
			qPrev = q;
			started = true;
		}
		// friction elements, from the position increment
		const Vec4 dqStep = q - qPrev;
		qPrev = q;
		const Vec4 dx = TM * dqStep;
		Vec4 fm, fmF;
		double ff = 0.0;
		for (int m = 0; m < 4; ++m) {
			double f = 0.0;
			for (int i = 0; i < KM; ++i) {
				zm[m][i] = clamp(zm[m][i] + dx[m], p.motorDelta[i]);
				f += p.motorW[m][i] * zm[m][i] / p.motorDelta[i];
				zmF[m][i] = clamp(zmF[m][i] + dx[m], p.motorDelta[i]);
				ff += p.motorW[m][i] * zmF[m][i] / p.motorDelta[i];
			}
			fm[m] = f;
			fmF[m] = ff;
			ff = 0.0;
		}
		hyst = TM.transpose() * fm;
		hystF = TM.transpose() * fmF;
		for (int j = 0; j < 2; ++j) {
			double f = 0.0;
			for (int i = 0; i < KJ; ++i) {
				zj[j][i] = clamp(zj[j][i] + dqStep[1 + j], p.jointDelta[i]);
				f += p.jointW[j][i] * zj[j][i] / p.jointDelta[i];
				zjF[j][i] = clamp(zjF[j][i] + dqStep[1 + j], p.jointDelta[i]);
				ff += p.jointW[j][i] * zjF[j][i] / p.jointDelta[i];
			}
			hyst[1 + j] += f;
			hystF[1 + j] += ff;
			ff = 0.0;
		}

		// rigid body: W is linear in ddq, so inertia = (W(q,dq,ddq) - W(q,dq,0)) beta
		double qa[4], dqa[4], ddqa[4], zero4[4] = {0.0, 0.0, 0.0, 0.0};
		for (int i = 0; i < 4; ++i) {
			qa[i] = q[i];
			dqa[i] = dq[i];
			ddqa[i] = ddq[i];
			qLast[i] = q[i];
			dqLast[i] = dq[i];
		}
		calculate_W(qa, dqa, zero4, W0);
		calculate_W(qa, dqa, ddqa, W1);
		for (int r = 0; r < 4; ++r) {
			double a = 0.0, b = 0.0;
			for (int c = 0; c < 30; ++c) {
				a += W0[r * 30 + c] * beta[c];
				b += W1[r * 30 + c] * beta[c];
			}
			rbNoAcc[r] = a;
			inert[r] = b - a;
		}
		Vec4 xdd = TM * ddq, xd = TM * dq, rot, visc;
		for (int m = 0; m < 4; ++m) {
			rot[m] = p.rotor[m] * xdd[m];
			visc[m] = p.motorViscous[m] * xd[m];
		}
		inert += TM.transpose() * rot;
		viscous = TM.transpose() * visc;
		for (int j = 0; j < 4; ++j) {
			off[j] = p.offset[j];
		}
	}

	// The components of the last update(), joint torques J1-J4 (Nm).
	const Vec4& gravityCoriolis() const { return rbNoAcc; }  // W(q, dq, 0) beta
	const Vec4& inertia() const { return inert; }             // links and rotors
	const Vec4& hysteresis() const { return hyst; }           // the friction elements
	/* The friction elements as the feedforward uses them: a second set, driven
	 * by the same motion, whose stretch relaxes on a joint that stands still
	 * (relaxFeedforward()). The elements keep the friction of the last motion
	 * as long as the arm stands; fed forward, that is a steady push the way
	 * the arm last went (once the move to the sync pose left 1.7 N m on
	 * J1 and J3, 1.2 N m of it fed forward at a rest share of 0.7, and the
	 * arms fell from the link on). The estimate keeps hysteresis(). */
	const Vec4& hysteresisFeedforward() const { return hystF; }
	/* Each of the feedforward's elements on these joints (still[0..3], J1-J4)
	 * keeps `keep` (0..1) of its stretch; a motor's elements when every joint
	 * it drives is still (motors 2 and 3 drive J2 and J3 together). */
	void relaxFeedforward(const bool still[4], double keep) {
		const bool motorStill[4] = {still[0], still[1] && still[2], still[1] && still[2], still[3]};
		for (int m = 0; m < 4; ++m) {
			if (motorStill[m]) {
				for (int i = 0; i < KM; ++i) {
					zmF[m][i] *= keep;
				}
			}
		}
		for (int j = 0; j < 2; ++j) {
			if (still[1 + j]) {
				for (int i = 0; i < KJ; ++i) {
					zjF[j][i] *= keep;
				}
			}
		}
	}
	const Vec4& viscousFriction() const { return viscous; }
	const Vec4& offset() const { return off; }
	Vec4 full() const { return rbNoAcc + inert + hyst + viscous + off; }
	// Everything but the inertial torque: what the matched estimate
	// (estimator_core.h) low-passes together with the commanded torque.
	Vec4 withoutInertia() const { return rbNoAcc + hyst + viscous + off; }

	/* The inertial torque (links and rotors) of another acceleration at the
	 * last update()'s q and dq: the regressor is linear in the acceleration. */
	Vec4 inertiaFor(const Vec4& ddq) {
		double ddqa[4];
		for (int i = 0; i < 4; ++i) {
			ddqa[i] = ddq[i];
		}
		calculate_W(qLast, dqLast, ddqa, W2);
		Vec4 out;
		for (int r = 0; r < 4; ++r) {
			double s = 0.0;
			for (int c = 0; c < 30; ++c) {
				s += (W2[r * 30 + c] - W0[r * 30 + c]) * beta[c];
			}
			out[r] = s;
		}
		const Vec4 xdd = TM * ddq;
		Vec4 rot;
		for (int m = 0; m < 4; ++m) {
			rot[m] = p.rotor[m] * xdd[m];
		}
		return out + TM.transpose() * rot;
	}

private:
	static double clamp(double z, double d) {
		return z > d ? d : (z < -d ? -d : z);
	}
	void zero() {
		for (int m = 0; m < 4; ++m) {
			for (int i = 0; i < KM; ++i) {
				zm[m][i] = zmF[m][i] = 0.0;
			}
		}
		for (int j = 0; j < 2; ++j) {
			for (int i = 0; i < KJ; ++i) {
				zj[j][i] = zjF[j][i] = 0.0;
			}
		}
		for (int i = 0; i < 4; ++i) {
			qLast[i] = dqLast[i] = 0.0;
		}
		for (int i = 0; i < 120; ++i) {
			W0[i] = 0.0;
		}
		rbNoAcc.setZero();
		inert.setZero();
		hyst.setZero();
		hystF.setZero();
		viscous.setZero();
		off.setZero();
	}

	const Params p;
	Eigen::Matrix<double, 4, 4> TM;
	double beta[30];
	double W0[120], W1[120], W2[120];
	double qLast[4], dqLast[4];
	double zm[4][KM], zj[2][KJ];
	double zmF[4][KM], zjF[2][KJ];  // hysteresisFeedforward()'s elements
	Vec4 qPrev;
	bool started;
	Vec4 rbNoAcc, inert, hyst, hystF, viscous, off;
};

}  // namespace cable_model
