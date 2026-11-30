#pragma once

/* The friction of the follower's wrist (J5-J7) as a feedforward
 * (follower --wrist-friction-model), modelled where it arises: at the three
 * wrist motors. J5 and J6 share two motors through the differential,
 *
 *   m5 = N (q5 - q6),  m6 = N (q5 + q6),  m7 = N7 q7,
 *
 * so turning one joint drags on both, and a joint-by-joint model cannot
 * describe it. Each motor carries spring-slider elements, as the arm's cable
 * model does (lib/cable_drive_model.h): element k of a motor stretches with
 * the motor's angle up to its slip distance and then slides,
 *
 *   z_k <- clamp(z_k + dm, +-delta_k),   f = sum_k w_k z_k / delta_k,
 *
 * and the joints get  tau5 = N (f5 + f6),  tau6 = N (-f5 + f6),  tau7 = N7 f7.
 *
 * The angles fed in are the reference's (the leader's wrist), not this arm's
 * own: the torque then helps the wrist along the way it is being led, and
 * closes no loop around this arm's own encoders (driven by those it acts as a
 * negative stiffness, and a model stiffer than the joint oscillates). The
 * torque is bounded by the sliding levels whatever comes in: 0.23 Nm on J5
 * and J6, 0.10 Nm on J7 with slax()'s parameters.
 *
 * No library, no ROS: test/test_wrist_friction.cpp. */

#include <algorithm>
#include <cmath>

namespace wrist_friction {

const int MOTORS = 3;
const int ELEMENTS = 6;

struct Params {
	double n;                         // m5, m6 per rad of J5 -+ J6
	double n7;                        // m7 per rad of J7
	double delta[ELEMENTS];           // rad at the motor
	double w[MOTORS][ELEMENTS];       // Nm at the motor, commanded units
};

/* The follower "slax" with the Robotiq gripper and the force/torque sensor:
 * fitted on its teleop recordings against the sensor (two runs, each
 * scored on the other; signals filtered at 12 Hz, which gives
 * the softer end of the presliding stiffness). No viscous term. */
inline Params slax() {
	const Params p = {
		9.7, -14.93,
		{0.0077, 0.016, 0.032, 0.064, 0.13, 0.26},
		{{0.00171473, 0.00172750, 0.00217117, 0.00084137, 0.0, 0.00261411},
		 {0.00817419, 0.0, 0.00296319, 0.00197050, 0.00098988, 0.00044792},
		 {0.00118848, 0.00082417, 0.00097731, 0.00086301, 0.00145748, 0.00110475}}};
	return p;
}

class Model {
public:
	explicit Model(const Params& params = slax()) : p(params), started(false) {
		clear();
	}

	/* Forget everything: the next step() starts from rest at its angles. */
	void reset() {
		started = false;
		clear();
	}

	/* One control cycle. q: the reference for J5, J6, J7 (rad); tau: the
	 * modelled friction along the motion on J5, J6, J7 (Nm), to be fed
	 * forward in part. An angle that is not a number changes nothing. */
	void step(const double* q, double* tau) {
		double f[MOTORS] = {0.0, 0.0, 0.0};
		if (std::isfinite(q[0]) && std::isfinite(q[1]) && std::isfinite(q[2])) {
			const double m[MOTORS] = {p.n * (q[0] - q[1]), p.n * (q[0] + q[1]), p.n7 * q[2]};
			for (int i = 0; i < MOTORS; ++i) {
				const double dm = started ? m[i] - last[i] : 0.0;
				last[i] = m[i];
				for (int k = 0; k < ELEMENTS; ++k) {
					z[i][k] = std::max(-p.delta[k], std::min(p.delta[k], z[i][k] + dm));
				}
			}
			started = true;
		}
		for (int i = 0; i < MOTORS; ++i) {
			for (int k = 0; k < ELEMENTS; ++k) {
				f[i] += p.w[i][k] * z[i][k] / p.delta[k];
			}
		}
		tau[0] = p.n * (f[0] + f[1]);
		tau[1] = p.n * (-f[0] + f[1]);
		tau[2] = p.n7 * f[2];
	}

	/* The most step() can give on a joint: every element sliding. */
	double limit(int joint) const {
		double s[MOTORS] = {0.0, 0.0, 0.0};
		for (int i = 0; i < MOTORS; ++i) {
			for (int k = 0; k < ELEMENTS; ++k) {
				s[i] += p.w[i][k];
			}
		}
		return joint < 2 ? std::fabs(p.n) * (s[0] + s[1]) : std::fabs(p.n7) * s[2];
	}

private:
	void clear() {
		for (int i = 0; i < MOTORS; ++i) {
			last[i] = 0.0;
			for (int k = 0; k < ELEMENTS; ++k) {
				z[i][k] = 0.0;
			}
		}
	}

	Params p;
	bool started;
	double last[MOTORS];
	double z[MOTORS][ELEMENTS];
};

}  // namespace wrist_friction
