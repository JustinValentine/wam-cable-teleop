#pragma once

/* The follower's force/torque sensor in the teleop: the arithmetic, without
 * libbarrett (tested offline: test/test_low_latency.cpp).
 *
 * Why. The wrist is coupled position-position: the leader's wrist feels its
 * position controller pulling it toward the follower's wrist, and the
 * follower's wrist lags by its own friction and inertia, so the operator's
 * hand drags the follower's wrist around (a median 0.1-0.25 Nm against the
 * hand while turning, 0.4-0.6 Nm a tenth of the time).
 * A contact is felt only through the same position error.
 *
 * With the sensor on the follower's tool plate the contact is measured, so
 * the leader no longer needs the position error to feel it:
 *
 *   follower   reading - the weight of what hangs beyond the sensor
 *              -> joint torques (Jacobian transpose), sent to the leader as
 *                 the external torque: J1-J4 in place of the model's estimate
 *                 (follower --ft arm), the wrist in the three slots that were
 *                 zero (--ft wrist);
 *   leader     applies the wrist's (--wrist-force) and ignores small wrist
 *              position errors (--wrist-deadband): the position coupling
 *              becomes a tether that only pulls when the follower's wrist is
 *              really left behind.
 *
 * Frames. T: libbarrett's tool frame (the tool plate; follower's
 * kinematics). S: the sensor's own axes; v_T = rot * v_S. The sensor's
 * measuring origin is at `origin` in T. gravityDirection is the unit vector
 * of gravity in T: R_world_tool^T (0, 0, -1).
 *
 * Zero. The library tares the sensor when the program opens it, in whatever
 * pose the arm is then, and strain gauges drift; so the readings are taken
 * relative to an average at a known moment with nothing touching the gripper
 * (Zero: at the sync pose, before linking). The gripper's weight to subtract
 * is then its weight now minus its weight at that moment, which needs only its
 * mass and centre of mass: scripts/ft_tool_cal.py fits them, the sensor's
 * axes and its sign convention from a recording. */

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

namespace ft_core {

const double GRAVITY = 9.81;  // m/s^2

inline void cross(const double* a, const double* b, double* out) {
	out[0] = a[1] * b[2] - a[2] * b[1];
	out[1] = a[2] * b[0] - a[0] * b[2];
	out[2] = a[0] * b[1] - a[1] * b[0];
}
/* out = M v, M row-major 3x3. */
inline void rotate(const double* m, const double* v, double* out) {
	for (int i = 0; i < 3; ++i) {
		out[i] = m[3 * i] * v[0] + m[3 * i + 1] * v[1] + m[3 * i + 2] * v[2];
	}
}
/* out = M^T v. */
inline void rotateBack(const double* m, const double* v, double* out) {
	for (int i = 0; i < 3; ++i) {
		out[i] = m[i] * v[0] + m[3 + i] * v[1] + m[6 + i] * v[2];
	}
}
inline double norm(const double* v) {
	return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}
inline double clamp(double x, double limit) {
	return x > limit ? limit : (x < -limit ? -limit : x);
}

/* Gravity's direction in the tool frame from the tool's rotation
 * (v_world = R v_tool, row-major): R^T (0, 0, -1). */
inline void gravityInTool(const double* worldFromTool, double* g) {
	g[0] = -worldFromTool[6];
	g[1] = -worldFromTool[7];
	g[2] = -worldFromTool[8];
}

/* What hangs beyond the sensor (the gripper), and how the sensor reports. */
struct Tool {
	double mass;        // kg
	double com[3];      // m, centre of mass from the sensor's measuring origin, in T
	double sign;        // +1: the reading is the wrench the gripper side applies to the arm; -1: the opposite
	double rot[9];      // v_T = rot v_S, row-major
	double origin[3];   // m, the sensor's measuring origin in T
	bool calibrated;    // from a file (ft_tool_cal.py), not these defaults
	Tool() : mass(0.0), sign(1.0), calibrated(false) {
		for (int i = 0; i < 3; ++i) {
			com[i] = origin[i] = 0.0;
		}
		for (int i = 0; i < 9; ++i) {
			rot[i] = (i % 4 == 0) ? 1.0 : 0.0;
		}
	}

	/* A file of "key = value" lines ('#' starts a comment): mass, com_x,
	 * com_y, com_z, sign, rot_xx ... rot_zz, origin_x, origin_y, origin_z. */
	bool load(const std::string& path, std::string* error) {
		std::ifstream in(path.c_str());
		if (!in) {
			*error = "cannot open " + path;
			return false;
		}
		static const char* const axes = "xyz";
		bool haveMass = false;
		std::string line;
		while (std::getline(in, line)) {
			const size_t hash = line.find('#');
			if (hash != std::string::npos) line.erase(hash);
			const size_t eq = line.find('=');
			if (eq == std::string::npos) {
				if (line.find_first_not_of(" \t\r") != std::string::npos) {
					*error = path + ": cannot read \"" + line + "\"";
					return false;
				}
				continue;
			}
			std::istringstream k(line.substr(0, eq)), v(line.substr(eq + 1));
			std::string key, rest;
			double value;
			if (!(k >> key) || !(v >> value) || (v >> rest) || !std::isfinite(value)) {
				*error = path + ": cannot read \"" + line + "\"";
				return false;
			}
			bool known = true;
			if (key == "mass") {
				mass = value;
				haveMass = true;
			} else if (key == "sign") {
				sign = value;
			} else if (key.size() == 5 && key.compare(0, 4, "com_") == 0 && std::string(axes).find(key[4]) != std::string::npos) {
				com[std::string(axes).find(key[4])] = value;
			} else if (key.size() == 8 && key.compare(0, 7, "origin_") == 0 && std::string(axes).find(key[7]) != std::string::npos) {
				origin[std::string(axes).find(key[7])] = value;
			} else if (key.size() == 6 && key.compare(0, 4, "rot_") == 0 && std::string(axes).find(key[4]) != std::string::npos &&
			           std::string(axes).find(key[5]) != std::string::npos) {
				rot[3 * std::string(axes).find(key[4]) + std::string(axes).find(key[5])] = value;
			} else {
				known = false;
			}
			if (!known) {
				*error = path + ": unknown key \"" + key + "\"";
				return false;
			}
		}
		if (!haveMass || !(mass >= 0.0 && mass < 20.0) || (sign != 1.0 && sign != -1.0)) {
			*error = path + ": needs mass (0 to 20 kg) and sign +1 or -1";
			return false;
		}
		for (int i = 0; i < 3; ++i) {
			if (std::fabs(com[i]) > 0.5 || std::fabs(origin[i]) > 0.5) {
				*error = path + ": a centre of mass or origin beyond 0.5 m";
				return false;
			}
		}
		if (!properRotation()) {
			*error = path + ": rot_* is not a rotation (orthonormal, determinant +1)";
			return false;
		}
		calibrated = true;
		return true;
	}

	bool properRotation() const {
		for (int i = 0; i < 3; ++i) {
			for (int j = 0; j < 3; ++j) {
				double dot = 0.0;
				for (int k = 0; k < 3; ++k) dot += rot[3 * i + k] * rot[3 * j + k];
				if (std::fabs(dot - (i == j ? 1.0 : 0.0)) > 1e-3) return false;
			}
		}
		const double det = rot[0] * (rot[4] * rot[8] - rot[5] * rot[7]) - rot[1] * (rot[3] * rot[8] - rot[5] * rot[6]) +
		                   rot[2] * (rot[3] * rot[7] - rot[4] * rot[6]);
		return det > 0.0;
	}

	/* The gripper's weight on the arm, in T about the sensor's origin. */
	void weight(const double* gravityDirection, double* force, double* torque) const {
		for (int i = 0; i < 3; ++i) force[i] = mass * GRAVITY * gravityDirection[i];
		cross(com, force, torque);
	}
};

/* The wrench the surroundings apply to the arm through the gripper, in T
 * about T's origin:
 *   sign rot (reading - reading at the zero) - (gripper weight now - at the zero),
 * the torque then moved from the sensor's origin to T's. */
inline void environmentWrench(const Tool& tool, const double* rawForce, const double* rawTorque,
                              const double* zeroForce, const double* zeroTorque, const double* gravityNow,
                              const double* gravityAtZero, double* force, double* torque) {
	double df[3], dn[3], f[3], n[3], fNow[3], nNow[3], fZero[3], nZero[3], shift[3];
	for (int i = 0; i < 3; ++i) {
		df[i] = rawForce[i] - zeroForce[i];
		dn[i] = rawTorque[i] - zeroTorque[i];
	}
	rotate(tool.rot, df, f);
	rotate(tool.rot, dn, n);
	tool.weight(gravityNow, fNow, nNow);
	tool.weight(gravityAtZero, fZero, nZero);
	for (int i = 0; i < 3; ++i) {
		force[i] = tool.sign * f[i] - (fNow[i] - fZero[i]);
		torque[i] = tool.sign * n[i] - (nNow[i] - nZero[i]);
	}
	cross(tool.origin, force, shift);
	for (int i = 0; i < 3; ++i) torque[i] += shift[i];
}

/* The sensor's zero: the average reading and gravity direction over a
 * stretch with nothing touching the gripper. */
struct Zero {
	double force[3], torque[3], gravity[3];
	bool valid;
	int count;       // zeros completed
	Zero() : valid(false), count(0), left(0), total(0) {
		for (int i = 0; i < 3; ++i) force[i] = torque[i] = gravity[i] = sumF[i] = sumN[i] = sumG[i] = 0.0;
	}
	void begin(int samples) {
		left = total = samples > 0 ? samples : 1;
		for (int i = 0; i < 3; ++i) sumF[i] = sumN[i] = sumG[i] = 0.0;
	}
	bool running() const { return left > 0; }
	/* One reading while running(); true when this one completed the zero. */
	bool add(const double* rawForce, const double* rawTorque, const double* gravityDirection) {
		if (left <= 0) return false;
		for (int i = 0; i < 3; ++i) {
			sumF[i] += rawForce[i];
			sumN[i] += rawTorque[i];
			sumG[i] += gravityDirection[i];
		}
		if (--left > 0) return false;
		const double g = norm(sumG);
		for (int i = 0; i < 3; ++i) {
			force[i] = sumF[i] / total;
			torque[i] = sumN[i] / total;
			gravity[i] = g > 0.0 ? sumG[i] / g : 0.0;
		}
		valid = g > 0.0;
		++count;
		return true;
	}

private:
	double sumF[3], sumN[3], sumG[3];
	int left, total;
};

/* Whether the readings can be used: the sensor must have answered recently,
 * and after a gap it must answer for a while before it is trusted again.
 * use() is 0..1 and moves gradually, so a sensor that drops out, or comes
 * back, never steps a torque. */
struct Health {
	int missed;       // cycles since the last reading
	double trust;     // 0..1
	Health() : missed(1000000), trust(0.0) {}
	static int maxMissed() { return 10; }           // 20 ms without a reading: stale
	static double riseTime() { return 0.5; }        // s of readings to full use
	static double fallTime() { return 0.1; }        // s to no use once stale
	void step(bool gotReading, bool usable, double period) {
		missed = gotReading ? 0 : (missed < 1000000 ? missed + 1 : missed);
		if (usable && missed <= maxMissed()) {
			trust += period / riseTime();
			if (trust > 1.0) trust = 1.0;
		} else {
			trust -= period / fallTime();
			if (trust < 0.0) trust = 0.0;
		}
	}
	bool stale() const { return missed > maxMissed(); }
	double use() const { return trust; }
};

/* The limits on what the sensor may ask of the arms: a reading beyond them
 * is a fault or a crash, not something to pass to the operator's hand. */
struct Limits {
	double force, torque;          // N, Nm: the wrench's magnitude
	double forceRate, torqueRate;  // N/s, Nm/s: how fast it may change
	double filterHz;               // first-order low-pass, 0: none
	Limits() : force(60.0), torque(6.0), forceRate(2000.0), torqueRate(200.0), filterHz(40.0) {}
};

/* The limits of the fast chain (HitGate below): what a hit may pass while the
 * gate is open. Wider than Limits, not absent: a reading beyond them is still
 * a fault. The low-pass is Limits' own. */
struct FastLimits {
	double force, torque;          // N, Nm
	double forceRate, torqueRate;  // N/s, Nm/s
	FastLimits() : force(150.0), torque(20.0), forceRate(20000.0), torqueRate(2000.0) {}
};

/* Reading by reading: zero, the gripper's weight, the limits, the low-pass.
 * force/torque: the wrench the surroundings apply to the arm, in T about T's
 * origin, to be used with weight use() (0 until a zero was taken and the
 * sensor has answered for a while). */
struct Processor {
	Tool tool;
	Limits limits;
	Zero zero;
	Health health;
	double rawForce[3], rawTorque[3];   // the last reading (S)
	double gravity[3];                  // gravity's direction in T, this cycle
	double force[3], torque[3];         // the result
	double unfiltered[3];               // the force before the rate limit and the low-pass (FastOnset); nothing else uses it
	double wide[6];                     // the wrench within fastLimits' magnitudes, no rate limit, no low-pass (Vibration); nothing else uses it
	FastLimits fastLimits;
	double fastForce[3], fastTorque[3]; // the same wrench by the fast chain: fastLimits, then the same low-pass (HitGate)
	bool fresh;                         // a reading arrived this cycle

	Processor() : fresh(false), haveReading(false), started(false) {
		for (int i = 0; i < 3; ++i) {
			rawForce[i] = rawTorque[i] = gravity[i] = force[i] = torque[i] = limited[i] = limited[3 + i] = 0.0;
			unfiltered[i] = wide[i] = wide[3 + i] = 0.0;
			fastForce[i] = fastTorque[i] = limitedFast[i] = limitedFast[3 + i] = 0.0;
		}
	}

	/* The average of the next `samples` readings becomes the zero. */
	void startZero(int samples) { zero.begin(samples); }

	/* Once per control cycle. gotReading: reading[F, N] is new. */
	void step(bool gotReading, const double* readingForce, const double* readingTorque, const double* worldFromTool,
	          double period) {
		fresh = gotReading;
		gravityInTool(worldFromTool, gravity);
		if (gotReading) {
			for (int i = 0; i < 3; ++i) {
				rawForce[i] = readingForce[i];
				rawTorque[i] = readingTorque[i];
			}
			haveReading = true;
			if (zero.running() && zero.add(rawForce, rawTorque, gravity)) {
				started = false;  // the result restarts from the new zero, through use()
				health.trust = 0.0;
			}
		}
		health.step(gotReading, zero.valid && !zero.running(), period);
		if (!haveReading || !zero.valid) {
			for (int i = 0; i < 3; ++i) force[i] = torque[i] = unfiltered[i] = fastForce[i] = fastTorque[i] = wide[i] = wide[3 + i] = 0.0;
			return;
		}
		double w[6], wf[6];
		environmentWrench(tool, rawForce, rawTorque, zero.force, zero.torque, gravity, zero.gravity, w, w + 3);
		for (int i = 0; i < 6; ++i) wf[i] = w[i];
		limitNorm(w, limits.force);
		limitNorm(w + 3, limits.torque);
		limitNorm(wf, fastLimits.force);
		limitNorm(wf + 3, fastLimits.torque);
		for (int i = 0; i < 3; ++i) unfiltered[i] = w[i];
		for (int i = 0; i < 6; ++i) wide[i] = wf[i];
		if (!started) {
			for (int i = 0; i < 6; ++i) {
				limited[i] = w[i];
				limitedFast[i] = wf[i];
			}
			for (int i = 0; i < 3; ++i) {
				force[i] = w[i];
				torque[i] = w[3 + i];
				fastForce[i] = wf[i];
				fastTorque[i] = wf[3 + i];
			}
			started = true;
			return;
		}
		const double k = limits.filterHz > 0.0 ? 1.0 - std::exp(-2.0 * M_PI * limits.filterHz * period) : 1.0;
		for (int i = 0; i < 6; ++i) {
			const double step = (i < 3 ? limits.forceRate : limits.torqueRate) * period;
			limited[i] += clamp(w[i] - limited[i], step);
			const double stepFast = (i < 3 ? fastLimits.forceRate : fastLimits.torqueRate) * period;
			limitedFast[i] += clamp(wf[i] - limitedFast[i], stepFast);
		}
		for (int i = 0; i < 3; ++i) {
			force[i] += k * (limited[i] - force[i]);
			torque[i] += k * (limited[3 + i] - torque[i]);
			fastForce[i] += k * (limitedFast[i] - fastForce[i]);
			fastTorque[i] += k * (limitedFast[3 + i] - fastTorque[i]);
		}
	}

	double use() const { return health.use(); }

private:
	static void limitNorm(double* v, double limit) {
		const double n = norm(v);
		if (n > limit && n > 0.0) {
			for (int i = 0; i < 3; ++i) v[i] *= limit / n;
		}
	}
	bool haveReading, started;
	double limited[6];
	double limitedFast[6];
};

/* What the follower's loop and its recording take of the sensor each cycle
 * (written by FtTorques::operate(), lib/ft_systems.h; read by
 * Follower::operate() after it has pulled FtTorques' output: the same thread,
 * the same cycle). */
struct Report {
	double rawForce[3], rawTorque[3];  // the last reading, sensor axes
	double gravity[3];                 // gravity's direction in the tool frame
	double force[3], torque[3];        // from the surroundings, tool frame, at its origin
	double jointTorque[7];             // the same as joint torques, Nm (not yet times use)
	double use;                        // 0..1 (Health)
	double fresh;                      // 1: a reading arrived this cycle
	double zeros;                      // zeros taken so far
	double pollSeconds;                // time the cycle spent reading the sensor
	double accel[3];                   // the accelerometer's last reading, sensor axes, m/s^2; NaN before the first
	double accelFresh;                 // 1: an accelerometer reading arrived this cycle
	double accelMix;                   // 0..1: how far the accelerometer's inertia term is in (AccelInertia)
	double contact;                    // 0..1: the contact level (ContactLevel); 0 without the accelerometer
	double contactForce;               // N: the force it is taken from, off its own slow level
	double turnForce;                  // N: what the gripper's turning was taken out as, largest of the last 0.1 s (0: no lever)
	double onsets;                     // contact onsets marked so far (ContactOnset); it counts whether or not they are sent
	double onsetSpeed;                 // m/s: the last one's approach speed
	double onsetWrist[3];              // ... and its direction as torques on J5-J7, each -1..1 (ContactSignals)
	double onsetsFast;                 // how many of `onsets` the fast trigger marked (FastOnset); 0 while it is off
	double hit;                        // 0..1: how far the fast chain is in this cycle (HitGate times its share)
	double hitTorque;                  // Nm: the largest it adds to a joint's torque this cycle (J1-J4, before `use`)
	double hits;                       // times the gate has opened so far, with the share above 0
	double hitWrist;                   // 0..1: the same for the wrist's slots (FtTorques::setHitWrist)
	double accelHold;                  // 1: the accelerometer's reading was held out of its term this cycle (AccelInertia::setHold)
	double stops;                      // pulses for the gripper's own stop so far (GripperStop)
	double accelHolds;                 // times such a hold has begun
	double turnMix;                    // 0..1: how far the gripper's turning is in the torques sent (FtTorques::setTurning)
	double onsetsAgain;                // how many of `onsets` came from the rules for a contact that grows (ContactSignals::setGrowth)
	double vibOn;                      // 1: the vibration is switched on (FtTorques::setVibration); the rest is 0 without it
	double vib[3];                     // Nm: the wrench's high-frequency part as torques on J5-J7 (Vibration), times use
	double vibAxial;                   // Nm: its force along the tool's axis, as if at the fingertips' lever from the wrist
	double vibSize;                    // N: the force's high-frequency part, before the gate
	double vibOpen;                    // 0..1: the gate
	Report() : use(0.0), fresh(0.0), zeros(0.0), pollSeconds(0.0), accelFresh(0.0), accelMix(0.0), contact(0.0), contactForce(0.0),
	           turnForce(0.0), onsets(0.0), onsetSpeed(0.0), onsetsFast(0.0), hit(0.0), hitTorque(0.0), hits(0.0), hitWrist(0.0),
	           accelHold(0.0), stops(0.0), accelHolds(0.0), turnMix(0.0), onsetsAgain(0.0), vibOn(0.0), vibAxial(0.0), vibSize(0.0),
	           vibOpen(0.0) {
		onsetWrist[0] = onsetWrist[1] = onsetWrist[2] = 0.0;
		vib[0] = vib[1] = vib[2] = 0.0;
		for (int i = 0; i < 3; ++i) rawForce[i] = rawTorque[i] = gravity[i] = force[i] = torque[i] = 0.0;
		for (int i = 0; i < 3; ++i) accel[i] = std::nan("");
		for (int i = 0; i < 7; ++i) jointTorque[i] = 0.0;
	}
};

/* The wrist's position coupling as a tether: no pull while the follower's
 * wrist is within `width` of the leader's, the usual spring beyond it. The
 * same shape keeps a small measured torque (the gripper's own inertia as the
 * wrist turns) out of the wrist's force channel. */
inline double softDeadband(double x, double width) {
	if (width <= 0.0) return x;
	if (x > width) return x - width;
	if (x < -width) return x + width;
	return 0.0;
}

/* x moved toward target by at most step. */
inline double toward(double x, double target, double step) {
	return x < target ? (target - x < step ? target : x + step) : (x - target < step ? target : x - step);
}

/* The gripper's own inertia in the sensor's signal (follower --ft-inertia).
 * The sensor sits before the gripper, so whenever the arm accelerates it
 * reads the gripper's inertial reaction, minus M_tool(q) times the joint
 * accelerations with M_tool = m Jc^T Jc (Jc: the Jacobian of the gripper's
 * centre of mass), as if the surroundings had pushed. Sent to the leader as
 * a force, that is the arm's own motion coming back through the force
 * channel: it is what limits the force gain with the sensor.
 *
 * Adding M_tool a back needs an acceleration, and the loop only has a slow
 * one: a = LP_lp(d/dt LP_hp(v)), the chain of the external-torque estimate
 * (lib/estimator_core.h; 25 and 50 rad/s in follower.cpp). Added to the
 * sensor's torque as it is, the two cancel only for slow motion. So the
 * sensor's torque goes through the same two low-passes, and the inertial term
 * through the low-pass the sensor's wrench already went through (`filterHz`):
 *
 *     out = LP_hp(LP_lp(tau)) + scale * LP_f(M_tool(q) a)
 *
 * For a pose that does not change the two then cancel at every frequency in
 * free motion, and what is left is the torque from the surroundings through
 * those low-passes: later by 1/hp + 1/lp (60 ms), and smoother. `scale`: 1
 * for the calibrated mass, more if the gripper carries something. The
 * velocity-product terms of the centre of mass's acceleration are left out.
 *
 * N joints. step(): velocity rad/s; jc 3 x N, row after row, in the axes the
 * torques' Jacobian uses; tau and out Nm. test/test_tool_inertia.cpp. */
template <int N>
struct ToolInertia {
	ToolInertia() : period(0.002), started(false) { configure(25.0, 50.0, 40.0, 0.002); }

	void configure(double hpOmega, double lpOmega, double filterHz, double T) {
		period = T;
		gHp = hpOmega * T / (1.0 + hpOmega * T);
		gLp = lpOmega * T / (1.0 + lpOmega * T);
		gF = filterHz > 0.0 ? 1.0 - std::exp(-2.0 * M_PI * filterHz * T) : 1.0;
		started = false;
	}
	void reset() { started = false; }

	void step(const double* velocity, const double* jc, double mass, double scale, const double* tau, double* out) {
		if (!started) {  // at rest in the filters' view: no start-up spike
			for (int j = 0; j < N; ++j) {
				vel[j] = previous[j] = velocity[j];
				acc[j] = 0.0;
				first[j] = second[j] = tau[j];
				inertia[j] = 0.0;
			}
			started = true;
		}
		double ac[3] = {0.0, 0.0, 0.0};  // the centre of mass's acceleration
		for (int j = 0; j < N; ++j) {
			vel[j] += gHp * (velocity[j] - vel[j]);
			acc[j] += gLp * ((vel[j] - previous[j]) / period - acc[j]);
			previous[j] = vel[j];
			for (int i = 0; i < 3; ++i) {
				ac[i] += jc[i * N + j] * acc[j];
			}
		}
		for (int j = 0; j < N; ++j) {
			const double m = mass * (jc[j] * ac[0] + jc[N + j] * ac[1] + jc[2 * N + j] * ac[2]);
			inertia[j] += gF * (m - inertia[j]);
			first[j] += gHp * (tau[j] - first[j]);
			second[j] += gLp * (first[j] - second[j]);
			out[j] = second[j] + scale * inertia[j];
		}
	}

	double acc[N];      // rad/s^2, the slow acceleration
	double inertia[N];  // Nm, M_tool a through the sensor's low-pass

private:
	double period, gHp, gLp, gF;
	bool started;
	double vel[N], previous[N], first[N], second[N];
};

/* The sensor's accelerometer, calibrated (follower --ft-accel-cal; the file
 * scripts/ft_accel_check.py --write makes from a recording). Its reading r
 * (the library's m/s^2, the sensor's axes) gives the specific force on the
 * sensor in the tool frame, acceleration minus gravity:
 *
 *     s_T = scale rot (r - bias)
 *
 * rot is a rotation or the mirror image of one: this sensor reports gravity
 * minus acceleration, so the fit comes out as minus the force/torque axes.
 * mass: the inertial mass the gripper shows against this acceleration in free
 * motion (the fit of the recording; not the weight's mass of the tool file). */
struct AccelCal {
	double scale, mass;
	double rot[9];   // row-major
	double bias[3];  // the reading's units
	bool loaded;
	/* The gripper's turning (GripperTurning below): its mass, and the lever
	 * from the accelerometer to its centre of mass in the tool frame, m. Not
	 * the `mass` above, which was fitted without a lever and so carries a part
	 * of it. haveLever: all four were in the file. */
	double leverMass;
	double lever[3];
	bool haveLever;
	AccelCal() : scale(1.0), mass(0.0), loaded(false), leverMass(0.0), haveLever(false) {
		for (int i = 0; i < 9; ++i) rot[i] = (i % 4 == 0) ? 1.0 : 0.0;
		for (int i = 0; i < 3; ++i) bias[i] = lever[i] = 0.0;
	}

	/* "key = value" lines ('#' starts a comment): scale, mass, bias_x ..
	 * bias_z, rot_xx .. rot_zz; and, all four or none, lever_mass, lever_x ..
	 * lever_z. */
	bool load(const std::string& path, std::string* error) {
		std::ifstream in(path.c_str());
		if (!in) {
			*error = "cannot open " + path;
			return false;
		}
		static const std::string axes = "xyz";
		bool haveMass = false, haveScale = false;
		int haveRot = 0, leverKeys = 0;
		std::string line;
		while (std::getline(in, line)) {
			const size_t hash = line.find('#');
			if (hash != std::string::npos) line.erase(hash);
			const size_t eq = line.find('=');
			if (eq == std::string::npos) {
				if (line.find_first_not_of(" \t\r") != std::string::npos) {
					*error = path + ": cannot read \"" + line + "\"";
					return false;
				}
				continue;
			}
			std::istringstream k(line.substr(0, eq)), v(line.substr(eq + 1));
			std::string key, rest;
			double value;
			if (!(k >> key) || !(v >> value) || (v >> rest) || !std::isfinite(value)) {
				*error = path + ": cannot read \"" + line + "\"";
				return false;
			}
			if (key == "mass") {
				mass = value;
				haveMass = true;
			} else if (key == "scale") {
				scale = value;
				haveScale = true;
			} else if (key == "lever_mass") {
				leverMass = value;
				++leverKeys;
			} else if (key.size() == 7 && key.compare(0, 6, "lever_") == 0 && axes.find(key[6]) != std::string::npos) {
				lever[axes.find(key[6])] = value;
				++leverKeys;
			} else if (key.size() == 6 && key.compare(0, 5, "bias_") == 0 && axes.find(key[5]) != std::string::npos) {
				bias[axes.find(key[5])] = value;
			} else if (key.size() == 6 && key.compare(0, 4, "rot_") == 0 && axes.find(key[4]) != std::string::npos &&
			           axes.find(key[5]) != std::string::npos) {
				rot[3 * axes.find(key[4]) + axes.find(key[5])] = value;
				++haveRot;
			} else {
				*error = path + ": unknown key \"" + key + "\"";
				return false;
			}
		}
		if (!haveMass || !haveScale || haveRot != 9) {
			*error = path + ": needs scale, mass and the nine rot_* values";
			return false;
		}
		if (!(mass > 0.0 && mass < 20.0) || !(scale > 0.2 && scale < 20.0)) {
			*error = path + ": mass must be 0 to 20 kg and scale 0.2 to 20";
			return false;
		}
		if (leverKeys != 0 && (leverKeys != 4 || !(leverMass > 0.0 && leverMass < 20.0) || std::fabs(lever[0]) > 0.5 ||
		                       std::fabs(lever[1]) > 0.5 || std::fabs(lever[2]) > 0.5)) {
			*error = path + ": the lever needs lever_mass (0 to 20 kg) and lever_x, lever_y, lever_z (within 0.5 m), once each";
			return false;
		}
		haveLever = leverKeys == 4;
		for (int i = 0; i < 3; ++i) {
			if (std::fabs(bias[i]) > 5.0) {
				*error = path + ": a bias beyond 5";
				return false;
			}
			for (int j = 0; j < 3; ++j) {
				double dot = 0.0;
				for (int n = 0; n < 3; ++n) dot += rot[3 * i + n] * rot[3 * j + n];
				if (std::fabs(dot - (i == j ? 1.0 : 0.0)) > 1e-3) {
					*error = path + ": rot_* is not a rotation or its mirror image (rows not orthonormal)";
					return false;
				}
			}
		}
		loaded = true;
		return true;
	}

	/* The specific force on the sensor in the tool frame, m/s^2. */
	void specificForce(const double* reading, double* out) const {
		double d[3];
		for (int i = 0; i < 3; ++i) d[i] = reading[i] - bias[i];
		rotate(rot, d, out);
		for (int i = 0; i < 3; ++i) out[i] *= scale;
	}
};

/* The gripper's own inertia taken out of the sensor's torques with the
 * sensor's accelerometer (follower --ft-accel-inertia), instead of with the
 * loop's slow acceleration (ToolInertia above, which has to pass the sensor's
 * torques through its two low-passes and so delivers a contact 40-60 ms late).
 *
 * Each cycle the acceleration of the sensor in the tool frame is the specific
 * force plus gravity along its direction there, a = s_T + g gravityDirection.
 * It is zero at rest up to the calibration's errors, so it is high-passed:
 * nothing at rest changes, whatever the accelerometer's offset does. The
 * corner is low, 0.05 Hz: a first-order high-pass at 0.3 Hz would still turn
 * the phase 17 degrees at 1 Hz and leave 29 % of the inertia in there.
 * It is then low-passed (20 Hz): in a teleop recording the sensor's
 * force follows this acceleration up to about 10 Hz (coherence 0.93-0.99
 * below 5 Hz, 0.7-0.85 at 5-10 Hz) and not at all above 20 Hz, where the
 * accelerometer's own noise is. The torques to add to the sensor's are
 *
 *     mass Jc^T W a
 *
 * (Jc: the Jacobian of the gripper's centre of mass, world axes; W: the tool
 * frame's rotation). The sensor's own torques are not filtered here. The
 * accelerometer sits at the sensor, not at the centre of mass: what the
 * gripper's turning adds there is left in.
 *
 * N joints. step(): jc 3 x N row after row; out Nm. test/test_tool_inertia.cpp. */
template <int N>
struct AccelInertia {
	AccelInertia() : holding(false), holds(0), started(false), rail(RAIL), holdCycles(0), held(0) {
		for (int i = 0; i < 3; ++i) acceleration[i] = fast[i] = level[i] = 0.0;
		configure(0.05, 20.0, 0.002);
	}

	/* The accelerometer at its rail (follower --ft-accel-hold, the second number
	 * of key A). Its readings stop at 19.6 m/s^2 (2 g) either way, of which
	 * gravity takes up to 8.5 on one axis. In a hit the gripper rings faster
	 * than the loop samples and harder than that: for 12 to 14 ms the readings
	 * go from one rail to the other, the sign changing every cycle, and their
	 * integral over the hit is nothing like the gripper's change of velocity
	 * (0 +- 0.3 of it in recorded hits, 1.06 of it in free
	 * motion). So with `cycles` above 0, while any axis reads RAIL or more and
	 * for that many cycles after, the low-pass that makes the torque term is fed
	 * zero in place of the reading: what a gripper held against something does.
	 * `fast` is left as read (the contact triggers want the knock itself).
	 * 0, the default: off, and the term is exactly what it was. */
	static constexpr double RAIL = 19.5;  // m/s^2, the reading's units
	void setHold(int cycles) { holdCycles = cycles > 0 ? cycles : 0; }
	int getHold() const { return holdCycles; }
	bool holding;          // this cycle's reading was not used for the term
	unsigned long holds;   // times a hold began

	void configure(double highPassHz, double lowPassHz, double T) {
		gHigh = 1.0 - std::exp(-2.0 * M_PI * highPassHz * T);
		gLow = lowPassHz > 0.0 ? 1.0 - std::exp(-2.0 * M_PI * lowPassHz * T) : 1.0;
		started = false;
	}
	void reset() {
		started = false;
		holding = false;
		held = 0;
	}

	void step(const double* reading, const AccelCal& cal, const double* gravityDirection, const double* worldFromTool,
	          const double* jc, double* out) {
		double s[3], a[3], aw[3];
		cal.specificForce(reading, s);
		for (int i = 0; i < 3; ++i) a[i] = s[i] + GRAVITY * gravityDirection[i];
		if (!started) {  // at rest in the filters' view: no start-up step
			for (int i = 0; i < 3; ++i) {
				level[i] = a[i];
				acceleration[i] = 0.0;
			}
			started = true;
			held = 0;
		}
		bool atRail = false;
		if (holdCycles > 0) {
			for (int i = 0; i < 3; ++i) atRail = atRail || std::fabs(reading[i]) >= rail;
		}
		const bool was = holding;
		if (atRail) {
			held = holdCycles;
		}
		holding = holdCycles > 0 && (atRail || held > 0);
		if (!atRail && held > 0) {
			--held;
		}
		if (holding && !was) {
			++holds;
		}
		for (int i = 0; i < 3; ++i) {
			level[i] += gHigh * (a[i] - level[i]);
			fast[i] = a[i] - level[i];
			acceleration[i] += gLow * ((holding ? 0.0 : fast[i]) - acceleration[i]);
		}
		rotate(worldFromTool, acceleration, aw);
		for (int j = 0; j < N; ++j) {
			out[j] = cal.mass * (jc[j] * aw[0] + jc[N + j] * aw[1] + jc[2 * N + j] * aw[2]);
		}
	}

	double acceleration[3];  // m/s^2, tool axes, after both filters
	double fast[3];          // the same after the high-pass only (ContactSignals filters it itself)

	double lowGain() const { return gLow; }

private:
	double gHigh, gLow;
	bool started;
	double rail;
	int holdCycles, held;
	double level[3];
};

/* Is the gripper in contact? A level from 0 (free motion) to 1 (a firm
 * contact), for gains that are raised in contact only (lib/contact_gains.h).
 *
 * The sensor's force cannot be compared with a fixed threshold: its zero
 * drifts by newtons within minutes, and a carried object adds its weight. So
 * the force (the gripper's inertia taken out with the accelerometer, or brisk
 * free motion would count) is measured from a base of its own:
 *
 *   while it is within FREE_BELOW of the base, the base follows it (2 s);
 *   beyond that the base only creeps toward it (0.3 N/s), so a wrong base
 *   cannot hold "contact" for ever, and a press held for long fades slowly.
 *
 * The level is a smooth step of that distance between lowN and highN, with a
 * rise and a fall time. On a teleop recording (2 to 6 N): above 0.1
 * in 5.7 % of free motion, 0.02 on average, while the zero drifted by 2 N. */
struct ContactLevel {
	ContactLevel() : level(0.0), c(0.0), started(false) { configure(2.0, 6.0, 0.2, 0.5, 0.002); }

	void configure(double lowN, double highN, double riseSeconds, double fallSeconds, double T) {
		low = lowN;
		high = highN > lowN ? highN : lowN + 1.0;
		period = T;
		gRise = 1.0 - std::exp(-T / riseSeconds);
		gFall = 1.0 - std::exp(-T / fallSeconds);
		gFree = 1.0 - std::exp(-T / 2.0);
	}
	void reset() {
		started = false;
		level = c = 0.0;
	}

	/* force: from the surroundings, tool axes, the gripper's inertia taken
	 * out. usable: it can be trusted this cycle (the sensor in use, the
	 * accelerometer answering); if not, the level falls away. margin (N): how
	 * far that force may be off this cycle (ContactSignals: a share of what
	 * the gripper's turning was taken out as); it is not counted as contact. */
	double step(const double* force, bool usable, double margin = 0.0) {
		if (!usable) {
			started = false;
			level = 0.0;
			c -= gFall * c;
			return c;
		}
		if (!started) {
			for (int i = 0; i < 3; ++i) base[i] = force[i];
			started = true;
		}
		double d[3];
		for (int i = 0; i < 3; ++i) d[i] = force[i] - base[i];
		const double distance = norm(d);
		level = distance > margin ? distance - margin : 0.0;
		if (level < FREE_BELOW) {
			for (int i = 0; i < 3; ++i) base[i] += gFree * d[i];
		} else {
			const double share = CREEP * period / distance;
			for (int i = 0; i < 3; ++i) base[i] += (share < 1.0 ? share : 1.0) * d[i];
		}
		double s = (level - low) / (high - low);
		s = s < 0.0 ? 0.0 : (s > 1.0 ? 1.0 : s);
		const double target = s * s * (3.0 - 2.0 * s);
		c += (target > c ? gRise : gFall) * (target - c);
		return c;
	}

	double level;  // N from the base, beyond the margin
	double c;      // 0..1
	/* The force's level out of contact as it stands (NULL before the first usable cycle). */
	const double* freeLevel() const { return started ? base : NULL; }

private:
	static constexpr double FREE_BELOW = 1.5;  // N
	static constexpr double CREEP = 0.3;       // N/s
	double low, high, period, gRise, gFall, gFree;
	bool started;
	double base[3];
};

/* The gripper's turning in the sensor's force.
 *
 * The accelerometer sits in the sensor; the gripper's centre of mass is a
 * lever r beyond it. When the tool turns, the centre of mass accelerates by
 *
 *     alpha x r + omega x (omega x r)
 *
 * more than the accelerometer reads, and the sensor's force carries the
 * gripper's mass times that as if the surroundings had pushed: 10 N rms and
 * 28 N at most when the wrist was swung at 8 rad/s, of which
 * the accelerometer's own term explained 6. omega is the tool's angular
 * velocity in its own axes, from the joint rates; alpha its difference from
 * one cycle to the next (the rates carry libbarrett's 180 rad/s low-pass and
 * an encoder's grain, so the result goes through two low-passes, 20 Hz).
 *
 * force: what to ADD to the sensor's force (as mass times the accelerometer's
 * acceleration is added). turn: its largest size in the last holdSeconds: how
 * much was taken out lately, a share of which may be wrong.
 * Fitted on four recordings: 1.18 kg; lever 0, 0.027, 0.099 m. */
struct GripperTurning {
	GripperTurning() { configure(20.0, 0.1, 0.002); }

	void configure(double lowPassHz, double holdSeconds, double T) {
		period = T;
		gLow = lowPassHz > 0.0 ? 1.0 - std::exp(-2.0 * M_PI * lowPassHz * T) : 1.0;
		holdCycles = static_cast<int>(holdSeconds / T + 0.5);
		holdCycles = holdCycles < 1 ? 1 : (holdCycles > HOLD_MOST ? HOLD_MOST : holdCycles);
		reset();
	}
	void reset() {
		started = false;
		turn = 0.0;
		at = 0;
		for (int i = 0; i < 3; ++i) force[i] = first[i] = previous[i] = 0.0;
		for (int i = 0; i < HOLD_MOST; ++i) sizes[i] = 0.0;
	}

	void step(const double* omega, double mass, const double* lever) {
		double alpha[3], ar[3], wr[3], wwr[3], raw[3];
		for (int i = 0; i < 3; ++i) alpha[i] = started ? (omega[i] - previous[i]) / period : 0.0;
		cross(alpha, lever, ar);
		cross(omega, lever, wr);
		cross(omega, wr, wwr);
		for (int i = 0; i < 3; ++i) {
			raw[i] = mass * (ar[i] + wwr[i]);
			previous[i] = omega[i];
		}
		if (!started) {  // at rest in the filters' view
			for (int i = 0; i < 3; ++i) first[i] = force[i] = raw[i];
			const double size = norm(force);
			for (int i = 0; i < holdCycles; ++i) sizes[i] = size;
			started = true;
		}
		for (int i = 0; i < 3; ++i) {
			first[i] += gLow * (raw[i] - first[i]);
			force[i] += gLow * (first[i] - force[i]);
		}
		sizes[at] = norm(force);
		at = (at + 1) % holdCycles;
		turn = 0.0;
		for (int i = 0; i < holdCycles; ++i) {
			if (sizes[i] > turn) turn = sizes[i];
		}
	}

	double force[3];  // N, tool axes
	double turn;      // N

private:
	static const int HOLD_MOST = 100;
	double period, gLow;
	int holdCycles, at;
	bool started;
	double first[3], previous[3];
	double sizes[HOLD_MOST];
};

/* The moment of a contact, for a transient played once on the leader
 * (lib/contact_pulse.h).
 *
 * The contact level above takes 0.15 s to come in; this marks the cycle. x is
 * the sensor's force with the gripper's inertia taken out and nothing slower
 * on it than the sensor's own low-pass. Each cycle:
 *
 *     pre   the mean of x over the PRE cycles that ended GAP cycles ago
 *     jump  x - pre
 *     calm  the farthest x was from pre in the QUIET cycles before those GAP
 *
 * and a contact is marked when
 *
 *     |jump| >= ON + K_TURN turn      the force has left its level, by more
 *                                     than the turning term could be wrong
 *     the force alone, nothing added, has left its own level by RAW_SHARE ON
 *                                     (a twitch of J7 makes the turning term
 *                                     jump with nothing in the force)
 *     calm  <= CALM + K_CALM turn     and it had been at that level for 0.2 s
 *     it is not a release: pre was not RELEASE newtons or more from the
 *                                     force's free level (ContactLevel's base)
 *                                     with x now nearer to it
 *     no mark in the last REFRACT cycles, and usable all through that window.
 *
 * On four recordings (11 minutes of free motion with brisk wrist swings, 54
 * contacts found by a detector that looks ahead): 47 marked within 20 ms of
 * the contact (47 of the 48 with a sharp rise; the others are presses that
 * creep up), a median 10 ms after it; no mark in free motion. It also marks
 * a tap repeated while resting on a surface and a harder push while pressing.
 *
 * step(): x, the force alone, the fingertip's velocity (all tool axes),
 * `turn` of GripperTurning, and the force's free level (NULL: not known, no
 * release test). True in the cycle a contact is marked; then jump is its
 * first direction and speed how fast the fingertip was moving into it over
 * the PRE cycles (m/s, never negative: its whole speed head on, half of it
 * across the force, none along it). */
struct ContactOnset {
	static const int GAP = 6, PRE = 15, QUIET = 100, REFRACT = 100;
	static constexpr double ON = 3.0, CALM = 2.5, K_TURN = 1.0, K_CALM = 0.25, RAW_SHARE = 0.5, RELEASE = 4.0;
	/* A rise on top of a contact (setSteps; off unless asked for). The test
	 * above wants 0.2 s within CALM of the level the force leaves, and a
	 * contact that is being held or slid is seldom that calm: on the
	 * recordings a rise of 3 N or more with 2 N or more already
	 * there was marked 140 times of 735. With the steps on, when that test
	 * fails and STEP_THERE newtons or more are already there (pre, off the
	 * force's free level), a contact is also marked when
	 *     |jump| >= max(STEP_ON, STEP_SHARE x what is there) + K_TURN turn
	 *     the force grows away from its free level (not a release, not a swing across it)
	 *     calm for STEP_QUIET cycles, within CALM + STEP_CALM x what is there
	 * and no mark in the last REFRACT cycles, as before. Replayed there: 252
	 * of the 735, 0.5 marks a second in a held contact (0.1 before), and not
	 * one mark more with nothing touching (the rule needs a contact). */
	static const int STEP_QUIET = 30;
	static constexpr double STEP_THERE = 2.0, STEP_ON = 4.0, STEP_SHARE = 0.5, STEP_CALM = 0.25;

	ContactOnset() : stepped(false), steps(false) { reset(); }
	void setSteps(bool on) { steps = on; }
	bool getSteps() const { return steps; }
	void reset() {
		filled = 0;
		at = 0;
		sinceMark = REFRACT;
		count = 0;
		speed = 0.0;
		jump[0] = jump[1] = jump[2] = 0.0;
	}

	bool step(const double* x, const double* forceAlone, const double* tipVelocity, double turn, bool usable,
	          const double* freeLevel = NULL) {
		bool mark = false;
		stepped = false;
		if (sinceMark < REFRACT) {
			++sinceMark;
		}
		if (!usable) {
			filled = 0;
			at = 0;
			return false;
		}
		if (filled >= KEPT && sinceMark >= REFRACT) {
			mark = test(x, forceAlone, turn, freeLevel);
			if (!mark && steps && freeLevel != NULL) {
				mark = stepped = testStep(x, forceAlone, turn, freeLevel);
			}
		}
		for (int i = 0; i < 3; ++i) {
			xs[at][i] = x[i];
			fs[at][i] = forceAlone[i];
			vs[at][i] = tipVelocity[i];
		}
		at = (at + 1) % KEPT;
		if (filled < KEPT) {
			++filled;
		}
		if (mark) {
			sinceMark = 0;
			++count;
		}
		return mark;
	}

	double jump[3];   // N, tool axes: x - pre when the last contact was marked
	double speed;     // m/s
	unsigned count;   // contacts marked since reset()
	bool stepped;     // this cycle's mark is the step rule's (setSteps)

	/* For a second trigger beside this one (FastOnset, through ContactSignals):
	 * ready(): no mark in the last REFRACT cycles, so the other may mark;
	 * marked(): the other has marked this cycle's contact: it is counted
	 * here, with its jump and speed, and this one waits out REFRACT as after a
	 * mark of its own. Neither is used while the other trigger is off. */
	bool ready() const { return sinceMark >= REFRACT; }
	int since() const { return sinceMark; }  // cycles since the last mark, counted to REFRACT
	void marked(const double* otherJump, double otherSpeed) {
		for (int i = 0; i < 3; ++i) jump[i] = otherJump[i];
		speed = otherSpeed;
		sinceMark = 0;
		++count;
	}

private:
	static const int KEPT = GAP + QUIET;  // cycles kept: the newest is the one before this cycle

	/* where the cycle `back` cycles before this one is kept, back 1..KEPT */
	int slot(int back) const { return (at - back + 2 * KEPT) % KEPT; }

	bool test(const double* x, const double* forceAlone, double turn, const double* freeLevel) {
		double pre[3] = {0.0, 0.0, 0.0}, preF[3] = {0.0, 0.0, 0.0}, v[3] = {0.0, 0.0, 0.0};
		for (int b = GAP + 1; b <= GAP + PRE; ++b) {
			const double* px = xs[slot(b)];
			const double* pf = fs[slot(b)];
			const double* pv = vs[slot(b)];
			for (int i = 0; i < 3; ++i) {
				pre[i] += px[i];
				preF[i] += pf[i];
				v[i] += pv[i];
			}
		}
		double j[3], jf[3];
		for (int i = 0; i < 3; ++i) {
			pre[i] /= PRE;
			preF[i] /= PRE;
			v[i] /= PRE;
			j[i] = x[i] - pre[i];
			jf[i] = forceAlone[i] - preF[i];
		}
		const double size = norm(j);
		if (size < ON + K_TURN * turn || norm(jf) < RAW_SHARE * ON) {
			return false;
		}
		if (freeLevel != NULL) {  // letting go is a step in the force too
			const double was[3] = {pre[0] - freeLevel[0], pre[1] - freeLevel[1], pre[2] - freeLevel[2]};
			const double now[3] = {x[0] - freeLevel[0], x[1] - freeLevel[1], x[2] - freeLevel[2]};
			if (norm(was) >= RELEASE && norm(now) < norm(was)) {
				return false;
			}
		}
		const double most = CALM + K_CALM * turn;
		for (int b = GAP + 1; b <= GAP + QUIET; ++b) {
			const double* px = xs[slot(b)];
			const double d[3] = {px[0] - pre[0], px[1] - pre[1], px[2] - pre[2]};
			if (norm(d) > most) {
				return false;
			}
		}
		// The approach speed: all of the fingertip's speed when the force is
		// square against its motion, half when it is across it (a glancing
		// contact; the first 3 N give the direction only roughly), none when
		// it points along the motion.
		speed = 0.5 * (norm(v) - (v[0] * j[0] + v[1] * j[1] + v[2] * j[2]) / size);
		if (speed < 0.0) {
			speed = 0.0;
		}
		for (int i = 0; i < 3; ++i) jump[i] = j[i];
		return true;
	}

	bool testStep(const double* x, const double* forceAlone, double turn, const double* freeLevel) {
		double pre[3] = {0.0, 0.0, 0.0}, preF[3] = {0.0, 0.0, 0.0}, v[3] = {0.0, 0.0, 0.0};
		for (int b = GAP + 1; b <= GAP + PRE; ++b) {
			const double* px = xs[slot(b)];
			const double* pf = fs[slot(b)];
			const double* pv = vs[slot(b)];
			for (int i = 0; i < 3; ++i) {
				pre[i] += px[i];
				preF[i] += pf[i];
				v[i] += pv[i];
			}
		}
		double j[3], jf[3], was[3], now[3];
		for (int i = 0; i < 3; ++i) {
			pre[i] /= PRE;
			preF[i] /= PRE;
			v[i] /= PRE;
			j[i] = x[i] - pre[i];
			jf[i] = forceAlone[i] - preF[i];
			was[i] = pre[i] - freeLevel[i];
			now[i] = x[i] - freeLevel[i];
		}
		const double there = norm(was), size = norm(j);
		if (there < STEP_THERE) {
			return false;
		}
		const double need = STEP_ON > STEP_SHARE * there ? STEP_ON : STEP_SHARE * there;
		if (size < need + K_TURN * turn || norm(jf) < RAW_SHARE * need) {
			return false;
		}
		if (norm(now) < there + 0.5 * size) {
			return false;
		}
		const double most = CALM + STEP_CALM * there + K_CALM * turn;
		for (int b = GAP + 1; b <= GAP + STEP_QUIET; ++b) {
			const double* px = xs[slot(b)];
			const double d[3] = {px[0] - pre[0], px[1] - pre[1], px[2] - pre[2]};
			if (norm(d) > most) {
				return false;
			}
		}
		speed = 0.5 * (norm(v) - (v[0] * j[0] + v[1] * j[1] + v[2] * j[2]) / size);
		if (speed < 0.0) {
			speed = 0.0;
		}
		for (int i = 0; i < 3; ++i) jump[i] = j[i];
		return true;
	}

	bool steps;
	int filled, at, sinceMark;
	double xs[KEPT][3], fs[KEPT][3], vs[KEPT][3];
};

/* A hard contact marked sooner (follower --contact-onset-fast, key O), beside
 * ContactOnset and off unless asked for.
 *
 * ContactOnset works on the force after the sensor's rate limit (4 N a cycle)
 * and 40 Hz low-pass, so a tap that puts 20-80 N on the gripper within one
 * cycle reaches its 3 N one to three cycles late: on recordings it marked a
 * sharp contact a median 4 ms after the first cycle
 * whose readings show it (10 ms at the 90th percentile). This one works on
 * what is not filtered:
 *
 *     xr = the force before the rate limit and low-pass
 *          + m (the accelerometer's acceleration, high-passed only) + turning
 *
 * (an impact first decelerates the gripper: the accelerometer's term shows
 * it a cycle before the force does in three contacts of five). Each cycle:
 *
 *     pre   the mean of xr over the PRE cycles that ended GAP cycles ago
 *     jump  xr - pre
 *
 * and a contact is marked when
 *
 *     |jump| >= on + K_TURN turn + K_OMEGA w   w: the tool's largest angular
 *                                     speed of the last 0.1 s. Unfiltered, a
 *                                     brisk wrist swing shows knocks of 6-12 N
 *                                     lasting one cycle (the drive taking up
 *                                     its slack); they are not contacts
 *     the measured part alone (no turning term) has moved MEAS_SHARE on
 *     every one of the QUIET cycles before those GAP was within
 *                                     CALM + K_CALM turn of pre: the gripper's
 *                                     own motor and a twitch of J7 build up a
 *                                     buzz of 5-8 N over 20 ms, a contact
 *                                     does not announce itself
 *     it is not a release (as ContactOnset)
 *     armed: ContactOnset has not marked within its REFRACT cycles (one
 *                                     contact, one mark, whichever is first).
 *
 * `on` is 6 N unless changed (4 to 15): what is under it is left to
 * ContactOnset, which goes on marking as before.
 *
 * step(): xr, the measured part, the fingertip's velocity (tool axes), `turn`
 * of GripperTurning, the size of the tool's angular velocity (rad/s), and the
 * force's free level (NULL: no release test). True in the cycle it marks;
 * then jump and speed as ContactOnset's. */
struct FastOnset {
	static const int GAP = 2, PRE = 15, QUIET = 100, SWING = 50;
	static constexpr double CALM = 3.0, K_TURN = 1.0, K_CALM = 0.25, K_OMEGA = 2.0, MEAS_SHARE = 0.5, RELEASE = 4.0;
	static double onDefault() { return 6.0; }  // N
	static double onLeast() { return 4.0; }
	static double onMost() { return 15.0; }
	/* A contact already marked that goes on to much more (the last two
	 * arguments of step(); ContactSignals::setGrowth). A light first touch
	 * takes the mark, and the hit that follows a tenth of a second later finds
	 * the trigger waiting out its 0.2 s: on recordings, 64
	 * of 726 marks saw 7 N and were followed by 61 N a median 133 ms later,
	 * and that hit had a mark of its own 6 times. With `escalation` true
	 * (ContactSignals gives it from ESC_AFTER cycles after a mark) a contact
	 * is marked again when
	 *     |jump| >= ESC_ON + K_TURN turn + K_OMEGA w, and the measured part moved
	 *     the force, off its free level, is at ESC_RATIO times `top` or more
	 *                                     and ESC_MORE newtons above it; `top`:
	 *                                     the largest the last mark's event
	 *                                     reached, or what was there just
	 *                                     before this rise if that is more.
	 * Each such mark needs the force doubled again, so a contact gets two or
	 * three at most. Replayed there: 53 of the 64 hits marked, at the cycle
	 * the hit is at a quarter of its peak (median), and no mark more with
	 * nothing touching. */
	static constexpr double ESC_RATIO = 2.0, ESC_ON = 4.0, ESC_MORE = 8.0;

	FastOnset() { reset(); }
	void reset() {
		filled = 0;
		at = 0;
		count = 0;
		escalated = false;
		speed = 0.0;
		jump[0] = jump[1] = jump[2] = 0.0;
	}

	bool step(const double* xr, const double* measured, const double* tipVelocity, double turn, double omegaSize, bool usable,
	          bool armed, double on, const double* freeLevel = NULL, bool escalation = false, double top = 0.0) {
		escalated = false;
		if (!usable) {
			filled = 0;
			at = 0;
			return false;
		}
		bool mark = false;
		if (filled >= KEPT && armed && on > 0.0) {
			mark = test(xr, measured, turn, omegaSize, on, freeLevel);
		}
		if (!mark && escalation && filled >= KEPT && on > 0.0 && freeLevel != NULL) {
			mark = escalated = testEscalation(xr, measured, turn, omegaSize, top, freeLevel);
		}
		for (int i = 0; i < 3; ++i) {
			xs[at][i] = xr[i];
			ms[at][i] = measured[i];
			vs[at][i] = tipVelocity[i];
		}
		ws[at] = omegaSize;
		at = (at + 1) % KEPT;
		if (filled < KEPT) {
			++filled;
		}
		if (mark) {
			++count;
		}
		return mark;
	}

	double jump[3];   // N, tool axes
	double speed;     // m/s
	unsigned count;   // contacts this one marked since reset()
	bool escalated;   // this cycle's mark is an escalation

private:
	static const int KEPT = GAP + QUIET;  // cycles kept: the newest is the one before this cycle
	int slot(int back) const { return (at - back + 2 * KEPT) % KEPT; }

	bool test(const double* xr, const double* measured, double turn, double omegaSize, double on, const double* freeLevel) {
		double pre[3] = {0.0, 0.0, 0.0}, preM[3] = {0.0, 0.0, 0.0}, v[3] = {0.0, 0.0, 0.0};
		for (int b = GAP + 1; b <= GAP + PRE; ++b) {
			const double* px = xs[slot(b)];
			const double* pm = ms[slot(b)];
			const double* pv = vs[slot(b)];
			for (int i = 0; i < 3; ++i) {
				pre[i] += px[i];
				preM[i] += pm[i];
				v[i] += pv[i];
			}
		}
		double j[3], jm[3];
		for (int i = 0; i < 3; ++i) {
			pre[i] /= PRE;
			preM[i] /= PRE;
			v[i] /= PRE;
			j[i] = xr[i] - pre[i];
			jm[i] = measured[i] - preM[i];
		}
		double swing = omegaSize;
		for (int b = 1; b < SWING; ++b) {
			if (ws[slot(b)] > swing) swing = ws[slot(b)];
		}
		const double size = norm(j);
		if (size < on + K_TURN * turn + K_OMEGA * swing || norm(jm) < MEAS_SHARE * on) {
			return false;
		}
		if (freeLevel != NULL) {  // letting go is a step in the force too
			const double was[3] = {pre[0] - freeLevel[0], pre[1] - freeLevel[1], pre[2] - freeLevel[2]};
			const double now[3] = {xr[0] - freeLevel[0], xr[1] - freeLevel[1], xr[2] - freeLevel[2]};
			if (norm(was) >= RELEASE && norm(now) < norm(was)) {
				return false;
			}
		}
		const double most = CALM + K_CALM * turn;
		for (int b = GAP + 1; b <= GAP + QUIET; ++b) {
			const double* px = xs[slot(b)];
			const double d[3] = {px[0] - pre[0], px[1] - pre[1], px[2] - pre[2]};
			if (norm(d) > most) {
				return false;
			}
		}
		speed = 0.5 * (norm(v) - (v[0] * j[0] + v[1] * j[1] + v[2] * j[2]) / size);
		if (speed < 0.0) {
			speed = 0.0;
		}
		for (int i = 0; i < 3; ++i) jump[i] = j[i];
		return true;
	}

	bool testEscalation(const double* xr, const double* measured, double turn, double omegaSize, double top, const double* freeLevel) {
		double pre[3] = {0.0, 0.0, 0.0}, preM[3] = {0.0, 0.0, 0.0}, v[3] = {0.0, 0.0, 0.0};
		for (int b = GAP + 1; b <= GAP + PRE; ++b) {
			const double* px = xs[slot(b)];
			const double* pm = ms[slot(b)];
			const double* pv = vs[slot(b)];
			for (int i = 0; i < 3; ++i) {
				pre[i] += px[i];
				preM[i] += pm[i];
				v[i] += pv[i];
			}
		}
		double j[3], jm[3], was[3], now[3];
		for (int i = 0; i < 3; ++i) {
			pre[i] /= PRE;
			preM[i] /= PRE;
			v[i] /= PRE;
			j[i] = xr[i] - pre[i];
			jm[i] = measured[i] - preM[i];
			was[i] = pre[i] - freeLevel[i];
			now[i] = xr[i] - freeLevel[i];
		}
		double swing = omegaSize;
		for (int b = 1; b < SWING; ++b) {
			if (ws[slot(b)] > swing) swing = ws[slot(b)];
		}
		const double size = norm(j), level = norm(now), there = norm(was);
		const double before = top > there ? top : there;
		if (size < ESC_ON + K_TURN * turn + K_OMEGA * swing || norm(jm) < MEAS_SHARE * ESC_ON) {
			return false;
		}
		if (level < ESC_RATIO * before || level < before + ESC_MORE) {
			return false;
		}
		speed = 0.5 * (norm(v) - (v[0] * j[0] + v[1] * j[1] + v[2] * j[2]) / size);
		if (speed < 0.0) {
			speed = 0.0;
		}
		for (int i = 0; i < 3; ++i) jump[i] = j[i];
		return true;
	}

	int filled, at;
	double xs[KEPT][3], ms[KEPT][3], vs[KEPT][3], ws[KEPT];
};

/* The two contact signals of the follower, cycle by cycle: the level
 * (ContactLevel, for the gains in contact) and the onset (ContactOnset, for
 * the leader's transient), from the sensor's force, the accelerometer and the
 * tool's turning.
 *
 * Without the lever (the calibration has none, or setLever(false)) the level
 * is what it was: the force plus the calibration's mass times AccelInertia's
 * acceleration; and no onset is marked.
 *
 * With it the gripper is the lever's mass at the lever from the
 * accelerometer:
 *
 *     level   LP20(force) + m [LP20(LP40(a)) + turning]   margin LEVEL_SHARE turn
 *     onset   force + m [LP40(a) + turning]
 *
 * a: the accelerometer's acceleration after its high-pass (AccelInertia::
 * fast), through the 40 Hz the force itself went through; the level's three
 * parts then through one more low-pass each, so they stay aligned (the
 * turning term has its own two).
 *
 * With fastOn above 0 and the unfiltered force given, FastOnset runs beside
 * the onset on
 *
 *     fast    unfiltered force + m [a + turning]
 *
 * and whichever marks a contact first counts it (onset.count, onset.jump,
 * onset.speed; fastCount says how many were the fast one's); the other then
 * waits out the same 0.2 s. With fastOn 0 nothing of it runs. */
struct ContactSignals {
	static constexpr double LEVEL_SHARE = 0.25;  // of `turn`, not counted as contact
	static constexpr double FORCE_HZ = 40.0, LEVEL_HZ = 20.0;

	ContactSignals() : fastCount(0), againCount(0), plain(false), started(false), g40(0.0), g20(0.0), keptAt(0), keptFilled(0),
	                   escalate(false), eventTop(0.0), markedBefore(false), freeCycles(0) {
		configure(2.0, 6.0, 0.2, 0.5, 0.002);
	}

	/* Marks again for a contact that grows (follower --contact-grow, key g;
	 * both off unless asked for): `escalation`, a contact already marked that
	 * goes on to twice as much (FastOnset; it needs the fast trigger), from
	 * ESC_AFTER cycles after the mark; `steps`, a rise on top of a contact
	 * that is not calm enough for the first rule (ContactOnset::setSteps).
	 * againCount: how many of onset.count were theirs. */
	static const int ESC_AFTER = 15, ESC_FREE = 100;  // cycles
	static constexpr double ESC_FREE_N = 1.5;         // N off the free level for ESC_FREE cycles: the contact is over
	void setGrowth(bool escalation, bool steps) {
		escalate = escalation;
		onset.setSteps(steps);
	}
	bool getEscalation() const { return escalate; }
	bool getSteps() const { return onset.getSteps(); }

	/* A mark's speed and direction without the accelerometer (setPlain(true);
	 * the follower sets it with the accelerometer's hold). The triggers take
	 * their jump from the force plus the gripper's mass times the
	 * accelerometer's reading, and in a hit that reading is at its rail with
	 * either sign: on recordings the speed that sizes the
	 * leader's pulse was under a third of the real one in 16 of 75 hits
	 * (correlation with it 0.37). With this, a mark's
	 *     jump   is the gauges' own: the unfiltered force less its mean over the
	 *            PRE cycles that ended GAP cycles before;
	 *     speed  is the fingertip's whole speed over those cycles, for a jump
	 *            anywhere from square against the motion to across it, falling
	 *            to nothing for one that points along the motion (a release).
	 * In those hits the gripper's whole velocity is what it loses (1.04 of it,
	 * 5 degrees off), so the whole speed is the measure. */
	void setPlain(bool on) { plain = on; }
	bool getPlain() const { return plain; }

	void configure(double lowN, double highN, double riseSeconds, double fallSeconds, double T) {
		level.configure(lowN, highN, riseSeconds, fallSeconds, T);
		turning.configure(LEVEL_HZ, 0.1, T);
		g40 = 1.0 - std::exp(-2.0 * M_PI * FORCE_HZ * T);
		g20 = 1.0 - std::exp(-2.0 * M_PI * LEVEL_HZ * T);
		started = false;
		onset.reset();
		fast.reset();
		fastCount = 0;
		againCount = 0;
		eventTop = 0.0;
		markedBefore = false;
		freeCycles = 0;
		keptAt = keptFilled = 0;
	}
	/* force: Processor::force. accel: the AccelInertia that was stepped this
	 * cycle (untouched if the accelerometer has never answered). usable: the
	 * sensor in use and the accelerometer answering. leverOn: the lever term
	 * wanted. omega, tipVelocity: the tool's angular velocity and the
	 * fingertip's velocity, tool axes; NULL without the joint rates (then as
	 * without the lever). unfiltered: Processor::unfiltered, and fastOn the
	 * fast trigger's threshold in N (FastOnset; NULL or 0: off, the default).
	 * True in the cycle a contact onset is marked. */
	template <int N>
	bool step(const double* force, const AccelInertia<N>& accel, const AccelCal& cal, bool usable, bool leverOn,
	          const double* omega, const double* tipVelocity, const double* unfiltered = NULL, double fastOn = 0.0) {
		const bool lever = leverOn && cal.haveLever && omega != NULL && tipVelocity != NULL;
		if (!lever) {
			double clean[3];
			for (int i = 0; i < 3; ++i) clean[i] = force[i] + (usable ? cal.mass * accel.acceleration[i] : 0.0);
			level.step(clean, usable);
			if (started) {
				turning.reset();
				started = false;
			}
			onset.step(clean, force, clean, 0.0, false);
			if (fastWas) {
				fast.reset();
				fastWas = false;
			}
			return false;
		}
		turning.step(omega, cal.leverMass, cal.lever);
		if (!started) {
			for (int i = 0; i < 3; ++i) {
				a40[i] = accel.fast[i];
				a20[i] = a40[i];
				f20[i] = force[i];
			}
			started = true;
		}
		double x[3], clean[3];
		for (int i = 0; i < 3; ++i) {
			a40[i] += g40 * (accel.fast[i] - a40[i]);
			a20[i] += g20 * (a40[i] - a20[i]);
			f20[i] += g20 * (force[i] - f20[i]);
			x[i] = force[i] + cal.leverMass * a40[i] + turning.force[i];
			clean[i] = f20[i] + cal.leverMass * a20[i] + turning.force[i];
		}
		level.step(clean, usable, LEVEL_SHARE * turning.turn);
		const bool slow = onset.step(x, force, tipVelocity, turning.turn, usable, level.freeLevel());
		bool quick = false;
		if (unfiltered == NULL || !(fastOn > 0.0)) {
			if (fastWas) {  // switched off: it starts from nothing when it comes back
				fast.reset();
				fastWas = false;
			}
		} else {
			fastWas = true;
			double xr[3], measured[3];
			for (int i = 0; i < 3; ++i) {
				measured[i] = unfiltered[i] + cal.leverMass * accel.fast[i];
				xr[i] = measured[i] + turning.force[i];
			}
			const unsigned before = fast.count;
			// setGrowth(): the largest force of the last mark's event (its first
			// ESC_AFTER cycles), and from then on a new rise may be an escalation
			const double* fl = level.freeLevel();
			double size = 0.0;
			if (fl != NULL) {
				const double off[3] = {xr[0] - fl[0], xr[1] - fl[1], xr[2] - fl[2]};
				size = norm(off);
			}
			if (slow) {
				eventTop = size;
			} else if (markedBefore && onset.since() < ESC_AFTER && size > eventTop) {
				eventTop = size;
			}
			const bool mayEscalate = escalate && markedBefore && !slow && onset.since() >= ESC_AFTER;
			quick = fast.step(xr, measured, tipVelocity, turning.turn, norm(omega), usable, !slow && onset.ready(), fastOn,
			                  level.freeLevel(), mayEscalate, eventTop);
			if (quick) {
				onset.marked(fast.jump, fast.speed);  // one count for both, one wait
				fastCount += fast.count - before;
				eventTop = size;
				if (fast.escalated) {
					++againCount;
				}
			}
			if (slow || quick) {
				markedBefore = true;
			}
			if (fl != NULL && size < ESC_FREE_N) {  // the contact over: the next mark is a first one again
				if (++freeCycles > ESC_FREE) {
					markedBefore = false;
					eventTop = 0.0;
				}
			} else {
				freeCycles = 0;
			}
		}
		if (slow && onset.stepped) {
			++againCount;
		}
		// setPlain(): the mark's jump and speed from the gauges and the joint rates alone
		const double* gauge = unfiltered != NULL ? unfiltered : force;
		if ((slow || quick) && plain && keptFilled >= KEPT) {
			double pre[3] = {0.0, 0.0, 0.0}, v[3] = {0.0, 0.0, 0.0}, j[3];
			for (int b = PLAIN_GAP + 1; b <= KEPT; ++b) {
				const int at = (keptAt - b + 2 * KEPT) % KEPT;
				for (int i = 0; i < 3; ++i) {
					pre[i] += gs[at][i];
					v[i] += vs[at][i];
				}
			}
			for (int i = 0; i < 3; ++i) {
				pre[i] /= KEPT - PLAIN_GAP;
				v[i] /= KEPT - PLAIN_GAP;
				j[i] = gauge[i] - pre[i];
			}
			const double size = norm(j), whole = norm(v);
			double speed = whole;
			if (size > 0.0 && whole > 0.0) {
				const double c = -(v[0] * j[0] + v[1] * j[1] + v[2] * j[2]) / (size * whole);  // 1: square against the motion
				if (c < 0.0) {
					speed = whole * (1.0 + c);
				}
				for (int i = 0; i < 3; ++i) onset.jump[i] = j[i];
			}
			onset.speed = speed;
		}
		for (int i = 0; i < 3; ++i) {
			gs[keptAt][i] = gauge[i];
			vs[keptAt][i] = tipVelocity[i];
		}
		keptAt = (keptAt + 1) % KEPT;
		if (keptFilled < KEPT) {
			++keptFilled;
		}
		return slow || quick;
	}

	ContactLevel level;
	GripperTurning turning;
	ContactOnset onset;
	FastOnset fast;
	unsigned fastCount;  // how many of onset.count were the fast trigger's, since configure()
	unsigned againCount; // how many were for a contact that grows (setGrowth)

private:
	static const int KEPT = 17, PLAIN_GAP = 2;  // setPlain(): cycles kept; the newest PLAIN_GAP are left out of the mean
	bool plain;
	bool started;
	bool fastWas = false;  // the fast trigger ran last cycle
	double g40, g20;
	double a40[3], a20[3], f20[3];
	int keptAt, keptFilled;
	double gs[KEPT][3], vs[KEPT][3];
	bool escalate;
	double eventTop;     // N: the largest force of the last mark's event
	bool markedBefore;   // a mark since the force was last at its free level
	int freeCycles;
};

/* A hit let through (follower --hit-through, key h).
 *
 * Limits holds every change of the wrench to 4 N a cycle and 60 N, and the
 * leader's force channel has a notch. Both are there for what a held contact
 * and free motion would otherwise feed back; a hit pays for them. On the
 * recordings a tap on the table is 68 N within one or two
 * cycles and over in 6 to 8 ms, and the leader's motors had been given 11 %
 * of its impulse after 6 ms, 31 % after 20 ms.
 *
 * So for a short window after a contact is marked (ContactSignals: either
 * trigger; the marks come a cycle before the force is at a quarter of its
 * peak) the follower sends the wrench by Processor's fast chain (FastLimits,
 * the same low-pass) in place of the limited one, and tells the leader, which
 * leaves its notch out for as long: replayed open loop on 78 of those hits,
 * 52 % of the impulse after 6 ms, 82 % after 20 ms. Then both fade back. A
 * mark needs 0.2 s of calm before it, so the gate opens once per contact
 * (or once for a knock on top of a steady press): free motion, a held
 * contact and a contact that bounces are never on the fast chain.
 *
 * step(): mark, a contact was marked this cycle; usable, the contact signals
 * can be trusted (if not, it shuts at once). Returns 0..1: 1 for `hold`
 * cycles from the mark's own cycle on, then down to 0 over `fade` cycles. */
struct HitGate {
	static double windowDefault() { return 0.024; }  // s the gate stays open
	static double windowLeast() { return 0.004; }
	static double windowMost() { return 0.040; }
	static double fadeSeconds() { return 0.010; }    // s from open to shut

	HitGate() { reset(); }
	void reset() {
		since = 1000000;
		value = 0.0;
		opened = 0;
	}

	double step(bool mark, bool usable, int hold, int fade) {
		if (!usable) {
			since = 1000000;
			value = 0.0;
			return value;
		}
		if (mark) {
			since = 0;
			++opened;
		}
		if (since < hold) {
			value = 1.0;
		} else if (since < hold + fade) {
			value = 1.0 - static_cast<double>(since - hold + 1) / (fade + 1);
		} else {
			value = 0.0;
		}
		if (since < 1000000) {
			++since;
		}
		return value;
	}

	double value;          // 0..1
	unsigned long opened;  // marks taken since reset()

private:
	int since;  // cycles since the last mark
};

/* The fast chain's extra on J1-J4, held back as a whole so that no joint
 * gets more than its share of `most` (Nm on J2; J1, J3 and J4 as HIT_SHARE):
 * the direction stays the hit's. extra: in and out. Returns the largest size
 * left on a joint. */
const double HIT_SHARE[4] = {0.6, 1.0, 0.5, 0.25};
inline double limitHit(double* extra, double most) {
	double scale = 1.0;
	for (int j = 0; j < 4; ++j) {
		const double room = most * HIT_SHARE[j], size = std::fabs(extra[j]);
		if (size > room && size > 0.0) {
			scale = std::min(scale, room / size);
		}
	}
	double largest = 0.0;
	for (int j = 0; j < 4; ++j) {
		extra[j] *= scale;
		largest = std::max(largest, std::fabs(extra[j]));
	}
	return largest;
}

/* The gripper's own stop at a hit (follower --hit-inertia, the second number
 * of key H).
 *
 * The strain gauges sit before the gripper: of the force at the fingertips
 * they read what reaches the arm, not what stops the gripper's own 1.2 to
 * 1.4 kg. That part is mass times the acceleration the accelerometer should
 * read, and in a hit it reads nothing usable (AccelInertia::setHold). On the
 * recordings it is 0.30 N s a hit, a third of the hit's whole
 * impulse at the fingertips, and it is never sent.
 *
 * It need not be measured: the gripper stops. Over those hits its change of
 * velocity is 1.04 (0.96 to 1.12) of the velocity it had just before the
 * mark, 5 degrees off it, which the joint rates give well. So when a contact
 * is marked and the accelerometer is being held at its rail, one sample of
 *
 *     a = -v / T          v: the sensor point's velocity over the cycles just
 *                            before, tool axes, at most V_MOST
 *
 * goes through a low-pass like the accelerometer's own: the term an
 * accelerometer with range to spare would have added for a gripper that
 * stops in a cycle, m v / tau falling off with tau = 8 ms at 20 Hz.
 *
 * Once per hold; the mark and the hold's start may come up to WAIT cycles
 * apart, either first. A soft contact that never takes the accelerometer to
 * its rail gets none (the accelerometer reports that stop itself), nor does a
 * knock at the rail that no trigger marks.
 *
 * step(): v, tool axes, m/s; mark; holding (AccelInertia::holding); usable
 * (if not, nothing is started and what is there dies away). pulse: m/s^2,
 * tool axes, to be used like AccelInertia::acceleration. */
struct GripperStop {
	static const int KEPT = 10, SKIP = 3, WAIT = 3;
	static constexpr double V_MOST = 0.6;  // m/s

	GripperStop() : gLow(1.0), period(0.002) { reset(); }
	void configure(double lowGain, double T) {
		gLow = lowGain;
		period = T;
		reset();
	}
	void reset() {
		at = filled = 0;
		sinceMark = 1000000;
		done = false;
		stops = 0;
		for (int i = 0; i < 3; ++i) pulse[i] = 0.0;
	}

	void step(const double* v, bool mark, bool holding, bool usable) {
		double in[3] = {0.0, 0.0, 0.0};
		if (mark) {
			sinceMark = 0;
		} else if (sinceMark < 1000000) {
			++sinceMark;
		}
		if (!holding) {
			done = false;
		}
		if (usable && holding && !done && sinceMark <= WAIT && filled >= KEPT) {
			double pre[3] = {0.0, 0.0, 0.0};
			for (int b = SKIP + 1; b <= KEPT; ++b) {
				const int k = (at - b + 2 * KEPT) % KEPT;
				for (int i = 0; i < 3; ++i) pre[i] += vs[k][i];
			}
			for (int i = 0; i < 3; ++i) pre[i] /= KEPT - SKIP;
			const double size = norm(pre), scale = size > V_MOST ? V_MOST / size : 1.0;
			for (int i = 0; i < 3; ++i) in[i] = -scale * pre[i] / period;
			done = true;
			++stops;
		}
		for (int i = 0; i < 3; ++i) {
			pulse[i] += gLow * (in[i] - pulse[i]);
			vs[at][i] = v[i];
		}
		at = (at + 1) % KEPT;
		if (filled < KEPT) {
			++filled;
		}
	}

	double pulse[3];      // m/s^2, tool axes
	unsigned long stops;  // pulses started since reset()

private:
	double gLow, period;
	int at, filled, sinceMark;
	bool done;
	double vs[KEPT][3];
};

/* The contact's vibration for the leader's wrist (follower --vibration, key
 * v; the leader's --wrist-vibration, key v).
 *
 * Why. What a hand takes for a hard, crisp contact is mostly vibration at the
 * handle, above some tens of hertz, in a contact's first tens of milliseconds
 * and while it slides or grows (Okamura et al. 2001; Kuchenbecker and Niemeyer
 * 2006, who play the follower's measured high-frequency acceleration on the
 * leader's own motors). The gauges have it. On recordings the raw force above 30 Hz is 0.2 N rms with nothing touching (under 0.7 N
 * in a brisk swing of the wrist), 1 to 2 N in a held contact, and 2 to 5 N in
 * the 0.1 s after a contact starts, with peaks of 10 to 23 N. None of it
 * reached the hand: J1-J4's path has the 40 Hz low-pass, the rate limit and
 * the leader's notch, the wrist's force channel a 15 Hz low-pass, and the
 * pulse (lib/contact_pulse.h) is one canned shape that plays only when a
 * contact is marked (a third of the sharp rises on top of a contact were).
 *
 * Here. Each cycle the wrench as read (Processor::wide: zero and weight out,
 * the fast chain's magnitudes, no rate limit, no low-pass) goes through two
 * second-order high-passes in series at `hz`, and a gate. hz is 80 unless
 * changed: the two arms vibrate together at 46-57 Hz in a held contact and
 * the wrist's own loop rings at 52-53 Hz, and at 53 Hz this passes a seventh.
 * The gate follows the largest |force| of the last moments (it lets go with
 * RELEASE) and opens from `gate` newtons to twice that. Under it nothing is
 * sent: the sensor's own noise and the drive's hum, which a hand on the
 * handle would feel as a hiss. Well above it the wrench passes whole, its
 * shape kept (a threshold on each sample would cut every swing at its zero
 * crossing), and it opens within the sample that first exceeds it. Nothing
 * here decides whether a contact has happened.
 *
 * The way back. The leader's wrist is the follower's wrist's reference, so
 * what the leader plays returns through the follower's wrist controller and
 * the gripper's inertia. From recordings: the leader's J6 and J7 turn 1.2 to 1.9 mrad
 * per Nm at 80-200 Hz, the follower's J5 and J6 controllers give 300 to 480
 * Nm/rad there (their kd), so at most 0.4 to 0.9 Nm comes back per Nm played,
 * times the lever ratio of a third and the leader's gain: 0.13 to 0.3 at a
 * gain of 1. The leader has a guard for what that estimate misses
 * (lib/leader_wam8g.h, setWristVibration()).
 *
 * step(): wrench, 6 numbers, tool axes, N then Nm; usable (if not: nothing
 * out and the filter starts again); hz, gateN (0: no gate), T. out: the same
 * 6 through the high-passes and the gate. size: N, |force| after the
 * high-passes, before the gate; open: 0..1. test/test_contact_pulse.cpp. */
struct Vibration {
	static double hzDefault() { return 80.0; }
	static double hzLeast() { return 40.0; }
	static double hzMost() { return 150.0; }
	static double gateDefault() { return 0.5; }  // N
	static double gateMost() { return 5.0; }
	static constexpr double RELEASE = 0.030;      // s: how long the gate holds on to the largest force

	Vibration() : size(0.0), open(0.0) { reset(); }
	void reset() {
		started = false;
		hzNow = periodNow = 0.0;
		envelope = 0.0;
		size = open = 0.0;
		b0 = b1 = b2 = a1 = a2 = 0.0;
		for (int s = 0; s < 2; ++s) {
			for (int i = 0; i < 6; ++i) z[s][i][0] = z[s][i][1] = 0.0;
		}
	}

	void step(const double* wrench, bool usable, double hz, double gateN, double T, double* out) {
		for (int i = 0; i < 6; ++i) out[i] = 0.0;
		if (!usable) {
			reset();
			return;
		}
		const double f = hz < hzLeast() ? hzLeast() : (hz > hzMost() ? hzMost() : hz);
		if (!started || f != hzNow || T != periodNow) {
			// second-order Butterworth high-pass (bilinear transform), used twice
			const double k = std::tan(M_PI * f * T), n = 1.0 / (1.0 + M_SQRT2 * k + k * k);
			b0 = n;
			b1 = -2.0 * n;
			b2 = n;
			a1 = 2.0 * (k * k - 1.0) * n;
			a2 = (1.0 - M_SQRT2 * k + k * k) * n;
			hzNow = f;
			periodNow = T;
			// at rest on this cycle's wrench: a constant in gives nothing out
			for (int i = 0; i < 6; ++i) {
				z[0][i][0] = -b0 * wrench[i];
				z[0][i][1] = b2 * wrench[i];
				z[1][i][0] = z[1][i][1] = 0.0;
			}
			started = true;
		}
		double hp[6];
		for (int i = 0; i < 6; ++i) {
			double x = wrench[i];
			for (int s = 0; s < 2; ++s) {
				const double y = b0 * x + z[s][i][0];
				z[s][i][0] = b1 * x - a1 * y + z[s][i][1];
				z[s][i][1] = b2 * x - a2 * y;
				x = y;
			}
			hp[i] = x;
		}
		size = norm(hp);
		const double held = envelope * std::exp(-T / RELEASE);
		envelope = size > held ? size : held;
		const double g = gateN > 0.0 ? (gateN > gateMost() ? gateMost() : gateN) : 0.0;
		open = g > 0.0 ? (envelope <= g ? 0.0 : (envelope >= 2.0 * g ? 1.0 : (envelope - g) / g)) : 1.0;
		for (int i = 0; i < 6; ++i) out[i] = open * hp[i];
	}

	double size;  // N
	double open;  // 0..1

private:
	bool started;
	double hzNow, periodNow, envelope;
	double b0, b1, b2, a1, a2;
	double z[2][6][2];
};

}  // namespace ft_core
