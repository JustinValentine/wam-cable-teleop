/* The controller's cable-drive model (lib/cable_drive_model.h) against the
 * identification (ident/: python -m cable_ident), sample by sample on 12 s of
 * each arm's excitation log, plus the friction elements' properties:
 *   - the same torque as the Python model (test/data/cable_model_*.txt);
 *   - a joint toggling one encoder count at rest moves the friction by a
 *     fraction of an element's force, never by a sign flip;
 *   - over a closed cycle of motion the elements dissipate (passivity).
 * After a new fit: python -m cable_ident testvectors (ident/) rewrites test/data.
 * Build: catkin target cable_model_tests, or
 *   g++ -std=c++11 -I/usr/include/eigen3 -Isrc/lib test/test_cable_drive_model.cpp */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "cable_drive_model.h"
#include "models/cable_params_slax_20261112.h"
#include "models/cable_params_slax_20261207.h"
#include "models/cable_params_wam8g.h"
#include "models/cable_params_zeus_hand.h"

#ifndef TEST_DATA_DIR
#define TEST_DATA_DIR "test/data"
#endif

static int failures = 0;
#define CHECK(cond, ...)                         \
	do {                                         \
		if (!(cond)) {                           \
			++failures;                          \
			printf("FAIL %s:%d: ", __FILE__, __LINE__); \
			printf(__VA_ARGS__);                 \
			printf("\n");                        \
		}                                        \
	} while (0)

static bool agreesWithPython(const char* name, const cable_model::Params& p) {
	const std::string path = std::string(TEST_DATA_DIR) + "/cable_model_" + name + ".txt";
	std::ifstream in(path.c_str());
	if (!in) {
		printf("SKIP %s: no %s (python -m cable_ident writes it)\n", name, path.c_str());
		return true;
	}
	cable_model::Model m(p);
	std::string line;
	double worst = 0.0;
	int rows = 0;
	while (std::getline(in, line)) {
		if (line.empty() || line[0] == '#') {
			continue;
		}
		std::istringstream s(line);
		double v[16];
		for (int i = 0; i < 16; ++i) {
			s >> v[i];
		}
		cable_model::Vec4 q, dq, ddq;
		for (int i = 0; i < 4; ++i) {
			q[i] = v[i];
			dq[i] = v[4 + i];
			ddq[i] = v[8 + i];
		}
		m.update(q, dq, ddq);
		const cable_model::Vec4 tau = m.full();
		for (int i = 0; i < 4; ++i) {
			worst = std::max(worst, std::fabs(tau[i] - v[12 + i]));
		}
		++rows;
	}
	printf("%s: %d samples, largest difference from the identification %.2e Nm\n", name, rows, worst);
	CHECK(rows > 1000, "%s: only %d samples", name, rows);
	CHECK(worst < 1e-6, "%s: the controller's model differs from the identification by %g Nm", name, worst);
	return worst < 1e-6;
}

// A joint dithering one encoder count at rest (2 pi / 4096 at the motor).
static void countToggle(const char* name, const cable_model::Params& p) {
	cable_model::Model m(p);
	cable_model::Vec4 q(1.57, -1.57, -1.57, 1.57), z = cable_model::Vec4::Zero();
	// approach from below so the elements are loaded in +
	for (int k = 0; k <= 200; ++k) {
		cable_model::Vec4 qk = q;
		qk[0] = q[0] - 0.01 + 0.01 * k / 200.0;
		m.update(qk, z, z);
	}
	const double loaded = m.hysteresis()[0];
	const double count = 2.0 * M_PI / 4096.0 / 42.0;  // J1, joint rad
	double lo = loaded, hi = loaded;
	for (int k = 0; k < 100; ++k) {
		cable_model::Vec4 qk = q;
		qk[0] += (k % 2) ? -count : 0.0;
		m.update(qk, z, z);
		lo = std::min(lo, m.hysteresis()[0]);
		hi = std::max(hi, m.hysteresis()[0]);
	}
	double total = 0.0;
	for (int i = 0; i < cable_model::KM; ++i) {
		total += std::fabs(42.0 * p.motorW[0][i]);
	}
	printf("%s: J1 friction %.2f Nm after a move; a one-count toggle moves it by %.2f Nm (of %.2f)\n", name,
	       loaded, hi - lo, 2 * total);
	CHECK(hi - lo < 0.5 * total, "%s: a one-count toggle swings the friction by %g of %g Nm", name, hi - lo, 2 * total);
}

// Passivity: over closed cycles the friction elements take energy out.
static void dissipates(const char* name, const cable_model::Params& p) {
	cable_model::Model m(p);
	cable_model::Vec4 q0(1.57, -1.57, -1.57, 1.57), z = cable_model::Vec4::Zero();
	double work = 0.0;
	cable_model::Vec4 qPrev = q0;
	m.update(q0, z, z);
	for (int k = 1; k <= 20000; ++k) {
		const double t = k * 0.002;
		cable_model::Vec4 q = q0;
		q[0] += 0.004 * std::sin(2.1 * t) + 0.001 * std::sin(13.0 * t);
		q[1] += 0.003 * std::sin(1.3 * t + 0.4);
		q[2] += 0.005 * std::sin(1.7 * t + 1.0) + 0.0005 * std::sin(9.0 * t);
		q[3] += 0.002 * std::sin(3.1 * t);
		m.update(q, z, z);
		const cable_model::Vec4 f = m.hysteresis();
		work += f.dot(q - qPrev);  // energy taken from the motion by the friction torque
		qPrev = q;
	}
	printf("%s: friction elements over 40 s of mixed cycles: %.3f J taken from the motion\n", name, work);
	CHECK(work > 0.0, "%s: the friction elements returned %g J", name, -work);
}

// The friction share by a joint's speed (--ff-friction-rest).
static void speedShares() {
	using cable_model::speedShare;
	const double v1 = cable_model::REST_SPEED, v2 = cable_model::MOVING_SPEED;
	CHECK(speedShare(0.0, -1.0, 0.8) == 0.8 && speedShare(1.0, -1.0, 0.8) == 0.8, "not set: the share in motion at every speed%s", "");
	CHECK(speedShare(0.0, 0.8, 0.8) == 0.8 && speedShare(0.0, 0.9, 0.8) == 0.8, "a share at rest that is not below the one in motion: none%s", "");
	CHECK(speedShare(0.0, 0.4, 0.8) == 0.4 && speedShare(v1, 0.4, 0.8) == 0.4 && speedShare(0.008, 0.4, 0.8) == 0.4,
			"at rest and up to %g rad/s (velocity noise is under 0.009): the share at rest", v1);
	CHECK(speedShare(v2, 0.4, 0.8) == 0.8 && speedShare(1.0, 0.4, 0.8) == 0.8, "from %g rad/s: the share in motion", v2);
	CHECK(std::fabs(speedShare(0.5 * (v1 + v2), 0.4, 0.8) - 0.6) < 1e-12, "halfway between the two speeds: halfway between the shares%s", "");
	double last = 0.4, steepest = 0.0;
	bool rising = true;
	for (int i = 0; i <= 1000; ++i) {
		const double s = speedShare(1e-4 * i, 0.4, 0.8);
		rising = rising && s >= last - 1e-15;
		steepest = std::max(steepest, (s - last) / 1e-4);
		last = s;
	}
	CHECK(rising && steepest < 1.5 * (0.8 - 0.4) / (v2 - v1) + 1e-9, "rising all the way, at most 1.5 times the mean slope (%g per rad/s)", steepest);
	CHECK(speedShare(0.0, 0.0, 0.8) == 0.0, "a share of 0 at rest is allowed%s", "");
	printf("friction share by speed: %.2f at rest, %.2f at %.0f mrad/s, %.2f from %.0f mrad/s\n", speedShare(0.0, 0.4, 0.8),
			speedShare(0.05, 0.4, 0.8), 50.0, speedShare(v2, 0.4, 0.8), 1e3 * v2);
}

// The friction share in contact (--ff-friction-contact) and the level it follows.
static void contactShares() {
	using cable_model::contactShare;
	CHECK(contactShare(0.7, 1.0, 1.0) == 0.7 && contactShare(0.7, 1.0, -1.0) == 0.7 && contactShare(0.7, 1.0, 1.5) == 0.7 &&
	      contactShare(0.7, 1.0, std::nan("")) == 0.7, "not set (1, or not a share): the share as in free motion, whatever the level%s", "");
	CHECK(contactShare(0.7, 0.0, 0.2) == 0.7, "free motion: the share untouched%s", "");
	CHECK(std::fabs(contactShare(0.7, 1.0, 0.2) - 0.14) < 1e-15 && contactShare(0.7, 1.0, 0.0) == 0.0, "full contact: that part of it, or none%s", "");
	CHECK(std::fabs(contactShare(0.7, 0.5, 0.0) - 0.35) < 1e-15, "half the level: halfway%s", "");
	CHECK(contactShare(0.7, 3.0, 0.0) == 0.0 && contactShare(0.7, -2.0, 0.0) == 0.7 && contactShare(0.7, std::nan(""), 0.0) == 0.7,
			"a level beyond 0 to 1, or not a number, is held to it%s", "");
	double last = 0.7;
	bool falling = true;
	for (int i = 0; i <= 100; ++i) {
		const double s = contactShare(0.7, 0.01 * i, 0.25);
		falling = falling && s <= last + 1e-15 && s >= 0.7 * 0.25 - 1e-15;
		last = s;
	}
	CHECK(falling, "never above the free-motion share, never below the part kept%s", "");

	cable_model::ContactFade fade;
	const double T = 0.002;
	CHECK(fade.level == 0.0 && fade.step(0.0, T) == 0.0, "the level starts at 0 and stays there in free motion%s", "");
	const double first = fade.step(1.0, T);
	CHECK(std::fabs(first - T / cable_model::CONTACT_FADE_TIME) < 1e-15, "a level that jumps to 1 comes in at %g per cycle", first);
	int n = 1;
	while (fade.level < 1.0 && n < 1000) {
		fade.step(1.0, T);
		++n;
	}
	CHECK(n == 50 && fade.level == 1.0, "and is all in after %g s, exactly", n * T);
	fade.step(0.99, T);
	CHECK(fade.level == 0.99, "a level that moves slower than that is followed as it is%s", "");
	fade.step(0.0, T);  // the link drops
	CHECK(std::fabs(fade.level - 0.97) < 1e-12, "a level that drops to 0 (the link lost) goes out as slowly%s", "");
	fade.step(std::nan(""), T);
	CHECK(std::fabs(fade.level - 0.95) < 1e-12, "not a number counts as 0%s", "");
	// the feedforward torque this leaves on a joint whose friction elements all slip (J2, 2.4 N m) never steps
	cable_model::ContactFade f2;
	double worst = 0.0, torque = 0.7 * 2.4;
	for (int i = 0; i < 400; ++i) {
		const double wanted = (i / 60) % 2 ? 1.0 : 0.0;  // the level switched on and off every 0.12 s
		const double now = contactShare(0.7, f2.step(wanted, T), 0.0) * 2.4;
		worst = std::max(worst, std::fabs(now - torque));
		torque = now;
	}
	CHECK(worst < 0.7 * 2.4 * T / cable_model::CONTACT_FADE_TIME + 1e-12, "on a joint with 2.4 N m of friction the feedforward moves %.3f N m a cycle at most", worst);
	printf("friction share in contact: 0.70 free, %.2f at level 0.5 and %.2f in full contact with 0.25 kept\n", contactShare(0.7, 0.5, 0.25),
			contactShare(0.7, 1.0, 0.25));
}

/* The feedforward's elements (hysteresisFeedforward): the same as the
 * estimate's while the arm moves; relaxed on a still joint; stretched again by
 * the next motion. */
static void relaxes(const char* name, const cable_model::Params& p) {
	cable_model::Model m(p);
	cable_model::Vec4 q = cable_model::Vec4::Zero(), zero = cable_model::Vec4::Zero();
	const double dt = 0.002;
	m.update(q, zero, zero);
	for (int n = 0; n < 500; ++n) {  // 0.3 rad of J1 and J3 in 1 s, J2 the other way
		q[0] += 0.3 * dt; q[1] -= 0.1 * dt; q[2] += 0.3 * dt; q[3] += 0.2 * dt;
		m.update(q, zero, zero);
	}
	double same = 0.0, size = 0.0;
	for (int j = 0; j < 4; ++j) {
		same = std::max(same, std::fabs(m.hysteresis()[j] - m.hysteresisFeedforward()[j]));
		size = std::max(size, std::fabs(m.hysteresis()[j]));
	}
	CHECK(same == 0.0 && size > 0.3, "%s: while moving the feedforward's elements are the estimate's (%.3f Nm apart, %.2f Nm)", name, same, size);
	const cable_model::Vec4 h = m.hysteresis();
	const bool still[4] = {true, true, true, true};
	const double keep = std::exp(-dt / cable_model::RELAX_TIME);
	for (int n = 0; n < 1000; ++n) {  // 2 s still
		m.update(q, zero, zero);
		m.relaxFeedforward(still, keep);
	}
	double left = 0.0, moved = 0.0;
	for (int j = 0; j < 4; ++j) {
		left = std::max(left, std::fabs(m.hysteresisFeedforward()[j]) / std::max(std::fabs(h[j]), 1e-9));
		moved = std::max(moved, std::fabs(m.hysteresis()[j] - h[j]));
	}
	CHECK(left < 0.02 && moved == 0.0, "%s: 2 s still: the feedforward's friction down to %.3f of it, the estimate's unchanged", name, left);
	// On the same way, 40 mrad in 2 s. Motor 3 turns least, 0.29 rad (J2 and J3 pull it opposite ways), and
	// that is still more than its longest element's slip of 0.26 rad: every element is at its limit again.
	for (int n = 0; n < 1000; ++n) {
		q[0] += 0.02 * dt; q[1] -= 0.0067 * dt; q[2] += 0.02 * dt; q[3] += 0.0133 * dt;
		m.update(q, zero, zero);
	}
	double back = 0.0;
	for (int j = 0; j < 4; ++j) {
		back = std::max(back, std::fabs(m.hysteresis()[j] - m.hysteresisFeedforward()[j]));
	}
	CHECK(back < 1e-9, "%s: 40 mrad on, slowly: the feedforward's friction is the estimate's again (%.1e Nm apart)", name, back);
	const bool onlyJ4[4] = {false, false, false, true};
	const cable_model::Vec4 f0 = m.hysteresisFeedforward();
	for (int n = 0; n < 1000; ++n) {
		m.update(q, zero, zero);
		m.relaxFeedforward(onlyJ4, keep);
	}
	CHECK(m.hysteresisFeedforward()[0] == f0[0] && m.hysteresisFeedforward()[1] == f0[1] && m.hysteresisFeedforward()[2] == f0[2] &&
	      std::fabs(m.hysteresisFeedforward()[3]) < 0.02 * std::fabs(f0[3]) + 1e-9,
	      "%s: only J4 still: only J4's relax", name);
}

int main() {
	speedShares();
	contactShares();
	const cable_model::Params pl = cable_params_wam8g::params();
	const cable_model::Params pf = cable_params_zeus_hand::params();
	const cable_model::Params ps = cable_params_slax_20261112::params();
	const cable_model::Params pn = cable_params_slax_20261207::params();  // what follower --model cable loads
	agreesWithPython("leader", pl);
	agreesWithPython("follower", pf);
	agreesWithPython("slax", ps);
	agreesWithPython("slax_20261207", pn);
	CHECK(pf.tilt[0] == 0.0 && pf.tilt[1] == 0.0 && ps.tilt[0] == 0.0, "a parameter header without a tilt: 0%s", "");
	CHECK(pn.tilt[0] != 0.0 && pn.tilt[1] != 0.0, "the 2026-12-07 header has the base tilt%s", "");
	CHECK(pl.tilt[0] != 0.0 && pl.tilt[1] != 0.0, "the leader's 2026-12-09 header has the base tilt%s", "");
	countToggle("leader", pl);
	countToggle("follower", pf);
	countToggle("slax", ps);
	countToggle("slax_20261207", pn);
	dissipates("leader", pl);
	dissipates("follower", pf);
	dissipates("slax", ps);
	dissipates("slax_20261207", pn);
	relaxes("leader", pl);
	relaxes("slax", ps);
	relaxes("slax_20261207", pn);
	printf(failures ? "%d FAILED\n" : "all passed\n", failures);
	return failures ? 1 : 0;
}
