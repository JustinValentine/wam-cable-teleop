/* lib/arm_gravity.h (libbarrett's calgrav, read from an arm's configuration)
 * against the identification's Python version (ident/cable_ident/config.py,
 * test/data/arm_gravity_*.txt), on the configurations in test/data/arms. */

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "arm_gravity.h"
#include "wam8g_config.h"

#ifndef TEST_DATA_DIR
#define TEST_DATA_DIR "test/data"
#endif

static int check(const char* file, const char* group, const char* name, int dof) {
	libconfig::Config cfg;
	if (!wam8g_config::readConfig(file, cfg, "arm_gravity_tests")) {
		return 1;
	}
	arm_gravity::Model g;
	if (!g.load(cfg.lookup(group), "arm_gravity_tests") || g.getDof() != dof) {
		printf("FAIL %s: no %d-joint gravity model in %s\n", name, dof, file);
		return 1;
	}
	std::ifstream in((std::string(TEST_DATA_DIR) + "/arm_gravity_" + name + ".txt").c_str());
	std::string line;
	double worst = 0.0;
	int rows = 0;
	while (std::getline(in, line)) {
		if (line.empty() || line[0] == '#') {
			continue;
		}
		std::istringstream s(line);
		double q[8], tau[8], dg[4], t[8];
		for (int j = 0; j < dof; ++j) s >> q[j];
		for (int j = 0; j < dof; ++j) s >> tau[j];
		for (int j = 0; j < 4; ++j) s >> dg[j];
		g.torque(q, t);
		for (int j = 0; j < dof; ++j) worst = std::max(worst, std::fabs(t[j] - tau[j]));
		const double ref[8] = {0, 0, 0, 0, 0, 0, 0, 0};
		const Eigen::Matrix<double, 4, 1> c = g.wristCorrection(q, 4, ref);
		for (int j = 0; j < 4; ++j) worst = std::max(worst, std::fabs(c[j] - dg[j]));
		++rows;
	}
	printf("%s: %d poses, largest difference from the identification's gravity %.2e Nm\n", name, rows, worst);
	return (rows < 100 || worst > 1e-9) ? 1 : 0;
}

// tiltTorque() against the identification: q1-q7, then the J1-J4 torque per rad of tilt about x, about y.
static int checkTilt(const char* file, const char* group, const char* name, int dof) {
	libconfig::Config cfg;
	if (!wam8g_config::readConfig(file, cfg, "arm_gravity_tests")) {
		return 1;
	}
	arm_gravity::Model g;
	if (!g.load(cfg.lookup(group), "arm_gravity_tests") || g.getDof() != dof) {
		printf("FAIL %s: no %d-joint gravity model in %s\n", name, dof, file);
		return 1;
	}
	std::ifstream in((std::string(TEST_DATA_DIR) + "/arm_gravity_tilt_" + name + ".txt").c_str());
	std::string line;
	double worst = 0.0, worstLinear = 0.0, largest = 0.0;
	int rows = 0;
	while (std::getline(in, line)) {
		if (line.empty() || line[0] == '#') {
			continue;
		}
		std::istringstream s(line);
		double q[8], tx[4], ty[4];
		for (int j = 0; j < dof; ++j) s >> q[j];
		for (int j = 0; j < 4; ++j) s >> tx[j];
		for (int j = 0; j < 4; ++j) s >> ty[j];
		const Eigen::Matrix<double, 4, 1> ax = g.tiltTorque(q, 1.0, 0.0), ay = g.tiltTorque(q, 0.0, 1.0),
		                                  both = g.tiltTorque(q, 0.01, -0.02);
		for (int j = 0; j < 4; ++j) {
			worst = std::max(worst, std::max(std::fabs(ax[j] - tx[j]), std::fabs(ay[j] - ty[j])));
			worstLinear = std::max(worstLinear, std::fabs(both[j] - (0.01 * tx[j] - 0.02 * ty[j])));
			largest = std::max(largest, std::max(std::fabs(tx[j]), std::fabs(ty[j])));
		}
		++rows;
	}
	printf("%s: %d poses, base-tilt torque: largest difference from the identification's %.2e Nm per rad (largest term %.1f)\n",
	       name, rows, worst, largest);
	return (rows < 100 || worst > 1e-9 || worstLinear > 1e-9 || largest < 1.0) ? 1 : 0;
}

int main() {
	// The arms' configurations of December 2026, kept in test/data/arms: a new calibration does not change them.
	const std::string leader = std::string(TEST_DATA_DIR) + "/arms/leader/wam8g.conf";
	const std::string follower = std::string(TEST_DATA_DIR) + "/arms/follower/wam7w.conf";
	const int f = check(leader.c_str(), "wam8g", "leader", 8) + check(follower.c_str(), "wam7w", "follower", 7) +
	              checkTilt(leader.c_str(), "wam8g", "leader", 8) + checkTilt(follower.c_str(), "wam7w", "follower", 7);
	printf(f ? "%d FAILED\n" : "all passed\n", f);
	return f ? 1 : 0;
}
