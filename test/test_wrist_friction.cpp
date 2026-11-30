/* follower --wrist-friction-model without arms: lib/wrist_friction_model.h by
 * itself, then in a follower led by a leader whose wrist turns, as in
 * test_wam8g_loopback.cpp.
 *
 *   1. The model: each joint sliding alone and both together give the levels
 *      the differential predicts; small motions are springy and come back;
 *      a reversal turns the torque round within the longest slip distance;
 *      whatever comes in, the torque stays within the sliding levels.
 *   2. In the follower: nothing before the link or with share 0; linked, the
 *      share of the model along the way the leader leads the wrist, on the
 *      right joints with the wrist map's signs; a live change of the share;
 *      nothing once unlinked, and from rest again at the next link.
 */

#include <unistd.h>
#include <cmath>
#include <cstdio>

#include <barrett/systems.h>
#include <barrett/systems/manual_execution_manager.h>
#include <barrett/units.h>

#include "follower.h"
#include "leader_wam8g.h"
#include "wrist_friction_model.h"

using namespace barrett;

namespace {

int failures = 0;
int checks = 0;

void check(bool ok, const char* what) {
	++checks;
	if (!ok) {
		++failures;
	}
	printf("  %s %s\n", ok ? "ok  " : "FAIL", what);
}

bool near(double a, double b, double tolerance = 1e-9) { return std::fabs(a - b) < tolerance; }

// The sliding levels of slax()'s three motors, Nm at the motor.
const double S5 = 0.00171473 + 0.00172750 + 0.00217117 + 0.00084137 + 0.00261411;
const double S6 = 0.00817419 + 0.00296319 + 0.00197050 + 0.00098988 + 0.00044792;
const double S7 = 0.00118848 + 0.00082417 + 0.00097731 + 0.00086301 + 0.00145748 + 0.00110475;
const double N = 9.7, N7 = 14.93;

// Turns the joints by `by` rad in `steps` equal steps from where they are.
void turn(wrist_friction::Model* m, double* q, double by5, double by6, double by7, int steps, double* tau) {
	for (int i = 0; i < steps; ++i) {
		q[0] += by5 / steps;
		q[1] += by6 / steps;
		q[2] += by7 / steps;
		m->step(q, tau);
	}
}

void testModel() {
	printf("the model\n");
	wrist_friction::Model m;
	double q[3] = {-1.571, 0.0, 1.571}, tau[3] = {1.0, 1.0, 1.0};
	m.step(q, tau);
	check(tau[0] == 0.0 && tau[1] == 0.0 && tau[2] == 0.0, "at rest at the start: nothing, wherever the wrist is");
	check(near(m.limit(0), N * (S5 + S6), 1e-6) && near(m.limit(1), N * (S5 + S6), 1e-6) && near(m.limit(2), N7 * S7, 1e-6) &&
			near(m.limit(0), 0.229, 2e-3) && near(m.limit(2), 0.096, 2e-3),
			"the most it gives: 0.23 Nm on J5 and J6, 0.10 Nm on J7");

	turn(&m, q, 0.0, 0.1, 0.0, 200, tau);
	check(near(tau[1], N * (S5 + S6), 1e-6) && near(tau[0], N * (S6 - S5), 1e-6) && tau[2] == 0.0,
			"J6 alone, sliding: 0.23 Nm along its motion and 0.05 Nm on J5 (both motors turn)");
	turn(&m, q, 0.0, -0.1, 0.0, 200, tau);
	check(near(tau[1], -N * (S5 + S6), 1e-6) && near(tau[0], -N * (S6 - S5), 1e-6), "... and the other way round");

	m.reset();
	turn(&m, q, 0.1, 0.0, 0.0, 200, tau);
	check(near(tau[0], N * (S5 + S6), 1e-6) && near(tau[1], N * (S6 - S5), 1e-6), "J5 alone: 0.23 Nm on J5, 0.05 Nm on J6");

	m.reset();
	turn(&m, q, 0.1, 0.1, 0.0, 200, tau);
	check(near(tau[0], N * S6, 1e-6) && near(tau[1], N * S6, 1e-6),
			"J5 and J6 together, the same way: one motor turns, 0.14 Nm on each");
	m.reset();
	turn(&m, q, 0.1, -0.1, 0.0, 200, tau);
	check(near(tau[0], N * S5, 1e-6) && near(tau[1], -N * S5, 1e-6), "... opposite ways: the other motor, 0.09 Nm on each");

	m.reset();
	turn(&m, q, 0.0, 0.0, 0.1, 200, tau);
	check(near(tau[2], N7 * S7, 1e-6) && tau[0] == 0.0 && tau[1] == 0.0, "J7 alone: 0.10 Nm along its motion, nothing on J5 and J6");
	turn(&m, q, 0.0, 0.0, -0.1, 200, tau);
	check(near(tau[2], -N7 * S7, 1e-6), "... and back");

	// Inside the shortest slip distance (0.8 mrad at J6) every element is a spring.
	m.reset();
	m.step(q, tau);
	turn(&m, q, 0.0, 0.0005, 0.0, 10, tau);
	const double spring = tau[1] / 0.0005;
	check(spring > 140.0 && spring < 165.0 && tau[1] < 0.1, "half a mrad of J6: a spring of about 150 Nm/rad, not the sliding level");
	turn(&m, q, 0.0, -0.0005, 0.0, 10, tau);
	check(near(tau[1], 0.0, 1e-9) && near(tau[0], 0.0, 1e-9), "... and back to nothing when the joint comes back");

	// A reversal: the torque passes through zero and reaches the other level
	// within twice the longest slip distance (2 x 0.26 rad at the motor = 54 mrad of J6).
	m.reset();
	turn(&m, q, 0.0, 0.1, 0.0, 200, tau);
	turn(&m, q, 0.0, -0.002, 0.0, 20, tau);
	const double early = tau[1];
	turn(&m, q, 0.0, -0.058, 0.0, 200, tau);
	check(early > -N * (S5 + S6) && early < 0.5 * N * (S5 + S6) && near(tau[1], -N * (S5 + S6), 1e-6),
			"a reversal: most of the torque turns within 2 mrad, all of it within 60 mrad");

	// Bounds.
	m.reset();
	m.step(q, tau);
	q[0] += 10.0;
	q[1] -= 7.0;
	q[2] += 20.0;
	m.step(q, tau);
	check(std::fabs(tau[0]) <= m.limit(0) + 1e-12 && std::fabs(tau[1]) <= m.limit(1) + 1e-12 && std::fabs(tau[2]) <= m.limit(2) + 1e-12,
			"a jump of the reference by radians: still within the sliding levels");
	const double before[3] = {tau[0], tau[1], tau[2]};
	double bad[3] = {q[0], std::nan(""), q[2]};
	m.step(bad, tau);
	check(tau[0] == before[0] && tau[1] == before[1] && tau[2] == before[2], "an angle that is not a number: nothing changes");
	m.step(q, tau);
	check(tau[0] == before[0] && tau[1] == before[1], "... and the next good one goes on from where it was");
	m.reset();
	m.step(q, tau);
	check(tau[0] == 0.0 && tau[1] == 0.0 && tau[2] == 0.0, "reset(): from rest again");
}

typedef units::JointPositions<8>::type jp8;
typedef units::JointVelocities<8>::type jv8;
typedef units::JointTorques<8>::type jt8;
typedef units::JointPositions<7>::type jp7;
typedef units::JointVelocities<7>::type jv7;
typedef units::JointTorques<7>::type jt7;

/* Reads a signal each execution cycle. */
template <typename T>
class Probe : public systems::System, public systems::SingleInput<T> {
public:
	explicit Probe(systems::ExecutionManager* em)
		: System("Probe"), systems::SingleInput<T>(this), defined(false) {
		em->startManaging(*this);
	}
	virtual ~Probe() { this->mandatoryCleanUp(); }
	T value;
	bool defined;

protected:
	virtual void operate() {
		value = this->input.getValue();
		defined = true;
	}
};

/* The leader's joint positions, each moving by its step every execution cycle. */
class Turning : public systems::System, public systems::SingleOutput<jp8> {
public:
	Turning(systems::ExecutionManager* em, const jp8& start)
		: System("Turning"), systems::SingleOutput<jp8>(this), value(start), step(0.0) {
		em->startManaging(*this);
	}
	virtual ~Turning() { this->mandatoryCleanUp(); }
	jp8 value;
	jp8 step;  // rad a cycle

protected:
	virtual void operate() {
		value += step;
		this->outputValue->setData(&value);
	}
};

void cycles(systems::ManualExecutionManager* a, systems::ManualExecutionManager* b, int n) {
	for (int i = 0; i < n; ++i) {
		a->runExecutionCycle();
		b->runExecutionCycle();
		usleep(2000);
	}
}

void testFollower(int port) {
	using wam8g_teleop::FOLLOWER_SYNC_POSE;
	using wam8g_teleop::SYNC_POSE;
	printf("in the follower, ports %d/%d\n", port, port + 1);
	const double full56 = N * (S5 + S6), cross = N * (S6 - S5), full7 = N7 * S7;
	const double speed = 0.2 * 0.002;  // 0.2 rad/s, a cycle

	systems::ManualExecutionManager lem(0.002), fem(0.002);
	jp8 ljp;
	for (int i = 0; i < 8; ++i) ljp[i] = SYNC_POSE[i];
	Turning lJp(&lem, ljp);
	systems::Constant<jv8> lJv(jv8(0.0));
	systems::Constant<jt8> lZero(jt8(0.0));
	LeaderWam8g leader(&lem, "127.0.0.1", port, port + 1, teleop_law::U4, wam8g_teleop::WristMap::coupled(), true);
	systems::connect(lJp.output, leader.wamJPIn);
	systems::connect(lJv.output, leader.wamJVIn);
	systems::connect(lZero.output, leader.extTorqueIn);
	systems::connect(lZero.output, leader.wamGravIn);
	systems::connect(lZero.output, leader.wamDynIn);

	jp7 fjp;
	for (int i = 0; i < 7; ++i) fjp[i] = FOLLOWER_SYNC_POSE[i];
	systems::Constant<jp7> fJp(fjp);
	systems::Constant<jv7> fJv(jv7(0.0));
	systems::Constant<jt7> fZero(jt7(0.0));
	Follower<7> follower(&fem, "127.0.0.1", port + 1, port);
	systems::connect(fJp.output, follower.wamJPIn);
	systems::connect(fJv.output, follower.wamJVIn);
	systems::connect(fZero.output, follower.extTorqueIn);
	systems::connect(fZero.output, follower.wamGravIn);
	systems::connect(fZero.output, follower.wamDynIn);
	Probe<jt7> torque(&fem);
	systems::connect(follower.wamJPOutput, torque.input);

	check(follower.getWristFrictionModel() == 0.0, "off unless asked for");
	follower.setWristFrictionModel(0.5);
	lJp.step[6] = speed;  // the leader's J7 -> the follower's J6, reversed
	cycles(&lem, &fem, 150);
	check(torque.value[4] == 0.0 && torque.value[5] == 0.0 && torque.value[6] == 0.0, "before the link: nothing, although the leader's wrist turns");

	leader.tryLink();
	follower.tryLink();
	cycles(&lem, &fem, 400);
	check(leader.isLinked() && follower.isLinked(), "both linked");
	check(near(torque.value[5], -0.5 * full56, 2e-3) && near(torque.value[4], -0.5 * cross, 2e-3) && torque.value[6] == 0.0,
			"the leader's J7 turning: half the model on the follower's J6, along its (reversed) motion, and the differential's part on J5");

	lJp.step[6] = -speed;
	cycles(&lem, &fem, 300);
	check(near(torque.value[5], 0.5 * full56, 2e-3) && near(torque.value[4], 0.5 * cross, 2e-3), "the leader turns back: the torque turns with it");

	lJp.step[6] = 0.0;
	cycles(&lem, &fem, 100);
	const double held = torque.value[5];
	cycles(&lem, &fem, 100);
	check(torque.value[5] == held && near(held, 0.5 * full56, 2e-3), "the leader stops: the torque stays as it is (the elements stay stretched)");

	follower.setWristFrictionModel(0.0);
	cycles(&lem, &fem, 300);
	check(torque.value[4] == 0.0 && torque.value[5] == 0.0, "share 0, set live: nothing half a second later");
	follower.setWristFrictionModel(0.7);
	cycles(&lem, &fem, 30);
	const double rising = torque.value[5];
	cycles(&lem, &fem, 400);
	check(rising > 0.0 && rising < 0.7 * full56 - 0.02 && near(torque.value[5], 0.7 * full56, 2e-3),
			"share 0.7, set live: it comes in gradually, then 0.7 of the model");

	lJp.step[5] = speed;   // the leader's J6 -> the follower's J5
	lJp.step[7] = speed;   // the leader's J8 -> the follower's J7
	cycles(&lem, &fem, 400);
	check(near(torque.value[4], 0.7 * full56, 2e-3) && near(torque.value[5], 0.7 * cross, 2e-3),
			"the leader's J6 turning now: 0.7 of the model on the follower's J5, and the differential's part on J6");
	check(near(torque.value[6], 0.7 * full7, 2e-3), "the leader's J8 turning: 0.7 of the model on the follower's J7, along its motion");
	check(std::fabs(torque.value[4]) <= 0.7 * full56 + 1e-9 && std::fabs(torque.value[5]) <= 0.7 * full56 + 1e-9,
			"... and nothing beyond the share of the sliding levels");

	follower.unlink();
	cycles(&lem, &fem, 20);
	check(!follower.isLinked() && torque.value[4] == 0.0 && torque.value[5] == 0.0 && torque.value[6] == 0.0, "unlinked: nothing");
	lJp.step.setZero();
	cycles(&lem, &fem, 50);
	follower.tryLink();
	cycles(&lem, &fem, 100);
	check(follower.isLinked() && near(torque.value[4], 0.0, 1e-6) && near(torque.value[5], 0.0, 1e-6) && near(torque.value[6], 0.0, 1e-6),
			"linked again with the leader still: from rest, nothing until the leader's wrist moves");
}

}  // namespace

int main() {
	testModel();
	testFollower(48000 + (getpid() % 400) * 4);
	printf("\n%d checks, %d failed\n", checks, failures);
	return failures == 0 ? 0 : 1;
}
