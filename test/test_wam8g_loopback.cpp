/* Software-in-the-loop check of the wam8g leader (lib/leader_wam8g.h) and the
 * P2 follower (lib/follower.h) talking over UDP on this computer. Fixed joint
 * states stand in for the two robots; each side runs on its own manual
 * execution manager. No robot or CAN bus.
 * Run: devel/lib/wam_teleop/wam8g_loopback_tests */

#include <sched.h>
#include <unistd.h>
#include <functional>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <libconfig.h++>

#include <barrett/math/kinematics.h>
#include <barrett/systems.h>
#include <barrett/systems/kinematics_base.h>
#include <barrett/systems/manual_execution_manager.h>
#include <barrett/units.h>

#include "dynamic_external_torque.h"
#include "estimator_systems.h"
#include "follower.h"
#include "ft_systems.h"
#include "follower_dynamics.h"  // the class RegressorDynamics replaces in follower.cpp
#include "leader_wam8g.h"
#include "teleop_recorder.h"
#include "wrist_hold.h"

using namespace barrett;

namespace {

int failures = 0;
int checks = 0;

void check(bool ok, const char* what) {
	++checks;
	if (!ok) {
		++failures;
		printf("FAIL: %s\n", what);
	}
}

bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }
/* A reference to the moving leader may be advanced with its sent velocity for
 * up to two cycles between packets (teleop_law::ReferenceTracker). */
bool nearRef(double a, double b) { return std::fabs(a - b) < 3e-3; }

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

/* A joint position whose J1 moves every execution cycle. */
template <typename T>
class Moving : public systems::System, public systems::SingleOutput<T> {
public:
	Moving(systems::ExecutionManager* em, const T& start, double step)
		: System("Moving"), systems::SingleOutput<T>(this), value(start), step(step) {
		em->startManaging(*this);
	}
	virtual ~Moving() { this->mandatoryCleanUp(); }
	T value;

protected:
	virtual void operate() {
		value[0] += step;
		this->outputValue->setData(&value);
	}
	double step;
};

/* The torque graph around an arm system in follower.cpp and leader_wam8g.cpp.
 * The Wam's low-level sink, managed first, pulls the Wam's torque sum each
 * cycle: the arm system's feedforward (JT_INPUT, pulled first), gravity, and
 * the position controller tracking the arm system's reference. customjtSum -
 * dynamics is the external torque estimate into the arm system. The
 * controller here is P only, kp 1: its torque is the reference it used minus
 * the measured position. */
template <size_t DOF>
struct WamStandIn {
	typedef typename units::JointPositions<DOF>::type jp_type;
	typedef typename units::JointTorques<DOF>::type jt_type;

	Probe<jt_type> sink;
	systems::Summer<jt_type, 3> jtSum;
	systems::PIDController<jp_type, jt_type> controller;
	systems::Summer<jt_type, 3> customjtSum;
	DynamicExternalTorque<DOF> extEstimate;
	systems::Constant<jt_type> grav, dyn;

	explicit WamStandIn(systems::ExecutionManager* em)
		: sink(em), jtSum(true), extEstimate(em), grav(jt_type(1.0)), dyn(jt_type(2.0)) {
		em->startManaging(customjtSum);
		controller.setKp(typename math::Vector<DOF>::type(1.0));
	}

	template <typename Arm>
	void attach(Arm* arm, systems::System::Output<jp_type>& jp) {
		systems::connect(arm->wamJPOutput, jtSum.getInput(0));
		systems::connect(grav.output, jtSum.getInput(1));
		systems::connect(controller.controlOutput, jtSum.getInput(2));
		systems::connect(jtSum.output, sink.input);
		systems::connect(arm->theirJPOutput, controller.referenceInput);
		systems::connect(jp, controller.feedbackInput);
		systems::connect(arm->wamJPOutput, customjtSum.getInput(0));
		systems::connect(grav.output, customjtSum.getInput(1));
		systems::connect(controller.controlOutput, customjtSum.getInput(2));
		systems::connect(customjtSum.output, extEstimate.wamTorqueSumIn);
		systems::connect(dyn.output, extEstimate.wamDynamicsIn);
		systems::connect(extEstimate.wamExternalTorqueOut, arm->extTorqueIn);
		systems::connect(jp, arm->wamJPIn);
		systems::connect(grav.output, arm->wamGravIn);
		systems::connect(dyn.output, arm->wamDynIn);
	}
};

typedef units::JointPositions<8>::type jp8;
typedef units::JointVelocities<8>::type jv8;
typedef units::JointTorques<8>::type jt8;
typedef units::JointPositions<7>::type jp7;
typedef units::JointVelocities<7>::type jv7;
typedef units::JointTorques<7>::type jt7;

void cycles(systems::ManualExecutionManager* a, systems::ManualExecutionManager* b, int n) {
	for (int i = 0; i < n; ++i) {
		a->runExecutionCycle();
		if (b != NULL) {
			b->runExecutionCycle();
		}
		usleep(2000);
	}
}

/* One leader-follower pair on its own ports; the follower runs u4. */
void runPair(teleop_law::Law leaderLaw, bool sendExtTorque, int port) {
	using wam8g_teleop::SYNC_POSE;
	printf("pair on ports %d/%d: leader %s, %s external torque\n", port, port + 1,
			teleop_law::name(leaderLaw), sendExtTorque ? "sends" : "does not send");
	systems::ManualExecutionManager lem(0.002), fem(0.002);

	// The wam8g near its sync pose.
	jp8 ljp;
	for (int i = 0; i < 8; ++i) ljp[i] = SYNC_POSE[i];
	ljp[0] += 0.1;
	ljp[3] -= 0.05;
	ljp[4] = 0.004;  // passive J5 as measured
	ljp[5] += 0.2;   // J6
	ljp[6] += 0.15;  // J7
	ljp[7] -= 0.3;   // J8
	jv8 ljv(0.0);
	ljv[0] = 0.1;
	ljv[5] = 0.5;
	ljv[6] = 0.7;
	ljv[7] = -0.4;
	jt8 lext, lgrav, ldyn;
	for (int i = 0; i < 8; ++i) {
		lext[i] = 1.0 + i;
		lgrav[i] = 10.0 + i;
		ldyn[i] = 12.0 + 2 * i;
	}
	systems::Constant<jp8> lJp(ljp);
	systems::Constant<jv8> lJv(ljv);
	systems::Constant<jt8> lExt(lext), lGrav(lgrav), lDyn(ldyn);
	LeaderWam8g leader(&lem, "127.0.0.1", port, port + 1, leaderLaw,
			wam8g_teleop::WristMap::coupled(), sendExtTorque);
	systems::connect(lJp.output, leader.wamJPIn);
	systems::connect(lJv.output, leader.wamJVIn);
	systems::connect(lExt.output, leader.extTorqueIn);
	systems::connect(lGrav.output, leader.wamGravIn);
	systems::connect(lDyn.output, leader.wamDynIn);
	Probe<jp8> leaderRef(&lem);
	Probe<jt8> leaderTorque(&lem);
	systems::connect(leader.theirJPOutput, leaderRef.input);
	systems::connect(leader.wamJPOutput, leaderTorque.input);

	// The P2 WAM near its sync pose.
	jp7 fjp;
	for (int i = 0; i < 7; ++i) fjp[i] = wam8g_teleop::FOLLOWER_SYNC_POSE[i];
	fjp[1] += 0.05;
	fjp[4] += 0.25;  // J5, from its sync angle
	fjp[5] -= 0.1;   // J6
	fjp[6] += 0.6;   // J7
	jv7 fjv(0.0);
	jt7 fext, fgrav, fdyn;
	for (int i = 0; i < 7; ++i) {
		fext[i] = 2.0 + i;
		fgrav[i] = 20.0 + i;
		fdyn[i] = 21.0 + 3 * i;
	}
	systems::Constant<jp7> fJp(fjp);
	systems::Constant<jv7> fJv(fjv);
	systems::Constant<jt7> fExt(fext), fGrav(fgrav), fDyn(fdyn);
	Follower<7> follower(&fem, "127.0.0.1", port + 1, port);
	follower.setLaw(4);
	systems::connect(fJp.output, follower.wamJPIn);
	systems::connect(fJv.output, follower.wamJVIn);
	systems::connect(fExt.output, follower.extTorqueIn);
	systems::connect(fGrav.output, follower.wamGravIn);
	systems::connect(fDyn.output, follower.wamDynIn);
	Probe<jp7> followerRef(&fem);
	Probe<jt7> followerTorque(&fem);
	systems::connect(follower.theirJPOutput, followerRef.input);
	systems::connect(follower.wamJPOutput, followerTorque.input);

	cycles(&lem, &fem, 100);
	check(leaderRef.defined && followerRef.defined, "both sides receive");

	// Unlinked: references flow, no feedforward.
	for (int i = 0; i < 8; ++i) check(leaderTorque.value[i] == 0.0, "unlinked leader: no feedforward");
	for (int i = 0; i < 7; ++i) check(followerTorque.value[i] == 0.0, "unlinked follower: no feedforward");

	// What the follower tracks: leader J1-J4, then the mapped wrist.
	for (int i = 0; i < 4; ++i) check(nearRef(followerRef.value[i], ljp[i]), "follower tracks leader J1-J4");
	using wam8g_teleop::FOLLOWER_SYNC_POSE;
	check(nearRef(followerRef.value[4], FOLLOWER_SYNC_POSE[4] + 0.2), "follower J5 = sync + wam8g J6 offset (+0.2)");
	check(nearRef(followerRef.value[5], FOLLOWER_SYNC_POSE[5] - 0.15), "follower J6 = sync - wam8g J7 offset (reversed)");
	check(nearRef(followerRef.value[6], FOLLOWER_SYNC_POSE[6] - 0.3), "follower J7 = sync + wam8g J8 offset (-0.3)");

	// What the leader tracks: follower J1-J4, its own J5, the wrist mapped back.
	for (int i = 0; i < 4; ++i) check(near(leaderRef.value[i], fjp[i]), "leader tracks follower J1-J4");
	check(near(leaderRef.value[4], ljp[4]), "leader J5 reference = measured J5");
	check(near(leaderRef.value[5], SYNC_POSE[5] + 0.25), "leader J6 = sync + follower J5");
	check(near(leaderRef.value[6], SYNC_POSE[6] + 0.1), "leader J7 = sync - follower J6 (reversed)");
	check(near(leaderRef.value[7], SYNC_POSE[7] + 0.6), "leader J8 = sync + follower J7");

	// The leader linked alone: the unlinked follower sends no external torque,
	// so the leader's law has no force channel yet.
	const double u6Own = leaderLaw == teleop_law::U6 ? -0.15 : 0.0;
	leader.tryLink();
	cycles(&lem, &fem, 50);
	for (int i = 0; i < 4; ++i) {
		check(near(leaderTorque.value[i], u6Own * lext[i] + ldyn[i] - lgrav[i]),
				"unlinked follower sends no external torque");
	}

	// Both linked: the force channels fade in over FORCE_FADE_TIME.
	follower.tryLink();
	cycles(&lem, &fem, 50);
	check(leader.isLinked() && follower.isLinked(), "both linked");
	const double leaderFade = (leaderTorque.value[0] - (u6Own * lext[0] + ldyn[0] - lgrav[0]))
			/ ((leaderLaw == teleop_law::U6 ? -0.65 : -0.5) * fext[0]);
	check(leaderFade > 0.0 && leaderFade < 0.1, "leader force channel fading in after 0.1 s");
	if (sendExtTorque) {
		const double followerFade = (followerTorque.value[0] - (fdyn[0] - fgrav[0])) / (-0.5 * lext[0]);
		check(followerFade > 0.0 && followerFade < 0.1, "follower force channel fading in after 0.1 s");
	}

	// Past the fade: the laws act on J1-J4, nothing on the wrists.
	cycles(&lem, &fem, 1050);
	check(leader.isLinked() && follower.isLinked(), "still linked");
	for (int i = 0; i < 8; ++i) {
		double want = 0.0;
		if (i < 4 && leaderLaw == teleop_law::U4) {
			want = -0.5 * fext[i] + ldyn[i] - lgrav[i];
		} else if (i < 4 && leaderLaw == teleop_law::U6) {
			want = -0.5 * fext[i] - 0.15 * (fext[i] + lext[i]) + ldyn[i] - lgrav[i];
		}
		check(near(leaderTorque.value[i], want), "leader law on J1-J4, zero on J5-J8");
	}
	for (int i = 0; i < 7; ++i) {
		const double refExt = sendExtTorque && i < 4 ? lext[i] : 0.0;
		const double want = i < 4 ? -0.5 * refExt + fdyn[i] - fgrav[i] : 0.0;
		check(near(followerTorque.value[i], want),
				sendExtTorque ? "follower u4 uses the leader's external torque"
						: "follower gets zero external torque from an unfitted leader");
	}

	// The mode on both mid-teleop ('c', 'p', `wam 4c|pp`): full -> 4C off
	// (u2) -> P-P (u1) -> full, each term fading over MODE_FADE_TIME.
	if (sendExtTorque) {
		const double lChannel = leaderLaw == teleop_law::U6 ? -0.65 : -0.5;  // on fext
		// the leader's and follower's J1 torque with the terms at these shares
		auto lWant = [&](int i, double force, double own, double dyn) {
			return force * lChannel * fext[i] + own * u6Own * lext[i] + dyn * (ldyn[i] - lgrav[i]);
		};
		auto fWant = [&](int i, double force, double dyn) {
			return force * -0.5 * lext[i] + dyn * (fdyn[i] - fgrav[i]);
		};
		auto near5 = [](double a, double b) { return std::fabs(a - b) <= 0.05 * std::fabs(b) + 1e-6; };

		leader.setMode(teleop_law::NO_4C);
		follower.setMode(teleop_law::NO_4C);
		cycles(&lem, &fem, 250);  // 0.5 s
		check(near5(leaderTorque.value[0], lWant(0, 0.5, 0.5, 1.0)) && near5(followerTorque.value[0], fWant(0, 0.5, 1.0)),
				"4C off: the force channels halfway out after 0.5 s");
		cycles(&lem, &fem, 300);
		for (int i = 0; i < 4; ++i) {
			check(near(leaderTorque.value[i], ldyn[i] - lgrav[i]) && near(followerTorque.value[i], fdyn[i] - fgrav[i]),
					"4C off: u2 on both after 1 s");
		}
		check(leader.isLinked() && follower.isLinked(), "4C off: still linked");

		leader.setMode(teleop_law::PP);
		follower.setMode(teleop_law::PP);
		cycles(&lem, &fem, 250);
		check(near5(leaderTorque.value[0], lWant(0, 0.0, 0.0, 0.5)) && near5(followerTorque.value[0], fWant(0, 0.0, 0.5)),
				"P-P: the dynamics compensation halfway out after 0.5 s");
		cycles(&lem, &fem, 300);
		for (int i = 0; i < 8; ++i) {
			check(near(leaderTorque.value[i], 0.0), "P-P: u1 (no feedforward) on the leader after 1 s");
		}
		for (int i = 0; i < 7; ++i) {
			check(near(followerTorque.value[i], 0.0), "P-P: u1 (no feedforward) on the follower after 1 s");
		}
		check(leader.isLinked() && follower.isLinked(), "P-P: still linked");

		leader.setMode(teleop_law::FULL);
		follower.setMode(teleop_law::FULL);
		cycles(&lem, &fem, 250);
		check(near5(leaderTorque.value[0], lWant(0, 0.5, 0.5, 0.5)) && near5(followerTorque.value[0], fWant(0, 0.5, 0.5)),
				"full again: every term halfway in after 0.5 s");
		cycles(&lem, &fem, 300);
		for (int i = 0; i < 4; ++i) {
			check(near(leaderTorque.value[i], lWant(i, 1.0, 1.0, 1.0)) && near(followerTorque.value[i], fWant(i, 1.0, 1.0)),
					"full again: the laws as launched on both after 1 s");
		}
	}

	// The follower stops: the leader drops the link and its feedforward.
	cycles(&lem, NULL, 30);
	check(!leader.isLinked(), "leader unlinks after 20 ms without messages");
	for (int i = 0; i < 8; ++i) check(leaderTorque.value[i] == 0.0, "no feedforward after the link is lost");
}

/* Both arms moving, each inside the Wam's torque graph: every cycle, the
 * position controller must track the reference its arm system made from the
 * newest packet that cycle, not the previous cycle's. */
void testFreshReference(int port) {
	printf("reference timing on ports %d/%d\n", port, port + 1);
	systems::ManualExecutionManager lem(0.002), fem(0.002);
	const double step = 1e-4;  // rad per cycle on J1: 0.05 rad/s

	WamStandIn<8> lWam(&lem);
	jp8 ljp;
	for (int i = 0; i < 8; ++i) ljp[i] = wam8g_teleop::SYNC_POSE[i];
	Moving<jp8> lJp(&lem, ljp, step);
	systems::Constant<jv8> lJv(jv8(0.0));
	LeaderWam8g leader(&lem, "127.0.0.1", port, port + 1, teleop_law::U4,
			wam8g_teleop::WristMap::coupled(), true);
	systems::connect(lJv.output, leader.wamJVIn);
	lWam.attach(&leader, lJp.output);
	Probe<jp8> leaderRef(&lem), leaderJp(&lem);
	Probe<jt8> leaderControl(&lem);
	systems::connect(leader.theirJPOutput, leaderRef.input);
	systems::connect(lJp.output, leaderJp.input);
	systems::connect(lWam.controller.controlOutput, leaderControl.input);

	WamStandIn<7> fWam(&fem);
	jp7 fjp;
	for (int i = 0; i < 7; ++i) fjp[i] = wam8g_teleop::FOLLOWER_SYNC_POSE[i];
	Moving<jp7> fJp(&fem, fjp, -step);
	systems::Constant<jv7> fJv(jv7(0.0));
	Follower<7> follower(&fem, "127.0.0.1", port + 1, port);
	follower.setLaw(4);
	systems::connect(fJv.output, follower.wamJVIn);
	fWam.attach(&follower, fJp.output);
	Probe<jp7> followerRef(&fem), followerJp(&fem);
	Probe<jt7> followerControl(&fem);
	systems::connect(follower.theirJPOutput, followerRef.input);
	systems::connect(fJp.output, followerJp.input);
	systems::connect(fWam.controller.controlOutput, followerControl.input);

	cycles(&lem, &fem, 100);
	leader.tryLink();
	follower.tryLink();
	const int n = 300;
	int leaderLate = 0, followerLate = 0;
	for (int k = 0; k < n; ++k) {
		cycles(&lem, &fem, 1);
		// kp 1: the controller's J1 torque plus the measured J1 is the reference it used.
		if (std::fabs(leaderControl.value[0] + leaderJp.value[0] - leaderRef.value[0]) > 1e-9) ++leaderLate;
		if (std::fabs(followerControl.value[0] + followerJp.value[0] - followerRef.value[0]) > 1e-9) ++followerLate;
	}
	printf("  cycles the controller used the previous reference: leader %d, follower %d of %d\n", leaderLate,
			followerLate, n);
	check(leader.isLinked() && follower.isLinked(), "reference timing: both linked");
	check(leaderLate == 0, "leader: the position controller tracks this cycle's reference");
	check(followerLate == 0, "follower: the position controller tracks this cycle's reference");
}

/* One arm stops (SafetyWatch -> halt()): it unlinks and sends nothing more,
 * so the other arm's link times out and it holds the stopped arm's last
 * position; the stopped arm tracks its own position and cannot link again. */
void testHalt(bool haltLeader, int port) {
	printf("halt the %s on ports %d/%d\n", haltLeader ? "leader" : "follower", port, port + 1);
	systems::ManualExecutionManager lem(0.002), fem(0.002);
	jp8 ljp;
	for (int i = 0; i < 8; ++i) ljp[i] = wam8g_teleop::SYNC_POSE[i] + 0.01 * i;
	systems::Constant<jp8> lJp(ljp);
	systems::Constant<jv8> lJv(jv8(0.0));
	systems::Constant<jt8> lZero(jt8(0.0));
	LeaderWam8g leader(&lem, "127.0.0.1", port, port + 1, teleop_law::U4, wam8g_teleop::WristMap::coupled(), true);
	systems::connect(lJp.output, leader.wamJPIn);
	systems::connect(lJv.output, leader.wamJVIn);
	systems::connect(lZero.output, leader.extTorqueIn);
	systems::connect(lZero.output, leader.wamGravIn);
	systems::connect(lZero.output, leader.wamDynIn);
	Probe<jp8> leaderRef(&lem);
	systems::connect(leader.theirJPOutput, leaderRef.input);

	jp7 fjp;
	for (int i = 0; i < 7; ++i) fjp[i] = wam8g_teleop::FOLLOWER_SYNC_POSE[i] - 0.02 * i;
	systems::Constant<jp7> fJp(fjp);
	systems::Constant<jv7> fJv(jv7(0.0));
	systems::Constant<jt7> fZero(jt7(0.0));
	Follower<7> follower(&fem, "127.0.0.1", port + 1, port);
	systems::connect(fJp.output, follower.wamJPIn);
	systems::connect(fJv.output, follower.wamJVIn);
	systems::connect(fZero.output, follower.extTorqueIn);
	systems::connect(fZero.output, follower.wamGravIn);
	systems::connect(fZero.output, follower.wamDynIn);
	Probe<jp7> followerRef(&fem);
	systems::connect(follower.theirJPOutput, followerRef.input);

	cycles(&lem, &fem, 100);
	leader.tryLink();
	follower.tryLink();
	cycles(&lem, &fem, 50);
	check(leader.isLinked() && follower.isLinked(), "halt: both linked first");

	if (haltLeader) {
		leader.halt();
	} else {
		follower.halt();
	}
	cycles(&lem, &fem, 30);
	check(!leader.isLinked() && !follower.isLinked(), "halt: both unlinked 60 ms later");
	if (haltLeader) {
		for (int i = 0; i < 8; ++i) check(near(leaderRef.value[i], ljp[i]), "halted leader: tracks its own position");
		for (int i = 0; i < 4; ++i) check(near(followerRef.value[i], ljp[i]), "follower: holds the leader's last position");
		leader.tryLink();
	} else {
		for (int i = 0; i < 7; ++i) check(near(followerRef.value[i], fjp[i]), "halted follower: tracks its own position");
		for (int i = 0; i < 4; ++i) check(near(leaderRef.value[i], fjp[i]), "leader: holds the follower's last position");
		follower.tryLink();
	}
	cycles(&lem, &fem, 5);
	check(!(haltLeader ? leader.isLinked() : follower.isLinked()), "halt: the stopped arm does not link again");
}

/* The leader's J6 friction feedforward: on J6 only, linked or not, off once
 * the teleop has stopped. */
void testJ6Friction(int port) {
	printf("J6 friction feedforward on port %d\n", port);
	systems::ManualExecutionManager lem(0.002);
	jp8 ljp;
	for (int i = 0; i < 8; ++i) ljp[i] = wam8g_teleop::SYNC_POSE[i];
	jv8 ljv(0.0);
	ljv[5] = 0.2;  // J6 turning
	ljv[6] = -0.3;
	systems::Constant<jp8> lJp(ljp);
	systems::Constant<jv8> lJv(ljv);
	systems::Constant<jt8> lZero(jt8(0.0));
	LeaderWam8g leader(&lem, "127.0.0.1", port, port + 1, teleop_law::U4, wam8g_teleop::WristMap::held(), true);
	systems::connect(lJp.output, leader.wamJPIn);
	systems::connect(lJv.output, leader.wamJVIn);
	systems::connect(lZero.output, leader.extTorqueIn);
	systems::connect(lZero.output, leader.wamGravIn);
	systems::connect(lZero.output, leader.wamDynIn);
	Probe<jt8> torque(&lem);
	systems::connect(leader.wamJPOutput, torque.input);

	cycles(&lem, NULL, 5);
	check(torque.value[5] == 0.0, "J6 friction: off by default");
	leader.setJ6Friction(0.25);
	cycles(&lem, NULL, 5);
	const double want = teleop_law::frictionFeedforward(0.25, 0.2);
	check(near(torque.value[5], want), "J6 friction: unlinked, with J6's direction");
	for (int i = 0; i < 8; ++i) {
		if (i != 5) check(torque.value[i] == 0.0, "J6 friction: nothing on the other joints");
	}
	leader.tryLink();
	cycles(&lem, NULL, 5);
	check(near(torque.value[5], want), "J6 friction: linked");
	leader.halt();
	cycles(&lem, NULL, 5);
	check(torque.value[5] == 0.0, "J6 friction: off once the teleop stopped");
}

/* dynamics_excitation's wrist hold: PD on J6-J8 only, clamped. */
void testWristHold() {
	systems::ManualExecutionManager em(0.002);
	jp8 hold(0.0), jp(0.0);
	jv8 jv(0.0);
	for (int i = 0; i < 8; ++i) {
		hold[i] = 0.1 * i;
		jp[i] = 0.1 * i;
	}
	jp[5] += 0.1;   // J6 0.1 rad past its hold angle
	jp[6] -= 1.0;   // J7 far off: clamped
	jv[7] = 2.0;    // J8 moving
	jp[1] += 0.5;   // an arm joint off: not held
	math::Vector<8>::type kp(0.0), kd(0.0);
	jt8 limit(0.0);
	for (int i = 0; i < 8; ++i) {
		kp[i] = 20.0 - i;
		kd[i] = 0.1;
		limit[i] = 5.0;
	}
	systems::Constant<jp8> cJp(jp);
	systems::Constant<jv8> cJv(jv);
	WristHold<8> wristHold(5, hold, kp, kd, limit);
	Probe<jt8> probe(&em);
	systems::connect(cJp.output, wristHold.jpInput);
	systems::connect(cJv.output, wristHold.jvInput);
	systems::connect(wristHold.output, probe.input);
	em.runExecutionCycle();
	for (int i = 0; i < 5; ++i) check(probe.value[i] == 0.0, "wrist hold: nothing on J1-J5");
	check(near(probe.value[5], -(20.0 - 5) * 0.1), "wrist hold: J6 pulled back");
	check(near(probe.value[6], 5.0), "wrist hold: J7 clamped to its limit");
	check(near(probe.value[7], -0.1 * 2.0), "wrist hold: J8 damped");
}


/* The two arm systems on fixed joint states, for the checks below. */
struct QuietPair {
	systems::ManualExecutionManager lem, fem;
	jp8 ljp;
	jp7 fjp;
	systems::Constant<jp8> lJp;
	systems::Constant<jv8> lJv;
	systems::Constant<jt8> lGrav, lZero;
	systems::Constant<jp7> fJp;
	systems::Constant<jv7> fJv;
	systems::Constant<jt7> fGrav, fZero;
	LeaderWam8g leader;
	Follower<7> follower;
	Probe<jp8> leaderRef;
	Probe<jp7> followerRef;

	static jp8 leaderPose() {
		jp8 q;
		for (int i = 0; i < 8; ++i) q[i] = wam8g_teleop::SYNC_POSE[i] + 0.01 * i;
		return q;
	}
	static jp7 followerPose() {
		jp7 q;
		for (int i = 0; i < 7; ++i) q[i] = wam8g_teleop::FOLLOWER_SYNC_POSE[i] - 0.02 * i;
		return q;
	}
	static jv8 leaderVelocity(double j1) {
		jv8 v(0.0);
		v[0] = j1;
		return v;
	}

	QuietPair(int port, double leaderJ1Velocity)
		: lem(0.002), fem(0.002), ljp(leaderPose()), fjp(followerPose()), lJp(ljp),
		  lJv(leaderVelocity(leaderJ1Velocity)), lGrav(jt8(3.0)), lZero(jt8(0.0)), fJp(fjp), fJv(jv7(0.0)),
		  fGrav(jt7(4.0)), fZero(jt7(0.0)),
		  leader(&lem, "127.0.0.1", port, port + 1, teleop_law::U4, wam8g_teleop::WristMap::coupled(), true),
		  follower(&fem, "127.0.0.1", port + 1, port), leaderRef(&lem), followerRef(&fem) {
		systems::connect(lJp.output, leader.wamJPIn);
		systems::connect(lJv.output, leader.wamJVIn);
		systems::connect(lZero.output, leader.extTorqueIn);
		systems::connect(lGrav.output, leader.wamGravIn);
		systems::connect(lZero.output, leader.wamDynIn);
		systems::connect(leader.theirJPOutput, leaderRef.input);
		systems::connect(fJp.output, follower.wamJPIn);
		systems::connect(fJv.output, follower.wamJVIn);
		systems::connect(fZero.output, follower.extTorqueIn);
		systems::connect(fGrav.output, follower.wamGravIn);
		systems::connect(fZero.output, follower.wamDynIn);
		systems::connect(follower.theirJPOutput, followerRef.input);
	}
};

/* A mode change on one arm reaches the other in its packets (no ROS). */
void testModeOverLink(int port) {
	printf("mode over the link on ports %d/%d\n", port, port + 1);
	QuietPair p(port, 0.0);
	cycles(&p.lem, &p.fem, 50);
	p.leader.tryLink();
	p.follower.tryLink();
	cycles(&p.lem, &p.fem, 20);
	check(p.leader.getMode() == teleop_law::FULL && p.follower.getMode() == teleop_law::FULL &&
			p.follower.getModeAdoptions() == 0, "mode over the link: both start in full");
	p.leader.setMode(teleop_law::PP);
	cycles(&p.lem, &p.fem, 5);
	check(p.follower.getMode() == teleop_law::PP && p.follower.getModeAdoptions() == 1,
			"mode over the link: the follower takes the leader's P-P");
	check(p.leader.getMode() == teleop_law::PP && p.leader.getModeAdoptions() == 0,
			"mode over the link: the leader keeps it (no echo)");
	p.follower.setMode(teleop_law::FULL);
	cycles(&p.lem, &p.fem, 5);
	check(p.leader.getMode() == teleop_law::FULL && p.leader.getModeAdoptions() == 1,
			"mode over the link: the leader takes the follower's full");
	check(p.leader.isLinked() && p.follower.isLinked(), "mode over the link: still linked");
}

/* --reference age: the leader's position advanced by the packet's age. */
void testAgeReference(int port) {
	printf("aged reference on ports %d/%d\n", port, port + 1);
	const double speed = 0.5;  // rad/s on the leader's J1
	QuietPair p(port, speed);
	p.follower.setAgeReference(true);
	double lead = 0.0;
	for (int k = 0; k < 100; ++k) {  // the follower's cycle starts 1.5 ms after the leader's
		p.lem.runExecutionCycle();
		usleep(1500);
		p.fem.runExecutionCycle();
		usleep(500);
		lead = p.followerRef.value[0] - p.ljp[0];
	}
	printf("  follower reference leads the leader's sample by %.2f ms of its velocity\n", 1e3 * lead / speed);
	check(lead > speed * 0.0012 && lead < speed * 0.0040, "aged reference: advanced by the packet's age (about 1.5 ms)");
	for (int i = 1; i < 4; ++i) check(near(p.followerRef.value[i], p.ljp[i]), "aged reference: a joint at rest is not moved");

	p.follower.setAgeReference(false);
	for (int k = 0; k < 5; ++k) {
		p.lem.runExecutionCycle();
		usleep(1500);
		p.fem.runExecutionCycle();
		usleep(500);
	}
	check(near(p.followerRef.value[0], p.ljp[0]), "hold reference: a new packet is used as sent");

	// The leader stops sending: the age grows, the advance is limited.
	p.follower.setAgeReference(true);
	p.lem.runExecutionCycle();
	for (int k = 0; k < 5; ++k) {
		usleep(2000);
		p.fem.runExecutionCycle();
	}
	check(near(p.followerRef.value[0], p.ljp[0] + speed * teleop_law::REFERENCE_AGE_LIMIT),
			"aged reference: limited when packets stop");
}

/* --record: one row per cycle from each arm system. */
void testRecording(int port) {
	printf("recording on ports %d/%d\n", port, port + 1);
	const char* lPath = "/tmp/wam8g_loopback_leader.tlog";
	const char* fPath = "/tmp/wam8g_loopback_follower.tlog";
	const int n = 150;
	{
		QuietPair p(port, 0.0);
		TeleopRecorder lRec(lPath, LeaderWam8g::recordColumns(), "loopback test");
		TeleopRecorder fRec(fPath, Follower<7>::recordColumns(), "loopback test");
		p.leader.setRecorder(&lRec);
		p.follower.setRecorder(&fRec);
		cycles(&p.lem, &p.fem, 100);
		p.leader.tryLink();
		p.follower.tryLink();
		cycles(&p.lem, &p.fem, n - 100);
		p.leader.setRecorder(NULL);
		p.follower.setRecorder(NULL);
		lRec.close();
		fRec.close();
		check(lRec.written() == (unsigned long) n && fRec.written() == (unsigned long) n, "recording: one row per cycle");
		check(lRec.dropped() == 0 && fRec.dropped() == 0 && !lRec.writeFailed(), "recording: nothing dropped");
	}
	std::ifstream in(lPath, std::ios::binary);
	std::string first, names, note;
	std::getline(in, first);
	std::getline(in, names);
	std::getline(in, note);
	std::vector<std::string> columns;
	std::stringstream ss(names);
	for (std::string c; std::getline(ss, c, ',');) columns.push_back(c);
	check(columns.size() == LeaderWam8g::recordColumns().size(), "recording: the header lists the columns");
	auto col = [&](const char* name) {
		for (size_t i = 0; i < columns.size(); ++i) {
			if (columns[i] == name) return (int) i;
		}
		return -1;
	};
	const int cCycle = col("cycle"), cQ1 = col("q_1"), cGrav8 = col("tau_grav_8"), cPid1 = col("tau_pid_1"),
			cRef1 = col("ref_1"), cAge = col("rx_age"), cAlive = col("link_alive"), cState = col("state"),
			cDt = col("dt"), cSeq = col("rx_seq");
	check(cCycle >= 0 && cQ1 >= 0 && cGrav8 >= 0 && cPid1 >= 0 && cRef1 >= 0 && cAge >= 0 && cAlive >= 0 && cState >= 0 &&
			cDt >= 0 && cSeq >= 0, "recording: the expected columns exist");
	std::vector<double> row(columns.size());
	int rows = 0;
	bool counting = true, values = true, ages = true, sequence = true;
	double lastCycle = 0.0, lastSeq = 0.0, lastState = -1.0;
	const jp8 ljp = QuietPair::leaderPose();
	const jp7 fjp = QuietPair::followerPose();
	while (in.read(reinterpret_cast<char*>(&row[0]), sizeof(double) * row.size())) {
		if (rows > 0) {
			counting = counting && row[cCycle] == lastCycle + 1.0 && row[cDt] > 0.0015 && row[cDt] < 0.05;
		}
		values = values && row[cQ1] == ljp[0] && row[cGrav8] == 3.0 && row[cPid1] != row[cPid1];  // pid not connected: NaN
		if (row[cAlive] == 1.0) {
			ages = ages && row[cAge] > -0.001 && row[cAge] < 0.02 && std::fabs(row[cRef1] - fjp[0]) < 1e-9;
			sequence = sequence && row[cSeq] >= lastSeq;
			lastSeq = row[cSeq];
		}
		lastCycle = row[cCycle];
		lastState = row[cState];
		++rows;
	}
	check(rows == n && counting, "recording: consecutive cycles with their period");
	check(values, "recording: the joints, gravity and (unconnected) controller torque of the cycle");
	check(ages && sequence && lastSeq > 100.0, "recording: the link's age, sequence and the reference used");
	check(lastState == 1.0, "recording: the last rows are linked");
	if (std::getenv("KEEP_TEST_RECORDINGS") == NULL) {  // set it to try scripts/teleop_log.py on them
		std::remove(lPath);
		std::remove(fPath);
	}
}

/* RegressorDynamics against the class it replaces, and the matched estimate
 * at rest against the legacy one (they must agree when nothing moves). */
void testEstimatorSystems() {
	printf("estimator systems\n");
	typedef units::JointAccelerations<7>::type ja7;
	systems::ManualExecutionManager em(0.002);
	jp7 q;
	jv7 dq;
	ja7 a;
	jt7 torque;
	for (int i = 0; i < 7; ++i) {
		q[i] = 0.3 * i - 0.8;
		dq[i] = 0.25 - 0.1 * i;
		a[i] = 1.5 - 0.6 * i;
		torque[i] = 5.0 + i;
	}
	systems::Constant<jp7> cQ(q);
	systems::Constant<jv7> cDq(dq), cRest(jv7(0.0));
	systems::Constant<ja7> cA(a);
	systems::Constant<jt7> cTorque(torque);

	FollowerDynamics<7> old(&em);
	systems::connect(cQ.output, old.jpInputDynamics);
	systems::connect(cDq.output, old.jvInputDynamics);
	systems::connect(cA.output, old.jaInputDynamics);
	RegressorDynamics<7> now(initialize_follower_beta(), 0.25);
	systems::connect(cQ.output, now.jpInput);
	systems::connect(cDq.output, now.jvInput);
	systems::connect(cA.output, now.jaInput);
	systems::connect(cA.output, now.jaEstimatorInput);
	Probe<jt7> pOld(&em), pNow(&em), pStatic(&em), pInertia(&em);
	systems::connect(old.dynamicsFeedFWD, pOld.input);
	systems::connect(now.dynamicsFeedFWD, pNow.input);
	systems::connect(now.staticOutput, pStatic.input);
	systems::connect(now.estimatorInertiaOutput, pInertia.input);

	// The arm at rest in the estimator's view (zero velocity into its
	// acceleration): matched = commanded torque - static model, as legacy.
	RegressorDynamics<7> resting(initialize_follower_beta(), 0.25);
	MatchedAcceleration<7> acceleration(25.0, 50.0, 0.002);
	MatchedExternalTorque<7> matched(25.0, 50.0, 0.002);
	DynamicExternalTorque<7> legacy(&em);
	systems::connect(cQ.output, resting.jpInput);
	systems::connect(cRest.output, resting.jvInput);
	systems::connect(cRest.output, acceleration.jvInput);
	systems::connect(acceleration.output, resting.jaEstimatorInput);
	systems::connect(cTorque.output, matched.wamTorqueSumIn);
	systems::connect(resting.staticOutput, matched.staticIn);
	systems::connect(resting.estimatorInertiaOutput, matched.inertiaIn);
	systems::connect(cTorque.output, legacy.wamTorqueSumIn);
	systems::connect(resting.dynamicsFeedFWD, legacy.wamDynamicsIn);
	Probe<jt7> pMatched(&em), pLegacy(&em);
	systems::connect(matched.wamExternalTorqueOut, pMatched.input);
	systems::connect(legacy.wamExternalTorqueOut, pLegacy.input);

	for (int k = 0; k < 5; ++k) em.runExecutionCycle();
	for (int i = 0; i < 4; ++i) {
		check(std::fabs(pOld.value[i] - pNow.value[i]) < 1e-9, "RegressorDynamics: FollowerDynamics' feedforward");
		check(std::fabs(pStatic.value[i] + 0.25 * pInertia.value[i] - pNow.value[i]) < 1e-9,
				"RegressorDynamics: feedforward = static + a quarter of the inertial torque");
		check(std::fabs(pInertia.value[i]) > 1e-3, "RegressorDynamics: an inertial torque for the estimator");
		check(std::fabs(pMatched.value[i] - pLegacy.value[i]) < 1e-9, "matched estimate: equals the legacy one at rest");
	}
	for (int i = 4; i < 7; ++i) {
		check(pNow.value[i] == 0.0 && pMatched.value[i] == 0.0, "estimator systems: nothing on the wrist");
	}
}

/* The control thread the library starts, and what the arm system makes of it
 * (lib/rt_thread.h): real-time on both libraries. */
void testRealtimeThread(int port) {
	printf("control thread on port %d\n", port);
	try {
		systems::RealTimeExecutionManager em(0.002, 50);
		Follower<7> follower(&em, "127.0.0.1", port + 1, port);
		follower.setRealtime(50, -1);
		em.start();
		usleep(100000);
		const rt_thread::Report& r = follower.getRealtimeReport();
		check(r.done != 0, "control thread: the arm system configured it in its first cycle");
		printf("  this library starts its control thread as %s; ", rt_thread::policyName(r.policyBefore));
		rt_thread::print("the arm system's", r);
		if (r.schedError == 0) {
			check(r.policyAfter == SCHED_FIFO || r.policyAfter == SCHED_RR, "control thread: real-time once the arm system runs");
		} else {
			printf("  (no real-time permission here: run in the wam_ros container)\n");
		}
		em.stop();
	} catch (const std::exception& e) {
		printf("  could not start a real-time execution manager here (%s)\n", e.what());
	}
}

}  // namespace

/* The follower's kinematics (config/follower-zeus-hand/wam7w.conf). */
const char* const FOLLOWER_KINEMATICS =
	"kinematics: {\n"
	"  world_to_base = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1));\n"
	"  moving: (\n"
	"    { alpha_pi = -0.5; a =      0; d =      0; },\n"
	"    { alpha_pi =  0.5; a =      0; d =      0; },\n"
	"    { alpha_pi = -0.5; a =  0.045; d = 0.5500; },\n"
	"    { alpha_pi =  0.5; a = -0.045; d =      0; },\n"
	"    { alpha_pi = -0.5; a =      0; d = 0.3000; },\n"
	"    { alpha_pi =  0.5; a =      0; d =      0; },\n"
	"    { alpha_pi =    0; a =      0; d = 0.0609; }\n"
	"  );\n"
	"  toolplate = { alpha_pi = 0; theta_pi = 0; a = 0; d = 0; };\n"
	"};\n";

/* A force/torque sensor that reads what the test says. */
struct FakeFt : public FtSource {
	double force[3], torque[3];
	bool answering;
	long polls;
	FakeFt() : answering(true), polls(0) {
		for (int i = 0; i < 3; ++i) force[i] = torque[i] = 0.0;
	}
	virtual bool poll(double* f, double* n) {
		++polls;
		if (!answering) {
			return false;
		}
		for (int i = 0; i < 3; ++i) {
			f[i] = force[i];
			n[i] = torque[i];
		}
		return true;
	}
};

/* The tool's position and rotation (tool axes as columns, in the world) at q. */
struct ToolPose {
	double p[3], r[9];
};
ToolPose toolPose(math::Kinematics<7>& kin, const jp7& q) {
	kin.eval(q, jv7(0.0));
	ToolPose t;
	for (int i = 0; i < 3; ++i) {
		t.p[i] = gsl_vector_get(kin.impl->tool->origin_pos, i);
		for (int j = 0; j < 3; ++j) t.r[3 * i + j] = gsl_matrix_get(kin.impl->tool->rot_to_world, i, j);
	}
	return t;
}

/* The joint torques a wrench at the tool (tool axes, about its origin) causes,
 * from virtual work with numerical derivatives of the tool's pose: no
 * Jacobian of the library's. */
jt7 wrenchTorques(math::Kinematics<7>& kin, const jp7& q, const double* toolForce, const double* toolTorque) {
	const ToolPose at = toolPose(kin, q);
	double fw[3], nw[3];
	ft_core::rotate(at.r, toolForce, fw);
	ft_core::rotate(at.r, toolTorque, nw);
	jt7 tau;
	const double h = 1e-6;
	for (int j = 0; j < 7; ++j) {
		jp7 a(q), b(q);
		a[j] += h;
		b[j] -= h;
		const ToolPose plus = toolPose(kin, a), minus = toolPose(kin, b);
		double dp[3], dr[9], w[9];
		for (int i = 0; i < 3; ++i) dp[i] = (plus.p[i] - minus.p[i]) / (2 * h);
		for (int i = 0; i < 9; ++i) dr[i] = (plus.r[i] - minus.r[i]) / (2 * h);
		for (int i = 0; i < 3; ++i) {  // (dR/dq) R^T = [omega]x
			for (int k = 0; k < 3; ++k) {
				w[3 * i + k] = dr[3 * i] * at.r[3 * k] + dr[3 * i + 1] * at.r[3 * k + 1] + dr[3 * i + 2] * at.r[3 * k + 2];
			}
		}
		const double omega[3] = {w[7], w[2], w[3]};
		tau[j] = fw[0] * dp[0] + fw[1] * dp[1] + fw[2] * dp[2] + nw[0] * omega[0] + nw[1] * omega[1] + nw[2] * omega[2];
	}
	return tau;
}

/* The library's frames as lib/ft_systems.h takes them, and FtTorques' joint
 * torques against virtual work. */
void testFtTorques() {
	printf("force/torque sensor: frames and joint torques\n");
	libconfig::Config config;
	config.readString(FOLLOWER_KINEMATICS);
	math::Kinematics<7> kin(config.lookup("kinematics"));

	// rot_to_world's columns are the tool's axes in the world: its third one
	// is the direction from J7's frame... the last link's offset (d = 0.0609
	// along the tool's z) from the wrist centre to the tool plate.
	jp7 q;
	q << 0.3, -0.7, 0.4, 1.9, -0.6, 0.5, 0.8;
	const ToolPose at = toolPose(kin, q);
	double wrist[3];
	for (int i = 0; i < 3; ++i) wrist[i] = gsl_vector_get(kin.impl->link[5]->origin_pos, i);
	bool column = true, row = true;
	for (int i = 0; i < 3; ++i) {
		const double along = (at.p[i] - wrist[i]) / 0.0609;
		column = column && std::fabs(at.r[3 * i + 2] - along) < 1e-9;
		row = row && std::fabs(at.r[6 + i] - along) < 1e-9;
	}
	check(column && !row, "ft: rot_to_world turns tool-frame vectors into the world's (its columns are the tool's axes)");
	q.setZero();
	const ToolPose up = toolPose(kin, q);
	double g[3];
	ft_core::gravityInTool(up.r, g);
	check(near(up.p[2], 0.55 + 0.30 + 0.0609) && near(g[2], -1.0), "ft: the arm straight up has gravity along the tool's -z");

	// FtTorques on that kinematics, a sensor with its axes as the tool's.
	systems::ManualExecutionManager em(0.002);
	q << 0.3, -0.7, 0.4, 1.9, -0.6, 0.5, 0.8;
	systems::Constant<jp7> jp(q);
	systems::Constant<jv7> jv(jv7(0.0));
	systems::KinematicsBase<7> kinBase(config.lookup("kinematics"));
	systems::connect(jp.output, kinBase.jpInput);
	systems::connect(jv.output, kinBase.jvInput);
	FakeFt sensor;
	ft_core::Limits limits;
	FtTorques<7> ft(&sensor, ft_core::Tool(), limits, 0.002);
	systems::connect(kinBase.kinOutput, ft.kinInput);
	Probe<jt7> tau(&em);
	systems::connect(ft.output, tau.input);

	const double bias[3] = {2.0, -3.0, 5.0};
	for (int i = 0; i < 3; ++i) sensor.force[i] = bias[i];
	cycles(&em, NULL, 20);
	for (int i = 0; i < 7; ++i) check(tau.value[i] == 0.0, "ft: no joint torques before the zero");
	ft.startZero(0.1);
	cycles(&em, NULL, 60);
	check(ft.zerosDone() == 1, "ft: the zero is taken in the loop");
	const double pushF[3] = {4.0, -7.5, 11.0}, pushN[3] = {0.3, 0.45, -0.2};
	for (int i = 0; i < 3; ++i) {
		sensor.force[i] = bias[i] + pushF[i];
		sensor.torque[i] = pushN[i];
	}
	cycles(&em, NULL, 500);
	const jt7 want = wrenchTorques(kin, q, pushF, pushN);
	double largest = 0.0;
	for (int i = 0; i < 7; ++i) {
		check(std::fabs(tau.value[i] - want[i]) < 1e-5, "ft: joint torques = J^T wrench (virtual work, every joint)");
		check(std::fabs(ft.report().jointTorque[i] - want[i]) < 1e-5, "ft: ... and in the report");
		largest = std::max(largest, std::fabs(want[i]));
	}
	check(largest > 3.0 && std::fabs(want[6]) > 0.05, "ft: (the wrench used turns every part of the arm)");
	check(ft.report().use == 1.0 && ft.report().fresh == 1.0 && sensor.polls == 580, "ft: one poll per cycle");
	sensor.answering = false;
	cycles(&em, NULL, 80);
	for (int i = 0; i < 7; ++i) check(tau.value[i] == 0.0, "ft: no joint torques once the sensor stops answering");
	check(std::fabs(ft.report().jointTorque[1] - want[1]) < 1e-5 && ft.report().use == 0.0, "ft: (its last wrench held, out of use)");
}

/* A leader-follower pair with the follower's sensor: its torques reach the
 * leader's J1-J4 (ft arm) and wrist (ft wrist, wrist force gain), the tether,
 * and the way back to the plain coupling when the sensor stops or 4C is off. */
void testFtPair(int port) {
	printf("force/torque sensor: pair on ports %d/%d\n", port, port + 1);
	using wam8g_teleop::SYNC_POSE;
	libconfig::Config config;
	config.readString(FOLLOWER_KINEMATICS);
	math::Kinematics<7> kin(config.lookup("kinematics"));

	QuietPair p(port, 0.0);
	// The follower's model estimate, to tell it from the sensor's.
	jt7 fext;
	for (int i = 0; i < 7; ++i) fext[i] = 2.0 + i;
	systems::Constant<jt7> fExt(fext);
	systems::forceConnect(fExt.output, p.follower.extTorqueIn);
	Probe<jt8> leaderTorque(&p.lem);
	systems::connect(p.leader.wamJPOutput, leaderTorque.input);
	Probe<jt7> followerTorque(&p.fem);
	systems::connect(p.follower.wamJPOutput, followerTorque.input);

	systems::KinematicsBase<7> kinBase(config.lookup("kinematics"));
	systems::connect(p.fJp.output, kinBase.jpInput);
	systems::connect(p.fJv.output, kinBase.jvInput);
	FakeFt sensor;
	ft_core::Limits limits;
	FtTorques<7> ft(&sensor, ft_core::Tool(), limits, 0.002);
	systems::connect(kinBase.kinOutput, ft.kinInput);
	systems::connect(ft.output, p.follower.ftTorqueIn);
	p.follower.setFt(&ft.report(), true, true);

	const char* lPath = "/tmp/wam8g_loopback_ft_leader.tlog";
	const char* fPath = "/tmp/wam8g_loopback_ft_follower.tlog";
	TeleopRecorder lRec(lPath, LeaderWam8g::recordColumns(), "loopback test: force/torque sensor");
	TeleopRecorder fRec(fPath, Follower<7>::recordColumns(), "loopback test: force/torque sensor");
	p.leader.setRecorder(&lRec);
	p.follower.setRecorder(&fRec);

	const double gains[3] = {1.0, 0.5, 0.25};
	const double deadband = 3.0 * M_PI / 180.0;
	p.leader.setWristForce(gains);
	p.leader.setWristForceFilter(15.0, 0.0);
	p.leader.setWristDeadband(deadband);

	// The wrist's position errors as the leader sees them: J6 and J8 outside
	// the 3 degree tether, J7 inside.
	const double ref[3] = {SYNC_POSE[5] + (p.fjp[4] - wam8g_teleop::FOLLOWER_SYNC_POSE[4]),
	                       SYNC_POSE[6] - (p.fjp[5] - wam8g_teleop::FOLLOWER_SYNC_POSE[5]),
	                       SYNC_POSE[7] + (p.fjp[6] - wam8g_teleop::FOLLOWER_SYNC_POSE[6])};
	const double error[3] = {ref[0] - p.ljp[5], ref[1] - p.ljp[6], ref[2] - p.ljp[7]};
	check(error[0] < -deadband && std::fabs(error[1]) < deadband && error[2] < -deadband, "ft pair: (errors on both sides of the tether)");

	const double pushF[3] = {1.0, 0.5, -0.8}, pushN[3] = {0.10, -0.20, 0.15};
	const jt7 tauEnv = wrenchTorques(kin, p.fjp, pushF, pushN);
	const double wristSign[3] = {1.0, -1.0, 1.0};
	// The leader's u4 on J1-J4 with this pair's model (dyn 0, grav 3): -0.5 ext_follower - 3.
	const double own = -3.0;

	// Linked, the sensor not zeroed yet: everything as without it.
	cycles(&p.lem, &p.fem, 50);
	p.leader.tryLink();
	p.follower.tryLink();
	cycles(&p.lem, &p.fem, 1100);
	check(p.leader.isLinked() && p.follower.isLinked(), "ft pair: linked");
	for (int i = 0; i < 4; ++i) check(near(leaderTorque.value[i], -0.5 * fext[i] + own), "ft pair: not zeroed: J1-J4 from the model's estimate");
	for (int k = 0; k < 3; ++k) {
		check(leaderTorque.value[5 + k] == 0.0, "ft pair: not zeroed: no wrist torque");
		check(near(p.leaderRef.value[5 + k], ref[k]), "ft pair: not zeroed: the plain wrist coupling");
	}
	check(p.leader.getWristUse() == 0.0, "ft pair: not zeroed: the leader sees no measured wrist torques");

	// Zeroed, in free space: J1-J4 get the sensor's nothing instead of the
	// model's estimate; the wrist is slack within the tether.
	ft.startZero(0.1);
	cycles(&p.lem, &p.fem, 500);
	check(ft.zerosDone() == 1 && ft.report().use == 1.0 && p.leader.getWristUse() == 1.0, "ft pair: zeroed and in use on both sides");
	for (int i = 0; i < 4; ++i) check(std::fabs(leaderTorque.value[i] - own) < 1e-9, "ft pair: free space: no force channel on J1-J4");
	for (int k = 0; k < 3; ++k) check(std::fabs(leaderTorque.value[5 + k]) < 1e-9, "ft pair: free space: nothing on the wrist");
	check(near(p.leaderRef.value[5], p.ljp[5] + error[0] + deadband), "ft pair: J6 beyond the tether: pulled by what is beyond");
	check(near(p.leaderRef.value[6], p.ljp[6]), "ft pair: J7 within the tether: no pull");
	check(near(p.leaderRef.value[7], p.ljp[7] + error[2] + deadband), "ft pair: J8 beyond the tether: pulled by what is beyond");
	for (int i = 0; i < 4; ++i) check(near(p.leaderRef.value[i], p.fjp[i]), "ft pair: J1-J4's coupling untouched");

	// A push on the gripper: J1-J4 get half its joint torques (u4), the wrist
	// its wrist torques times the gain, with the position map's signs.
	for (int i = 0; i < 3; ++i) {
		sensor.force[i] = pushF[i];
		sensor.torque[i] = pushN[i];
	}
	cycles(&p.lem, &p.fem, 500);
	for (int i = 0; i < 4; ++i) {
		check(std::fabs(leaderTorque.value[i] - (0.5 * tauEnv[i] + own)) < 1e-5, "ft pair: a push: J1-J4 pushed the way the follower is");
	}
	bool wristFelt = true;
	for (int k = 0; k < 3; ++k) {
		const double want = gains[k] * wristSign[k] * tauEnv[4 + k];
		check(std::fabs(leaderTorque.value[5 + k] - want) < 1e-5, "ft pair: a push: the wrist torque, gain and sign per joint");
		wristFelt = wristFelt && std::fabs(want) > 0.02 && std::fabs(want) < LeaderWam8g::wristForceLimit();
	}
	check(wristFelt, "ft pair: (the push turns every wrist joint, under the limit)");
	for (int i = 4; i < 7; ++i) check(followerTorque.value[i] == 0.0, "ft pair: the follower's own wrist gets nothing");

	// The follower's local force term: its own motors push back against the
	// sensed torque on J1-J4 by the share, taken from the sensor's slow path.
	{
		systems::connect(p.fJv.output, ft.jvInput);
		systems::connect(ft.slowOutput, p.follower.ftSlowIn);
		const jt7 before = followerTorque.value;
		cycles(&p.lem, &p.fem, 50);
		bool idle = true;
		for (int i = 0; i < 7; ++i) idle = idle && followerTorque.value[i] == before[i];
		check(idle && p.follower.getForceLocal() == 0.0, "ft pair: local force term: off unless asked for, and connecting it changes nothing");
		ft.setSlowCopy(true);
		p.follower.setForceLocal(0.2);
		cycles(&p.lem, &p.fem, 100);
		bool gradual = true;
		for (int i = 0; i < 4; ++i) gradual = gradual && std::fabs(followerTorque.value[i] - before[i]) < 0.35 * 0.2 * std::fabs(tauEnv[i]) + 1e-9;
		check(gradual, "ft pair: local force term: it comes in gradually (under 35 % of a share of 0.2 after 0.2 s)");
		cycles(&p.lem, &p.fem, 1400);
		bool pushed = true, wristLeft = true;
		for (int i = 0; i < 4; ++i) pushed = pushed && std::fabs(followerTorque.value[i] - (before[i] - 0.2 * tauEnv[i])) < 1e-4;
		for (int i = 4; i < 7; ++i) wristLeft = wristLeft && followerTorque.value[i] == before[i];
		check(pushed, "ft pair: local force term 0.2: J1-J4 push back against the sensed torque with a fifth of it");
		check(wristLeft, "ft pair: local force term: the wrist gets none of it");
		p.follower.setForceLocal(1.0);
		check(p.follower.getForceLocal() == Follower<7>::forceLocalMost(), "ft pair: local force term: a share beyond the most is held to it");
		p.follower.setForceLocal(0.0);
		cycles(&p.lem, &p.fem, 800);
		bool back = true;
		for (int i = 0; i < 4; ++i) back = back && std::fabs(followerTorque.value[i] - before[i]) < 1e-9;
		check(back, "ft pair: local force term off again: as before");
	}

	// A small wrist torque stays out (the gripper's inertia as the wrist turns).
	p.leader.setWristForceFilter(15.0, 0.5);
	cycles(&p.lem, &p.fem, 100);
	for (int k = 0; k < 3; ++k) check(leaderTorque.value[5 + k] == 0.0, "ft pair: wrist torques under the deadzone stay out");
	p.leader.setWristForceFilter(15.0, 0.0);
	cycles(&p.lem, &p.fem, 300);

	// 4C off: the wrist's force channel and tether go with J1-J4's.
	p.leader.setMode(teleop_law::NO_4C);
	cycles(&p.lem, &p.fem, 600);
	for (int k = 0; k < 3; ++k) {
		check(leaderTorque.value[5 + k] == 0.0, "ft pair: 4C off: no wrist torque");
		check(near(p.leaderRef.value[5 + k], ref[k]), "ft pair: 4C off: the plain wrist coupling");
	}
	p.leader.setMode(teleop_law::FULL);
	cycles(&p.lem, &p.fem, 600);
	check(std::fabs(leaderTorque.value[5] - gains[0] * tauEnv[4]) < 1e-5 && near(p.leaderRef.value[6], p.ljp[6]),
			"ft pair: full again: both back");

	// The sensor stops answering: within half a second J1-J4 are back on the
	// model's estimate and the wrist on the plain coupling, without a step.
	sensor.answering = false;
	double largestStep = 0.0, last = leaderTorque.value[5];
	for (int n = 0; n < 250; ++n) {
		cycles(&p.lem, &p.fem, 1);
		largestStep = std::max(largestStep, std::fabs(leaderTorque.value[5] - last));
		last = leaderTorque.value[5];
	}
	check(largestStep < 0.05 * std::fabs(gains[0] * tauEnv[4]) + 1e-9, "ft pair: sensor lost: the wrist torque fades, no step");
	for (int i = 0; i < 4; ++i) check(near(leaderTorque.value[i], -0.5 * fext[i] + own), "ft pair: sensor lost: J1-J4 back on the model's estimate");
	for (int k = 0; k < 3; ++k) {
		check(leaderTorque.value[5 + k] == 0.0, "ft pair: sensor lost: no wrist torque");
		check(near(p.leaderRef.value[5 + k], ref[k]), "ft pair: sensor lost: the plain wrist coupling");
	}
	check(p.leader.getWristUse() == 0.0 && p.leader.isLinked() && p.follower.isLinked(), "ft pair: sensor lost: still linked");

	// It answers again: back in use by itself.
	sensor.answering = true;
	cycles(&p.lem, &p.fem, 600);
	check(std::fabs(leaderTorque.value[5] - gains[0] * tauEnv[4]) < 1e-5 && near(p.leaderRef.value[6], p.ljp[6]),
			"ft pair: sensor back: in use again");

	// The tether without a force gain is always slack while linked (a test of the coupling alone).
	const double none[3] = {0.0, 0.0, 0.0};
	p.leader.setWristForce(none);
	sensor.answering = false;
	cycles(&p.lem, &p.fem, 300);
	check(near(p.leaderRef.value[6], p.ljp[6]) && leaderTorque.value[5] == 0.0, "ft pair: the tether alone: slack without the sensor");

	p.leader.setRecorder(NULL);
	p.follower.setRecorder(NULL);
	lRec.close();
	fRec.close();
	check(lRec.dropped() == 0 && fRec.dropped() == 0, "ft pair: recorded");
	if (std::getenv("KEEP_TEST_RECORDINGS") == NULL) {
		std::remove(lPath);
		std::remove(fPath);
	}
}

/* Wrist load scaling (lib/hand_reflect.h): below 1 Hz the leader's J6 and J7
 * settle on the follower's measured wrist torque times the scale, whatever the
 * position controller and the wrist force channel deliver. */
void testHandReflect(int port) {
	printf("wrist load scaling: pair on ports %d/%d\n", port, port + 1);
	libconfig::Config config;
	config.readString(FOLLOWER_KINEMATICS);
	math::Kinematics<7> kin(config.lookup("kinematics"));

	QuietPair p(port, 0.0);
	Probe<jt8> leaderTorque(&p.lem);
	systems::connect(p.leader.wamJPOutput, leaderTorque.input);
	// The leader's position controller, standing still at these torques.
	jt8 pid(0.0);
	pid[5] = 0.40;
	pid[6] = -0.90;
	pid[7] = 0.25;
	systems::Constant<jt8> lPid(pid);
	systems::connect(lPid.output, p.leader.pidIn);

	systems::KinematicsBase<7> kinBase(config.lookup("kinematics"));
	systems::connect(p.fJp.output, kinBase.jpInput);
	systems::connect(p.fJv.output, kinBase.jvInput);
	FakeFt sensor;
	ft_core::Limits limits;
	FtTorques<7> ft(&sensor, ft_core::Tool(), limits, 0.002);
	systems::connect(kinBase.kinOutput, ft.kinInput);
	systems::connect(ft.output, p.follower.ftTorqueIn);
	p.follower.setFt(&ft.report(), true, true);

	const double scale = 0.07 / 0.21;
	const double wristSign[3] = {1.0, -1.0, 1.0};
	p.leader.setHandReflect(1.0, scale);
	p.leader.setWristForceFilter(15.0, 0.0);

	cycles(&p.lem, &p.fem, 50);
	p.leader.tryLink();
	p.follower.tryLink();
	cycles(&p.lem, &p.fem, 1100);
	check(p.leader.isLinked() && p.follower.isLinked(), "hand: linked");
	for (int k = 0; k < 3; ++k) check(leaderTorque.value[5 + k] == 0.0, "hand: sensor not in use: nothing added, the coupling as it is");

	// In use, nothing touching: the coupling's steady torque is taken out of
	// J6 and J7, but no more of it than the slack: what is beyond could be the
	// follower's wrist stopped by something the sensor does not see.
	ft.startZero(0.1);
	cycles(&p.lem, &p.fem, 5000);
	check(ft.report().use == 1.0 && p.leader.getWristUse() == 1.0, "hand: the sensor is in use on both sides");
	check(std::fabs(leaderTorque.value[5] + pid[5]) < 1e-5, "hand: free space: J6's 0.40 Nm from the coupling is taken out");
	check(std::fabs(leaderTorque.value[6] + pid[6] - (pid[6] + hand_reflect::SLACK)) < 1e-5,
	      "hand: free space: of J7's 0.90 Nm only the slack is taken out");
	check(leaderTorque.value[7] == 0.0, "hand: J8 is left alone");

	// What the scaling should add on J6 (k 0) or J7 (k 1) for the torque tau
	// from outside on its partner, at this gain, with `delivered` from the
	// position controller and the wrist force channel.
	const auto added = [&](int k, const jt7& tau, double gain, double delivered) {
		const double want = scale * wristSign[k] * hand_reflect::deadzone(tau[4 + k]);
		const double most = hand_reflect::allowed(tau[4 + k], 3.0);
		return gain * std::max(-most, std::min(most, want - delivered));
	};

	// A sensed torque inside the deadzone (a sensor offset) is not passed on.
	const double smallF[3] = {0.5, -0.4, 0.3}, smallN[3] = {0.02, -0.03, 0.01};
	const jt7 tauSmall = wrenchTorques(kin, p.fjp, smallF, smallN);
	for (int i = 0; i < 3; ++i) {
		sensor.force[i] = smallF[i];
		sensor.torque[i] = smallN[i];
	}
	cycles(&p.lem, &p.fem, 5000);
	check(std::fabs(tauSmall[5]) > 0.01, "hand: (a small torque on the follower's J6)");
	for (int k = 0; k < 2; ++k) {
		check(std::fabs(leaderTorque.value[5 + k] - added(k, tauSmall, 1.0, pid[5 + k])) < 1e-5 &&
		      hand_reflect::deadzone(tauSmall[4 + k]) == 0.0, "hand: a sensed torque inside the deadzone asks for no torque");
	}

	// A push on the gripper: J6 and J7 settle on the measured wrist torque
	// beyond the deadzone, times the scale.
	const double pushF[3] = {4.0, -6.0, 9.0}, pushN[3] = {0.30, -0.50, 0.80};
	const jt7 tauEnv = wrenchTorques(kin, p.fjp, pushF, pushN);
	for (int i = 0; i < 3; ++i) {
		sensor.force[i] = pushF[i];
		sensor.torque[i] = pushN[i];
	}
	cycles(&p.lem, &p.fem, 40);  // 0.08 s
	const double early = leaderTorque.value[6] - added(1, tauSmall, 1.0, pid[6]);
	cycles(&p.lem, &p.fem, 5000);
	bool felt = true;
	for (int k = 0; k < 2; ++k) {
		const double want = scale * wristSign[k] * hand_reflect::deadzone(tauEnv[4 + k]);
		check(std::fabs(leaderTorque.value[5 + k] + pid[5 + k] - want) < 1e-5, "hand: a push: coupling plus scaling is the measured torque beyond the deadzone, times the scale");
		check(std::fabs(want - pid[5 + k]) < hand_reflect::allowed(tauEnv[4 + k], 3.0), "hand: (inside the limit the measured torque allows)");
		felt = felt && std::fabs(want) > 0.05;
	}
	check(felt, "hand: (the push turns both joints)");
	check(std::fabs(early) < 0.5 * std::fabs(added(1, tauEnv, 1.0, pid[6]) - added(1, tauSmall, 1.0, pid[6])), "hand: it comes in slowly (1 Hz)");
	check(leaderTorque.value[7] == 0.0, "hand: J8 still left alone");

	// With a wrist force gain as well, the total is the same: the scaling takes that into account.
	const double gains[3] = {0.1, 0.1, 0.1};
	p.leader.setWristForce(gains);
	cycles(&p.lem, &p.fem, 5000);
	for (int k = 0; k < 2; ++k) {
		const double want = scale * wristSign[k] * hand_reflect::deadzone(tauEnv[4 + k]);
		check(std::fabs(leaderTorque.value[5 + k] + pid[5 + k] - want) < 1e-5, "hand: with a wrist force gain: the same total");
	}
	check(std::fabs(leaderTorque.value[7] - gains[2] * wristSign[2] * tauEnv[6]) < 1e-5, "hand: J8 keeps its wrist force channel");
	const double off[3] = {0.0, 0.0, 0.0};
	p.leader.setWristForce(off);

	// Half the gain: half way.
	p.leader.setHandReflect(0.5, scale);
	cycles(&p.lem, &p.fem, 5000);
	for (int k = 0; k < 2; ++k) {
		const double want = scale * wristSign[k] * hand_reflect::deadzone(tauEnv[4 + k]);
		check(std::fabs(leaderTorque.value[5 + k] + pid[5 + k] - (0.5 * pid[5 + k] + 0.5 * want)) < 1e-5, "hand: gain 0.5: half way between the coupling and the scaled torque");
	}

	// Gain 0 is the teleop as before.
	p.leader.setHandReflect(0.0, scale);
	cycles(&p.lem, &p.fem, 200);
	for (int k = 0; k < 3; ++k) check(leaderTorque.value[5 + k] == 0.0, "hand: gain 0: nothing added");

	// The sensor stops answering: the scaling fades out with the measured torques.
	p.leader.setHandReflect(1.0, scale);
	cycles(&p.lem, &p.fem, 5000);
	sensor.answering = false;
	cycles(&p.lem, &p.fem, 2000);
	check(p.leader.getWristUse() == 0.0, "hand: sensor lost: its torques no longer in use");
	for (int k = 0; k < 3; ++k) check(leaderTorque.value[5 + k] == 0.0, "hand: sensor lost: the plain coupling again");
	check(p.leader.isLinked() && p.follower.isLinked(), "hand: still linked");
	p.follower.setFt(NULL, false, false);
}

/* follower --wrist-friction: a torque on its J5-J7 in the direction the
 * leader's wrist turns, while linked. */
/* A contact onset on the follower becomes a pulse on the leader's wrist
 * (lib/contact_pulse.h), through the packet's spare word; and nothing of it
 * with either side's option off, unlinked, or with the force channels off. */
void testContactPulse(int port) {
	printf("contact onset to pulse: pair on ports %d/%d\n", port, port + 1);
	QuietPair p(port, 0.0);
	Probe<jt8> leaderTorque(&p.lem);
	systems::connect(p.leader.wamJPOutput, leaderTorque.input);
	// The follower's sensor report, written here by hand.
	ft_core::Report rep;
	rep.use = 1.0;
	systems::Constant<jt7> noTorque(jt7(0.0));
	systems::connect(noTorque.output, p.follower.ftTorqueIn);
	p.follower.setFt(&rep, false, false);
	const char* lPath = "/tmp/wam8g_loopback_pulse_leader.tlog";
	TeleopRecorder lRec(lPath, LeaderWam8g::recordColumns(), "loopback test: contact pulse");
	p.leader.setRecorder(&lRec);

	cycles(&p.lem, &p.fem, 50);
	p.leader.tryLink();
	p.follower.tryLink();
	cycles(&p.lem, &p.fem, 1100);  // the force channels' fade-in
	check(p.leader.isLinked() && p.follower.isLinked(), "pulse: linked");
	jt8 rest = leaderTorque.value;

	// what one onset does to the leader's wrist torques over the next 60 cycles
	struct Seen {
		double peak[3];
		int cycles;
		bool others;
	};
	auto onset = [&](double speed, double w5, double w6, double w7, double level) {
		rep.onsets += 1.0;
		rep.onsetSpeed = speed;
		rep.onsetWrist[0] = w5;
		rep.onsetWrist[1] = w6;
		rep.onsetWrist[2] = w7;
		rep.contact = level;
		Seen s = {{0.0, 0.0, 0.0}, 0, false};
		for (int n = 0; n < 60; ++n) {
			cycles(&p.lem, &p.fem, 1);
			bool any = false;
			for (int k = 0; k < 3; ++k) {
				const double d = leaderTorque.value[5 + k] - rest[5 + k];
				if (std::fabs(d) > std::fabs(s.peak[k])) s.peak[k] = d;
				any = any || d != 0.0;
			}
			for (int i = 0; i < 5; ++i) s.others = s.others || leaderTorque.value[i] != rest[i];
			s.cycles += any ? 1 : 0;
		}
		cycles(&p.lem, &p.fem, 100);
		return s;
	};

	Seen s = onset(0.2, 0.0, 1.0, 0.0, 0.3);
	check(s.cycles == 0, "pulse: both options off (the default): an onset changes nothing");
	check(near(p.leader.getContactGain(), 1.0), "pulse: (gains in contact off)");
	p.leader.setContactPulse(1.2, 0.4);
	s = onset(0.2, 0.0, 1.0, 0.0, 0.3);
	check(s.cycles == 0, "pulse: the leader's on, the follower not sending: nothing");
	p.follower.setContactOnset(true);
	cycles(&p.lem, &p.fem, 20);  // the first count only sets the leader's
	s = onset(0.2, 0.0, 1.0, 0.0, 0.3);
	check(s.cycles == 19 && std::fabs(s.peak[1] + 0.24) < 1e-9 && s.peak[0] == 0.0 && s.peak[2] == 0.0,
	      "pulse: both on: 0.2 m/s on the follower's J6 is 0.24 Nm on the leader's J7, reversed, for 40 ms");
	check(!s.others, "pulse: J1-J5 untouched");
	check(p.leader.getContactPulses() == 1, "pulse: counted");
	s = onset(0.5, 1.0, 0.0, 0.0, 1.0);
	check(std::fabs(s.peak[0] - 0.4) < 1e-9 && s.peak[1] == 0.0, "pulse: a fast one on J5: the leader's J6, held to 0.4 Nm; a full contact level beside it does not disturb it");
	s = onset(0.25, 0.0, 0.0, 0.0, 0.0);
	check(std::fabs(s.peak[1] - 0.30) < 1e-9, "pulse: no share on the wrist: played on J7");

	// 4C off: the pulse goes with the force channels
	p.leader.setMode(teleop_law::NO_4C);
	cycles(&p.lem, &p.fem, 700);
	rest = leaderTorque.value;
	s = onset(0.2, 0.0, 1.0, 0.0, 0.3);
	check(s.cycles == 0, "pulse: 4C off: none");
	p.leader.setMode(teleop_law::FULL);
	cycles(&p.lem, &p.fem, 700);
	rest = leaderTorque.value;
	s = onset(0.2, 0.0, 1.0, 0.0, 0.3);
	check(s.cycles == 19, "pulse: 4C on again: back");

	// unlinked: nothing, and the onsets missed meanwhile are not played later
	p.follower.unlink();
	cycles(&p.lem, &p.fem, 50);
	rest = leaderTorque.value;
	s = onset(0.2, 0.0, 1.0, 0.0, 0.3);
	check(s.cycles == 0, "pulse: the follower unlinked: none");
	p.follower.tryLink();
	cycles(&p.lem, &p.fem, 1100);
	rest = leaderTorque.value;
	check(p.leader.getContactPulses() == 4, "pulse: linked again: the missed onset is not played");
	s = onset(0.2, 0.0, 1.0, 0.0, 0.3);
	check(s.cycles == 19, "pulse: the next one is");
	// its shape (setContactPulseShape): a tick, then the first shape again
	p.leader.setContactPulseShape(120.0, 0.005, 90.0);
	check(near(p.leader.getContactPulseHz(), 120.0) && near(p.leader.getContactPulseDecay(), 0.005) && near(p.leader.getContactPulseLead(), 90.0) &&
	      near(p.leader.getContactPulseMost(), 0.4) && p.leader.getContactPulseLimit() > 0.5 && p.leader.getContactPulseLimit() <= 0.8 + 1e-12,
	      "pulse: another shape (120 Hz, 5 ms, lead 90): taken; the most stays where it was set; a joint may get up to 0.8 Nm with it");
	const unsigned long before = p.leader.getContactPulses();
	s = onset(0.2, 0.0, 1.0, 0.0, 0.3);
	check(p.leader.getContactPulses() == before + 1 && std::fabs(s.peak[1] + 0.24) < 1e-9 && s.peak[0] == 0.0 && s.peak[2] == 0.0 && s.cycles >= 8 &&
	      s.cycles <= 20 && !s.others,
	      "pulse: with that shape the same onset is still 0.24 Nm on J7, reversed, within 40 ms, J1-J5 untouched");
	p.leader.setContactPulseShape(60.0, 0.012, 0.0);
	s = onset(0.2, 0.0, 1.0, 0.0, 0.3);
	check(s.cycles == 19 && std::fabs(s.peak[1] + 0.24) < 1e-9, "pulse: the first shape again: 19 samples, as before");
	p.leader.setRecorder(NULL);
	lRec.close();
	std::ifstream in(lPath, std::ios::binary);
	std::string first, header, note;
	std::getline(in, first);
	std::getline(in, header);
	std::getline(in, note);
	std::vector<std::string> names;
	std::stringstream ss(header);
	for (std::string c; std::getline(ss, c, ',');) names.push_back(c);
	int cPulse = -1, cRx = -1, cFf = -1;
	for (size_t i = 0; i < names.size(); ++i) {
		if (names[i] == "pulse_2") cPulse = static_cast<int>(i);
		if (names[i] == "onsets_rx") cRx = static_cast<int>(i);
		if (names[i] == "tau_ff_7") cFf = static_cast<int>(i);
	}
	check(cPulse >= 0 && cRx >= 0 && cFf >= 0, "pulse: its columns are in the leader's recording");
	if (cPulse >= 0 && cRx >= 0 && cFf >= 0) {
		std::vector<double> row(names.size());
		double largest = 0.0, lastCount = 0.0;
		bool inFf = true;
		while (in.read(reinterpret_cast<char*>(&row[0]), sizeof(double) * row.size())) {
			largest = std::max(largest, std::fabs(row[cPulse]));
			lastCount = row[cRx];
			inFf = inFf && (row[cPulse] == 0.0 || row[cFf] == row[cPulse]);
		}
		check(std::fabs(largest - 0.30) < 1e-9 && lastCount == static_cast<double>(contact_pulse::countFor(static_cast<unsigned long>(rep.onsets))) && inFf,
		      "pulse: recorded as played (J7 up to 0.30 Nm, part of tau_ff), with the follower's count");
	}
	std::remove(lPath);
}

/* A hit let through, over the link: the follower's share travels in the
 * packet's flags, and the leader leaves its notch out of J1-J4's force channel
 * by it. The sensor's joint torques and its report are written here by hand. */
void testHitThrough(int port) {
	printf("a hit let through: pair on ports %d/%d\n", port, port + 1);
	QuietPair p(port, 0.0);
	p.leader.setForceNotch(35.0);
	Probe<jt8> leaderTorque(&p.lem);
	systems::connect(p.leader.wamJPOutput, leaderTorque.input);
	ft_core::Report rep;
	rep.use = 1.0;
	systems::ExposedOutput<jt7> sensed;
	sensed.setValue(jt7(0.0));
	systems::connect(sensed.output, p.follower.ftTorqueIn);
	p.follower.setFt(&rep, true, false);
	const char* lPath = "/tmp/wam8g_loopback_hit_leader.tlog";
	const char* fPath = "/tmp/wam8g_loopback_hit_follower.tlog";
	TeleopRecorder lRec(lPath, LeaderWam8g::recordColumns(), "loopback test: a hit let through");
	TeleopRecorder fRec(fPath, Follower<7>::recordColumns(), "loopback test: a hit let through");
	p.leader.setRecorder(&lRec);
	p.follower.setRecorder(&fRec);

	cycles(&p.lem, &p.fem, 50);
	p.leader.tryLink();
	p.follower.tryLink();
	cycles(&p.lem, &p.fem, 1100);  // the force channels' fade-in
	check(p.leader.isLinked() && p.follower.isLinked(), "hit: linked");
	jt8 rest = leaderTorque.value;

	// A tap on the follower's J2: 10 Nm sensed for four cycles. What the leader's
	// J2 gets over the next 60 cycles, with the share `hit` sent for `open` cycles.
	bool others = false;
	auto tap = [&](double hit, int open) {
		std::vector<double> out;
		for (int n = 0; n < 60; ++n) {
			jt7 t(0.0);
			if (n < 4) t[1] = 10.0;
			sensed.setValue(t);
			rep.hit = n < open ? hit : 0.0;
			cycles(&p.lem, &p.fem, 1);
			out.push_back(leaderTorque.value[1] - rest[1]);
			for (int i = 4; i < 8; ++i) others = others || leaderTorque.value[i] != rest[i];
		}
		cycles(&p.lem, &p.fem, 150);
		return out;
	};
	const std::vector<double> as = tap(0.0, 0);
	int first = 0;
	while (first < 60 && as[first] == 0.0) ++first;
	double asPeak = 0.0, asSum = 0.0;
	bool asExact = false;
	for (int n = 0; n < 60; ++n) {
		asPeak = std::max(asPeak, std::fabs(as[n]));
		asSum += as[n];
		asExact = asExact || near(as[n], 5.0);
	}
	check(first <= 2 && asPeak < 4.5 && !asExact && std::fabs(asSum - 20.0) < 0.5,
	      "hit: off, a 10 Nm tap of four cycles reaches the leader's J2 through the notch (rounded, under 4.5 Nm; all of its impulse in the end)");

	const std::vector<double> through = tap(1.0, 16);
	bool square = true;
	for (int n = 0; n < 16; ++n) square = square && near(through[n], n >= first && n < first + 4 ? 5.0 : 0.0);
	check(square, "hit: the whole share, sent with the tap: the leader's J2 gets the tap as it is, 5 Nm for its four cycles, nothing after");

	const std::vector<double> part = tap(0.6, 16);
	bool between = true;
	for (int n = 0; n < 16; ++n) {
		const double plain = n >= first && n < first + 4 ? 5.0 : 0.0;
		between = between && near(part[n], as[n] + 0.6 * (plain - as[n]));
	}
	check(between, "hit: a share of 0.6: six tenths of the way from the notched torque to the plain one, cycle by cycle");

	const std::vector<double> brief = tap(1.0, 2);
	bool back = true;
	for (int n = first + 2; n < 60; ++n) back = back && near(brief[n], as[n]);
	check(near(brief[first], 5.0) && near(brief[first + 1], 5.0) && back,
	      "hit: sent for two cycles only: after them the notch's own torque, as if it had never been left out (it ran on)");
	check(!others, "hit: J5-J8 untouched throughout");

	// 4C off: the force channel is out, the share with it
	p.leader.setMode(teleop_law::NO_4C);
	cycles(&p.lem, &p.fem, 700);
	rest = leaderTorque.value;
	const std::vector<double> off = tap(1.0, 16);
	bool nothing = true;
	for (int n = 0; n < 60; ++n) nothing = nothing && off[n] == 0.0;
	check(nothing, "hit: 4C off: nothing reaches the leader's J2, share or not");
	p.leader.setMode(teleop_law::FULL);
	cycles(&p.lem, &p.fem, 700);
	rest = leaderTorque.value;

	// the sensor not in the force channel (--ft log or wrist): no share is sent
	p.follower.setFt(&rep, false, false);
	cycles(&p.lem, &p.fem, 20);
	const std::vector<double> unused = tap(1.0, 16);
	nothing = true;
	for (int n = 0; n < 60; ++n) nothing = nothing && unused[n] == 0.0;
	check(nothing, "hit: the sensor not in J1-J4's force channel: its torque is not sent, nor the share");

	p.leader.setRecorder(NULL);
	p.follower.setRecorder(NULL);
	lRec.close();
	fRec.close();
	double largest[2] = {0.0, 0.0};
	int found = 0;
	const char* paths[2] = {lPath, fPath};
	const char* wanted[2] = {"hit_rx", "hit"};
	for (int f = 0; f < 2; ++f) {
		std::ifstream in(paths[f], std::ios::binary);
		std::string firstLine, header, note;
		std::getline(in, firstLine);
		std::getline(in, header);
		std::getline(in, note);
		std::vector<std::string> names;
		std::stringstream ss(header);
		for (std::string c; std::getline(ss, c, ',');) names.push_back(c);
		int col = -1;
		for (size_t i = 0; i < names.size(); ++i) {
			if (names[i] == wanted[f]) col = static_cast<int>(i);
		}
		if (col >= 0) {
			++found;
			std::vector<double> row(names.size());
			while (in.read(reinterpret_cast<char*>(&row[0]), sizeof(double) * row.size())) {
				if (row[col] == row[col]) largest[f] = std::max(largest[f], row[col]);
			}
		}
		std::remove(paths[f]);
	}
	check(found == 2 && near(largest[0], 1.0) && near(largest[1], 1.0), "hit: recorded on both arms (hit on the follower, hit_rx on the leader), up to 1");
}

/* The hit's twist on the leader's wrist, and the wrist's kp in contact, over
 * the link. The sensor's joint torques and its report are written by hand; the
 * two position controllers stand alone (their gains are all that is looked at). */
void testHitWrist(int port) {
	printf("the hit's twist and the wrist's gains in contact: pair on ports %d/%d\n", port, port + 1);
	QuietPair p(port, 0.0);
	Probe<jt8> leaderTorque(&p.lem);
	systems::connect(p.leader.wamJPOutput, leaderTorque.input);
	ft_core::Report rep;
	rep.use = 1.0;
	systems::ExposedOutput<jt7> sensed;
	sensed.setValue(jt7(0.0));
	systems::connect(sensed.output, p.follower.ftTorqueIn);
	p.follower.setFt(&rep, true, true);
	typedef systems::PIDController<jp7, jt7> Pid7;
	typedef systems::PIDController<jp8, jt8> Pid8;
	Pid7 fPid;
	Pid8 lPid;
	Pid7::unitless_type fKp, fKd;
	Pid8::unitless_type lKp, lKd;
	fKp << 750, 1000, 400, 200, 30, 25, 8;
	fKd << 10, 8, 3.3, 2.0, 0.5, 0.5, 0.05;
	lKp << 750, 1000, 400, 200, 0, 20, 10, 10;
	lKd << 10, 8, 3.3, 1.2, 0, 0.1, 0.1, 0.1;
	fPid.setKp(fKp);
	fPid.setKd(fKd);
	lPid.setKp(lKp);
	lPid.setKd(lKd);
	p.follower.setContactController(&fPid);
	p.leader.setContactController(&lPid);
	const char* lPath = "/tmp/wam8g_loopback_twist_leader.tlog";
	TeleopRecorder lRec(lPath, LeaderWam8g::recordColumns(), "loopback test: the hit's twist");
	p.leader.setRecorder(&lRec);

	cycles(&p.lem, &p.fem, 50);
	p.leader.tryLink();
	p.follower.tryLink();
	cycles(&p.lem, &p.fem, 1100);  // the force channels' fade-in, and the wrist's measured torques into use
	check(p.leader.isLinked() && p.follower.isLinked() && near(p.leader.getWristUse(), 1.0), "twist: linked, the wrist's measured torques in use");
	const jt8 free = leaderTorque.value;

	// a load carried on the follower's J5 and J6: nothing of it reaches the leader's wrist motors (its force channel is off)
	jt7 load(0.0);
	load[4] = 2.0;
	load[5] = -1.0;
	sensed.setValue(load);
	cycles(&p.lem, &p.fem, 300);
	jt8 rest = leaderTorque.value;
	check(near(rest[5], free[5]) && near(rest[6], free[6]), "twist: a load held on the follower's wrist: nothing on the leader's wrist motors (as before)");

	// a hit on top of it: `d5`, `d6` more on the follower's J5, J6 for eight cycles; the share sent for `open` cycles
	struct Seen {
		double j6, j7;
		bool others;
	};
	auto hit = [&](double d5, double d6, double share, int open) {
		Seen s = {0.0, 0.0, false};
		for (int n = 0; n < 60; ++n) {
			jt7 t(load);
			if (n < 8) {
				t[4] += d5;
				t[5] += d6;
			}
			sensed.setValue(t);
			rep.hitWrist = n < open ? share : 0.0;
			cycles(&p.lem, &p.fem, 1);
			const double a = leaderTorque.value[5] - rest[5], b = leaderTorque.value[6] - rest[6];
			if (std::fabs(a) > std::fabs(s.j6)) s.j6 = a;
			if (std::fabs(b) > std::fabs(s.j7)) s.j7 = b;
			for (int i = 0; i < 5; ++i) s.others = s.others || leaderTorque.value[i] != rest[i];
			s.others = s.others || leaderTorque.value[7] != rest[7];
		}
		cycles(&p.lem, &p.fem, 100);
		return s;
	};
	Seen s = hit(1.5, 0.0, 0.0, 0);
	check(s.j6 == 0.0 && s.j7 == 0.0, "twist: no share sent: a hit puts nothing on the leader's wrist motors");
	s = hit(1.5, 0.0, 1.0, 16);
	check(near(s.j6, 0.5) && s.j7 == 0.0, "twist: 1.5 Nm more on the follower's J5: a third of it (the handle's lever) on the leader's J6, the carried load not counted");
	check(!s.others, "twist: J1-J5 and J8 untouched");
	s = hit(0.0, 1.5, 1.0, 16);
	check(near(s.j7, -0.5) && s.j6 == 0.0, "twist: on the follower's J6: the leader's J7, reversed as the wrists are coupled");
	s = hit(6.0, 0.0, 1.0, 16);
	check(near(s.j6, 0.8), "twist: a large one is held to the wrist force channel's 0.8 Nm");
	s = hit(1.5, 0.0, 0.6, 16);
	check(near(s.j6, 0.3), "twist: a share of 0.6: six tenths of it");
	s = hit(1.5, 0.0, 1.0, 2);
	check(near(s.j6, 0.5), "twist: the gate open for two cycles only: there for those two");

	// the wrist's limit can be set: the same large hit comes further through, and the setter keeps to its range
	p.leader.setWristLimit(1.6);
	s = hit(6.0, 0.0, 1.0, 16);
	check(near(s.j6, 1.6), "twist: with the wrist's limit at 1.6 Nm the large one is held to that");
	s = hit(3.0, 0.0, 1.0, 16);
	check(near(s.j6, 1.0), "twist: and one inside it comes whole (a third of 3 Nm)");
	p.leader.setWristLimit(9.0);
	const bool limitTop = p.leader.getWristLimit() == LeaderWam8g::wristLimitMost();
	p.leader.setWristLimit(0.0);
	check(limitTop && p.leader.getWristLimit() == LeaderWam8g::wristLimitLeast() && LeaderWam8g::wristLimitMost() == 5.8,
	      "twist: the limit keeps to 0.2 to 5.8 Nm");
	p.leader.setWristLimit(4.0);
	s = hit(9.0, 0.0, 1.0, 16);
	check(near(s.j6, 3.0), "twist: with the limit at 4 Nm a third of 9 Nm comes whole");
	s = hit(15.0, 0.0, 1.0, 16);
	check(near(s.j6, 4.0), "twist: and a third of 15 Nm is held to the 4 Nm");
	p.leader.setWristLimit(LeaderWam8g::wristForceLimit());

	// with the wrist's force channel on, the twist counts what the channel adds: the two together are the
	// handle's share of the hit (not that plus the channel's), and with a carried load they stay within the limit
	{
		const double on[3] = {0.5, 0.5, 0.5}, off[3] = {0.0, 0.0, 0.0};
		p.leader.setWristForce(on);
		p.leader.setWristForceFilter(15.0, 0.0);
		cycles(&p.lem, &p.fem, 400);
		const jt8 held = leaderTorque.value;
		check(near(std::fabs(held[5] - free[5]), 0.8) && near(std::fabs(held[6] - free[6]), 0.5),
		      "channel on: the carried load on the leader's wrist motors, half of it and held to the limit");
		rest = held;
		s = hit(0.0, 0.6, 1.0, 16);
		check(near(std::fabs(s.j7), 0.2) && s.j6 == 0.0,
		      "channel on: 0.6 Nm more on the follower's J6: its third on the leader's J7 from the twist and the channel together");
		rest = free;
		s = hit(0.0, -6.0, 1.0, 16);
		check(near(std::fabs(s.j7), 0.8), "channel on: a large hit on top of the carried load: channel and twist together held to 0.8 Nm");
		p.leader.setWristLimit(1.2);
		s = hit(0.0, -6.0, 1.0, 16);
		check(near(std::fabs(s.j7), 1.2), "channel on: and to 1.2 Nm with the limit there");
		p.leader.setWristLimit(LeaderWam8g::wristForceLimit());
		p.leader.setWristForce(off);
		p.leader.setWristForceFilter(LeaderWam8g::wristForceFilterDefault(), LeaderWam8g::wristForceDeadzoneDefault());
		cycles(&p.lem, &p.fem, 300);
		rest = leaderTorque.value;
		check(near(rest[5], free[5]) && near(rest[6], free[6]), "channel off again: the leader's wrist motors as they were");
	}

	p.leader.setMode(teleop_law::NO_4C);
	cycles(&p.lem, &p.fem, 700);
	rest = leaderTorque.value;
	s = hit(1.5, 0.0, 1.0, 16);
	check(s.j6 == 0.0 && s.j7 == 0.0, "twist: 4C off: none");
	p.leader.setMode(teleop_law::FULL);
	cycles(&p.lem, &p.fem, 700);
	rest = leaderTorque.value;
	p.follower.setFt(&rep, true, false);  // the wrist's slots not sent
	cycles(&p.lem, &p.fem, 200);
	rest = leaderTorque.value;
	s = hit(1.5, 0.0, 1.0, 16);
	check(s.j6 == 0.0 && s.j7 == 0.0, "twist: the follower not sending its wrist's torques: none");
	p.follower.setFt(&rep, true, true);
	cycles(&p.lem, &p.fem, 400);

	// the wrist's kp in contact, and at a mark
	auto fk = [&](int j) { return fPid.getKp()[j]; };
	auto lk = [&](int j) { return lPid.getKp()[j]; };
	check(p.follower.getContactGainWrist() == 1.0 && p.leader.getContactGainWrist() == 1.0, "wrist gains: off unless asked for");
	rep.onsets += 1.0;
	cycles(&p.lem, &p.fem, 30);
	check(fk(4) == 30.0 && fk(5) == 25.0 && lk(5) == 20.0 && lk(6) == 10.0, "wrist gains: off: a mark changes nothing");
	p.follower.setContactGainWrist(1.6);
	p.leader.setContactGainWrist(1.6);
	p.follower.setContactOnset(true);  // the leader learns of marks from the onsets
	cycles(&p.lem, &p.fem, 200);
	check(fk(4) == 30.0 && lk(5) == 20.0, "wrist gains: on, free motion: the gains as they are");
	rep.onsets += 1.0;
	cycles(&p.lem, &p.fem, 14);
	check(near(fk(4), 48.0) && near(fk(5), 40.0) && fk(6) == 8.0 && fk(0) == 750.0 && fPid.getKd()[4] == 0.5 && fPid.getKd()[5] == 0.5,
	      "wrist gains: within 28 ms of a mark the follower's J5 and J6 kp are times 1.6; kd, J7 and the arm as they were");
	check(near(lk(5), 32.0) && near(lk(6), 16.0) && lk(7) == 10.0 && lk(0) == 750.0 && lPid.getKd()[5] == 0.1,
	      "wrist gains: and the leader's J6 and J7 kp, from the onset the follower sent");
	cycles(&p.lem, &p.fem, 220);
	check(fk(4) == 30.0 && fk(5) == 25.0 && lk(5) == 20.0 && lk(6) == 10.0, "wrist gains: 0.3 s on with no contact: back");
	rep.contact = 1.0;
	cycles(&p.lem, &p.fem, 60);
	check(near(fk(4), 48.0) && near(lk(6), 16.0), "wrist gains: in contact (the level): up, and they stay");
	cycles(&p.lem, &p.fem, 300);
	check(near(fk(4), 48.0) && near(lk(6), 16.0), "... for as long as the contact lasts");
	rep.contact = 0.0;
	cycles(&p.lem, &p.fem, 60);
	check(fk(4) == 30.0 && lk(6) == 10.0, "wrist gains: out of contact: exactly the gains they started from");
	// a hit let through tells the leader as well, without the onsets
	p.follower.setContactOnset(false);
	cycles(&p.lem, &p.fem, 20);
	rep.hitWrist = 1.0;
	cycles(&p.lem, &p.fem, 14);
	rep.hitWrist = 0.0;
	check(near(lk(5), 32.0), "wrist gains: the leader also takes a hit let through as the mark");
	cycles(&p.lem, &p.fem, 250);
	p.follower.unlink();
	cycles(&p.lem, &p.fem, 60);
	check(fk(4) == 30.0 && lk(5) == 20.0, "wrist gains: unlinked: the controllers' own");

	p.leader.setRecorder(NULL);
	lRec.close();
	std::ifstream in(lPath, std::ios::binary);
	std::string firstLine, header, note;
	std::getline(in, firstLine);
	std::getline(in, header);
	std::getline(in, note);
	std::vector<std::string> names;
	std::stringstream ss(header);
	for (std::string c; std::getline(ss, c, ',');) names.push_back(c);
	int cShare = -1, cFf = -1, cScale = -1;
	for (size_t i = 0; i < names.size(); ++i) {
		if (names[i] == "hit_wrist_rx") cShare = static_cast<int>(i);
		if (names[i] == "hit_ff_1") cFf = static_cast<int>(i);
		if (names[i] == "gain_scale_wrist") cScale = static_cast<int>(i);
	}
	double mostShare = 0.0, mostFf = 0.0, mostScale = 0.0;
	if (cShare >= 0 && cFf >= 0 && cScale >= 0) {
		std::vector<double> row(names.size());
		while (in.read(reinterpret_cast<char*>(&row[0]), sizeof(double) * row.size())) {
			mostShare = std::max(mostShare, row[cShare]);
			mostFf = std::max(mostFf, std::fabs(row[cFf]));
			mostScale = std::max(mostScale, row[cScale]);
		}
	}
	check(near(mostShare, 1.0) && near(mostFf, 4.0) && near(mostScale, 1.6), "twist: recorded on the leader (share, torque up to the 4 Nm the limit was at, the wrist's scale up to 1.6)");
	std::remove(lPath);
}

/* The wrist force channel's damper (LeaderWam8g::setWristDamping()). */
void testWristDamper(int port) {
	printf("the wrist force channel's damper: pair on ports %d/%d\n", port, port + 1);
	QuietPair p(port, 0.0);
	Probe<jt8> leaderTorque(&p.lem);
	systems::connect(p.leader.wamJPOutput, leaderTorque.input);
	ft_core::Report rep;
	rep.use = 1.0;
	systems::ExposedOutput<jt7> sensed;
	sensed.setValue(jt7(0.0));
	systems::connect(sensed.output, p.follower.ftTorqueIn);
	p.follower.setFt(&rep, true, true);
	systems::ExposedOutput<jv8> vel;
	vel.setValue(jv8(0.0));
	systems::forceConnect(vel.output, p.leader.wamJVIn);
	cycles(&p.lem, &p.fem, 50);
	p.leader.tryLink();
	p.follower.tryLink();
	cycles(&p.lem, &p.fem, 1100);
	check(p.leader.isLinked() && p.follower.isLinked() && near(p.leader.getWristUse(), 1.0), "damper: linked, the wrist's measured torques in use");
	check(p.leader.getWristDamping() == LeaderWam8g::wristDampingDefault(), "damper: 0.5 Nm s/rad per unit of gain unless set");
	const jt8 rest = leaderTorque.value;

	// leader joint `joint` (0-based) swinging at `hz` with `amp` rad/s for 1.2 s: the largest torque change on it
	// after the high-pass has settled, the work that torque does on the joint, and whether another joint changed
	struct Seen {
		double most, work;
		bool others;
	};
	auto swing = [&](double hz, double amp, int joint) {
		Seen s = {0.0, 0.0, false};
		for (int n = 0; n < 600; ++n) {
			jv8 v(0.0);
			v[joint] = amp * std::sin(2.0 * M_PI * hz * 0.002 * n);
			vel.setValue(v);
			cycles(&p.lem, &p.fem, 1);
			const double d = leaderTorque.value[joint] - rest[joint];
			if (n >= 250) {
				s.most = std::max(s.most, std::fabs(d));
				s.work += d * v[joint] * 0.002;
			}
			// (another wrist joint swung before still has 1e-9 of its high-pass left)
			for (int i = 0; i < 8; ++i) s.others = s.others || (i != joint && std::fabs(leaderTorque.value[i] - rest[i]) > 1e-6);
		}
		vel.setValue(jv8(0.0));
		cycles(&p.lem, &p.fem, 300);
		return s;
	};
	Seen s = swing(10.0, 2.0, 6);
	check(s.most == 0.0 && !s.others, "damper: nothing while the wrist force gain is 0");
	const double on[3] = {0.5, 0.5, 0.5}, off[3] = {0.0, 0.0, 0.0};
	p.leader.setWristForce(on);
	cycles(&p.lem, &p.fem, 50);
	s = swing(10.0, 2.0, 6);
	check(s.most > 0.41 && s.most < 0.45 && s.work < -0.05 && !s.others,
	      "damper: gain 0.5, J7 at 10 Hz and 2 rad/s: 0.43 Nm (0.25 Nm s/rad through the 5 Hz high-pass), taking energy out, J7 only");
	s = swing(1.0, 2.0, 6);
	check(s.most > 0.07 && s.most < 0.12, "damper: the same swing at 1 Hz: a fifth of it");
	s = swing(10.0, 2.0, 5);
	check(s.most > 0.41 && s.most < 0.45 && s.work < 0.0 && !s.others, "damper: J6 alike");
	s = swing(10.0, 20.0, 6);
	check(near(s.most, 3.0) && s.work < 0.0, "damper: held to 3 Nm (1 Nm until 2026-11-25: a swing past 2.5 rad/s then outran it)");
	p.leader.setWristDamping(1.0);
	s = swing(10.0, 1.0, 6);
	check(s.most > 0.41 && s.most < 0.45, "damper: 1.0 Nm s/rad per unit of gain: twice the torque for the speed");
	p.leader.setWristDamping(7.0);
	const bool top = p.leader.getWristDamping() == LeaderWam8g::wristDampingMost();
	p.leader.setWristDamping(0.0);
	s = swing(10.0, 2.0, 6);
	check(top && s.most == 0.0, "damper: the setter keeps to 0 to 1, and 0 is off");
	p.leader.setWristDamping(LeaderWam8g::wristDampingDefault());
	p.leader.setMode(teleop_law::NO_4C);
	cycles(&p.lem, &p.fem, 700);
	const jt8 quiet = leaderTorque.value;
	{
		double most = 0.0;
		for (int n = 0; n < 300; ++n) {
			jv8 v(0.0);
			v[6] = 2.0 * std::sin(2.0 * M_PI * 10.0 * 0.002 * n);
			vel.setValue(v);
			cycles(&p.lem, &p.fem, 1);
			most = std::max(most, std::fabs(leaderTorque.value[6] - quiet[6]));
		}
		check(most == 0.0, "damper: 4C off: none, like the channel");
	}
	p.leader.setWristForce(off);
}

/* --force-fast (teleop_law::ForceShelf) in the leader: the follower senses the same torque on J2 and J4; J2's force
 * channel is left whole and is the reference for J4's. */
void testForceFast(int port) {
	printf("the force channel's fast part on J4: pair on ports %d/%d\n", port, port + 1);
	QuietPair p(port, 0.0);
	Probe<jt8> leaderTorque(&p.lem);
	systems::connect(p.leader.wamJPOutput, leaderTorque.input);
	ft_core::Report rep;
	rep.use = 1.0;
	systems::ExposedOutput<jt7> sensed;
	sensed.setValue(jt7(0.0));
	systems::connect(sensed.output, p.follower.ftTorqueIn);
	p.follower.setFt(&rep, true, false);
	cycles(&p.lem, &p.fem, 50);
	p.leader.tryLink();
	p.follower.tryLink();
	cycles(&p.lem, &p.fem, 1100);  // the force channels' fade-in
	check(p.leader.isLinked() && p.follower.isLinked(), "fast part: linked");
	bool unset = true;
	for (int i = 0; i < 4; ++i) unset = unset && p.leader.getForceFast(i) == 1.0;
	check(unset, "fast part: whole on J1-J4 unless set");
	const jt8 rest = leaderTorque.value;

	// `amp` Nm sensed on J2 and J4 at `hz` (0: steady) for `n` cycles: rms of the leader's J4 and J2 torque change over
	// the last `last` cycles, the largest J4 - J2 difference over them, and whether J1, J3 or J5-J8 moved
	struct Seen {
		double j4, j2, diff;
		bool others;
	};
	auto drive = [&](double hz, double amp, int n, int last) {
		Seen s = {0.0, 0.0, 0.0, false};
		for (int k = 0; k < n; ++k) {
			const double x = hz > 0.0 ? amp * std::sin(2.0 * M_PI * hz * 0.002 * k) : amp;
			jt7 t(0.0);
			t[1] = x;
			t[3] = x;
			sensed.setValue(t);
			cycles(&p.lem, &p.fem, 1);
			const double d2 = leaderTorque.value[1] - rest[1], d4 = leaderTorque.value[3] - rest[3];
			if (k >= n - last) {
				s.j4 += d4 * d4 / last;
				s.j2 += d2 * d2 / last;
				s.diff = std::max(s.diff, std::fabs(d4 - d2));
			}
			for (int i = 0; i < 8; ++i) s.others = s.others || (i != 1 && i != 3 && leaderTorque.value[i] != rest[i]);
		}
		s.j4 = std::sqrt(s.j4);
		s.j2 = std::sqrt(s.j2);
		sensed.setValue(jt7(0.0));
		cycles(&p.lem, &p.fem, 1500);
		return s;
	};
	Seen s = drive(12.0, 4.0, 500, 250);
	check(s.j2 > 0.5 && s.diff == 0.0 && !s.others, "fast part: unset, J4 gets exactly what J2 gets at 12 Hz; J1, J3, J5-J8 untouched");

	p.leader.setForceFast(3, 0.2);
	check(p.leader.getForceFast(3) == 0.2 && p.leader.getForceFast(1) == 1.0, "fast part: J4 set to 0.2, J2 still whole");
	s = drive(0.0, 3.0, 2000, 100);
	check(s.j2 > 1.0 && std::fabs(s.j4 - s.j2) < 0.01 * s.j2, "fast part: a steady 3 Nm reaches J4 whole (within 1 % after 4 s)");
	s = drive(12.0, 4.0, 1000, 500);
	check(s.j4 / s.j2 > 0.2 && s.j4 / s.j2 < 0.32 && !s.others, "fast part: at 12 Hz J4 gets a quarter of J2's (0.26 by the formula)");
	s = drive(1.0, 4.0, 2500, 1500);
	check(s.j4 / s.j2 > 0.85 && s.j4 / s.j2 < 0.95, "fast part: at 1 Hz nine tenths (0.90)");

	p.leader.setForceFast(3, 0.0);
	const bool least = p.leader.getForceFast(3) == LeaderWam8g::forceFastLeast();
	p.leader.setForceFast(3, 3.0);
	const bool most = p.leader.getForceFast(3) == 1.0;
	p.leader.setForceFast(7, 0.5);
	p.leader.setForceFast(-1, 0.5);
	bool kept = true;
	for (int i = 0; i < 4; ++i) kept = kept && p.leader.getForceFast(i) == 1.0;
	check(least && most && kept, "fast part: the setter keeps to 0.1 to 1 and to J1-J4");
	s = drive(12.0, 4.0, 500, 500);
	printf("  (back to 1: largest J4 - J2 difference %.3g Nm)\n", s.diff);
	check(s.diff < 1e-9, "fast part: back to 1: J4 as J2 again from the first cycle (to rounding: J4's history downstream differs)");
}

/* The operator's arm carried (lib/arm_support.h) in the leader: on armOutput, the torque the arm gets, and not on
 * wamJPOutput, which is what the external-torque estimate is given. */
void testArmSupport(int port) {
	printf("the arm support: pair on ports %d/%d\n", port, port + 1);
	QuietPair p(port, 0.0);
	Probe<jt8> plain(&p.lem), arm(&p.lem);
	systems::connect(p.leader.wamJPOutput, plain.input);
	systems::connect(p.leader.armOutput, arm.input);
	cycles(&p.lem, &p.fem, 50);
	p.leader.setArmSupport(20.0, 0.12);
	cycles(&p.lem, &p.fem, 200);
	bool same = true;
	for (int i = 0; i < 8; ++i) same = same && arm.value[i] == plain.value[i];
	check(same && p.leader.armSupportNow() == 0.0, "arm support: set but not linked: none, the arm gets what it got");
	p.leader.tryLink();
	p.follower.tryLink();
	cycles(&p.lem, &p.fem, 1300);  // linked; 20 N are in after 2 s
	const jp8 pose = QuietPair::leaderPose();
	const double q[4] = {pose[0], pose[1], pose[2], pose[3]};
	double lift[4];
	arm_support::liftPerNewton(q, 0.12, lift);
	bool arms = true, wrist = true;
	for (int j = 0; j < 4; ++j) arms = arms && near(arm.value[j] - plain.value[j], 20.0 * lift[j]);
	for (int j = 4; j < 8; ++j) wrist = wrist && arm.value[j] == plain.value[j];
	check(p.leader.isLinked() && arms && wrist && near(p.leader.armSupportNow(), 20.0) && std::fabs(lift[1]) > 0.3,
	      "arm support: linked, 20 N at 0.12 m along the forearm: 20 x the point's rise per radian on J1-J4 of what the arm gets, J5-J8 untouched");
	const jt8 with = plain.value;
	p.leader.setArmSupport(0.0, 0.12);
	cycles(&p.lem, &p.fem, 300);
	bool told = true;
	for (int i = 0; i < 8; ++i) told = told && near(plain.value[i], with[i]) && arm.value[i] == plain.value[i];
	check(told && p.leader.armSupportNow() == 0.0, "arm support: what the estimate is given is the same with it and without; set to 0 it is gone within 0.6 s");
	// it ends with the link, and does not come back with the next one
	p.leader.setArmSupport(16.0, 0.12);
	cycles(&p.lem, &p.fem, 400);
	const double before = p.leader.armSupportNow();
	p.leader.unlink();
	cycles(&p.lem, &p.fem, 300);
	const bool ended = p.leader.getArmSupport() == 0.0 && p.leader.armSupportNow() == 0.0;
	p.leader.tryLink();
	cycles(&p.lem, &p.fem, 500);
	bool none = true;
	for (int i = 0; i < 8; ++i) none = none && arm.value[i] == plain.value[i];
	check(before > 7.0 && ended && p.leader.isLinked() && none && p.leader.getArmSupport() == 0.0,
	      "arm support: unlinked, it is set to 0 and gone within 0.6 s; linked again it stays off until it is set");
	p.leader.setArmSupport(100.0, 1.0);
	const bool most = p.leader.getArmSupport() == arm_support::forceMost() && p.leader.getArmSupportAlong() == arm_support::alongMost();
	p.leader.setArmSupportElbow(0.5);
	const bool elbowMost = p.leader.getArmSupportElbow() == arm_support::elbowMost();
	p.leader.setArmSupportElbow(-0.5);
	check(elbowMost && p.leader.getArmSupportElbow() == 0.0, "arm support: the elbow setter keeps to 0 to 0.30 m");
	p.leader.setArmSupport(-3.0, -1.0);
	check(most && p.leader.getArmSupport() == 0.0 && p.leader.getArmSupportAlong() == 0.0, "arm support: the setter keeps to 0 to 40 N and 0 to 0.30 m");
}

/* The feed guard (lib/feed_guard.h) in the leader: a force channel that pushes a joint along its own swing is held
 * back on that joint, and only there. The leader's joints swing as told; the follower's sensed torques are set so
 * that the channel's torque goes with the joint's speed. */
void testFeedGuard(int port) {
	printf("the feed guard: pair on ports %d/%d\n", port, port + 1);
	auto about = [](double a, double b, double tol) { return std::fabs(a - b) < tol; };
	QuietPair p(port, 0.0);
	Probe<jt8> leaderTorque(&p.lem);
	systems::connect(p.leader.wamJPOutput, leaderTorque.input);
	ft_core::Report rep;
	rep.use = 1.0;
	systems::ExposedOutput<jt7> sensed;
	sensed.setValue(jt7(0.0));
	systems::connect(sensed.output, p.follower.ftTorqueIn);
	p.follower.setFt(&rep, true, true);
	systems::ExposedOutput<jp8> angle;
	angle.setValue(p.ljp);
	systems::forceConnect(angle.output, p.leader.wamJPIn);
	cycles(&p.lem, &p.fem, 50);
	p.leader.tryLink();
	p.follower.tryLink();
	cycles(&p.lem, &p.fem, 1100);
	check(p.leader.isLinked() && p.follower.isLinked(), "feed guard: linked");
	check(p.leader.getFeedGuardArm() == LeaderWam8g::feedGuardArmDefault() && p.leader.getFeedGuardWrist() == LeaderWam8g::feedGuardWristDefault() &&
	      LeaderWam8g::feedGuardArmDefault() == 0.15 && LeaderWam8g::feedGuardWristDefault() == 0.05,
	      "feed guard: on unless told, 0.15 J for the arm and 0.05 J for the wrist");
	check(p.leader.getFeedDampingArm() == 0.03 && p.leader.getFeedDampingWrist() == 0.01 && LeaderWam8g::feedGuardArmDampMost(0) == 10.0 &&
	      LeaderWam8g::feedGuardArmDampMost(3) == 2.4, "feed guard: its damping on unless told, from 0.03 and 0.01 J; at most 10, 8, 3.3, 2.4 Nm s/rad on J1-J4");
	p.leader.setFeedDamping(0.0, 0.0);  // first the hold by itself
	bool all = true;
	for (int j = 0; j < 7; ++j) all = all && p.leader.feedGuardShare(j) == 1.0 && p.leader.feedGuardBouts(j) == 0;
	check(all, "feed guard: every share 1 at the start");
	const double gains[3] = {0.8, 0.8, 0.8}, none[3] = {0.0, 0.0, 0.0};
	p.leader.setWristForce(gains);
	p.leader.setWristLimit(4.5);
	cycles(&p.lem, &p.fem, 200);
	const jt8 rest = leaderTorque.value;

	// leader joint `joint` swings `amp` rad at `hz` for n cycles while the follower's slot `slot` reads `torque` Nm
	// a quarter of a cycle ahead (`way` +1) or behind (-1). Returns the largest change of the leader's torque on
	// that joint over the last 100 cycles.
	auto swing = [&](int joint, int slot, double hz, double amp, double torque, int way, int n) {
		double most = 0.0;
		for (int i = 0; i < n; ++i) {
			const double w = 2.0 * M_PI * hz * 0.002 * i;
			jp8 q = p.ljp;
			q[joint] += amp * std::sin(w);
			angle.setValue(q);
			jt7 t(0.0);
			t[slot] = way * torque * std::cos(w);
			sensed.setValue(t);
			cycles(&p.lem, &p.fem, 1);
			if (i >= n - 100) most = std::max(most, std::fabs(leaderTorque.value[joint] - rest[joint]));
		}
		return most;
	};
	auto settle = [&](int n) {
		angle.setValue(p.ljp);
		sensed.setValue(jt7(0.0));
		cycles(&p.lem, &p.fem, n);
	};

	// The wrist: the leader's J7 (index 6) with the follower's J6 (slot 5). Which sign of the sensed torque pushes
	// J7 along is found here: one way the channel feeds the swing, the other way it takes from it.
	double before[2], after[2], share[2];
	unsigned long bouts[2];
	for (int k = 0; k < 2; ++k) {
		const int way = k == 0 ? 1 : -1;
		p.leader.setFeedGuard(0.0, 0.0);
		before[k] = swing(6, 5, 11.7, 0.050, 2.0, way, 300);
		settle(600);
		p.leader.setFeedGuard(LeaderWam8g::feedGuardArmDefault(), LeaderWam8g::feedGuardWristDefault());
		const unsigned long had = p.leader.feedGuardBouts(5);
		after[k] = swing(6, 5, 11.7, 0.050, 2.0, way, 300);
		share[k] = p.leader.feedGuardShare(5);
		bouts[k] = p.leader.feedGuardBouts(5) - had;
		p.leader.setFeedGuard(0.0, 0.0);
		settle(600);
	}
	const int fed = share[0] < share[1] ? 0 : 1, damped = 1 - fed;
	printf("    the wrist's channel pushing J7 along a 50 mrad swing at 11.7 Hz: %.2f Nm without the guard, %.2f Nm with it (share %.2f)\n",
	       before[fed], after[fed], share[fed]);
	check(before[0] > 0.8 && about(before[0], before[1], 0.05), "feed guard: off, the wrist's channel plays the swing's torque whichever way it goes");
	check(share[fed] < 0.25 && bouts[fed] == 1 && after[fed] < 0.3 * before[fed], "feed guard: the channel pushing J7 along its swing: held back to a fifth, one bout");
	check(share[damped] == 1.0 && bouts[damped] == 0 && about(after[damped], before[damped], 0.02), "feed guard: the same torque against the swing: left alone");
	p.leader.setFeedGuard(LeaderWam8g::feedGuardArmDefault(), LeaderWam8g::feedGuardWristDefault());
	swing(6, 5, 11.7, 0.050, 2.0, fed == 0 ? 1 : -1, 300);
	bool others = true;
	for (int j = 0; j < 7; ++j) others = others && (j == 5 || p.leader.feedGuardShare(j) == 1.0);
	check(p.leader.feedGuardShare(5) < 0.25 && others, "feed guard: J7's share alone; J1-J4, J6 and J8 keep theirs");
	settle(400);
	check(p.leader.feedGuardShare(5) < 0.25, "feed guard: the swing over, still held back 0.8 s later");
	settle(2200);
	check(p.leader.feedGuardShare(5) == 1.0, "feed guard: ... and all of the channel again within 5 s");

	// The arm: J4 (index 3, the follower's slot 3) at 13.7 Hz.
	p.leader.setWristForce(none);
	settle(200);
	const jt8 armRest = leaderTorque.value;
	double armBefore[2], armAfter[2], armShare[2];
	for (int k = 0; k < 2; ++k) {
		const int way = k == 0 ? 1 : -1;
		auto run = [&](int n) {
			double most = 0.0;
			for (int i = 0; i < n; ++i) {
				const double w = 2.0 * M_PI * 13.7 * 0.002 * i;
				jp8 q = p.ljp;
				q[3] += 0.015 * std::sin(w);
				angle.setValue(q);
				jt7 t(0.0);
				t[3] = way * 12.0 * std::cos(w);
				sensed.setValue(t);
				cycles(&p.lem, &p.fem, 1);
				if (i >= n - 100) most = std::max(most, std::fabs(leaderTorque.value[3] - armRest[3]));
			}
			return most;
		};
		p.leader.setFeedGuard(0.0, 0.0);
		armBefore[k] = run(300);
		settle(600);
		p.leader.setFeedGuard(LeaderWam8g::feedGuardArmDefault(), LeaderWam8g::feedGuardWristDefault());
		armAfter[k] = run(300);
		armShare[k] = p.leader.feedGuardShare(3);
		p.leader.setFeedGuard(0.0, 0.0);
		settle(600);
	}
	const int armFed = armShare[0] < armShare[1] ? 0 : 1;
	printf("    the arm's channel pushing J4 along a 15 mrad swing at 13.7 Hz: %.2f Nm without the guard, %.2f Nm with it (share %.2f)\n",
	       armBefore[armFed], armAfter[armFed], armShare[armFed]);
	check(armBefore[armFed] > 2.0 && about(armShare[armFed], 0.3, 1e-9) && armAfter[armFed] < 0.35 * armBefore[armFed],
	      "feed guard: the arm's channel pushing J4 along its swing: held back to its floor, 0.3");
	check(armShare[1 - armFed] == 1.0 && about(armAfter[1 - armFed], armBefore[1 - armFed], 0.05 * armBefore[1 - armFed] + 0.02),
	      "feed guard: the same torque against J4's swing: left alone");
	p.leader.setFeedGuard(9.0, 9.0);
	check(p.leader.getFeedGuardArm() == 9.0, "feed guard: the thresholds are set as given");

	// The damping by itself (the hold off): the joint gets a torque against its swing, by as much as the channel
	// feeds it and no more than the joint's most; the channel's own torque stays whole.
	p.leader.setFeedGuard(0.0, 0.0);
	settle(600);
	// work on leader joint `joint` by the change of its torque over n cycles of the swing, and the largest change
	auto work = [&](int joint, int slot, double hz, double amp, double torque, int way, int n, const jt8& from, double* most) {
		double sum = 0.0;
		*most = 0.0;
		for (int i = 0; i < n; ++i) {
			const double w = 2.0 * M_PI * hz * 0.002 * i;
			jp8 q = p.ljp;
			q[joint] += amp * std::sin(w);
			angle.setValue(q);
			jt7 t(0.0);
			t[slot] = way * torque * std::cos(w);
			sensed.setValue(t);
			cycles(&p.lem, &p.fem, 1);
			const double d = leaderTorque.value[joint] - from[joint];
			if (i >= n / 2) {
				sum += d * amp * 2.0 * M_PI * hz * std::cos(w) * 0.002;
				*most = std::max(*most, std::fabs(d));
			}
		}
		return sum;
	};
	const int armWay = armFed == 0 ? 1 : -1;
	double mostOff, mostOn;
	const double fedOff = work(3, 3, 13.7, 0.015, 12.0, armWay, 400, armRest, &mostOff);
	settle(600);
	p.leader.setFeedDamping(LeaderWam8g::feedDampingArmDefault(), LeaderWam8g::feedDampingWristDefault());
	const double fedOn = work(3, 3, 13.7, 0.015, 12.0, armWay, 400, armRest, &mostOn);
	printf("    the arm's channel pushing J4 along (0.4 s): %.2f J into the swing without the damping, %.2f J with it (damping %.2f Nm s/rad)\n",
	       fedOff, fedOn, p.leader.feedGuardDamping(3));
	check(fedOff > 0.5 && fedOn < fedOff - 0.5 && about(p.leader.feedGuardDamping(3), 2.4, 1e-9) && p.leader.feedGuardShare(3) == 1.0 &&
	      p.leader.feedGuardDampings(3) == 1, "feed guard: J4 damped at its most (2.4 Nm s/rad): energy taken out of the swing, the share untouched");
	bool othersDamped = false;
	for (int j = 0; j < 7; ++j) othersDamped = othersDamped || (j != 3 && p.leader.feedGuardDamping(j) != 0.0);
	check(!othersDamped, "feed guard: no other joint damped");
	settle(4000);
	check(p.leader.feedGuardDamping(3) < 0.05, "feed guard: out of contact, the damping is gone within 8 s (the energy dies away, then a second's time constant)");
	// the wrist's J7
	p.leader.setWristForce(gains);
	settle(600);
	const jt8 wristRest = leaderTorque.value;
	const int wristWay = fed == 0 ? 1 : -1;
	p.leader.setFeedDamping(0.0, 0.0);
	const double wOff = work(6, 5, 11.7, 0.020, 1.0, wristWay, 400, wristRest, &mostOff);
	settle(600);
	p.leader.setFeedDamping(LeaderWam8g::feedDampingArmDefault(), LeaderWam8g::feedDampingWristDefault());
	const double wOn = work(6, 5, 11.7, 0.020, 1.0, wristWay, 400, wristRest, &mostOn);
	printf("    the wrist's channel pushing J7 along a 20 mrad swing (0.4 s): %.3f J without the damping, %.3f J with it (damping %.2f Nm s/rad)\n",
	       wOff, wOn, p.leader.feedGuardDamping(5));
	check(wOff > 0.05 && wOn < 0.0 && p.leader.feedGuardDamping(5) > 0.3 && p.leader.feedGuardDamping(5) <= 1.0 && p.leader.feedGuardShare(5) == 1.0,
	      "feed guard: J7 damped by more than the channel puts in: the swing loses energy, the share untouched");
	check(mostOn <= LeaderWam8g::wristLimitMost() && p.leader.getFeedDampingWrist() == 0.01, "feed guard: within the wrist's bounds");

	// The damping from the first touch (setFeedDampingFloor()): J7 alone, while the follower's contact level is up,
	// before any swing has shown.
	check(LeaderWam8g::feedDampingFloorDefault(0) == 0.0 && LeaderWam8g::feedDampingFloorDefault(1) == 0.5 && LeaderWam8g::feedDampingFloorDefault(2) == 0.0 &&
	      p.leader.getFeedDampingFloor(0) == 0.0 && p.leader.getFeedDampingFloor(1) == 0.5 && p.leader.getFeedDampingFloor(2) == 0.0,
	      "feed guard: from the first touch J7 is damped by at least 0.5 Nm s/rad unless told; J6 and J8 by none");
	settle(4000);
	check(p.leader.feedGuardDamping(5) < 0.02, "feed guard: no contact, J7's damping from the swing before is gone");
	const jt8 floorRest = leaderTorque.value;
	const double ringOff = work(6, 5, 12.5, 0.010, 0.0, 1, 400, floorRest, &mostOff);
	settle(100);
	const unsigned long floorHad = p.leader.feedGuardDampings(5);
	rep.contact = 1.0;
	cycles(&p.lem, &p.fem, 60);
	bool floorOthers = false;
	for (int j = 0; j < 7; ++j) floorOthers = floorOthers || (j != 5 && p.leader.feedGuardDamping(j) != 0.0);
	check(about(p.leader.feedGuardDamping(5), 0.5, 1e-9) && !floorOthers && p.leader.feedGuardDampings(5) == floorHad,
	      "feed guard: the contact level up, nothing swinging: J7 damped at 0.5 Nm s/rad within 0.12 s, no other joint");
	const double ringOn = work(6, 5, 12.5, 0.010, 0.0, 1, 400, floorRest, &mostOn);
	printf("    J7 swinging 10 mrad at 12.5 Hz in contact with nothing from the channel (0.4 s): %.3f J by the leader's torque without the floor's damping, %.3f J with it\n",
	       ringOff, ringOn);
	check(ringOn < ringOff - 0.04 && ringOn > ringOff - 0.08 && mostOn <= LeaderWam8g::wristLimitMost(),
	      "feed guard: ... and a ring passed through loses 0.06 J more in 0.4 s (0.5 Nm s/rad on 0.56 rad/s rms)");
	settle(100);
	p.leader.setFeedDampingFloor(1, 0.0);
	cycles(&p.lem, &p.fem, 60);
	check(p.leader.feedGuardDamping(5) == 0.0, "feed guard: the floor at 0: no damping in contact until a swing shows");
	p.leader.setFeedDampingFloor(1, 0.3);
	cycles(&p.lem, &p.fem, 60);
	check(about(p.leader.feedGuardDamping(5), 0.3, 1e-9), "feed guard: ... at 0.3: 0.3 Nm s/rad");
	p.leader.setFeedDampingFloor(1, 7.0);
	p.leader.setFeedDampingFloor(3, 0.4);
	check(p.leader.getFeedDampingFloor(1) == 0.5 && p.leader.getFeedDampingMost(1) == 0.5 && LeaderWam8g::feedGuardWristDampMost(1) == 0.5 &&
	      p.leader.getFeedDampingFloor(2) == 0.0, "feed guard: the floor is held to its joint's most (J7: 0.5 Nm s/rad); a joint that is not there changes nothing");
	check(p.leader.getFeedDampingMost(0) == 0.4 && p.leader.getFeedDampingMost(2) == 0.0, "feed guard: the most the wrist is damped: 0.4 on J6, none on J8, unless set");
	p.leader.setFeedDampingMost(1, 1.0);
	p.leader.setFeedDampingFloor(1, 0.8);
	cycles(&p.lem, &p.fem, 60);
	const bool raised = about(p.leader.feedGuardDamping(5), 0.8, 1e-9);
	p.leader.setFeedDampingMost(1, 0.5);
	cycles(&p.lem, &p.fem, 2);
	check(raised && p.leader.getFeedDampingFloor(1) == 0.5 && about(p.leader.feedGuardDamping(5), 0.5, 1e-9),
	      "feed guard: the most raised to 1 lets the floor up to 0.8; taken back to 0.5 it takes the floor and the damping down with it at once");
	p.leader.setFeedDampingMost(1, 7.0);
	p.leader.setFeedDampingMost(5, 0.3);
	const bool held = p.leader.getFeedDampingMost(1) == 1.0;
	p.leader.setFeedDampingMost(1, LeaderWam8g::feedGuardWristDampMost(1));
	check(held && p.leader.getFeedDampingMost(1) == 0.5, "feed guard: the most is held to 0 to 1; a joint that is not there changes nothing");
	p.leader.setFeedDampingFloor(1, 0.5);
	p.leader.setFeedDamping(0.0, 0.0);
	cycles(&p.lem, &p.fem, 60);
	check(p.leader.feedGuardDamping(5) == 0.0, "feed guard: the damping switched off: the floor's with it");
	p.leader.setFeedDamping(LeaderWam8g::feedDampingArmDefault(), LeaderWam8g::feedDampingWristDefault());
	cycles(&p.lem, &p.fem, 60);
	check(about(p.leader.feedGuardDamping(5), 0.5, 1e-9), "feed guard: ... and on again: there again");
	rep.contact = 0.0;
	settle(4000);
	check(p.leader.feedGuardDamping(5) < 0.02, "feed guard: out of contact it is gone within 8 s");
	p.leader.setWristForce(none);
	p.leader.setFeedGuard(LeaderWam8g::feedGuardArmDefault(), LeaderWam8g::feedGuardWristDefault());
}

/* The contact's vibration (lib/ft_core.h, Vibration): FtTorques makes it from
 * the sensor's readings; the follower sends it in the packet's tail; the
 * leader plays it on J6-J8 within its bounds, and its guard switches it off
 * when it sustains itself. */
void testVibrationSystem() {
	printf("the contact's vibration: FtTorques\n");
	libconfig::Config config;
	config.readString(FOLLOWER_KINEMATICS);
	math::Kinematics<7> kin(config.lookup("kinematics"));
	systems::ManualExecutionManager em(0.002);
	jp7 q;
	q << 0.3, -0.7, 0.4, 1.9, -0.6, 0.5, 0.8;
	systems::Constant<jp7> jp(q);
	systems::Constant<jv7> jv(jv7(0.0));
	systems::KinematicsBase<7> kinBase(config.lookup("kinematics"));
	systems::connect(jp.output, kinBase.jpInput);
	systems::connect(jv.output, kinBase.jvInput);
	FakeFt sensor;
	ft_core::Limits limits;
	FtTorques<7> ft(&sensor, ft_core::Tool(), limits, 0.002);
	systems::connect(kinBase.kinOutput, ft.kinInput);
	Probe<jt7> tau(&em);
	systems::connect(ft.output, tau.input);
	ft.startZero(0.1);
	cycles(&em, NULL, 600);
	check(!ft.getVibration() && ft.getVibrationHz() == ft_core::Vibration::hzDefault() && ft.getVibrationGate() == ft_core::Vibration::gateDefault(),
	      "vibration: off unless switched on; 80 Hz and 0.5 N unless set");

	// a 160 Hz tone on the sensor: 6 N across the tool, 4 N along it, 0.2 Nm
	auto run = [&](int n, double* peak, double* axial, jt7* outPeak) {
		for (int k = 0; k < 3; ++k) peak[k] = 0.0;
		*axial = 0.0;
		outPeak->setZero();
		for (int i = 0; i < n; ++i) {
			const double s = std::sin(2.0 * M_PI * 160.0 * 0.002 * i);
			sensor.force[0] = 6.0 * s;
			sensor.force[1] = 0.0;
			sensor.force[2] = 4.0 * s;
			sensor.torque[0] = 0.0;
			sensor.torque[1] = 0.2 * s;
			sensor.torque[2] = 0.0;
			cycles(&em, NULL, 1);
			if (i > n / 2) {
				for (int k = 0; k < 3; ++k) peak[k] = std::max(peak[k], std::fabs(ft.report().vib[k]));
				*axial = std::max(*axial, std::fabs(ft.report().vibAxial));
				for (int j = 0; j < 7; ++j) (*outPeak)[j] = std::max((*outPeak)[j], std::fabs(tau.value[j]));
			}
		}
	};
	double peak[3], axial;
	jt7 offOut, onOut;
	run(500, peak, &axial, &offOut);
	check(peak[0] == 0.0 && peak[1] == 0.0 && peak[2] == 0.0 && axial == 0.0 && ft.report().vibOn == 0.0, "vibration: off, nothing in the report");
	ft.setVibration(true);
	run(500, peak, &axial, &onOut);
	const double f[3] = {6.0, 0.0, 4.0}, n[3] = {0.0, 0.2, 0.0};
	const jt7 want = wrenchTorques(kin, q, f, n);
	// 0.98 of a 160 Hz tone passes the two high-passes (test_contact_pulse.cpp)
	bool match = true;
	for (int k = 0; k < 3; ++k) match = match && std::fabs(peak[k] - 0.984 * std::fabs(want[4 + k])) < 0.02 * std::fabs(want[4 + k]) + 1e-3;
	printf("    a 160 Hz tone: %.3f %.3f %.3f Nm on J5-J7 (J^T of its wrench: %.3f %.3f %.3f), %.3f Nm for the part along the tool\n",
	       peak[0], peak[1], peak[2], std::fabs(want[4]), std::fabs(want[5]), std::fabs(want[6]), axial);
	check(match && ft.report().vibOn == 1.0, "vibration: on, a 160 Hz tone comes out as J^T of its wrench on J5-J7");
	check(std::fabs(axial - 0.984 * 0.22 * 4.0) < 0.02, "vibration: its part along the tool's axis, as if across the fingertips' 0.22 m");
	bool same = true;
	for (int j = 0; j < 7; ++j) same = same && onOut[j] == offOut[j];
	check(same, "vibration: the torques FtTorques puts out are not changed by it");
	ft.setVibrationShape(500.0, 99.0);
	check(ft.getVibrationHz() == ft_core::Vibration::hzMost() && ft.getVibrationGate() == ft_core::Vibration::gateMost(), "vibration: its frequency and gate are held to their ranges");
	ft.setVibrationShape(ft_core::Vibration::hzDefault(), ft_core::Vibration::gateDefault());
	sensor.answering = false;
	cycles(&em, NULL, 80);
	check(ft.report().vib[0] == 0.0 && ft.report().vib[1] == 0.0 && ft.report().vibAxial == 0.0, "vibration: nothing once the sensor stops answering");
}

void testVibration(int port) {
	printf("the contact's vibration: pair on ports %d/%d\n", port, port + 1);
	QuietPair p(port, 0.0);
	Probe<jt8> leaderTorque(&p.lem);
	systems::connect(p.leader.wamJPOutput, leaderTorque.input);
	ft_core::Report rep;  // the follower's sensor report, written here by hand
	rep.use = 1.0;
	systems::Constant<jt7> noTorque(jt7(0.0));
	systems::connect(noTorque.output, p.follower.ftTorqueIn);
	p.follower.setFt(&rep, true, true);
	cycles(&p.lem, &p.fem, 50);
	p.leader.tryLink();
	p.follower.tryLink();
	cycles(&p.lem, &p.fem, 1100);
	check(p.leader.isLinked() && p.follower.isLinked(), "vibration: linked");
	auto about = [](double a, double b, double tol) { return std::fabs(a - b) < tol; };
	check(p.leader.getWristVibration() == 0.0 && p.leader.getWristVibrationMost() == LeaderWam8g::wristVibrationMostDefault() &&
	      !p.leader.wristVibrationArriving(),
	      "vibration: the leader's gain is 0 unless set, 1 Nm at most, and nothing arrives while the follower has it off");
	p.leader.setWristLimit(4.5);  // as on the arms (0.8 unless set, which is under the vibration's own most)
	cycles(&p.lem, &p.fem, 4);
	const jt8 rest = leaderTorque.value;
	const uint64_t rejected = p.leader.getLinkStats().rejected;
	// what the leader's torques change by with this in the follower's report
	auto play = [&](double v5, double v6, double v7, double axial, int n) {
		rep.vib[0] = v5;
		rep.vib[1] = v6;
		rep.vib[2] = v7;
		rep.vibAxial = axial;
		cycles(&p.lem, &p.fem, n);
		jt8 d = leaderTorque.value - rest;
		return d;
	};
	auto quiet = [&]() {
		rep.vib[0] = rep.vib[1] = rep.vib[2] = rep.vibAxial = 0.0;
		cycles(&p.lem, &p.fem, 400);  // the guard's average dies away
	};
	auto only = [](const jt8& d, int a, int b) {
		bool ok = true;
		for (int i = 0; i < 8; ++i) ok = ok && (i == a || i == b || d[i] == 0.0);
		return ok;
	};
	p.leader.setWristVibration(1.0, 1.0);
	jt8 d = play(0.3, -0.6, 0.0, 0.0, 4);
	check(d.norm() == 0.0, "vibration: the follower's is off: nothing played whatever its report holds");
	rep.vibOn = 1.0;
	p.leader.setWristVibration(0.0, 1.0);
	d = play(0.3, -0.6, 0.0, 0.0, 4);
	check(d.norm() == 0.0 && p.leader.wristVibrationArriving() && p.leader.getLinkStats().rejected == rejected,
	      "vibration: sent, it arrives (no packet rejected); with the leader's gain at 0 nothing is played");
	p.leader.setWristVibration(1.0, 1.0);
	d = play(0.3, -0.6, 0.0, 0.0, 4);
	printf("    0.3 and -0.6 Nm on the follower's J5 and J6: %+.4f and %+.4f Nm on the leader's J6 and J7\n", d[5], d[6]);
	check(about(std::fabs(d[5]), 0.1, 2e-4) && about(std::fabs(d[6]), 0.2, 2e-4) && only(d, 5, 6),
	      "vibration: gain 1: a third of it (the handle's lever) on the partner joints, and nowhere else");
	const jt8 first = d;
	d = play(-0.3, 0.6, 0.0, 0.0, 4);
	check(about(d[5], -first[5], 2e-4) && about(d[6], -first[6], 2e-4), "vibration: turned round, it is played turned round");
	// the twist's own mapping: handScale x -sign x (what the follower sends, which is minus its report)
	{
		rep.vib[0] = 0.3;
		rep.vib[1] = 0.0;
		const jt8 a = play(0.3, 0.0, 0.0, 0.0, 4);
		const jt8 b = play(0.0, 0.3, 0.0, 0.0, 4);
		check(only(a, 5, 5) && only(b, 6, 6), "vibration: the follower's J5 on J6, its J6 on J7");
	}
	d = play(0.0, 0.0, 0.0, 0.9, 4);
	check(about(std::fabs(d[6]), 0.3, 2e-4) && only(d, 6, 6), "vibration: the part along the tool's axis on J7");
	// setWristVibrationAxial(): which joints play that part
	check(p.leader.getWristVibrationAxial(0) == 0.0 && p.leader.getWristVibrationAxial(1) == 1.0 && p.leader.getWristVibrationAxial(2) == 0.0,
	      "vibration: unless set, the axial part is J7's alone");
	p.leader.setWristVibrationAxial(0.0, 1.0, 1.0);
	d = play(0.0, 0.0, 0.0, 0.9, 4);
	check(about(std::fabs(d[6]), 0.3, 2e-4) && about(std::fabs(d[7]), 0.3, 2e-4) && only(d, 6, 7), "vibration: axial shares 0,1,1: the same on J7 and J8");
	p.leader.setWristVibrationAxial(0.5, 0.0, 1.0);
	d = play(0.0, 0.0, 0.0, 0.9, 4);
	check(about(std::fabs(d[5]), 0.15, 2e-4) && d[6] == 0.0 && about(std::fabs(d[7]), 0.3, 2e-4), "vibration: 0.5,0,1: half of it on J6, none on J7, all on J8");
	d = play(0.0, 0.0, 0.3, 0.9, 4);
	{
		const jt8 both = d;
		d = play(0.0, 0.0, 0.3, 0.0, 4);
		check(about(std::fabs(d[7]), 0.1, 2e-4) && only(d, 7, 7) && about(std::fabs(both[7] - d[7]), 0.3, 4e-4),
		      "vibration: the follower's J7 on J8 as before, and the axial part beside it");
	}
	p.leader.setWristVibrationAxial(7.0, -1.0, 0.3);
	check(p.leader.getWristVibrationAxial(0) == 1.0 && p.leader.getWristVibrationAxial(1) == 0.0 && p.leader.getWristVibrationAxial(2) == 0.3,
	      "vibration: the shares are kept to 0..1");
	p.leader.setWristVibrationAxial(0.0, 1.0, 0.0);
	// setWristVibrationFriction(): J6 stands still in this pair
	check(p.leader.getWristVibrationFriction() == 0.0, "J6 friction under the vibration: none unless set");
	p.leader.setWristVibrationFriction(0.2);
	d = play(0.3, -0.6, 0.0, 0.0, 30);
	printf("    0.1 Nm asked of a J6 that stands still, 0.2 Nm of friction: %.4f Nm played\n", std::fabs(d[5]));
	check(about(std::fabs(d[5]), 0.1 + 0.2 * std::tanh(1.0), 3e-4) && about(std::fabs(d[6]), 0.2, 2e-4) && only(d, 5, 6),
	      "J6 friction: 0.2 Nm x tanh(asked / 0.1) more on J6, in the vibration's direction; J7 as it was");
	{
		const jt8 one = d;
		d = play(-0.3, 0.6, 0.0, 0.0, 4);
		check(about(d[5], -one[5], 3e-4), "J6 friction: turned round with the vibration");
	}
	d = play(3.0, 0.0, 0.0, 0.0, 4);
	check(near(std::fabs(d[5]), 1.0), "J6 friction: inside the most (1 Nm)");
	d = play(0.0, 0.0, 0.0, 0.0, 4);
	check(d.norm() == 0.0, "J6 friction: nothing asked, nothing added");
	check(LeaderWam8g::wristVibrationBoost(0.1, 0.2, 0.0) > 0.15 && LeaderWam8g::wristVibrationBoost(0.1, 0.2, 0.2) == 0.0 &&
	      LeaderWam8g::wristVibrationBoost(0.1, 0.2, 1.0) == 0.0 &&
	      about(LeaderWam8g::wristVibrationBoost(0.1, 0.2, 0.125), 0.5 * LeaderWam8g::wristVibrationBoost(0.1, 0.2, 0.0), 1e-9) &&
	      about(LeaderWam8g::wristVibrationBoost(2.0, 0.2, 0.0), 0.2, 1e-6) && LeaderWam8g::wristVibrationBoost(0.01, 0.2, 0.0) < 0.021,
	      "J6 friction: all of it while J6 stands still, none from 0.2 rad/s, small for a small vibration, never more than set");
	p.leader.setWristVibrationFriction(9.0);
	check(p.leader.getWristVibrationFriction() == LeaderWam8g::wristVibrationFrictionMost(), "J6 friction: kept to its range");
	p.leader.setWristVibrationFriction(0.0);
	d = play(0.3, 0.0, 0.0, 0.0, 4);
	check(about(std::fabs(d[5]), 0.1, 2e-4), "J6 friction: off again, the vibration as asked");
	quiet();
	p.leader.setWristVibration(2.0, 1.0);
	d = play(0.3, 0.0, 0.0, 0.0, 4);
	check(about(std::fabs(d[5]), 0.2, 4e-4), "vibration: gain 2: twice");
	d = play(30.0, 0.0, 0.0, 0.0, 4);
	check(near(std::fabs(d[5]), 1.0), "vibration: held to the most on a joint (1 Nm)");
	quiet();
	p.leader.setWristVibration(1.0, 3.0);
	d = play(30.0, 0.0, 0.0, 0.0, 4);
	check(about(std::fabs(d[5]), 32767 * teleop_link::TAIL_UNIT / 3.0, 1e-6), "vibration: with a most of 3 Nm: a third of the tail's 8.19 Nm");
	quiet();
	p.leader.setWristLimit(LeaderWam8g::wristLimitLeast());
	d = play(3.0, 0.0, 0.0, 0.0, 4);
	check(near(std::fabs(d[5]), LeaderWam8g::wristLimitLeast()), "vibration: within the wrist's limit, whatever its own most");
	{
		int at = -1;  // the guard measures against what a joint can be given: here the limit, not the most
		for (int i = 0; i < 400 && at < 0; ++i) {
			play(6.0 * std::sin(2.0 * M_PI * 125.0 * 0.002 * i + 0.4), 0.0, 0.0, 0.0, 1);
			if (p.leader.wristVibrationTripped()) at = i;
		}
		check(at > 50 && at < 150 && p.leader.getWristVibrationTrips() == 1, "guard: a tone that stays at a wrist limit under the most trips it too");
	}
	p.leader.setWristLimit(4.5);
	quiet();
	p.leader.setWristVibration(9.0, 0.0);
	check(p.leader.getWristVibration() == LeaderWam8g::wristVibrationGainMost() && p.leader.getWristVibrationMost() == LeaderWam8g::wristVibrationMostLeast(),
	      "vibration: the setter keeps the gain and the most to their ranges");

	// the guard: a burst at the most is left alone, a tone that stays is switched off
	p.leader.setWristVibration(1.0, 1.0);
	bool burstOk = true;
	for (int i = 0; i < 20; ++i) {  // 40 ms at the most: a hard hit at a high gain
		d = play((i % 2) ? 30.0 : -30.0, 0.0, 0.0, 0.0, 1);
		burstOk = burstOk && (i < 3 || near(std::fabs(d[5]), 1.0));
	}
	quiet();
	check(burstOk && !p.leader.wristVibrationTripped() && p.leader.getWristVibrationTrips() == 1, "guard: 40 ms at the most: played, not tripped");
	int trippedAt = -1;
	for (int i = 0; i < 400 && trippedAt < 0; ++i) {  // a 125 Hz tone at twice the most, cut off at it
		d = play(6.0 * std::sin(2.0 * M_PI * 125.0 * 0.002 * i + 0.4), 0.0, 0.0, 0.0, 1);
		if (p.leader.wristVibrationTripped()) trippedAt = i;
	}
	printf("    a tone held at the most: switched off after %d ms\n", 2 * trippedAt);
	check(trippedAt > 50 && trippedAt < 150 && p.leader.getWristVibrationTrips() == 2, "guard: a tone that stays at the most: off within 0.3 s, counted once more");
	d = play(3.0, 0.0, 0.0, 0.0, 4);
	check(d.norm() == 0.0, "guard: and it stays off");
	quiet();
	p.leader.setWristVibration(1.0, 1.0);
	d = play(0.3, 0.0, 0.0, 0.0, 4);
	check(about(std::fabs(d[5]), 0.1, 2e-4) && !p.leader.wristVibrationTripped(), "guard: set again, it plays again");

	// like the pulse: nothing with the force channels off, nothing once the packets stop
	rep.vib[0] = 0.3;
	cycles(&p.lem, NULL, 2);
	const double held = std::fabs(leaderTorque.value[5] - rest[5]);
	cycles(&p.lem, NULL, 2);
	check(about(held, 0.1, 2e-4) && leaderTorque.value[5] == rest[5], "vibration: held over two cycles without a packet, then dropped");
	cycles(&p.lem, &p.fem, 4);
	p.leader.setMode(teleop_law::NO_4C);
	cycles(&p.lem, &p.fem, 700);
	const jt8 off = leaderTorque.value;
	rep.vib[0] = 0.0;
	cycles(&p.lem, &p.fem, 4);
	check((leaderTorque.value - off).norm() == 0.0, "vibration: 4C off: none");
	rep.vibOn = 0.0;
	cycles(&p.lem, &p.fem, 4);
	check(!p.leader.wristVibrationArriving() && p.leader.getLinkStats().rejected == rejected, "vibration: switched off at the follower, the tail is gone and the link goes on");
}

void testWristFriction(int port) {
	printf("follower wrist friction feedforward on ports %d/%d\n", port, port + 1);
	QuietPair p(port, 0.0);
	jv8 ljv(0.0);
	ljv[5] = 0.5;   // J6 -> follower J5
	ljv[6] = 0.7;   // J7 -> follower J6, reversed
	ljv[7] = -0.4;  // J8 -> follower J7
	systems::Constant<jv8> lJv(ljv);
	systems::forceConnect(lJv.output, p.leader.wamJVIn);
	Probe<jt7> followerTorque(&p.fem);
	systems::connect(p.follower.wamJPOutput, followerTorque.input);
	const double nm[3] = {0.2, 0.1, 0.05};
	p.follower.setWristFriction(nm);
	cycles(&p.lem, &p.fem, 50);
	for (int i = 4; i < 7; ++i) check(followerTorque.value[i] == 0.0, "wrist friction: nothing unlinked");
	p.leader.tryLink();
	p.follower.tryLink();
	cycles(&p.lem, &p.fem, 50);
	check(near(followerTorque.value[4], teleop_law::frictionFeedforward(0.2, 0.5)) &&
			near(followerTorque.value[5], teleop_law::frictionFeedforward(0.1, -0.7)) &&
			near(followerTorque.value[6], teleop_law::frictionFeedforward(0.05, -0.4)),
			"wrist friction: on J5-J7, the way the leader's wrist turns");
	check(followerTorque.value[4] > 0.19 && followerTorque.value[5] < -0.09, "wrist friction: (nearly all of it at these speeds)");
}

/* Run without arguments: every test, one after the other (several minutes; the
 * links run in real time). With "PART PARTS", for example "2 8": only every
 * eighth test, starting at the second, so that the parts can run side by side. */
int main(int argc, char** argv) {
	setvbuf(stdout, NULL, _IOLBF, 0);
	const int part = argc > 2 ? atoi(argv[1]) : 1, parts = argc > 2 ? atoi(argv[2]) : 1;
	if (part < 1 || part > parts) {
		printf("usage: %s [PART PARTS]\n", argv[0]);
		return 2;
	}
	const std::function<void()> tests[] = {
		[] { testFtTorques(); },
		[] { testFtPair(25654); },
		[] { testHandReflect(25674); },
		[] { testWristFriction(25664); },
		[] { testContactPulse(25684); },
		[] { testHitThrough(25694); },
		[] { testHitWrist(25704); },
		[] { testWristDamper(25714); },
		[] { testForceFast(25744); },
		[] { testArmSupport(25754); },
		[] { testFeedGuard(25734); },
		[] { testVibrationSystem(); },
		[] { testVibration(25724); },
		[] { testWristHold(); },
		[] { runPair(teleop_law::U4, false, 25554); },
		[] { runPair(teleop_law::U6, true, 25564); },
		[] { testFreshReference(25574); },
		[] { testHalt(true, 25584); },
		[] { testHalt(false, 25594); },
		[] { testJ6Friction(25604); },
		[] { testModeOverLink(25614); },
		[] { testAgeReference(25624); },
		[] { testRecording(25634); },
		[] { testEstimatorSystems(); },
		[] { testRealtimeThread(25644); },
	};
	int n = 0;
	for (const auto& test : tests) {
		if (n++ % parts == part - 1) {
			test();
		}
	}
	printf("%d checks, %d failed\n", checks, failures);
	return failures == 0 ? 0 : 1;
}
