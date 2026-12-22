/* follower --ft-inertia without arms: ft_core::ToolInertia by itself, then in
 * FtTorques on the follower's kinematics with a simulated sensor that reads
 * what a gripper of that mass would make it read while the arm moves.
 *
 *   1. The arithmetic: in free motion the inertial reaction and the term
 *      added back cancel, at 1, 3 and 7.5 Hz; a torque from the surroundings
 *      comes through whole, about 60 ms later; a scale other than 1 leaves
 *      the difference; no spike at the start.
 *   2. In FtTorques: with the option off the gripper's inertia is in the
 *      torques, with it on it is all but gone, on the arm joints and the
 *      wrist; a push on top still comes through; without the joint
 *      velocities connected the option does nothing; a live change comes in
 *      without a step.
 */

#include <unistd.h>
#include <cmath>
#include <cstdio>

#include <libconfig.h++>

#include <barrett/math/kinematics.h>
#include <barrett/systems.h>
#include <barrett/systems/kinematics_base.h>
#include <barrett/systems/manual_execution_manager.h>
#include <barrett/units.h>

#include "ft_core.h"
#include "contact_gains.h"
#include "ft_systems.h"
#include "cable_drive_dynamics.h"
#include "models/cable_params_slax_20261112.h"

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

const double T = 0.002;

// ---- 1. the arithmetic -------------------------------------------------------

// A fixed centre-of-mass Jacobian for four joints, 3 x 4 row after row.
const double JC[12] = {0.60, 0.10, -0.20, 0.05,
                       -0.15, 0.70, 0.25, 0.40,
                       0.05, -0.30, 0.45, 0.35};
const double MASS = 1.2;

// M_tool a for the Jacobian above.
void toolInertia(const double* a, double* out) {
	double ac[3] = {0.0, 0.0, 0.0};
	for (int i = 0; i < 3; ++i) {
		for (int j = 0; j < 4; ++j) ac[i] += JC[i * 4 + j] * a[j];
	}
	for (int j = 0; j < 4; ++j) out[j] = MASS * (JC[j] * ac[0] + JC[4 + j] * ac[1] + JC[8 + j] * ac[2]);
}

/* Free motion at `hz`: every joint swings with its own amplitude, the sensor
 * reads minus M_tool a through its 40 Hz low-pass. Returns the rms of the
 * compensated torque over the last second as a fraction of the rms of the
 * same torque through the two low-passes alone (scale 0 leaves that). */
double freeMotion(double hz, double scale) {
	const double amp[4] = {0.02, 0.015, 0.03, 0.025};
	const double k40 = 1.0 - std::exp(-2.0 * M_PI * 40.0 * T);
	ft_core::ToolInertia<4> comp, plain;
	double sensor[4] = {0.0, 0.0, 0.0, 0.0}, sumComp = 0.0, sumPlain = 0.0;
	const double w = 2.0 * M_PI * hz;
	for (int n = 0; n < 2000; ++n) {
		const double t = n * T;
		double v[4], a[4], reaction[4], out[4], outPlain[4];
		for (int j = 0; j < 4; ++j) {
			v[j] = amp[j] * w * std::cos(w * t + 0.4 * j);
			a[j] = -amp[j] * w * w * std::sin(w * t + 0.4 * j);
		}
		toolInertia(a, reaction);
		for (int j = 0; j < 4; ++j) {
			sensor[j] += k40 * (-reaction[j] - sensor[j]);
		}
		comp.step(v, JC, MASS, scale, sensor, out);
		plain.step(v, JC, MASS, 0.0, sensor, outPlain);
		if (n >= 1500) {
			for (int j = 0; j < 4; ++j) {
				sumComp += out[j] * out[j];
				sumPlain += outPlain[j] * outPlain[j];
			}
		}
	}
	return std::sqrt(sumComp / sumPlain);
}

void testArithmetic() {
	printf("the arithmetic\n");
	const double at1 = freeMotion(1.0, 1.0), at3 = freeMotion(3.0, 1.0), at7 = freeMotion(7.5, 1.0);
	printf("       free motion, what is left of the gripper's inertia: %.3f at 1 Hz, %.3f at 3 Hz, %.3f at 7.5 Hz\n", at1, at3, at7);
	check(at1 < 0.03 && at3 < 0.05 && at7 < 0.08, "free motion: the inertial reaction and the term added back cancel at 1, 3 and 7.5 Hz");
	const double low = freeMotion(3.0, 0.8), high = freeMotion(3.0, 1.2);
	check(std::fabs(low - 0.2) < 0.05 && std::fabs(high - 0.2) < 0.05, "scale 0.8 or 1.2: a fifth of it is left, as it should");

	// At rest, a torque from the surroundings steps on.
	ft_core::ToolInertia<4> comp;
	const double zero[4] = {0.0, 0.0, 0.0, 0.0};
	double tau[4] = {0.0, 0.0, 0.0, 0.0}, out[4];
	for (int n = 0; n < 50; ++n) comp.step(zero, JC, MASS, 1.0, tau, out);
	check(out[0] == 0.0 && out[3] == 0.0, "at rest with nothing pushing: nothing");
	const double push[4] = {1.5, -0.8, 0.4, 2.0};
	double at60 = 0.0, largest = 0.0, before = 0.0;
	for (int n = 0; n < 500; ++n) {
		comp.step(zero, JC, MASS, 1.0, push, out);
		largest = std::max(largest, std::fabs(out[3] - before));
		before = out[3];
		if (n == 29) at60 = out[3] / push[3];
	}
	check(at60 > 0.35 && at60 < 0.60, "a push from the surroundings: about half of it there after 60 ms");
	check(std::fabs(out[0] - push[0]) < 1e-3 && std::fabs(out[1] - push[1]) < 1e-3 && std::fabs(out[3] - push[3]) < 1e-3,
			"... and all of it after a second");
	check(largest < 0.06 * push[3], "... coming in smoothly (no step)");

	// Started in motion and under load: no spike.
	ft_core::ToolInertia<4> late;
	const double moving[4] = {0.8, -0.5, 0.3, 1.0};
	late.step(moving, JC, MASS, 1.0, push, out);
	check(std::fabs(out[0] - push[0]) < 1e-12 && std::fabs(out[3] - push[3]) < 1e-12,
			"started while moving and pushed: the first output is the sensor's torque, no spike");
	late.reset();
	late.step(zero, JC, MASS, 1.0, zero, out);
	check(out[0] == 0.0 && out[2] == 0.0, "reset(): from rest again");
}

// ---- 2. in FtTorques ---------------------------------------------------------

typedef units::JointPositions<7>::type jp7;
typedef units::JointVelocities<7>::type jv7;
typedef units::JointTorques<7>::type jt7;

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

/* The joints at time t: at rest until START, then every joint swings about
 * the pose, the swing coming in over half a second. */
const double START = 0.4;
double swingSize = 1.0;  // testContactLever() makes the swing smaller for its second part
jp7 jointsAt(double t) {
	jp7 q;
	q << 0.3, -0.7, 0.4, 1.9, -0.6, 0.5, 0.8;
	if (t > START) {
		const double s = t - START, in = swingSize * (s < 0.5 ? 0.5 - 0.5 * std::cos(M_PI * s / 0.5) : 1.0);
		const double amp[7] = {0.015, 0.02, 0.015, 0.025, 0.03, 0.03, 0.02};
		const double hz[7] = {2.0, 3.0, 4.0, 7.5, 3.0, 5.0, 2.0};
		for (int j = 0; j < 7; ++j) {
			q[j] += in * amp[j] * std::sin(2.0 * M_PI * hz[j] * s);
		}
	}
	return q;
}

/* The joints as signals: positions and velocities, one step of time per
 * execution cycle. */
class Wave : public systems::System {
public:
	Output<jp7> jp;
	Output<jv7> jv;
	explicit Wave(systems::ExecutionManager* em) : System("Wave"), jp(this, &jpValue), jv(this, &jvValue), cycle(0) {
		em->startManaging(*this);
	}
	virtual ~Wave() { this->mandatoryCleanUp(); }
	long cycle;

protected:
	virtual void operate() {
		++cycle;
		const double t = cycle * T, h = 1e-5;
		q = jointsAt(t);
		const jp7 a = jointsAt(t + h), b = jointsAt(t - h);
		for (int j = 0; j < 7; ++j) v[j] = (a[j] - b[j]) / (2.0 * h);
		jpValue->setData(&q);
		jvValue->setData(&v);
	}
	Output<jp7>::Value* jpValue;
	Output<jv7>::Value* jvValue;
	jp7 q;
	jv7 v;
};

/* A sensor before a gripper of the tool's mass on the arm above: its weight,
 * its inertial reaction from the centre of mass's true acceleration (the
 * arm's pose differentiated twice, velocity terms and all), and a push. The
 * sensor's axes are the tool's, its origin the tool's. */
struct GripperSensor : public FtSource {
	math::Kinematics<7> kin;
	ft_core::Tool tool;
	long cycle;
	double pushForce[3];  // N, tool axes: from the surroundings, on the gripper
	// Its accelerometer, here at the centre of mass: it reports gravity minus
	// acceleration (as the real one does), tool axes, plus an offset.
	bool accelAnswers;
	double accelBias[3], accelNow[3];
	// ... or, with accelElsewhere, at accelPoint (tool frame, from its origin):
	// then the gripper's turning is in the force and not in its reading.
	bool accelElsewhere;
	double accelPoint[3];
	int railLeft;  // cycles for which its accelerometer reads its rail, the sign changing every cycle (a hit)
	GripperSensor(const libconfig::Setting& setting, const ft_core::Tool& t) : kin(setting), tool(t), cycle(0), accelAnswers(false),
	                                                                           accelElsewhere(false), railLeft(0) {
		accelPoint[0] = accelPoint[1] = accelPoint[2] = 0.0;
		pushForce[0] = pushForce[1] = pushForce[2] = 0.0;
		accelBias[0] = 0.4;
		accelBias[1] = -0.1;
		accelBias[2] = 0.5;
		accelNow[0] = accelNow[1] = accelNow[2] = 0.0;
	}
	virtual bool pollAccel(double* a) {
		for (int i = 0; i < 3; ++i) a[i] = accelNow[i];
		if (railLeft > 0) {
			const double side = railLeft % 2 == 0 ? 19.6 : -19.6;
			a[0] = side;
			a[1] = -side;
			a[2] = 19.6;
			--railLeft;
		}
		return accelAnswers;
	}
	void pose(double t, double* centre, double* worldFromTool) {
		kin.eval(jointsAt(t), jv7(0.0));
		for (int i = 0; i < 3; ++i) {
			for (int j = 0; j < 3; ++j) worldFromTool[3 * i + j] = gsl_matrix_get(kin.impl->tool->rot_to_world, i, j);
		}
		double c[3];
		ft_core::rotate(worldFromTool, tool.com, c);
		for (int i = 0; i < 3; ++i) centre[i] = gsl_vector_get(kin.impl->tool->origin_pos, i) + c[i];
	}
	/* A point of the tool frame in the world at time t. */
	void point(double t, const double* local, double* out) {
		kin.eval(jointsAt(t), jv7(0.0));
		double r[9], c[3];
		for (int i = 0; i < 3; ++i) {
			for (int j = 0; j < 3; ++j) r[3 * i + j] = gsl_matrix_get(kin.impl->tool->rot_to_world, i, j);
		}
		ft_core::rotate(r, local, c);
		for (int i = 0; i < 3; ++i) out[i] = gsl_vector_get(kin.impl->tool->origin_pos, i) + c[i];
	}
	virtual bool poll(double* f, double* n) {
		++cycle;
		const double t = cycle * T, h = 2e-4;
		double p0[3], p1[3], p2[3], r[9], unused[9];
		pose(t - h, p0, unused);
		pose(t + h, p2, unused);
		pose(t, p1, r);
		double g[3], weight[3], weightTorque[3], reactionWorld[3], reaction[3];
		ft_core::gravityInTool(r, g);
		tool.weight(g, weight, weightTorque);
		for (int i = 0; i < 3; ++i) reactionWorld[i] = -tool.mass * (p0[i] - 2.0 * p1[i] + p2[i]) / (h * h);
		ft_core::rotateBack(r, reactionWorld, reaction);
		for (int i = 0; i < 3; ++i) f[i] = weight[i] + reaction[i] + pushForce[i];
		// gravity minus acceleration: (weight + reaction) / mass
		for (int i = 0; i < 3; ++i) accelNow[i] = (weight[i] + reaction[i]) / tool.mass + accelBias[i];
		if (accelElsewhere) {
			double a0[3], a1[3], a2[3], aw[3], at[3];
			point(t - h, accelPoint, a0);
			point(t + h, accelPoint, a2);
			point(t, accelPoint, a1);
			for (int i = 0; i < 3; ++i) aw[i] = (a0[i] - 2.0 * a1[i] + a2[i]) / (h * h);
			ft_core::rotateBack(r, aw, at);
			for (int i = 0; i < 3; ++i) accelNow[i] = ft_core::GRAVITY * g[i] - at[i] + accelBias[i];
		}
		ft_core::cross(tool.com, f, n);  // every force acts at the centre of mass
		return true;
	}
};

template <typename V>
class Probe : public systems::System, public systems::SingleInput<V> {
public:
	explicit Probe(systems::ExecutionManager* em) : System("Probe"), systems::SingleInput<V>(this) {
		em->startManaging(*this);
	}
	virtual ~Probe() { this->mandatoryCleanUp(); }
	V value;

protected:
	virtual void operate() { value = this->input.getValue(); }
};

void testFtTorques() {
	printf("in FtTorques, on the follower's kinematics\n");
	libconfig::Config config;
	config.readString(FOLLOWER_KINEMATICS);
	ft_core::Tool tool;
	tool.mass = 1.18;
	tool.com[0] = 0.002;
	tool.com[1] = -0.002;
	tool.com[2] = 0.057;
	tool.calibrated = true;

	systems::ManualExecutionManager em(T);
	Wave wave(&em);
	systems::KinematicsBase<7> kinBase(config.lookup("kinematics"));
	systems::connect(wave.jp, kinBase.jpInput);
	systems::connect(wave.jv, kinBase.jvInput);

	// Four copies of the sensor system: off, on, on at 0.8, and on without velocities.
	ft_core::Limits limits;
	GripperSensor sOff(config.lookup("kinematics"), tool), sOn(config.lookup("kinematics"), tool), sLow(config.lookup("kinematics"), tool),
			sBlind(config.lookup("kinematics"), tool);
	FtTorques<7> off(&sOff, tool, limits, T), on(&sOn, tool, limits, T), low(&sLow, tool, limits, T), blind(&sBlind, tool, limits, T);
	FtTorques<7>* all[4] = {&off, &on, &low, &blind};
	Probe<jt7> pOff(&em), pOn(&em), pLow(&em), pBlind(&em);
	Probe<jt7>* probes[4] = {&pOff, &pOn, &pLow, &pBlind};
	for (int k = 0; k < 4; ++k) {
		systems::connect(kinBase.kinOutput, all[k]->kinInput);
		systems::connect(all[k]->output, probes[k]->input);
		all[k]->configureToolInertia(25.0, 50.0);
		if (k != 3) {
			systems::connect(wave.jv, all[k]->jvInput);
		}
	}
	on.setToolInertia(1.0);
	low.setToolInertia(0.8);
	blind.setToolInertia(1.0);
	check(off.getToolInertia() == 0.0 && on.getToolInertia() == 1.0, "off unless asked for");

	// At rest: the zero, then full use of the sensor.
	for (int n = 0; n < 20; ++n) em.runExecutionCycle();
	for (int k = 0; k < 4; ++k) all[k]->startZero(0.1);
	for (int n = 20; n < int(START / T) - 1; ++n) em.runExecutionCycle();
	bool quiet = true;
	for (int j = 0; j < 7; ++j) quiet = quiet && std::fabs(pOn.value[j]) < 1e-6 && std::fabs(pOff.value[j]) < 1e-6;
	check(quiet && on.zerosDone() == 1, "at rest after the zero: nothing, with it or without");

	// The swing, 1.2 s to 3.2 s after the start.
	double sum[4][7] = {{0.0}};
	for (int n = int(START / T) - 1; n < 1800; ++n) {
		em.runExecutionCycle();
		if (n >= 800) {
			for (int k = 0; k < 4; ++k) {
				for (int j = 0; j < 7; ++j) sum[k][j] += probes[k]->value[j] * probes[k]->value[j];
			}
		}
	}
	double rms[4][7];
	for (int k = 0; k < 4; ++k) {
		for (int j = 0; j < 7; ++j) rms[k][j] = std::sqrt(sum[k][j] / 1000.0);
	}
	printf("       free swing, rms of the torques sent on (Nm), J1-J7:\n         left in:  ");
	for (int j = 0; j < 7; ++j) printf(" %.4f", rms[0][j]);
	printf("\n         taken out:");
	for (int j = 0; j < 7; ++j) printf(" %.4f", rms[1][j]);
	printf("\n         at 0.8:   ");
	for (int j = 0; j < 7; ++j) printf(" %.4f", rms[2][j]);
	printf("\n");
	check(off.report().use == 1.0 && rms[0][1] > 0.1 && rms[0][3] > 0.05, "left in: the gripper's inertia is in the torques (over 0.1 Nm on J2)");
	bool gone = true, partly = true, same = true;
	for (int j = 0; j < 7; ++j) {
		gone = gone && rms[1][j] < 0.12 * rms[0][j] + 1e-4;
		partly = partly && rms[2][j] > rms[1][j] && rms[2][j] < 0.4 * rms[0][j] + 1e-4;
		same = same && std::fabs(rms[3][j] - rms[0][j]) < 1e-12;
	}
	check(gone, "taken out: under an eighth of it is left on every joint, the wrist's too");
	check(partly, "at 0.8 of the gripper's mass: more is left, still well under half");
	check(same, "without the joint velocities connected: the option does nothing");

	// A push on the gripper on top of the swing: its mean comes through.
	for (int k = 0; k < 2; ++k) {
		GripperSensor* s = k == 0 ? &sOff : &sOn;
		s->pushForce[0] = 3.0;
		s->pushForce[1] = -2.0;
		s->pushForce[2] = 4.0;
	}
	double mean[2][7] = {{0.0}};
	for (int n = 0; n < 1500; ++n) {
		em.runExecutionCycle();
		if (n >= 500) {
			for (int j = 0; j < 7; ++j) {
				mean[0][j] += pOff.value[j] / 1000.0;
				mean[1][j] += pOn.value[j] / 1000.0;
			}
		}
	}
	bool through = true;
	double largest = 0.0;
	for (int j = 0; j < 7; ++j) {
		through = through && std::fabs(mean[1][j] - mean[0][j]) < 0.02 * std::fabs(mean[0][j]) + 0.005;
		largest = std::max(largest, std::fabs(mean[0][j]));
	}
	check(through && largest > 1.0, "a steady push on the gripper while it swings: the same torques on average with it on");

	// Switched live: what is sent on does not step. The report still holds
	// the torques as they are, which is what `off` sent until now.
	off.setToolInertia(1.0);
	em.runExecutionCycle();
	double jump = 0.0, size = 0.0;
	for (int j = 0; j < 4; ++j) {
		jump = std::max(jump, std::fabs(pOff.value[j] - off.report().jointTorque[j]));
		size = std::max(size, rms[0][j]);
	}
	for (int n = 0; n < 400; ++n) em.runExecutionCycle();
	double late = 0.0;
	for (int j = 0; j < 4; ++j) late = std::max(late, std::fabs(pOff.value[j] - pOn.value[j]));
	check(jump < 0.02 * size && late < 0.02,
			"switched on while it swings: the first cycle is within 2 % of what was sent before, and 0.8 s later it equals the one that was on");
	off.setToolInertia(0.0);
	for (int n = 0; n < 400; ++n) em.runExecutionCycle();
	check(off.getToolInertia() == 0.0, "... and off again");
}

/* The gripper's inertia taken out with the sensor's accelerometer instead
 * (ft_core::AccelInertia, FtTorques::setAccelInertia), and the slow copy for
 * the follower's local force term. */
void testAccelInertia() {
	printf("with the accelerometer, on the follower's kinematics\n");
	libconfig::Config config;
	config.readString(FOLLOWER_KINEMATICS);
	ft_core::Tool tool;
	tool.mass = 1.18;
	tool.com[0] = 0.002;
	tool.com[1] = -0.002;
	tool.com[2] = 0.057;
	tool.calibrated = true;
	ft_core::AccelCal cal;  // as fitted for a sensor that reports gravity minus acceleration: minus its axes
	for (int i = 0; i < 9; ++i) cal.rot[i] = (i % 4 == 0) ? -1.0 : 0.0;
	cal.scale = 1.0;
	cal.mass = tool.mass;
	cal.bias[0] = 0.4;
	cal.bias[1] = -0.1;
	cal.bias[2] = 0.5;
	cal.loaded = true;

	systems::ManualExecutionManager em(T);
	Wave wave(&em);
	systems::KinematicsBase<7> kinBase(config.lookup("kinematics"));
	systems::connect(wave.jp, kinBase.jpInput);
	systems::connect(wave.jv, kinBase.jvInput);
	ft_core::Limits limits;
	// Three copies: nothing taken out; the accelerometer's way; the slow way, with its copy.
	GripperSensor sOff(config.lookup("kinematics"), tool), sAcc(config.lookup("kinematics"), tool), sSlow(config.lookup("kinematics"), tool);
	FtTorques<7> off(&sOff, tool, limits, T), acc(&sAcc, tool, limits, T), slow(&sSlow, tool, limits, T);
	FtTorques<7>* all[3] = {&off, &acc, &slow};
	Probe<jt7> pOff(&em), pAcc(&em), pSlow(&em), pCopy(&em), pNoCopy(&em);
	Probe<jt7>* probes[3] = {&pOff, &pAcc, &pSlow};
	for (int k = 0; k < 3; ++k) {
		systems::connect(kinBase.kinOutput, all[k]->kinInput);
		systems::connect(all[k]->output, probes[k]->input);
		systems::connect(wave.jv, all[k]->jvInput);
		all[k]->configureToolInertia(25.0, 50.0);
	}
	systems::connect(slow.slowOutput, pCopy.input);
	systems::connect(off.slowOutput, pNoCopy.input);
	sAcc.accelAnswers = true;
	check(!acc.hasAccelCal(), "no calibration: none");
	acc.setAccelInertia(1.0);
	check(acc.getAccelInertia() == 0.0, "... and it cannot be switched on without one");
	acc.setAccelCal(cal, 0.05, 20.0);
	acc.setAccelInertia(1.0);
	slow.setToolInertia(1.0);
	slow.setSlowCopy(true);
	check(acc.hasAccelCal() && acc.getAccelInertia() == 1.0 && acc.getToolInertia() == 0.0, "with one: on when asked for");

	for (int n = 0; n < 20; ++n) em.runExecutionCycle();
	for (int k = 0; k < 3; ++k) all[k]->startZero(0.1);
	for (int n = 20; n < int(START / T) - 1; ++n) em.runExecutionCycle();
	bool quiet = true;
	for (int j = 0; j < 7; ++j) quiet = quiet && std::fabs(pAcc.value[j]) < 1e-6;
	check(quiet && acc.report().accelMix > 0.5, "at rest, while it comes in: nothing, whatever the accelerometer's offset");

	// The swing, as in testFtTorques.
	double sum[3][7] = {{0.0}};
	bool copyEqual = true, noCopy = true;
	for (int n = int(START / T) - 1; n < 1800; ++n) {
		em.runExecutionCycle();
		if (n >= 800) {
			for (int k = 0; k < 3; ++k) {
				for (int j = 0; j < 7; ++j) sum[k][j] += probes[k]->value[j] * probes[k]->value[j];
			}
			for (int j = 0; j < 7; ++j) {
				copyEqual = copyEqual && std::fabs(pCopy.value[j] - pSlow.value[j]) < 1e-9;
				noCopy = noCopy && pNoCopy.value[j] == 0.0;
			}
		}
	}
	double rms[3][7];
	for (int k = 0; k < 3; ++k) {
		for (int j = 0; j < 7; ++j) rms[k][j] = std::sqrt(sum[k][j] / 1000.0);
	}
	printf("       free swing, rms of the torques sent on (Nm), J1-J7:\n         left in:           ");
	for (int j = 0; j < 7; ++j) printf(" %.4f", rms[0][j]);
	printf("\n         accelerometer:     ");
	for (int j = 0; j < 7; ++j) printf(" %.4f", rms[1][j]);
	printf("\n         slow path:         ");
	for (int j = 0; j < 7; ++j) printf(" %.4f", rms[2][j]);
	printf("\n");
	bool gone = true;
	for (int j = 0; j < 7; ++j) gone = gone && rms[1][j] < 0.25 * rms[0][j] + 1e-4;
	check(gone && acc.report().accelMix == 1.0, "free swing, fully in: under a quarter of the gripper's inertia is left on every joint");
	check(copyEqual, "the slow copy equals the slow path's own output (switched on together)");
	check(noCopy, "the slow copy is nothing unless asked for");

	// A push from the surroundings at rest in the filters' view: no delay.
	for (int k = 0; k < 2; ++k) {
		GripperSensor* s = k == 0 ? &sOff : &sAcc;
		s->pushForce[0] = 3.0;
		s->pushForce[1] = -2.0;
		s->pushForce[2] = 4.0;
	}
	double worst = 0.0, size = 0.0;
	for (int n = 0; n < 60; ++n) {
		em.runExecutionCycle();
		// what the accelerometer's path adds is the swing's inertia: compare the push's part
		for (int j = 0; j < 4; ++j) size = std::max(size, std::fabs(pOff.value[j]));
	}
	double mean[2][7] = {{0.0}};
	for (int n = 0; n < 1500; ++n) {
		em.runExecutionCycle();
		if (n >= 500) {
			for (int j = 0; j < 7; ++j) {
				mean[0][j] += pOff.value[j] / 1000.0;
				mean[1][j] += pAcc.value[j] / 1000.0;
			}
		}
	}
	// The two differ by the mean of what is left of the swing's inertia (a
	// sixth of several Nm, over a window that is not a whole number of periods).
	bool through = true;
	printf("       a steady push while it swings, mean torques J1-J4: left in %.3f %.3f %.3f %.3f, accelerometer %.3f %.3f %.3f %.3f\n",
			mean[0][0], mean[0][1], mean[0][2], mean[0][3], mean[1][0], mean[1][1], mean[1][2], mean[1][3]);
	for (int j = 0; j < 7; ++j) through = through && std::fabs(mean[1][j] - mean[0][j]) < 0.05 * std::fabs(mean[0][j]) + 0.05;
	check(through && size > 1.0, "a steady push on the gripper while it swings: the same torques on average, within 5 %");
	(void) worst;

	// The accelerometer stops answering: back to the other path (here: nothing taken out) over half a second.
	sAcc.accelAnswers = false;
	for (int n = 0; n < 5; ++n) em.runExecutionCycle();
	check(acc.report().accelMix == 1.0, "a few cycles without a reading: still in");
	for (int n = 0; n < 300; ++n) em.runExecutionCycle();
	double apart = 0.0;
	for (int j = 0; j < 7; ++j) apart = std::max(apart, std::fabs(pAcc.value[j] - pOff.value[j]));
	check(acc.report().accelMix == 0.0 && apart < 1e-9, "the accelerometer silent for 0.6 s: its term is out, the torques are the sensor's own");
	sAcc.accelAnswers = true;
	for (int n = 0; n < 300; ++n) em.runExecutionCycle();
	check(acc.report().accelMix == 1.0, "answering again: back in");
	acc.setAccelInertia(0.0);
	for (int n = 0; n < 300; ++n) em.runExecutionCycle();
	check(acc.report().accelMix == 0.0 && acc.getAccelInertia() == 0.0, "switched off: out");
}

/* The contact level and the gains scaled with it. */
struct FakeGains {
	double v[4];
	double& operator[](size_t i) { return v[i]; }
	double operator[](size_t i) const { return v[i]; }
};
struct FakePid {
	FakeGains kp, kd;
	int sets;
	FakePid() : sets(0) {
		for (int i = 0; i < 4; ++i) {
			kp.v[i] = 100.0 * (i + 1);
			kd.v[i] = i + 1.0;
		}
	}
	const FakeGains& getKp() const { return kp; }
	const FakeGains& getKd() const { return kd; }
	void setKp(const FakeGains& g) { kp = g; ++sets; }
	void setKd(const FakeGains& g) { kd = g; ++sets; }
};

void testContact() {
	printf("the contact level and the gains in contact\n");
	ft_core::ContactLevel level;
	level.configure(2.0, 6.0, 0.2, 0.5, T);
	double f[3] = {0.5, -0.3, 0.2};
	for (int n = 0; n < 500; ++n) level.step(f, true);
	check(level.c == 0.0, "free: nothing");
	// the sensor's zero drifting by 3 N over 100 s
	double worst = 0.0;
	for (int n = 0; n < 50000; ++n) {
		f[2] = 0.2 + 3.0 * n / 50000.0;
		worst = std::max(worst, level.step(f, true));
	}
	check(worst < 1e-3, "the zero drifting by 3 N in 100 s: still nothing");
	// a press of 10 N on top of that
	f[0] += 10.0;
	for (int n = 0; n < 50; ++n) level.step(f, true);
	const double at100 = level.c;
	for (int n = 50; n < 500; ++n) level.step(f, true);
	check(at100 > 0.3 && at100 < 0.5 && level.c > 0.98, "a 10 N press: it comes in over 0.2 s (0.39 after 0.1 s), then full");
	for (int n = 0; n < 5000; ++n) level.step(f, true);
	check(level.c > 0.98 && level.level < 8.0 && level.level > 6.0, "held 10 s: still full, the base has crept 3 N toward it");
	f[0] -= 10.0;
	for (int n = 0; n < 250; ++n) level.step(f, true);
	const double falling = level.c;
	for (int n = 0; n < 2500; ++n) level.step(f, true);
	check(falling > 0.2 && falling < 0.8 && level.c < 0.02, "released: it goes out over 0.5 s");
	f[0] += 10.0;
	for (int n = 0; n < 500; ++n) level.step(f, true);
	for (int n = 0; n < 1500; ++n) level.step(f, false);
	check(level.c < 0.01, "not usable (the accelerometer silent): it falls away whatever the force");

	FakePid pid;
	ContactGains<FakePid, FakeGains> gains;
	gains.step(1.0, 3, T);
	check(pid.sets == 0, "gains: not attached: nothing");
	gains.attach(&pid);
	for (int n = 0; n < 100; ++n) gains.step(1.0, 3, T);
	check(pid.sets == 0 && gains.scale() == 1.0, "gains: factor 1 (the default): the controller is never touched, even in contact");
	gains.setFactor(2.0);
	gains.step(1.0, 3, T);
	check(pid.kp.v[0] < 103.0 && pid.kp.v[0] > 100.0, "gains: factor 2, in contact: the scale moves by 2 % a cycle, no step");
	for (int n = 0; n < 60; ++n) gains.step(1.0, 3, T);
	check(pid.kp.v[0] == 200.0 && pid.kp.v[2] == 600.0 && pid.kd.v[1] == 4.0 && pid.kp.v[3] == 400.0 && pid.kd.v[3] == 4.0 && gains.scale() == 2.0,
			"gains: after 0.1 s kp and kd of the scaled joints are doubled, the others are as they were");
	for (int n = 0; n < 60; ++n) gains.step(0.5, 3, T);
	check(std::fabs(pid.kp.v[1] - 300.0) < 1e-9, "gains: half the level: half the way");
	for (int n = 0; n < 60; ++n) gains.step(0.0, 3, T);
	check(pid.kp.v[0] == 100.0 && pid.kd.v[2] == 3.0 && gains.scale() == 1.0, "gains: out of contact: exactly the gains it started from");
	for (int n = 0; n < 60; ++n) gains.step(1.0, 3, T);
	gains.setFactor(1.0);
	for (int n = 0; n < 60; ++n) gains.step(1.0, 3, T);
	const int setsNow = pid.sets;
	pid.kp.v[0] = 150.0;  // key t, now that it is off
	for (int n = 0; n < 60; ++n) gains.step(1.0, 3, T);
	check(pid.kp.v[0] == 150.0 && pid.sets == setsNow, "gains: switched off in contact: back to its own gains, and they are the controller's again");
	gains.setFactor(5.0);
	check(gains.getFactor() == 2.0, "gains: a factor beyond the most is held to it");

	// kd's own factor (setKdFactor): kp as it was, kd by its own
	{
		FakePid kpid;
		ContactGains<FakePid, FakeGains> kg;
		kg.attach(&kpid);
		kg.setFactor(2.0);
		check(kg.getKdFactor() == 0.0 && kg.kdScale() == 1.0, "kd factor: not set to begin with");
		for (int n = 0; n < 60; ++n) kg.step(1.0, 3, T);
		check(kpid.kd.v[0] == 2.0 && kpid.kd.v[2] == 6.0 && kpid.kp.v[0] == 200.0 && kg.kdScale() == 2.0, "kd factor: not set: kd goes with kp, as before");
		kg.setKdFactor(1.3);
		kg.step(1.0, 3, T);
		check(kpid.kd.v[0] < 2.0 && kpid.kd.v[0] > 1.97 && kpid.kp.v[0] == 200.0, "kd factor: set while in contact: kd moves by 2 % a cycle, no step; kp stays");
		for (int n = 0; n < 60; ++n) kg.step(1.0, 3, T);
		check(std::fabs(kpid.kd.v[0] - 1.3) < 1e-9 && std::fabs(kpid.kd.v[2] - 3.9) < 1e-9 && kpid.kd.v[3] == 4.0 && kpid.kp.v[0] == 200.0 &&
		      kpid.kp.v[2] == 600.0 && kg.scale() == 2.0 && std::fabs(kg.kdScale() - 1.3) < 1e-9,
		      "kd factor 1.3 with kp's at 2: kd of the scaled joints times 1.3, their kp doubled, the others as they were");
		for (int n = 0; n < 60; ++n) kg.step(0.5, 3, T);
		check(std::fabs(kpid.kp.v[1] - 300.0) < 1e-9 && std::fabs(kpid.kd.v[1] - 2.3) < 1e-9, "kd factor: half the level: each half its own way");
		for (int n = 0; n < 60; ++n) kg.step(0.0, 3, T);
		check(kpid.kp.v[0] == 100.0 && kpid.kd.v[0] == 1.0 && kpid.kd.v[2] == 3.0 && kg.kdScale() == 1.0, "kd factor: out of contact: exactly the gains it started from");
		kg.setKdFactor(0.5);
		const bool least = kg.getKdFactor() == 1.0;
		for (int n = 0; n < 60; ++n) kg.step(1.0, 3, T);
		check(least && kpid.kd.v[0] == 1.0 && kpid.kd.v[2] == 3.0 && kpid.kp.v[0] == 200.0, "kd factor: under 1 is held to 1: kd left as it is in contact, kp doubled");
		kg.setKdFactor(7.0);
		const bool most = kg.getKdFactor() == 2.0;
		kg.setKdFactor(0.0);
		for (int n = 0; n < 60; ++n) kg.step(1.0, 3, T);
		check(most && kg.getKdFactor() == 0.0 && kpid.kd.v[0] == 2.0 && kg.kdScale() == 2.0, "kd factor: held to the most; 0: with kp again");
		kg.setKdFactor(1.3);
		for (int n = 0; n < 60; ++n) kg.step(1.0, 3, T);
		kg.setFactor(1.0);
		for (int n = 0; n < 60; ++n) kg.step(1.0, 3, T);
		const int setsThen = kpid.sets;
		for (int n = 0; n < 60; ++n) kg.step(1.0, 3, T);
		check(kpid.kp.v[0] == 100.0 && kpid.kd.v[0] == 1.0 && kpid.sets == setsThen, "kd factor: with kp's factor at 1 it does nothing: the controller's own gains, untouched");
	}

	// the wrist beside it: kp alone, its own level, faster
	FakePid wp;
	ContactGains<FakePid, FakeGains> wg;
	wg.attach(&wp);
	wg.setWristJoints(2, 2);
	for (int n = 0; n < 100; ++n) wg.step(1.0, 2, T, 1.0);
	check(wp.sets == 0 && wg.wristScale() == 1.0 && wg.getWristFactor() == 1.0, "wrist: factor 1 (the default): never touched");
	wg.setWristFactor(1.6);
	wg.step(0.0, 2, T, 1.0);
	check(wp.kp.v[2] > 300.0 && wp.kp.v[2] <= 330.0 + 1e-9 && wp.kp.v[0] == 100.0, "wrist: its level at 1 with the arm's at 0 (a mark): its kp moves by a tenth of its range a cycle");
	for (int n = 0; n < 10; ++n) wg.step(0.0, 2, T, 1.0);
	check(std::fabs(wp.kp.v[2] - 480.0) < 1e-9 && std::fabs(wp.kp.v[3] - 640.0) < 1e-9 && wp.kd.v[2] == 3.0 && wp.kd.v[3] == 4.0 && wp.kp.v[0] == 100.0 &&
	      wp.kp.v[1] == 200.0 && wp.kd.v[0] == 1.0,
	      "wrist: within 20 ms kp of its two joints is times 1.6; their kd and the arm's gains are as they were");
	wg.setFactor(2.0);
	for (int n = 0; n < 60; ++n) wg.step(1.0, 2, T, 1.0);
	check(wp.kp.v[0] == 200.0 && wp.kd.v[1] == 4.0 && std::fabs(wp.kp.v[2] - 480.0) < 1e-9 && wp.kd.v[2] == 3.0, "wrist: with the arm's factor on as well: each its own");
	for (int n = 0; n < 60; ++n) wg.step(1.0, 2, T);
	check(std::fabs(wp.kp.v[2] - 480.0) < 1e-9, "wrist: no level of its own given: the arm's");
	for (int n = 0; n < 60; ++n) wg.step(0.0, 2, T, 0.0);
	check(wp.kp.v[2] == 300.0 && wp.kp.v[3] == 400.0 && wp.kp.v[0] == 100.0 && wg.wristScale() == 1.0, "wrist: out of contact: exactly the gains it started from");
	wg.setWristFactor(9.0);
	check(wg.getWristFactor() == 2.0, "wrist: a factor beyond the most is held to it");
	wg.setWristFactor(1.0);
	wg.setFactor(1.0);
	for (int n = 0; n < 60; ++n) wg.step(1.0, 2, T, 1.0);
	const int wsets = wp.sets;
	wp.kp.v[2] = 333.0;
	for (int n = 0; n < 20; ++n) wg.step(1.0, 2, T, 1.0);
	check(wp.kp.v[2] == 333.0 && wp.sets == wsets, "wrist: both factors back at 1: the controller's gains are its own again");
}

/* The gripper's turning in FtTorques (ft_core::ContactSignals): the
 * accelerometer sits in the sensor, the centre of mass a lever beyond it, and
 * the wrist swings. With the lever in the calibration the contact level stays
 * out; a push is marked as an onset, with its direction on the wrist. */
void testContactLever() {
	printf("the gripper's turning in the contact level and the contact onset, in FtTorques\n");
	libconfig::Config config;
	config.readString(FOLLOWER_KINEMATICS);
	ft_core::Tool tool;
	tool.mass = 1.18;
	tool.com[0] = 0.002;
	tool.com[1] = -0.002;
	tool.com[2] = 0.057;
	tool.calibrated = true;
	ft_core::AccelCal plain;
	for (int i = 0; i < 9; ++i) plain.rot[i] = (i % 4 == 0) ? -1.0 : 0.0;
	plain.scale = 1.0;
	plain.mass = tool.mass;
	plain.bias[0] = 0.4;
	plain.bias[1] = -0.1;
	plain.bias[2] = 0.5;
	plain.loaded = true;
	ft_core::AccelCal lever = plain;
	lever.leverMass = tool.mass;
	lever.lever[0] = 0.0;
	lever.lever[1] = 0.027;
	lever.lever[2] = 0.099;
	lever.haveLever = true;

	systems::ManualExecutionManager em(T);
	Wave wave(&em);
	systems::KinematicsBase<7> kinBase(config.lookup("kinematics"));
	systems::connect(wave.jp, kinBase.jpInput);
	systems::connect(wave.jv, kinBase.jvInput);
	ft_core::Limits limits;
	GripperSensor sPlain(config.lookup("kinematics"), tool), sLever(config.lookup("kinematics"), tool), sOff(config.lookup("kinematics"), tool);
	FtTorques<7> without(&sPlain, tool, limits, T), with(&sLever, tool, limits, T), off(&sOff, tool, limits, T);
	FtTorques<7>* all[3] = {&without, &with, &off};
	GripperSensor* sensors[3] = {&sPlain, &sLever, &sOff};
	Probe<jt7> p0(&em), p1(&em), p2(&em);
	Probe<jt7>* probes[3] = {&p0, &p1, &p2};
	for (int k = 0; k < 3; ++k) {
		systems::connect(kinBase.kinOutput, all[k]->kinInput);
		systems::connect(all[k]->output, probes[k]->input);
		systems::connect(wave.jv, all[k]->jvInput);
		sensors[k]->accelAnswers = true;
		sensors[k]->accelElsewhere = true;
		for (int i = 0; i < 3; ++i) sensors[k]->accelPoint[i] = tool.com[i] - lever.lever[i];
	}
	without.setAccelCal(plain, 0.05, 20.0);
	with.setAccelCal(lever, 0.05, 20.0);
	off.setAccelCal(lever, 0.05, 20.0);
	off.setContactLever(false);
	check(!without.hasLever() && with.hasLever() && with.getContactLever() && !off.getContactLever(), "the lever: from the calibration, on unless switched off");

	for (int n = 0; n < 20; ++n) em.runExecutionCycle();
	for (int k = 0; k < 3; ++k) all[k]->startZero(0.1);
	// the swing of testFtTorques: the wrist's joints at 3, 5 and 2 Hz
	double worst[3] = {0.0, 0.0, 0.0}, force[3] = {0.0, 0.0, 0.0}, turn = 0.0;
	for (int n = 20; n < 2500; ++n) {
		em.runExecutionCycle();
		if (n >= 1000) {
			for (int k = 0; k < 3; ++k) {
				worst[k] = std::max(worst[k], all[k]->report().contact);
				force[k] = std::max(force[k], all[k]->report().contactForce);
			}
			turn = std::max(turn, with.report().turnForce);
		}
	}
	printf("       wrist swinging in free air: the level's force up to %.2f N without the lever, %.2f N with it (turning term up to %.2f N);\n"
	       "       contact level up to %.3f and %.3f\n", force[0], force[1], turn, worst[0], worst[1]);
	check(turn > 2.0 && force[0] > 2.0, "(the swing puts 2 N and more of turning in the force)");
	check(force[1] < 0.35 * force[0] && worst[1] < 0.01, "with the lever the level's force is a third of it or less, and no contact level");
	check(worst[2] == worst[0] && force[2] == force[0], "switched off: exactly as without the lever");
	check(with.report().onsets == 0.0 && without.report().onsets == 0.0, "no onset in free motion");

	// a push during that swing: the level comes in, but the onset's mark needs
	// 3 N more than the turning term, and the 0.2 s before it calm
	sLever.pushForce[0] = 0.8 * turn;
	for (int n = 0; n < 150; ++n) em.runExecutionCycle();
	check(with.report().onsets == 0.0 && with.report().contact > 0.3, "a push smaller than the turning term, during the swing: the level comes in, no onset");
	check(without.report().onsets == 0.0, "without the lever in the calibration: never an onset");

	// The onset, on a quarter of that swing: a push across the tool's axis,
	// then one along it.
	swingSize = 0.25;
	{
		systems::ManualExecutionManager em2(T);
		Wave wave2(&em2);
		systems::KinematicsBase<7> kinBase2(config.lookup("kinematics"));
		systems::connect(wave2.jp, kinBase2.jpInput);
		systems::connect(wave2.jv, kinBase2.jvInput);
		GripperSensor sensor(config.lookup("kinematics"), tool);
		FtTorques<7> ft(&sensor, tool, limits, T);
		Probe<jt7> probe(&em2);
		systems::connect(kinBase2.kinOutput, ft.kinInput);
		systems::connect(ft.output, probe.input);
		systems::connect(wave2.jv, ft.jvInput);
		sensor.accelAnswers = true;
		sensor.accelElsewhere = true;
		for (int i = 0; i < 3; ++i) sensor.accelPoint[i] = tool.com[i] - lever.lever[i];
		ft.setAccelCal(lever, 0.05, 20.0);
		for (int n = 0; n < 20; ++n) em2.runExecutionCycle();
		ft.startZero(0.1);
		for (int n = 20; n < 1500; ++n) em2.runExecutionCycle();
		const ft_core::Report& rep = ft.report();
		check(rep.onsets == 0.0 && rep.turnForce > 0.5 && rep.turnForce < 4.0, "a quarter of the swing: no onset in free motion");
		sensor.pushForce[0] = 12.0;
		for (int n = 0; n < 150; ++n) em2.runExecutionCycle();
		const double across = ft_core::norm(rep.onsetWrist);
		check(rep.onsets == 1.0 && rep.contact > 0.5, "a 12 N push across the tool's axis: one onset");
		printf("       its shares on J5-J7: %.2f %.2f %.2f; approach speed %.3f m/s; turning term %.1f N\n", rep.onsetWrist[0], rep.onsetWrist[1],
		       rep.onsetWrist[2], rep.onsetSpeed, rep.turnForce);
		check(across > 0.6 && across <= 1.0 + 1e-9, "its direction on the wrist: most of a full share (it acts at the fingertip)");
		sensor.pushForce[0] = 0.0;
		for (int n = 0; n < 1500; ++n) em2.runExecutionCycle();
		check(rep.onsets == 1.0, "letting go: no onset");
		sensor.pushForce[2] = -12.0;
		for (int n = 0; n < 150; ++n) em2.runExecutionCycle();
		check(rep.onsets == 2.0 && ft_core::norm(rep.onsetWrist) < 0.15, "a push along the tool's axis: an onset with next to no share on the wrist");
		check(rep.onsetsFast == 0.0 && ft.getContactOnsetFast() == 0.0, "the fast trigger is off unless asked for: none of the onsets is its own");
	}
	// The fast trigger (setContactOnsetFast): a hard push, 30 N within one
	// cycle, with it and without, on the same motion.
	{
		int marked[2] = {-1, -1};
		double fastCount[2] = {0.0, 0.0}, share[2] = {0.0, 0.0};
		for (int which = 0; which < 2; ++which) {
			systems::ManualExecutionManager em3(T);
			Wave wave3(&em3);
			systems::KinematicsBase<7> kinBase3(config.lookup("kinematics"));
			systems::connect(wave3.jp, kinBase3.jpInput);
			systems::connect(wave3.jv, kinBase3.jvInput);
			GripperSensor sensor(config.lookup("kinematics"), tool);
			FtTorques<7> ft(&sensor, tool, limits, T);
			Probe<jt7> probe(&em3);
			systems::connect(kinBase3.kinOutput, ft.kinInput);
			systems::connect(ft.output, probe.input);
			systems::connect(wave3.jv, ft.jvInput);
			sensor.accelAnswers = true;
			sensor.accelElsewhere = true;
			for (int i = 0; i < 3; ++i) sensor.accelPoint[i] = tool.com[i] - lever.lever[i];
			ft.setAccelCal(lever, 0.05, 20.0);
			ft.setContactOnsetFast(which == 1 ? 99.0 : 0.0);  // held to its range
			if (which == 1) {
				ft.setContactOnsetFast(ft_core::FastOnset::onDefault());
			}
			for (int n = 0; n < 20; ++n) em3.runExecutionCycle();
			ft.startZero(0.1);
			for (int n = 20; n < 1500; ++n) em3.runExecutionCycle();
			const ft_core::Report& rep = ft.report();
			const double before = rep.onsets;
			sensor.pushForce[0] = 30.0;
			for (int n = 0; n < 150; ++n) {
				em3.runExecutionCycle();
				if (marked[which] < 0 && rep.onsets > before) marked[which] = n;
			}
			fastCount[which] = rep.onsetsFast;
			share[which] = ft_core::norm(rep.onsetWrist);
			if (which == 1) {
				check(ft.getContactOnsetFast() == ft_core::FastOnset::onDefault() && rep.onsets == before + 1.0,
				      "the fast trigger on (6 N): a 30 N push is still one onset");
			}
		}
		printf("       a 30 N push within one cycle: marked %d cycles after it by the onset alone, %d with the fast trigger\n", marked[0], marked[1]);
		check(marked[0] >= 1 && marked[1] >= 0 && marked[1] < marked[0] && fastCount[0] == 0.0 && fastCount[1] == 1.0,
		      "... marked sooner than without it, and counted as the fast trigger's");
		check(share[1] > 0.6 && share[1] <= 1.0 + 1e-9, "... with its direction on the wrist, as the onset's");
	}
	swingSize = 1.0;
}

/* --ff-friction-contact in the cable model's system: two copies on the same
 * motion, one told to keep none of the friction share in contact, and the
 * level written where the follower's loop writes it. */
/* A hit let through, in FtTorques: three sensors on the same arm and the same
 * tap; one system as it always was, one with the whole fast chain, one with
 * half of it. */
void testHitThrough() {
	printf("a hit let through, in FtTorques\n");
	libconfig::Config config;
	config.readString(FOLLOWER_KINEMATICS);
	ft_core::Tool tool;
	tool.mass = 1.18;
	tool.com[0] = 0.002;
	tool.com[1] = -0.002;
	tool.com[2] = 0.057;
	tool.calibrated = true;
	ft_core::AccelCal lever;
	for (int i = 0; i < 9; ++i) lever.rot[i] = (i % 4 == 0) ? -1.0 : 0.0;
	lever.scale = 1.0;
	lever.mass = tool.mass;
	lever.bias[0] = 0.4;
	lever.bias[1] = -0.1;
	lever.bias[2] = 0.5;
	lever.loaded = true;
	lever.leverMass = tool.mass;
	lever.lever[0] = 0.0;
	lever.lever[1] = 0.027;
	lever.lever[2] = 0.099;
	lever.haveLever = true;

	swingSize = 0.25;
	systems::ManualExecutionManager em(T);
	Wave wave(&em);
	systems::KinematicsBase<7> kinBase(config.lookup("kinematics"));
	systems::connect(wave.jp, kinBase.jpInput);
	systems::connect(wave.jv, kinBase.jvInput);
	ft_core::Limits limits;
	GripperSensor s0(config.lookup("kinematics"), tool), s1(config.lookup("kinematics"), tool), s2(config.lookup("kinematics"), tool),
	        s3(config.lookup("kinematics"), tool);
	FtTorques<7> plain(&s0, tool, limits, T), whole(&s1, tool, limits, T), half(&s2, tool, limits, T), held(&s3, tool, limits, T);
	FtTorques<7>* all[4] = {&plain, &whole, &half, &held};
	GripperSensor* sensors[4] = {&s0, &s1, &s2, &s3};
	Probe<jt7> p0(&em), p1(&em), p2(&em), p3(&em);
	Probe<jt7>* probes[4] = {&p0, &p1, &p2, &p3};
	for (int k = 0; k < 4; ++k) {
		systems::connect(kinBase.kinOutput, all[k]->kinInput);
		systems::connect(all[k]->output, probes[k]->input);
		systems::connect(wave.jv, all[k]->jvInput);
		sensors[k]->accelAnswers = true;
		sensors[k]->accelElsewhere = true;
		for (int i = 0; i < 3; ++i) sensors[k]->accelPoint[i] = tool.com[i] - lever.lever[i];
		all[k]->setAccelCal(lever, 0.05, 20.0);
		all[k]->setAccelInertia(1.0);
		all[k]->setContactOnsetFast(8.0);
	}
	check(plain.getHitThrough() == 0.0 && plain.getHitWindow() == 0.024 && plain.getHitMost() == 20.0, "the default: off; 24 ms and 20 Nm on J2 once it is asked for");
	whole.setHitThrough(1.0);
	half.setHitThrough(0.5);
	held.setHitThrough(1.0);
	held.setHitMost(2.0);
	whole.setHitThrough(7.0);
	whole.setHitWindow(9.0);
	whole.setHitMost(400.0);
	check(whole.getHitThrough() == 1.0 && whole.getHitWindow() == 0.040 && whole.getHitMost() == 40.0, "share, window and the most are held to their ranges");
	whole.setHitWindow(0.024);
	half.setHitMost(40.0);

	for (int n = 0; n < 20; ++n) em.runExecutionCycle();
	for (int k = 0; k < 4; ++k) all[k]->startZero(0.1);
	bool same = true, shut = true;
	for (int n = 20; n < 1500; ++n) {
		em.runExecutionCycle();
		for (int j = 0; j < 7; ++j) same = same && p1.value[j] == p0.value[j] && p2.value[j] == p0.value[j];
		shut = shut && whole.report().hit == 0.0 && whole.report().hitTorque == 0.0;
	}
	check(same && shut && whole.report().hits == 0.0, "free motion: the gate stays shut and the torques are exactly those without it");

	// the tap: 30 N along the tool's axis for three cycles, then 8 N held
	double sum[4][4], peak[4][4], hit[4] = {0.0, 0.0, 0.0, 0.0}, most = 0.0, mostHeld[4] = {0.0, 0.0, 0.0, 0.0};
	for (int k = 0; k < 4; ++k) {
		for (int j = 0; j < 4; ++j) sum[k][j] = peak[k][j] = 0.0;
	}
	const jt7 level = p0.value;
	bool wristSame = true, halfway = true;
	int openCycles = 0, firstOpen = -1, markAt = -1;
	for (int n = 0; n < 60; ++n) {
		for (int k = 0; k < 4; ++k) sensors[k]->pushForce[2] = n < 3 ? -30.0 : -8.0;
		em.runExecutionCycle();
		if (markAt < 0 && whole.report().onsets > 0.0) markAt = n;
		if (whole.report().hit > 0.0) {
			++openCycles;
			if (firstOpen < 0) firstOpen = n;
		}
		for (int k = 0; k < 4; ++k) {
			for (int j = 0; j < 4; ++j) {
				const double d = probes[k]->value[j] - level[j];
				if (n < 6) sum[k][j] += d;
				if (std::fabs(d) > std::fabs(peak[k][j])) peak[k][j] = d;
			}
			hit[k] = std::max(hit[k], all[k]->report().hit);
		}
		for (int j = 4; j < 7; ++j) wristSame = wristSame && p1.value[j] == p0.value[j] && p2.value[j] == p0.value[j] && p3.value[j] == p0.value[j];
		for (int j = 0; j < 4; ++j) {
			// half the share: half of what the whole adds (neither is at its bound here)
			halfway = halfway && std::fabs((p2.value[j] - p0.value[j]) - 0.5 * (p1.value[j] - p0.value[j])) < 1e-9;
			mostHeld[j] = std::max(mostHeld[j], std::fabs(p3.value[j] - p0.value[j]));
		}
		most = std::max(most, whole.report().hitTorque);
	}
	// the joint the tap loads most
	int jm = 0;
	for (int j = 1; j < 4; ++j) {
		if (std::fabs(peak[1][j]) > std::fabs(peak[1][jm])) jm = j;
	}
	printf("       a 30 N tap of 6 ms: marked in its cycle %d, gate open from cycle %d for %d cycles; J%d over the first 12 ms:\n"
	       "       %.3f Nm s x 1e3 as it was, %.3f with the hit let through (%.1f times); the most it added to a joint: %.2f Nm\n",
	       markAt, firstOpen, openCycles, jm + 1, 2.0 * sum[0][jm], 2.0 * sum[1][jm], sum[1][jm] / sum[0][jm], most);
	check(markAt >= 0 && markAt <= 1 && firstOpen == markAt, "the tap is marked in its first or second cycle, and the gate opens in that same cycle");
	check(whole.report().onsetsFast == 1.0, "(by the fast trigger)");
	check(openCycles == 12 + 5 && hit[1] == 1.0 && hit[2] == 0.5 && hit[0] == 0.0, "open for its 24 ms and fading for 10 (17 cycles); the share is what was asked");
	check(sum[1][jm] / sum[0][jm] > 2.0 && std::fabs(sum[1][jm]) > std::fabs(sum[0][jm]), "the most loaded joint gets more than twice the impulse in the first 12 ms");
	check(std::fabs(peak[1][jm]) > 1.5 * std::fabs(peak[0][jm]), "... and its largest torque is more than half again as large");
	check(halfway, "half the share adds half of it, cycle by cycle");
	check(wristSame, "the wrist's torques are exactly as without it");
	check(mostHeld[1] <= 2.0 + 1e-9 && mostHeld[0] <= 1.2 + 1e-9 && mostHeld[2] <= 1.0 + 1e-9 && mostHeld[3] <= 0.5 + 1e-9 && most > 2.0,
	      "held to 2 Nm on J2: no joint gets more than its share of that (1.2, 2, 1, 0.5 Nm), where the tap alone would add more");
	same = true;
	for (int n = 0; n < 200; ++n) {
		em.runExecutionCycle();
		for (int j = 0; j < 7; ++j) same = same && p1.value[j] == p0.value[j] && p2.value[j] == p0.value[j] && p3.value[j] == p0.value[j];
	}
	check(same && whole.report().hit == 0.0 && whole.report().hits == 1.0, "after it, held at 8 N: shut, and the torques exactly those without it again");
	// the lever switched off: nothing marks a contact, so nothing opens
	for (int k = 0; k < 4; ++k) sensors[k]->pushForce[2] = 0.0;
	for (int n = 0; n < 600; ++n) em.runExecutionCycle();
	whole.setContactLever(false);
	for (int n = 0; n < 200; ++n) em.runExecutionCycle();
	double open = 0.0;
	for (int n = 0; n < 40; ++n) {
		for (int k = 0; k < 4; ++k) sensors[k]->pushForce[2] = n < 3 ? -30.0 : -8.0;
		em.runExecutionCycle();
		open = std::max(open, whole.report().hit);
	}
	check(open == 0.0 && half.report().hits == 2.0, "the lever switched off: no mark, so the gate stays shut (the others open again)");
	swingSize = 1.0;

	// the share in the packet's flags
	using namespace teleop_link;
	bool trip = true;
	for (int n = 0; n <= 255; ++n) trip = trip && std::fabs(unpackHit(packHit(n / 255.0)) - n / 255.0) < 1e-12;
	check(trip && packHit(0.0) == 0u && unpackHit(FLAG_LINKED | FLAG_MEASURED_ARM | FLAG_MEASURED_WRIST) == 0.0 &&
	      (packHit(1.0) & (FLAG_LINKED | FLAG_MEASURED_ARM | FLAG_MEASURED_WRIST)) == 0u && unpackHit(packHit(3.0)) == 1.0 &&
	      unpackHit(packHit(-1.0)) == 0.0,
	      "the share in the packet's flags: 0..1 in 255 steps, beside the three flags, held to its range");
}

/* The accelerometer held at its rail, the gripper's own stop and the wrist's
 * share of a hit, in FtTorques: six sensors on the same arm, the same tap and
 * the same seven cycles of an accelerometer going from rail to rail. */
void testHitMore() {
	printf("the accelerometer at its rail, the gripper's stop and the wrist's share, in FtTorques\n");
	libconfig::Config config;
	config.readString(FOLLOWER_KINEMATICS);
	ft_core::Tool tool;
	tool.mass = 1.18;
	tool.com[0] = 0.002;
	tool.com[1] = -0.002;
	tool.com[2] = 0.057;
	tool.calibrated = true;
	ft_core::AccelCal lever;
	for (int i = 0; i < 9; ++i) lever.rot[i] = (i % 4 == 0) ? -1.0 : 0.0;
	lever.scale = 1.0;
	lever.mass = tool.mass;
	lever.bias[0] = 0.4;
	lever.bias[1] = -0.1;
	lever.bias[2] = 0.5;
	lever.loaded = true;
	lever.leverMass = tool.mass;
	lever.lever[0] = 0.0;
	lever.lever[1] = 0.027;
	lever.lever[2] = 0.099;
	lever.haveLever = true;

	swingSize = 0.25;
	systems::ManualExecutionManager em(T);
	Wave wave(&em);
	systems::KinematicsBase<7> kinBase(config.lookup("kinematics"));
	systems::connect(wave.jp, kinBase.jpInput);
	systems::connect(wave.jv, kinBase.jvInput);
	ft_core::Limits limits;
	const int N = 6;  // as it was; held; held + the stop; held + half the stop; the wrist's share; the stop asked for without the hold
	std::vector<GripperSensor*> sensors;
	std::vector<FtTorques<7>*> ft;
	std::vector<Probe<jt7>*> probes;
	for (int k = 0; k < N; ++k) {
		sensors.push_back(new GripperSensor(config.lookup("kinematics"), tool));
		ft.push_back(new FtTorques<7>(sensors[k], tool, limits, T));
		probes.push_back(new Probe<jt7>(&em));
		systems::connect(kinBase.kinOutput, ft[k]->kinInput);
		systems::connect(ft[k]->output, probes[k]->input);
		systems::connect(wave.jv, ft[k]->jvInput);
		sensors[k]->accelAnswers = true;
		sensors[k]->accelElsewhere = true;
		for (int i = 0; i < 3; ++i) sensors[k]->accelPoint[i] = tool.com[i] - lever.lever[i];
		ft[k]->setAccelCal(lever, 0.05, 20.0);
		ft[k]->setAccelInertia(1.0);
		ft[k]->setContactOnsetFast(8.0);
		ft[k]->setHitMost(40.0);
	}
	check(ft[0]->getAccelHold() == 0.0 && ft[0]->getHitWrist() == 0.0 && ft[0]->getHitInertia() == 0.0, "the defaults: no hold, no share for the wrist, no stop");
	for (int k = 1; k <= 3; ++k) ft[k]->setAccelHold(0.010);
	ft[2]->setHitInertia(1.0);
	ft[3]->setHitInertia(0.5);
	ft[4]->setHitWrist(1.0);
	ft[5]->setHitInertia(1.0);  // no hold: it has nothing to stand in for
	ft[1]->setAccelHold(9.0);
	check(ft[1]->getAccelHold() == 0.050, "the hold is held to 50 ms");
	ft[1]->setAccelHold(0.010);
	const jt7 *out[6];
	for (int k = 0; k < N; ++k) out[k] = &probes[k]->value;

	for (int n = 0; n < 20; ++n) em.runExecutionCycle();
	for (int k = 0; k < N; ++k) ft[k]->startZero(0.1);
	bool same = true;
	for (int n = 20; n < 1500; ++n) {
		em.runExecutionCycle();
		for (int k = 1; k < N; ++k) {
			for (int j = 0; j < 7; ++j) same = same && (*out[k])[j] == (*out[0])[j];
		}
	}
	check(same && ft[1]->report().accelHolds == 0.0 && ft[2]->report().stops == 0.0, "free motion, nothing at the rail: all six give exactly the same torques");

	// the tap: 20 N across the tool's axis and 25 N along it for three cycles, then a third of that held;
	// every accelerometer at its rail for seven cycles from the tap's first
	double junk = 0.0, heldOff = 0.0, stopMost = 0.0, wristMost = 0.0, stopWrist = 0.0, holdSeen = 0.0, hitWrist = 0.0;
	bool halfway = true, armSame = true, noHoldSame = true;
	double impulse[4] = {0.0, 0.0, 0.0, 0.0};
	for (int n = 0; n < 120; ++n) {
		for (int k = 0; k < N; ++k) {
			sensors[k]->pushForce[0] = n < 3 ? 20.0 : 6.0;
			sensors[k]->pushForce[2] = n < 3 ? -25.0 : -8.0;
			if (n == 0) sensors[k]->railLeft = 7;
		}
		em.runExecutionCycle();
		holdSeen = std::max(holdSeen, ft[1]->report().accelHold);
		hitWrist = std::max(hitWrist, ft[4]->report().hitWrist);
		for (int j = 0; j < 7; ++j) {
			const double d = (*out[0])[j] - (*out[1])[j];        // what the rail's readings put in, as read
			const double s = (*out[2])[j] - (*out[1])[j];        // the stop
			const double h = (*out[3])[j] - (*out[1])[j];        // half of it
			if (j < 4) {
				junk = std::max(junk, std::fabs(d));
				stopMost = std::max(stopMost, std::fabs(s));
				impulse[j] += s * T;
				armSame = armSame && (*out[4])[j] == (*out[0])[j];
			} else {
				stopWrist = std::max(stopWrist, std::fabs(s));
				wristMost = std::max(wristMost, std::fabs((*out[4])[j] - (*out[0])[j]));
			}
			halfway = halfway && std::fabs(h - 0.5 * s) < 1e-9;
			noHoldSame = noHoldSame && (*out[5])[j] == (*out[0])[j];
		}
		if (n == 119) {
			for (int j = 0; j < 7; ++j) heldOff = std::max(heldOff, std::fabs((*out[2])[j] - (*out[1])[j]));
		}
	}
	printf("       seven cycles at the rail put up to %.2f Nm on an arm joint as read; the stop adds up to %.2f Nm (%.1f, %.1f, %.1f, %.1f mNm s on J1-J4)\n"
	       "       and up to %.3f Nm on a wrist slot; the wrist's share changes a wrist slot by up to %.3f Nm\n",
	       junk, stopMost, 1e3 * impulse[0], 1e3 * impulse[1], 1e3 * impulse[2], 1e3 * impulse[3], stopWrist, wristMost);
	check(holdSeen == 1.0 && ft[1]->report().accelHolds == 1.0 && junk > 0.3, "at the rail: held once; as read, the readings put torque on the arm joints that the held term does not have");
	check(ft[2]->report().stops == 1.0 && stopMost > 0.2 && stopWrist > 0.0, "the gripper's stop: one pulse at the marked hit, on the arm joints and on the wrist's slots");
	check(halfway, "half its share: half of it, cycle by cycle");
	check(heldOff < 0.02 * stopMost, "it has died away 0.24 s later");
	check(noHoldSame && ft[5]->report().stops == 0.0, "asked for without the hold: nothing, and the torques are exactly as they were");
	check(hitWrist == 1.0 && ft[4]->report().hit == 0.0 && armSame && wristMost > 0.0,
	      "the wrist's share alone: the gate opens, the wrist's slots take the fast chain, and J1-J4 are exactly as they were");
	// the stop within the most: 0.5 Nm on J2
	ft[2]->setHitMost(2.0);
	for (int k = 0; k < N; ++k) {
		sensors[k]->pushForce[0] = sensors[k]->pushForce[2] = 0.0;
	}
	for (int n = 0; n < 700; ++n) em.runExecutionCycle();
	double bound[4] = {0.0, 0.0, 0.0, 0.0};
	for (int n = 0; n < 60; ++n) {
		for (int k = 0; k < N; ++k) {
			sensors[k]->pushForce[2] = n < 3 ? -25.0 : -8.0;
			if (n == 0) sensors[k]->railLeft = 7;
		}
		em.runExecutionCycle();
		for (int j = 0; j < 4; ++j) bound[j] = std::max(bound[j], std::fabs((*out[2])[j] - (*out[1])[j]));
	}
	check(ft[2]->report().stops == 2.0 && bound[0] <= 1.2 + 1e-9 && bound[1] <= 2.0 + 1e-9 && bound[2] <= 1.0 + 1e-9 && bound[3] <= 0.5 + 1e-9,
	      "the stop is within the most as well (2 Nm on J2: 1.2, 2, 1, 0.5)");
	swingSize = 1.0;
	for (int k = 0; k < N; ++k) {
		delete probes[k];
		delete ft[k];
		delete sensors[k];
	}

	using namespace teleop_link;
	check(unpackHitWrist(packHitWrist(0.6)) == 153.0 / 255.0 && unpackHit(packHitWrist(1.0)) == 0.0 && unpackHitWrist(packHit(1.0)) == 0.0 &&
	      (packHitWrist(1.0) & (FLAG_LINKED | FLAG_MEASURED_ARM | FLAG_MEASURED_WRIST)) == 0u,
	      "the wrist's share in the packet's flags: its own eight bits, beside the arm's and the three flags");
}

void testFrictionInContact() {
	printf("the friction feedforward in contact (CableDriveDynamics)\n");
	typedef units::JointAccelerations<7>::type ja7;
	systems::ManualExecutionManager em(T);
	Wave wave(&em);
	systems::ExposedOutput<ja7> accel(ja7(0.0));
	CableDriveDynamics<7> plain(&em, cable_params_slax_20261112::params(), NULL, 4, 0.0, 0.7);
	CableDriveDynamics<7> fading(&em, cable_params_slax_20261112::params(), NULL, 4, 0.0, 0.7);
	fading.setFeedforwardContact(0.0);
	CableDriveDynamics<7>* both[2] = {&plain, &fading};
	Probe<jt7> ffPlain(&em), ffFading(&em), modelPlain(&em), modelFading(&em);
	for (int k = 0; k < 2; ++k) {
		systems::connect(wave.jp, both[k]->jpInput);
		systems::connect(wave.jv, both[k]->jvInput);
		systems::connect(accel.output, both[k]->jaInput);
	}
	systems::connect(plain.feedforwardOutput, ffPlain.input);
	systems::connect(fading.feedforwardOutput, ffFading.input);
	systems::connect(plain.modelOutput, modelPlain.input);
	systems::connect(fading.modelOutput, modelFading.input);
	check(fading.getFeedforwardContact() == 0.0 && plain.getFeedforwardContact() == 1.0, "the part kept in contact: 1 unless set");
	plain.setFeedforwardContact(1.7);
	check(plain.getFeedforwardContact() == 1.0, "a part that is not 0 to 1 is no change");

	auto difference = [&](double* worst, double* friction) {
		*worst = *friction = 0.0;
		const cable_model::Vec4 h = fading.getTerms().hysteresis;
		for (int j = 0; j < 4; ++j) {
			*worst = std::max(*worst, std::fabs(ffPlain.value[j] - ffFading.value[j] - 0.7 * h[j]));
			*friction = std::max(*friction, std::fabs(0.7 * h[j]));
		}
	};
	double same = 0.0, friction = 0.0, apart = 0.0, model = 0.0;
	for (int n = 0; n < 500; ++n) {  // free motion: the level never written, then written as 0
		if (n == 250) fading.contactLevelInput()->store(0.0);
		em.runExecutionCycle();
		for (int j = 0; j < 7; ++j) same = std::max(same, std::fabs(ffPlain.value[j] - ffFading.value[j]));
		friction = std::max(friction, std::fabs(0.7 * fading.getTerms().hysteresis[1]));
	}
	check(same == 0.0 && friction > 0.3, "free motion: the feedforward is the same, friction share and all");
	plain.contactLevelInput()->store(1.0);  // the copy that keeps all of it is not moved by the level
	fading.contactLevelInput()->store(1.0);
	double step = 0.0, before[4];
	for (int j = 0; j < 4; ++j) before[j] = ffPlain.value[j] - ffFading.value[j];
	em.runExecutionCycle();
	for (int j = 0; j < 4; ++j) step = std::max(step, std::fabs(ffPlain.value[j] - ffFading.value[j] - before[j]));
	check(step > 0.0 && step < 0.7 * 3.0 * T / cable_model::CONTACT_FADE_TIME, "the level jumps to 1: the friction share goes out a fiftieth a cycle, no step");
	for (int n = 0; n < 60; ++n) em.runExecutionCycle();
	for (int n = 0; n < 300; ++n) {
		em.runExecutionCycle();
		double w, f;
		difference(&w, &f);
		apart = std::max(apart, w);
		for (int j = 0; j < 4; ++j) model = std::max(model, std::fabs(modelPlain.value[j] - modelFading.value[j]));
	}
	check(apart < 1e-12, "in contact: the feedforward is the other copy's less the whole friction share, nothing else");
	check(model == 0.0, "the model the estimate uses is not touched by it");
	fading.setFeedforwardContact(0.5);
	for (int n = 0; n < 5; ++n) em.runExecutionCycle();
	double half = 0.0;
	{
		const cable_model::Vec4 h = fading.getTerms().hysteresis;
		for (int j = 0; j < 4; ++j) half = std::max(half, std::fabs(ffPlain.value[j] - ffFading.value[j] - 0.35 * h[j]));
	}
	check(half < 1e-12, "half kept: half the share out");
	fading.contactLevelInput()->store(0.0);  // released, or the link lost
	for (int n = 0; n < 60; ++n) em.runExecutionCycle();
	same = 0.0;
	for (int j = 0; j < 7; ++j) same = std::max(same, std::fabs(ffPlain.value[j] - ffFading.value[j]));
	check(same == 0.0, "out of contact again: after 0.1 s the feedforward is whole");
}

/* The feedforward's friction at rest (CableDriveDynamics, cable_model::STILL_*): after a move the arm stands, and the
 * friction of that move is no longer fed forward; the estimate keeps it. */
void testFrictionAtRest() {
	printf("the friction feedforward at rest (CableDriveDynamics)\n");
	typedef units::JointAccelerations<7>::type ja7;
	systems::ManualExecutionManager em(T);
	jp7 start(0.0);
	start[1] = -1.0; start[3] = 1.5;
	systems::ExposedOutput<jp7> pos(start);
	systems::ExposedOutput<jv7> vel(jv7(0.0));
	systems::ExposedOutput<ja7> accel(ja7(0.0));
	CableDriveDynamics<7> dyn(&em, cable_params_slax_20261112::params(), NULL, 4, 0.0, 0.7);
	dyn.setFeedforwardRest(0.7);
	systems::connect(pos.output, dyn.jpInput);
	systems::connect(vel.output, dyn.jvInput);
	systems::connect(accel.output, dyn.jaInput);
	Probe<jt7> ff(&em), model(&em);
	systems::connect(dyn.feedforwardOutput, ff.input);
	systems::connect(dyn.modelOutput, model.input);
	jp7 q = start;
	auto run = [&](int n, double rate) {  // n cycles, J1 and J3 at `rate` rad/s, J2 and J4 at half of it
		jv7 v(0.0);
		v[0] = rate; v[1] = 0.5 * rate; v[2] = rate; v[3] = 0.5 * rate;
		vel.setValue(v);
		for (int k = 0; k < n; ++k) {
			for (int j = 0; j < 4; ++j) q[j] += v[j] * T;
			pos.setValue(q);
			em.runExecutionCycle();
		}
	};
	run(500, 0.4);  // a move of 0.2 rad, like the one to the sync pose
	const jt7 ffMoving = ff.value;
	const cable_model::Vec4 hMoving = dyn.getTerms().hysteresis;
	run(10, 0.0);
	const jt7 ffStopped = ff.value, modelStopped = model.value;
	run(1500, 0.0);  // 3 s still
	double gone = 0.0, kept = 0.0, before = 0.0;
	for (int j = 0; j < 4; ++j) {
		before = std::max(before, std::fabs(ffStopped[j] - ff.value[j]));
		kept = std::max(kept, std::fabs(model.value[j] - modelStopped[j]));
		gone = std::max(gone, std::fabs(dyn.getTerms().hysteresis[j] - hMoving[j]));
	}
	printf("       after a move, 3 s still: the feedforward changed by %.2f Nm at most (the friction share at rest of it went)\n", before);
	check(before > 0.3 && kept < 1e-9 && gone < 1e-9, "3 s still: the friction of the last move is no longer fed forward; the estimate keeps it");
	// what is left: the gravity part and the offsets alone
	double left = 0.0;
	{
		const cable_model::Vec4 f = dyn.getTerms().hysteresisFeedforward;
		for (int j = 0; j < 4; ++j) left = std::max(left, std::fabs(f[j]));
	}
	check(left < 0.01, "... its elements are under 0.01 Nm");
	run(150, 0.0);
	run(1500, 0.02);  // 20 mrad/s for 3 s: 60 mrad of J1 and J3, 30 of J2 and J4, slowly
	double back = 0.0;
	{
		const cable_model::Vec4 f = dyn.getTerms().hysteresisFeedforward, h = dyn.getTerms().hysteresis;
		for (int j = 0; j < 4; ++j) back = std::max(back, std::fabs(f[j] - h[j]) / std::max(std::fabs(hMoving[j]), 1e-9));
	}
	printf("       then a slow move (20 and 10 mrad/s, 3 s): the feedforward's friction within %.2f of the estimate's\n", back);
	check(back < 0.1, "a slow move after it: the help is back (the largest elements slip at 15 mrad)");
	(void) ffMoving;
}

/* The calibration file. */
void testAccelCal() {
	printf("the accelerometer's calibration file\n");
	const char* path = "/tmp/tool_inertia_accel_cal.conf";
	FILE* f = fopen(path, "w");
	fprintf(f, "# test\nscale = 0.9866\nmass = 1.34\nbias_x = 0.455\nbias_y = 0.022\nbias_z = 0.558\n"
	           "rot_xx = 0\nrot_xy = -1\nrot_xz = 0\nrot_yx = 1\nrot_yy = 0\nrot_yz = 0\nrot_zx = 0\nrot_zy = 0\nrot_zz = -1\n");
	fclose(f);
	ft_core::AccelCal cal;
	std::string error;
	check(cal.load(path, &error) && cal.loaded && cal.mass == 1.34 && cal.rot[1] == -1.0 && cal.bias[2] == 0.558,
			"a mirrored set of axes is read");
	const double r[3] = {0.455, 0.022 + 9.81 / 0.9866, 0.558};
	double s[3];
	cal.specificForce(r, s);
	check(std::fabs(s[0] + 9.81) < 1e-9 && std::fabs(s[1]) < 1e-12 && std::fabs(s[2]) < 1e-12, "specific force: offset, scale and axes applied");
	f = fopen(path, "w");
	fprintf(f, "scale = 1\nmass = 1.3\nrot_xx = 1\nrot_xy = 0.2\nrot_xz = 0\nrot_yx = 0\nrot_yy = 1\nrot_yz = 0\nrot_zx = 0\nrot_zy = 0\nrot_zz = 1\n");
	fclose(f);
	ft_core::AccelCal bad;
	check(!bad.load(path, &error) && !bad.loaded, "axes that are not orthonormal are refused");
	f = fopen(path, "w");
	fprintf(f, "scale = 1\nmass = 1.3\n");
	fclose(f);
	ft_core::AccelCal partial;
	check(!partial.load(path, &error), "a file without the axes is refused");
}

/* The gripper's turning in the torques sent (FtTorques::setTurning). */
void testTurning() {
	printf("the gripper's turning in the torques sent, in FtTorques\n");
	libconfig::Config config;
	config.readString(FOLLOWER_KINEMATICS);
	ft_core::Tool tool;
	tool.mass = 1.18;
	tool.com[0] = 0.002;
	tool.com[1] = -0.002;
	tool.com[2] = 0.057;
	tool.calibrated = true;
	ft_core::AccelCal lever;
	for (int i = 0; i < 9; ++i) lever.rot[i] = (i % 4 == 0) ? -1.0 : 0.0;
	lever.scale = 1.0;
	lever.mass = tool.mass;
	lever.bias[0] = 0.4;
	lever.bias[1] = -0.1;
	lever.bias[2] = 0.5;
	lever.loaded = true;
	lever.leverMass = tool.mass;
	lever.lever[0] = 0.0;
	lever.lever[1] = 0.027;
	lever.lever[2] = 0.099;
	lever.haveLever = true;

	const double sizeBefore = swingSize;
	swingSize = 1.0;
	systems::ManualExecutionManager em(T);
	Wave wave(&em);
	systems::KinematicsBase<7> kinBase(config.lookup("kinematics"));
	systems::connect(wave.jp, kinBase.jpInput);
	systems::connect(wave.jv, kinBase.jvInput);
	ft_core::Limits limits;
	const int N = 6;  // as built; the full share; half; the full share with the lever switched off; ... with the accelerometer's term off; ... on the wrist's torques too
	std::vector<GripperSensor*> sensors;
	std::vector<FtTorques<7>*> ft;
	std::vector<Probe<jt7>*> probes;
	for (int k = 0; k < N; ++k) {
		sensors.push_back(new GripperSensor(config.lookup("kinematics"), tool));
		ft.push_back(new FtTorques<7>(sensors[k], tool, limits, T));
		probes.push_back(new Probe<jt7>(&em));
		systems::connect(kinBase.kinOutput, ft[k]->kinInput);
		systems::connect(ft[k]->output, probes[k]->input);
		systems::connect(wave.jv, ft[k]->jvInput);
		sensors[k]->accelAnswers = true;
		sensors[k]->accelElsewhere = true;
		for (int i = 0; i < 3; ++i) sensors[k]->accelPoint[i] = tool.com[i] - lever.lever[i];
		ft[k]->setAccelCal(lever, 0.05, 20.0);
		ft[k]->setAccelInertia(k == 4 ? 0.0 : 1.0);
	}
	check(ft[0]->getTurning() == 0.0, "turning: off unless asked for");
	ft[1]->setTurning(1.0);
	ft[2]->setTurning(0.5);
	ft[3]->setTurning(1.0);
	ft[3]->setContactLever(false);
	ft[4]->setTurning(1.0);
	ft[1]->setTurning(7.0);
	check(ft[1]->getTurning() == 1.0, "turning: the share is held to 1");
	check(ft[1]->getTurningWrist() == 0.0, "turning: on J1-J4's torques alone unless asked for");
	ft[5]->setTurning(1.0);
	ft[5]->setTurningWrist(7.0);
	check(ft[5]->getTurningWrist() == 1.0, "turning: its part on the wrist's torques is held to 1");

	for (int n = 0; n < 20; ++n) em.runExecutionCycle();
	for (int k = 0; k < N; ++k) ft[k]->startZero(0.1);
	// at rest (the swing starts at 0.4 s): the same torques, to the last bit
	bool same = true;
	for (int n = 20; n < 190; ++n) {
		em.runExecutionCycle();
		for (int k = 1; k < 4; ++k) {
			for (int j = 0; j < 7; ++j) same = same && probes[k]->value[j] == probes[0]->value[j];
		}
		for (int j = 0; j < 7; ++j) same = same && probes[5]->value[j] == probes[0]->value[j];
	}
	check(same, "turning: with the arm at rest the torques sent are the same to the last bit, whatever the share");
	// the swing of testFtTorques (every joint, the wrist's at 3, 5 and 2 Hz), free air
	double sum[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, most[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, wrist[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
	bool offSame = true, noAccelSame = true, wristAsBuilt = true, armSame = true;
	for (int n = 190; n < 3000; ++n) {
		em.runExecutionCycle();
		if (n >= 1200) {
			for (int k = 0; k < N; ++k) {
				for (int j = 0; j < 4; ++j) {
					const double v = probes[k]->value[j];
					sum[k] += v * v;
					most[k] = std::max(most[k], std::fabs(v));
				}
				for (int j = 4; j < 7; ++j) wrist[k] += probes[k]->value[j] * probes[k]->value[j];
			}
			for (int j = 0; j < 7; ++j) offSame = offSame && probes[3]->value[j] == probes[0]->value[j];
			for (int j = 4; j < 7; ++j) wristAsBuilt = wristAsBuilt && probes[1]->value[j] == probes[0]->value[j] && probes[2]->value[j] == probes[0]->value[j];
			for (int j = 0; j < 4; ++j) armSame = armSame && probes[5]->value[j] == probes[1]->value[j];
		}
		noAccelSame = noAccelSame && ft[4]->report().turnMix == 0.0;
	}
	const double rms0 = std::sqrt(sum[0] / (4 * 1800)), rms1 = std::sqrt(sum[1] / (4 * 1800)), rms2 = std::sqrt(sum[2] / (4 * 1800));
	printf("       wrist swinging in free air, the torques sent for J1-J4: %.3f Nm rms as built (%.2f at most), %.3f with the turning\n"
	       "       term (%.2f at most), %.3f at half its share; for J5-J7 %.4f Nm rms as built, and %.4f with the term on them too\n",
	       rms0, most[0], rms1, most[1], rms2, std::sqrt(wrist[0] / (3 * 1800)), std::sqrt(wrist[5] / (3 * 1800)));
	check(rms0 > 0.1, "(the swing puts 0.1 Nm rms and more on J1-J4 as built, with nothing touching)");
	// (not all of it is turning: every joint swings here, and the accelerometer's term lags the force)
	check(rms1 < 0.85 * rms0 && most[1] < 0.8 * most[0],
	      "turning: with the full share the torques sent in a free swing are a sixth less or more, their largest a fifth less");
	check(rms2 < rms0 && rms2 > rms1, "turning: half the share lies between");
	check(wristAsBuilt, "turning: J5-J7's torques are as built to the last bit, whatever the share (the term is on J1-J4's alone)");
	check(wrist[5] < wrist[0] && armSame, "turning: with its part on the wrist's torques at 1: less on J5-J7's as well, J1-J4's the same to the last bit");
	check(std::fabs(ft[1]->report().turnMix - 1.0) < 1e-9 && std::fabs(ft[2]->report().turnMix - 0.5) < 1e-9 && ft[0]->report().turnMix == 0.0,
	      "turning: the share is reported (1, 0.5, 0)");
	check(offSame && ft[3]->report().turnMix == 0.0, "turning: with the lever switched off the share does nothing: the torques as built, to the last bit");
	check(noAccelSame, "turning: nor without the accelerometer's term");
	// a push in the swing passes as it does as built
	for (int k = 0; k < 2; ++k) sensors[k]->pushForce[0] = 10.0;
	double d = 0.0, size = 0.0;
	for (int n = 0; n < 400; ++n) {
		em.runExecutionCycle();
		if (n >= 200) {
			for (int j = 0; j < 4; ++j) {
				d = std::max(d, std::fabs((probes[1]->value[j] - probes[0]->value[j])));
				size = std::max(size, std::fabs(probes[0]->value[j]));
			}
		}
	}
	check(size > 2.0 && d < 2.5 * most[0], "turning: a 10 N push during the swing: the same torques but for the turning term");
	swingSize = sizeBefore;
}

}  // namespace

int main() {
	testArithmetic();
	testFtTorques();
	testAccelCal();
	testAccelInertia();
	testContact();
	testContactLever();
	testHitThrough();
	testHitMore();
	testTurning();
	testFrictionInContact();
	testFrictionAtRest();
	printf("\n%d checks, %d failed\n", checks, failures);
	return failures == 0 ? 0 : 1;
}
