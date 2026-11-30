#pragma once

/* The follower's force/torque sensor as a system in its control loop
 * (lib/ft_core.h has the arithmetic and the reasons): each cycle it takes the
 * newest reading, removes the zero and the gripper's weight, and turns the
 * rest, the wrench the surroundings apply to the arm, into the joint torques
 * that wrench causes (Jacobian transpose at libbarrett's tool frame).
 *
 * FtSource is where the readings come from: the Barrett sensor on the
 * follower's bus (lib/ft_barrett.h), or a stand-in in the tests. */

#include <algorithm>
#include <atomic>
#include <string>

#include <gsl/gsl_matrix.h>

#include <barrett/detail/ca_macro.h>
#include <barrett/math/kinematics.h>
#include <barrett/systems/abstract/system.h>
#include <barrett/systems/kinematics_base.h>
#include <barrett/thread/abstract/mutex.h>
#include <barrett/units.h>

#include "ft_core.h"
#include "teleop_link.h"

struct FtSource {
	virtual ~FtSource() {}
	/* Once per control cycle, from the control thread; it must not wait. True
	 * when force (N) and torque (Nm), in the sensor's axes, are a new reading. */
	virtual bool poll(double* force, double* torque) = 0;
	/* Right after poll(), under the same rules: true when accel (m/s^2, the
	 * sensor's axes) is a new reading of the sensor's accelerometer. A source
	 * without one, or not asked for it, never has one. */
	virtual bool pollAccel(double* accel) { (void) accel; return false; }
};

template <size_t DOF>
class FtTorques : public barrett::systems::System, public barrett::systems::KinematicsInput<DOF> {
	BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

public:
	/* The joint torques the surroundings cause through the gripper, times
	 * use(): zero until the sensor is zeroed and answering. */
	Output<jt_type> output;
	/* The same torques by the slow path (the two low-passes and the loop's
	 * acceleration, ToolInertia), whatever `output` carries, times use(): for
	 * the follower's local force term. Zero unless setSlowCopy(true). */
	Output<jt_type> slowOutput;
	/* The joint velocities, for setToolInertia() (may be unconnected: then
	 * it stays off). */
	Input<jv_type> jvInput;

	FtTorques(FtSource* source, const ft_core::Tool& tool, const ft_core::Limits& limits, double period,
	          const std::string& sysName = "FtTorques")
		: System(sysName), barrett::systems::KinematicsInput<DOF>(this), output(this, &outputValue),
		  slowOutput(this, &slowOutputValue), jvInput(this),
		  source(source), period(period), zeroRequest(0), zeroCount(0), readings(0), worstPoll(0.0),
		  inertiaScale(0.0), inertiaLast(1.0), inertiaMix(0.0), slowCopy(false), accelScale(0.0), accelLast(1.0),
		  accelMix(0.0), accelAge(1000000), haveAccel(false), leverWanted(true), fastOn(0.0), hitShare(0.0),
		  hitWindow(ft_core::HitGate::windowDefault()), hitMost(hitMostDefault()), accelHoldCycles(0), hitWristShare(0.0),
		  hitInertiaShare(0.0), turnShare(0.0), turnWrist(0.0), turnMix(0.0), growEscalation(false), growSteps(false), vibOn(false),
		  vibHz(ft_core::Vibration::hzDefault()), vibGate(ft_core::Vibration::gateDefault()) {
		processor.tool = tool;
		processor.limits = limits;
		data.setZero();
		slowData.setZero();
		signals.configure(2.0, 6.0, 0.2, 0.5, period);
		lastAccel[0] = lastAccel[1] = lastAccel[2] = 0.0;
	}
	virtual ~FtTorques() { this->mandatoryCleanUp(); }

	/* Take the zero over the next `seconds` of readings: nothing may touch
	 * the gripper meanwhile. From any thread; zerosDone() counts up when it
	 * is done. */
	void startZero(double seconds) {
		const int n = static_cast<int>(seconds / period + 0.5);
		zeroRequest = n > 0 ? n : 1;
	}
	/* The gripper's own inertial reaction taken out of the torques
	 * (ft_core::ToolInertia): scale 0 is off, 1 the calibrated gripper, more
	 * with something carried. hpOmega, lpOmega: the two corners of the
	 * loop's acceleration (rad/s), which the sensor's torque is then passed
	 * through as well. From any thread; a change between off and on comes in
	 * over half a second. Needs jvInput connected. */
	void configureToolInertia(double hpOmega, double lpOmega) {
		inertia.configure(hpOmega, lpOmega, processor.limits.filterHz, period);
		slowInertia.configure(hpOmega, lpOmega, processor.limits.filterHz, period);
	}
	void setToolInertia(double scale) { inertiaScale = scale > 0.0 ? scale : 0.0; }
	double getToolInertia() const { return inertiaScale; }
	/* slowOutput kept running (from any thread). Needs jvInput connected. */
	void setSlowCopy(bool on) { slowCopy = on; }
	/* The gripper's inertia from the sensor's accelerometer instead
	 * (ft_core::AccelInertia): the calibration before the loop runs; then
	 * scale 0 is off, 1 the calibration's mass (from any thread). While it is
	 * on and the accelerometer answers, `output` is the sensor's torques as
	 * they come plus that term, and setToolInertia()'s path is not used; if
	 * the accelerometer stops answering (ACCEL_STALE cycles without a
	 * reading), `output` goes back to setToolInertia()'s over half a second. */
	void setAccelCal(const ft_core::AccelCal& cal, double highPassHz, double lowPassHz) {
		accelCal = cal;
		accelInertia.configure(highPassHz, lowPassHz, period);
		stop.configure(accelInertia.lowGain(), period);
	}
	/* The accelerometer held out of its term while it is at its rail and for
	 * `seconds` after (ft_core::AccelInertia::setHold), and with that a mark's
	 * speed and direction taken from the gauges and the joint rates alone
	 * (ft_core::ContactSignals::setPlain). 0, the default: off. From any thread. */
	void setAccelHold(double seconds) {
		const double s = seconds > 0.0 ? (seconds > accelHoldMost() ? accelHoldMost() : seconds) : 0.0;
		accelHoldCycles = s > 0.0 ? std::max(1, static_cast<int>(s / period + 0.5)) : 0;
	}
	double getAccelHold() const { return accelHoldCycles * period; }
	static double accelHoldMost() { return 0.050; }  // s
	/* The gripper's turning in the torques sent (follower --ft-turning, the
	 * third number of key A). The accelerometer sits in the sensor and the
	 * gripper's centre of mass a lever beyond it, so when the tool turns the
	 * sensor's force carries the gripper's mass times alpha x r + omega x
	 * (omega x r) that the accelerometer's term does not take out. The contact
	 * signals have that term (ft_core::GripperTurning);
	 * the torques sent to the leader had not, and a brisk swing of the wrist
	 * in free air pushed the leader's arm (1.3 to 3.4 Nm rms on
	 * J1-J3 at gain 0.7, up to 8). With a share s the torques sent get, on top
	 * of the accelerometer's term as it is,
	 *     s Jc^T [ (lever mass - calibration mass) a + turning ]
	 * which at s = 1 is the lever's model in full: the lever's mass on the
	 * accelerometer's acceleration, and the turning term. Replayed on those
	 * recordings it takes a fifth to a half off what a wrist swing
	 * sends, and changes nothing with the wrist still. It needs the lever in
	 * the calibration, the joint rates and the accelerometer's term on. 0, the
	 * default: the torques as they were. From any thread. */
	void setTurning(double share) { turnShare = share > 0.0 ? (share > 1.0 ? 1.0 : share) : 0.0; }
	double getTurning() const { return turnShare; }
	/* ... and how much of that goes on the wrist's own torques, J5 to J7's
	 * (follower --ft-turning-wrist, the fourth number of key A): a part of
	 * setTurning()'s share, 0 to 1. The term is there for the arm: a swing of
	 * the wrist pushed the leader's J1-J3. On the wrist's own torques it took
	 * 6 to 11 % off what a free swing leaves at 3 to 20 Hz (20.0 -> 18.8 and
	 * 15.8 -> 14.0 mNm rms on J6's), and with the gripper holding
	 * something it was 0.42 of J6's torque at 12 Hz and 74 to 107 degrees
	 * behind it (its rates are low-passed twice at 20 Hz): 18 to 44 % of the
	 * negative damping of the wrist's force channel on the leader's J7 in
	 * recorded swings, and at every frequency from 6 to 30 Hz the channel is
	 * smaller and earlier without it. 0, the default: J5 to J7's torques as
	 * they are without the term; J1 to J4's are not touched by this. 1: the
	 * whole share. From any thread. */
	void setTurningWrist(double part) { turnWrist = part > 0.0 ? (part > 1.0 ? 1.0 : part) : 0.0; }
	double getTurningWrist() const { return turnWrist; }
	/* Marks again for a contact that grows (follower --contact-grow, key g;
	 * ft_core::ContactSignals::setGrowth): the escalation (a contact already
	 * marked that goes on to twice as much; it needs the fast trigger) and the
	 * steps (a rise on top of a contact). Both off unless asked for. */
	void setContactGrowth(bool escalation, bool steps) {
		growEscalation = escalation;
		growSteps = steps;
	}
	bool getContactEscalation() const { return growEscalation; }
	bool getContactSteps() const { return growSteps; }
	/* The contact's vibration for the leader's wrist (ft_core::Vibration;
	 * follower --vibration, key v): the wrench's part above `hz` as torques on
	 * J5-J7 and its force along the tool's axis, in report().vib and vibAxial,
	 * for the follower to send in the packet's tail. Off unless switched on;
	 * `output` is never changed by it. gateN: newtons under which nothing is
	 * sent (0: no gate). From any thread. */
	void setVibration(bool on) { vibOn = on; }
	bool getVibration() const { return vibOn; }
	void setVibrationShape(double hz, double gateN) {
		const double lo = ft_core::Vibration::hzLeast(), hi = ft_core::Vibration::hzMost(), most = ft_core::Vibration::gateMost();
		vibHz = hz < lo ? lo : (hz > hi ? hi : hz);
		vibGate = gateN < 0.0 ? 0.0 : (gateN > most ? most : gateN);
	}
	double getVibrationHz() const { return vibHz; }
	double getVibrationGate() const { return vibGate; }
	void setAccelInertia(double scale) { accelScale = (scale > 0.0 && accelCal.loaded) ? scale : 0.0; }
	double getAccelInertia() const { return accelScale; }
	bool hasAccelCal() const { return accelCal.loaded; }
	static const int ACCEL_STALE = 10;  // cycles: 20 ms
	/* The contact level's thresholds (N) and its rise and fall times (s); before the loop runs. */
	void configureContact(double lowN, double highN, double riseSeconds, double fallSeconds) {
		signals.configure(lowN, highN, riseSeconds, fallSeconds, period);
	}
	/* The gripper's turning in the contact level and the contact onsets
	 * (ft_core::ContactSignals): in when the calibration has the lever, the
	 * joint velocities are connected and this is not switched off (from any
	 * thread). Out, the level is the accelerometer's alone, as before, and no
	 * onset is marked. */
	void setContactLever(bool on) { leverWanted = on; }
	bool getContactLever() const { return leverWanted; }
	bool hasLever() const { return accelCal.haveLever; }
	/* The fast trigger beside the contact onsets (ft_core::FastOnset): a hard
	 * contact is marked from the force before its rate limit and low-pass,
	 * one to three cycles sooner. newtons: its threshold, held to
	 * FastOnset's range; 0 (the default): off, and the onsets are exactly
	 * what they were. It needs what the onsets need (the lever in the
	 * calibration, the joint velocities). From any thread. */
	void setContactOnsetFast(double newtons) {
		const double least = ft_core::FastOnset::onLeast(), most = ft_core::FastOnset::onMost();
		fastOn = newtons > 0.0 ? (newtons < least ? least : (newtons > most ? most : newtons)) : 0.0;
	}
	double getContactOnsetFast() const { return fastOn; }
	/* A hit let through (ft_core::HitGate): for `window` seconds after a
	 * contact is marked, J1-J4 of `output` take the wrench by the fast chain
	 * (ft_core::FastLimits) in place of the limited one, by `share` (0, the
	 * default: off, and `output` is exactly what it was; 1: all of it), and
	 * report().hit says how far it is in, for the leader's notch
	 * (lib/teleop_link.h, packHit). What it adds is held to `most` Nm on J2 and
	 * ft_core::HIT_SHARE of that on J1, J3, J4. It needs what the onsets need
	 * (the lever in the calibration, the joint velocities); the wrist's slots
	 * are left as they are. From any thread. */
	void setHitThrough(double share) { hitShare = share > 0.0 ? (share > 1.0 ? 1.0 : share) : 0.0; }
	double getHitThrough() const { return hitShare; }
	void setHitWindow(double seconds) {
		const double least = ft_core::HitGate::windowLeast(), most = ft_core::HitGate::windowMost();
		hitWindow = seconds < least ? least : (seconds > most ? most : seconds);
	}
	double getHitWindow() const { return hitWindow; }
	/* The same for the wrist's slots (J5 and up): by `share`, they take the
	 * fast chain's torques while the gate is open, and report().hitWrist says
	 * how far, for the leader's wrist (lib/leader_wam8g.h: the hit's twist).
	 * 0, the default: off. From any thread. */
	void setHitWrist(double share) { hitWristShare = share > 0.0 ? (share > 1.0 ? 1.0 : share) : 0.0; }
	double getHitWrist() const { return hitWristShare; }
	/* The gripper's own stop at a marked hit (ft_core::GripperStop), by
	 * `share` (0, the default: off; 1: the whole of the gripper's momentum):
	 * added to every joint's torque like the accelerometer's term, and on
	 * J1-J4 held to the most together with what the fast chain adds. It needs
	 * setAccelHold() above 0: it stands in for the accelerometer while that is
	 * held. From any thread. */
	void setHitInertia(double share) { hitInertiaShare = share > 0.0 ? (share > 1.0 ? 1.0 : share) : 0.0; }
	double getHitInertia() const { return hitInertiaShare; }
	static double hitMostDefault() { return 20.0; }  // Nm on J2
	static double hitMostLeast() { return 2.0; }
	static double hitMostMost() { return 40.0; }
	void setHitMost(double nm) { hitMost = nm < hitMostLeast() ? hitMostLeast() : (nm > hitMostMost() ? hitMostMost() : nm); }
	double getHitMost() const { return hitMost; }
	/* Where a contact is taken to act, for an onset's approach speed and its
	 * direction on the wrist: on the tool's axis, this far beyond the tool
	 * plate (the fingertips), and that plus the plate's distance from the
	 * wrist's centre. */
	static double tipLever() { const double v = TIP_LEVER; return v; }
	static double wristToTip() { const double v = WRIST_TO_TIP; return v; }
	/* The kinematics are needed; jvInput may be left unconnected. */
	virtual bool inputsValid() { return this->kinInput.valueDefined(); }
	int zerosDone() const { return zeroCount; }
	unsigned long readingCount() const { return readings; }
	/* The longest the loop has spent reading the sensor in one cycle, s. */
	double worstPollSeconds() const { return worstPoll; }
	const ft_core::Report& report() const { return rep; }

protected:
	typename Output<jt_type>::Value* outputValue;
	typename Output<jt_type>::Value* slowOutputValue;

	virtual void operate() {
		const barrett::math::Kinematics<DOF>& kin = this->kinInput.getValue();
		const int request = zeroRequest.exchange(0);
		if (request > 0) {
			processor.startZero(request);
		}

		double f[3] = {0.0, 0.0, 0.0}, n[3] = {0.0, 0.0, 0.0};
		const double before = teleop_link::now();
		const bool fresh = source->poll(f, n);
		// The sensor's accelerometer: recorded, not used (lib/ft_barrett.h).
		double a[3] = {0.0, 0.0, 0.0};
		const bool freshAccel = source->pollAccel(a);
		const double took = teleop_link::now() - before;
		if (took > worstPoll) {
			worstPoll = took;
		}
		if (fresh) {
			readings = readings + 1;
		}

		double worldFromTool[9];
		for (int i = 0; i < 3; ++i) {
			for (int j = 0; j < 3; ++j) {
				worldFromTool[3 * i + j] = gsl_matrix_get(kin.impl->tool->rot_to_world, i, j);
			}
		}
		processor.step(fresh, f, n, worldFromTool, period);
		zeroCount = processor.zero.count;

		// The wrench in the world's axes, then J^T: the tool Jacobian's linear
		// rows on the force, its angular rows on the torque.
		double fw[3], nw[3];
		ft_core::rotate(worldFromTool, processor.force, fw);
		ft_core::rotate(worldFromTool, processor.torque, nw);
		const double use = processor.use();
		double raw[DOF], out[DOF];
		for (size_t j = 0; j < DOF; ++j) {
			double tau = 0.0;
			for (int i = 0; i < 3; ++i) {
				tau += gsl_matrix_get(kin.impl->tool_jacobian_linear, i, j) * fw[i] +
				       gsl_matrix_get(kin.impl->tool_jacobian_angular, i, j) * nw[i];
			}
			if (j < 7) {
				rep.jointTorque[j] = tau;
			}
			raw[j] = out[j] = tau;
		}

		// The centre of mass from the tool frame's origin, in the world's
		// axes, and its Jacobian, v + omega x c for each joint: made once a
		// cycle for whichever of the three uses below wants it.
		double jc[3 * DOF], velocity[DOF];
		bool haveJc = false;
		const bool haveJv = jvInput.valueDefined();
		auto makeJc = [&]() {
			if (haveJc) {
				return;
			}
			double c[3], cw[3];
			for (int i = 0; i < 3; ++i) {
				c[i] = processor.tool.origin[i] + processor.tool.com[i];
			}
			ft_core::rotate(worldFromTool, c, cw);
			for (size_t j = 0; j < DOF; ++j) {
				double v[3], w[3], wxc[3];
				for (int i = 0; i < 3; ++i) {
					v[i] = gsl_matrix_get(kin.impl->tool_jacobian_linear, i, j);
					w[i] = gsl_matrix_get(kin.impl->tool_jacobian_angular, i, j);
				}
				ft_core::cross(w, cw, wxc);
				for (int i = 0; i < 3; ++i) {
					jc[i * DOF + j] = v[i] + wxc[i];
				}
				velocity[j] = haveJv ? jvInput.getValue()[j] : 0.0;
			}
			haveJc = true;
		};

		// setToolInertia(): the gripper's own inertial reaction taken out.
		const double scale = inertiaScale;
		if (scale > 0.0) {
			inertiaLast = scale;
		}
		if ((scale > 0.0 || inertiaMix > 0.0) && haveJv) {
			makeJc();
			double compensated[DOF];
			inertia.step(velocity, jc, processor.tool.mass, inertiaLast, raw, compensated);
			inertiaMix = ft_core::toward(inertiaMix, scale > 0.0 ? 1.0 : 0.0, period / INERTIA_FADE);
			for (size_t j = 0; j < DOF; ++j) {
				out[j] = raw[j] + inertiaMix * (compensated[j] - raw[j]);
			}
		} else {
			inertia.reset();
			inertiaMix = 0.0;
		}

		// setSlowCopy(): the slow path again, on filters of its own, whatever
		// `out` becomes.
		double slow[DOF];
		for (size_t j = 0; j < DOF; ++j) {
			slow[j] = 0.0;
		}
		if (slowCopy && haveJv) {
			makeJc();
			slowInertia.step(velocity, jc, processor.tool.mass, inertiaLast, raw, slow);
		} else {
			slowInertia.reset();
		}

		// setAccelInertia(): the inertia from the accelerometer instead.
		if (freshAccel) {
			for (int i = 0; i < 3; ++i) {
				lastAccel[i] = a[i];
			}
			haveAccel = true;
			accelAge = 0;
		} else if (accelAge < 1000000) {
			++accelAge;
		}
		const double aScale = accelScale;
		if (aScale > 0.0) {
			accelLast = aScale;
		}
		if (accelCal.loaded && haveAccel) {  // also with the term off: the contact level below uses its acceleration
			makeJc();
			double add[DOF];
			const int holdCycles = accelHoldCycles;  // setAccelHold()
			accelInertia.setHold(holdCycles);
			signals.setPlain(holdCycles > 0);
			accelInertia.step(lastAccel, accelCal, processor.gravity, worldFromTool, jc, add);
			accelMix = ft_core::toward(accelMix, (aScale > 0.0 && accelAge <= ACCEL_STALE) ? 1.0 : 0.0, period / INERTIA_FADE);
			for (size_t j = 0; j < DOF; ++j) {
				out[j] += accelMix * (raw[j] + accelLast * add[j] - out[j]);
			}
		} else {
			accelInertia.reset();
			accelMix = 0.0;
		}
		for (size_t j = 0; j < DOF; ++j) {
			data[j] = use * out[j];
			slowData[j] = use * slow[j];
		}
		for (int i = 0; i < 3; ++i) {
			rep.rawForce[i] = processor.rawForce[i];
			rep.rawTorque[i] = processor.rawTorque[i];
			rep.gravity[i] = processor.gravity[i];
			rep.force[i] = processor.force[i];
			rep.torque[i] = processor.torque[i];
		}
		if (freshAccel) {
			for (int i = 0; i < 3; ++i) {
				rep.accel[i] = a[i];
			}
		}
		rep.accelFresh = freshAccel ? 1.0 : 0.0;
		rep.accelMix = accelMix;
		// The contact level and the contact onsets (ft_core::ContactSignals):
		// the force with the gripper's inertia taken out, as the accelerometer
		// gives it and, with the lever, as the tool's turning adds to it.
		bool hitMark = false, hitUsable = false;
		double toolVelocity[3] = {0.0, 0.0, 0.0};  // the tool frame's origin (the sensor), tool axes, m/s
		{
			const bool usable = accelCal.loaded && haveAccel && accelAge <= ACCEL_STALE && use >= 0.99;
			const bool lever = leverWanted && accelCal.haveLever && haveJv;
			hitUsable = usable && lever;
			double omega[3] = {0.0, 0.0, 0.0}, tipVelocity[3] = {0.0, 0.0, 0.0};
			if (lever) {
				// the tool's angular velocity and its origin's velocity, world
				// axes, turned into the tool's; the fingertip is on its z axis
				double ww[3] = {0.0, 0.0, 0.0}, vw[3] = {0.0, 0.0, 0.0}, v[3], wxr[3];
				for (size_t j = 0; j < DOF; ++j) {
					const double rate = jvInput.getValue()[j];
					for (int i = 0; i < 3; ++i) {
						ww[i] += gsl_matrix_get(kin.impl->tool_jacobian_angular, i, j) * rate;
						vw[i] += gsl_matrix_get(kin.impl->tool_jacobian_linear, i, j) * rate;
					}
				}
				ft_core::rotateBack(worldFromTool, ww, omega);
				ft_core::rotateBack(worldFromTool, vw, v);
				for (int i = 0; i < 3; ++i) toolVelocity[i] = v[i];
				const double tip[3] = {0.0, 0.0, TIP_LEVER};
				ft_core::cross(omega, tip, wxr);
				for (int i = 0; i < 3; ++i) {
					tipVelocity[i] = v[i] + wxr[i];
				}
			}
			signals.setGrowth(growEscalation, growSteps);  // setContactGrowth()
			const double fast = fastOn;  // setContactOnsetFast(); 0: the two extra arguments change nothing
			const bool onset = fast > 0.0
			        ? signals.step(processor.force, accelInertia, accelCal, usable, lever, lever ? omega : NULL,
			                       lever ? tipVelocity : NULL, processor.unfiltered, fast)
			        : signals.step(processor.force, accelInertia, accelCal, usable, lever, lever ? omega : NULL,
			                       lever ? tipVelocity : NULL);
			rep.contact = signals.level.c;
			rep.contactForce = signals.level.level;
			rep.turnForce = lever ? signals.turning.turn : 0.0;
			// setTurning(): the lever's model in the torques sent.
			{
				const double want = (lever && usable && accelMix > 0.0) ? static_cast<double>(turnShare) : 0.0;
				turnMix = ft_core::toward(turnMix, want, period / INERTIA_FADE);
				if (turnMix > 0.0) {
					makeJc();
					double ft[3], fwl[3];
					for (int i = 0; i < 3; ++i) {
						ft[i] = (accelCal.leverMass - accelCal.mass) * accelInertia.acceleration[i] + signals.turning.force[i];
					}
					ft_core::rotate(worldFromTool, ft, fwl);
					const double wristPart = turnWrist;  // setTurningWrist(): J5 on
					for (size_t j = 0; j < DOF; ++j) {
						const double term = use * accelMix * accelLast * turnMix * (jc[j] * fwl[0] + jc[DOF + j] * fwl[1] + jc[2 * DOF + j] * fwl[2]);
						if (j < 4) {
							data[j] += term;
						} else if (wristPart > 0.0) {
							data[j] += wristPart * term;
						}
					}
				}
				rep.turnMix = turnMix;
			}
			hitMark = onset;
			if (onset) {
				// Its direction for the leader's wrist: the torques that force,
				// acting at the fingertip, puts on J5-J7, as shares of what it
				// would put on a wrist joint square to it; 0 for a push along
				// the tool's axis.
				const double* jump = signals.onset.jump;
				const double size = ft_core::norm(jump);
				const double tip[3] = {0.0, 0.0, TIP_LEVER};
				double fw[3], rw[3], nw[3], share[3] = {0.0, 0.0, 0.0};
				ft_core::rotate(worldFromTool, jump, fw);
				ft_core::rotate(worldFromTool, tip, rw);
				ft_core::cross(rw, fw, nw);
				for (size_t j = 4; j < DOF && j < 7; ++j) {
					double tau = 0.0;
					for (int i = 0; i < 3; ++i) {
						tau += gsl_matrix_get(kin.impl->tool_jacobian_linear, i, j) * fw[i] +
						       gsl_matrix_get(kin.impl->tool_jacobian_angular, i, j) * nw[i];
					}
					share[j - 4] = size > 0.0 ? tau / (size * WRIST_TO_TIP) : 0.0;
				}
				const double n = ft_core::norm(share);
				for (int i = 0; i < 3; ++i) {
					rep.onsetWrist[i] = n > 1.0 ? share[i] / n : share[i];
				}
				rep.onsetSpeed = signals.onset.speed;
			}
			rep.onsets = signals.onset.count;
			rep.onsetsFast = signals.fastCount;
			rep.onsetsAgain = signals.againCount;
		}
		// A hit let through: for a short window after a contact is marked
		// (ft_core::HitGate), the mark's own cycle included, the fast chain on
		// J1-J4 (setHitThrough()) and on the wrist's slots (setHitWrist()); and
		// the gripper's own stop while the accelerometer is held
		// (setHitInertia(); ft_core::GripperStop).
		{
			const double share = hitShare, shareWrist = hitWristShare, shareInertia = hitInertiaShare;
			const int hold = static_cast<int>(hitWindow.load() / period + 0.5);
			const int fade = static_cast<int>(ft_core::HitGate::fadeSeconds() / period + 0.5);
			const double gate = hitGate.step(hitMark && (share > 0.0 || shareWrist > 0.0), hitUsable, hold, fade);
			rep.hit = share * gate;
			rep.hitWrist = shareWrist * gate;
			rep.hitTorque = 0.0;
			const bool stopOn = shareInertia > 0.0 && accelInertia.getHold() > 0 && accelCal.loaded && haveAccel;
			stop.step(toolVelocity, hitMark, accelInertia.holding, hitUsable && stopOn);
			const bool stopping = stopOn && (stop.pulse[0] != 0.0 || stop.pulse[1] != 0.0 || stop.pulse[2] != 0.0);
			if (rep.hit > 0.0 || rep.hitWrist > 0.0 || stopping) {
				double extra[DOF];
				for (size_t j = 0; j < DOF; ++j) {
					extra[j] = 0.0;
				}
				if (rep.hit > 0.0 || rep.hitWrist > 0.0) {
					double ff[3], nf[3];
					ft_core::rotate(worldFromTool, processor.fastForce, ff);
					ft_core::rotate(worldFromTool, processor.fastTorque, nf);
					for (size_t j = 0; j < DOF; ++j) {
						double tau = 0.0;
						for (int i = 0; i < 3; ++i) {
							tau += gsl_matrix_get(kin.impl->tool_jacobian_linear, i, j) * ff[i] +
							       gsl_matrix_get(kin.impl->tool_jacobian_angular, i, j) * nf[i];
						}
						extra[j] = (j < 4 ? rep.hit : rep.hitWrist) * (tau - raw[j]);
					}
				}
				if (stopping) {  // mass x Jc^T W pulse, as the accelerometer's term is made
					makeJc();
					double pw[3];
					ft_core::rotate(worldFromTool, stop.pulse, pw);
					for (size_t j = 0; j < DOF; ++j) {
						extra[j] += shareInertia * accelCal.mass * (jc[j] * pw[0] + jc[DOF + j] * pw[1] + jc[2 * DOF + j] * pw[2]);
					}
				}
				double arm[4] = {0.0, 0.0, 0.0, 0.0};
				for (size_t j = 0; j < DOF && j < 4; ++j) {
					arm[j] = extra[j];
				}
				rep.hitTorque = ft_core::limitHit(arm, hitMost);
				for (size_t j = 0; j < DOF; ++j) {
					// the wrist's slots: within what the sensor's own torque limit is
					const double e = j < 4 ? arm[j] : ft_core::clamp(extra[j], processor.limits.torque);
					data[j] += use * e;
				}
			}
			rep.hits = static_cast<double>(hitGate.opened);
			rep.accelHold = accelInertia.holding ? 1.0 : 0.0;
			rep.stops = static_cast<double>(stop.stops);
			rep.accelHolds = static_cast<double>(accelInertia.holds);
		}
		// setVibration(): the wrench's high-frequency part for the leader's wrist
		// (ft_core::Vibration), as torques on J5-J7 by the tool's Jacobian. A push
		// along the tool's axis puts no torque on the wrist: it goes beside them,
		// as if it acted across the fingertips' lever, for the leader to play on
		// one joint.
		{
			const bool on = vibOn;
			double v[6], fv[3], nv[3];
			vibration.step(processor.wide, on && use >= 0.99, vibHz, vibGate, period, v);
			ft_core::rotate(worldFromTool, v, fv);
			ft_core::rotate(worldFromTool, v + 3, nv);
			for (int k = 0; k < 3; ++k) {
				const size_t j = 4 + static_cast<size_t>(k);
				double tau = 0.0;
				if (j < DOF) {
					for (int i = 0; i < 3; ++i) {
						tau += gsl_matrix_get(kin.impl->tool_jacobian_linear, i, j) * fv[i] +
						       gsl_matrix_get(kin.impl->tool_jacobian_angular, i, j) * nv[i];
					}
				}
				rep.vib[k] = use * tau;
			}
			rep.vibAxial = use * WRIST_TO_TIP * v[2];
			rep.vibOn = on ? 1.0 : 0.0;
			rep.vibSize = vibration.size;
			rep.vibOpen = vibration.open;
		}
		rep.use = use;
		rep.fresh = fresh ? 1.0 : 0.0;
		rep.zeros = processor.zero.count;
		rep.pollSeconds = took;
		outputValue->setData(&data);
		slowOutputValue->setData(&slowData);
	}

private:
	FtSource* source;
	const double period;
	ft_core::Processor processor;
	ft_core::Report rep;
	jt_type data, slowData;
	std::atomic<int> zeroRequest;
	std::atomic<int> zeroCount;
	std::atomic<unsigned long> readings;
	std::atomic<double> worstPoll;
	static constexpr double INERTIA_FADE = 0.5;  // s between off and on
	std::atomic<double> inertiaScale;            // setToolInertia(); 0: off
	double inertiaLast;                          // the last scale that was not 0
	double inertiaMix;                           // 0..1, how far it is in
	ft_core::ToolInertia<static_cast<int>(DOF)> inertia;
	std::atomic<bool> slowCopy;                  // setSlowCopy()
	ft_core::ToolInertia<static_cast<int>(DOF)> slowInertia;
	ft_core::AccelCal accelCal;                  // setAccelCal()
	ft_core::AccelInertia<static_cast<int>(DOF)> accelInertia;
	std::atomic<double> accelScale;              // setAccelInertia(); 0: off
	double accelLast;                            // the last scale that was not 0
	double accelMix;                             // 0..1, how far it is in
	int accelAge;                                // cycles since the accelerometer's last reading
	bool haveAccel;
	double lastAccel[3];
	static constexpr double TIP_LEVER = 0.16;     // m beyond the tool plate (the sensor sees loads 0.162 m out)
	static constexpr double WRIST_TO_TIP = 0.22;  // m: that plus the plate's 0.061 m from the wrist's centre
	std::atomic<bool> leverWanted;               // setContactLever()
	std::atomic<double> fastOn;                  // setContactOnsetFast(): N; 0: off
	std::atomic<double> hitShare;                // setHitThrough(): 0..1; 0: off
	std::atomic<double> hitWindow;               // setHitWindow(): s
	std::atomic<double> hitMost;                 // setHitMost(): Nm on J2
	ft_core::HitGate hitGate;
	std::atomic<int> accelHoldCycles;            // setAccelHold(); 0: off
	std::atomic<double> hitWristShare;           // setHitWrist(): 0..1; 0: off
	std::atomic<double> hitInertiaShare;         // setHitInertia(): 0..1; 0: off
	std::atomic<double> turnShare;               // setTurning(): 0..1; 0: off
	std::atomic<double> turnWrist;               // setTurningWrist(): the part of it on J5 to J7's torques, 0..1
	double turnMix;                              // 0..1, how far it is in
	std::atomic<bool> growEscalation, growSteps; // setContactGrowth()
	std::atomic<bool> vibOn;                     // setVibration()
	std::atomic<double> vibHz, vibGate;          // setVibrationShape(): Hz, N
	ft_core::Vibration vibration;
	ft_core::GripperStop stop;
	ft_core::ContactSignals signals;

	DISALLOW_COPY_AND_ASSIGN(FtTorques);

public:
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
