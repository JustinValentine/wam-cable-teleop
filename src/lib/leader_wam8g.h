#pragma once

/* Leader side of the teleop for the eight-joint wam8g, paired with a
 * seven-joint P2 follower (follower --sync wam8g):
 *  - there is no separate wrist device: the Alberta wrist is J6-J8 of the WAM;
 *  - it works on eight joints but keeps the follower's seven-value message,
 *    [J1-J4, follower J5-J7], mapping the wrist through WristMap;
 *  - the law (teleop_law.h) acts on J1-J4 only, so the wrist keeps its
 *    gravity compensation;
 *  - with sendExtTorque false (no wam8g fit yet) it sends the follower zero
 *    external torque: without a model the estimate is the arm's gravity
 *    torque, which the follower's u4 would apply;
 *  - the wrist can take the follower's force/torque sensor (lib/ft_core.h):
 *    setWristForce() applies the wrist torques the follower measured, and
 *    setWristDeadband() makes the wrist's position coupling a tether that
 *    pulls only beyond that many radians. Both follow the 4C mode ('c' turns
 *    them off with the force channels) and fade in with it;
 *  - at a contact onset the follower marks, the wrist motors can play a short
 *    transient (lib/contact_pulse.h): setContactPulse().
 *
 * The control loop itself talks to the follower (teleop_link.h: no helper
 * thread, no lock), sets up its own thread (rt_thread.h), and can write one
 * row per cycle to a recorder (teleop_recorder.h). Nothing in operate() or
 * receive() prints, allocates or waits. */

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <barrett/detail/ca_macro.h>
#include <barrett/systems/abstract/system.h>
#include <barrett/systems/helpers.h>
#include <barrett/thread/abstract/mutex.h>
#include <barrett/units.h>

#include <barrett/systems/pid_controller.h>

#include "arm_support.h"
#include "contact_gains.h"
#include "contact_pulse.h"
#include "feed_guard.h"
#include "ft_core.h"
#include "hand_reflect.h"
#include "rt_thread.h"
#include "teleop_law.h"
#include "teleop_link.h"
#include "teleop_recorder.h"
#include "teleop_reference.h"
#include "wam8g_wrist_map.h"

class LeaderWam8g : public barrett::systems::System {
	BARRETT_UNITS_TYPEDEFS(8);

public:
	Input<jp_type> wamJPIn;
	Input<jv_type> wamJVIn;
	Input<jt_type> extTorqueIn;
	Input<jt_type> wamGravIn;
	Input<jt_type> wamDynIn;
	Input<jt_type> pidIn;  // the position controller's torque: the recording and the wrist load scaling (may be unconnected)

	Output<jt_type> wamJPOutput;    // feedforward torque (J1-J4)
	Output<jt_type> armOutput;      // the same with the operator's arm support on it (setArmSupport()): what the arm gets

private:
	// Before theirJPOutput, its output.
	TeleopReference<LeaderWam8g, jp_type> referenceSource;
	Input<jp_type> referenceIn;

public:
	// Position reference: the follower, mapped to J1-J8 (teleop_reference.h).
	Output<jp_type>& theirJPOutput;

	enum class State { INIT, LINKED, UNLINKED };

	LeaderWam8g(barrett::systems::ExecutionManager* em, const std::string& remoteHost,
			int recPort, int sendPort, teleop_law::Law law,
			const wam8g_teleop::WristMap& wrist, bool sendExtTorque,
			const std::string& sysName = "LeaderWam8g")
		: System(sysName), wamJPIn(this), wamJVIn(this), extTorqueIn(this),
		  wamGravIn(this), wamDynIn(this), pidIn(this), wamJPOutput(this, &jtOutputValue),
		  armOutput(this, &armOutputValue),
		  referenceSource(this, sysName + "::Reference"), referenceIn(this),
		  theirJPOutput(referenceSource.output), theirJp(0.0), theirExtTorque(0.0),
		  control(0.0), link(remoteHost, sendPort, recPort), law(law),
		  wrist(wrist), sendExtTorque(sendExtTorque), state(State::INIT) {
		period = (em != NULL) ? em->getPeriod() : 0.002;
		fadeTime = 0.0;
		for (int i = 0; i < 4; ++i) {
			forceScale[i] = 1.0;
		}
		forceCutoff = 0.0;
		forceFiltered.setZero();
		for (int i = 0; i < 4; ++i) {
			forceFast[i] = 1.0;
		}
		armControl.setZero();
		supportWant = 0.0;
		supportAlong = arm_support::alongDefault();
		supportElbow = 0.0;
		supportLinked = false;
		supportForce = 0.0;
		supportTau[0] = supportTau[1] = supportTau[2] = supportTau[3] = 0.0;
		notchHz = 0.0;
		j6Friction = 0.0;
		mode = teleop_law::FULL;
		modeEpoch = 0;
		modeAdoptions = 0;
		linkLostEvents = 0;
		linkAlive = false;
		halted = false;
		haveOwnJp = false;
		ageReference = false;
		rtPriority = 0;
		rtCpu = -1;
		rtConfigured = false;
		recorder = NULL;
		cycleStart = 0.0;
		cycleDt = 0.0;
		cycleCount = 0;
		rxNew = false;
		rxAge = std::numeric_limits<double>::quiet_NaN();
		sendOk = true;
		for (int k = 0; k < 3; ++k) {
			wristForceGain[k] = 0.0;
			theirWristExt[k] = wristFiltered[k] = wristFf[k] = wristRef[k] = 0.0;
		}
		wristForceCutoff = wristForceFilterDefault();
		wristDeadzone = wristForceDeadzoneDefault();
		wristDeadband = 0.0;
		wristLimit = WRIST_FORCE_LIMIT;
		wristDamping = wristDampingDefault();
		for (int k = 0; k < 3; ++k) {
			wristDampHp[k] = wristDampPrev[k] = wristDampFf[k] = 0.0;
		}
		deadbandNow = 0.0;
		wristUse = 0.0;
		handGain = 0.0;
		handScale = 1.0 / 3.0;
		handFf[0] = handFf[1] = handFf[2] = 0.0;
		theirFlags = 0;
		theirContact = 0.0;
		contactOut = NULL;
		pulseFf[0] = pulseFf[1] = pulseFf[2] = 0.0;
		hitNow = 0.0;
		wristMarks = 0u;
		wristHold = 0.0;
		contactGains.setWristJoints(5, 2);  // J6, J7
		hitWristNow = 0.0;
		for (int k = 0; k < 3; ++k) {
			wristPrev[k] = 0.0;
		}
		for (int k = 0; k < 2; ++k) {
			hitFf[k] = hitBase[k] = hitPidBase[k] = hitPidPrev[k] = 0.0;
			hitFfBase[k] = wristFfPrev[k] = 0.0;
		}
		vibGain = 0.0;
		vibMost = wristVibrationMostDefault();
		theirTailOn = false;
		theirVib[0] = theirVib[1] = theirVib[2] = theirVib[3] = 0.0;
		vibFf[0] = vibFf[1] = vibFf[2] = 0.0;
		vibAge = 1000000;
		vibPower = 0.0;
		vibTripped = false;
		vibTrips = 0;
		vibAxial[0] = 0.0;
		vibAxial[1] = 1.0;
		vibAxial[2] = 0.0;
		vibFriction = 0.0;
		vibBoost = 0.0;
		vibSpeed6 = 0.0;
		vibQ6Prev = 0.0;
		vibHaveQ6 = false;
		for (int j = 0; j < 4; ++j) {
			armGuard[j].set(feed_guard::arm());
			armGuard[j].setDampMost(feedGuardArmDampMost(j));
			armGuard[j].reset();
			guardTau[j] = guardCut[j] = 0.0;
		}
		guardTau[4] = guardTau[5] = guardTau[6] = guardCut[4] = guardCut[5] = guardCut[6] = 0.0;
		for (int k = 0; k < 3; ++k) {
			wristGuard[k].set(feed_guard::wrist());
			wristGuard[k].setDampMost(feedGuardWristDampMost(k));
			wristGuard[k].setDampFloor(feedDampingFloorDefault(k));
			wristGuard[k].reset();
		}
		sendFlags = 0;
		barrett::systems::connect(referenceSource.output, referenceIn);
		if (em != NULL) {
			em->startManaging(*this);
		}
	}

	virtual ~LeaderWam8g() {
		referenceSource.detach();
		this->mandatoryCleanUp();
	}

	virtual bool inputsValid() { return true; }

	bool isLinked() const { return state == State::LINKED; }
	void tryLink() {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		if (!halted) {
			state = State::LINKED;
		}
	}
	// Stops the teleop for good (SafetyWatch, when this arm leaves ACTIVE; or
	// exiting): unlinked, and nothing more is sent, so the follower's link
	// times out and it holds where it is. This arm's reference becomes its own
	// position, so it does not jump when it is active again.
	void halt() { halted = true; }
	bool isHalted() const { return halted; }
	// The force channel's gain in u4 and u6 (teleop_law::parseForceGain).
	void setForceGain(const teleop_law::ForceGains& gains) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		for (int i = 0; i < 4; ++i) {
			forceScale[i] = gains.g[i] / teleop_law::FORCE_GAIN;
		}
	}
	// The operator's arm carried (lib/arm_support.h): an upward force of
	// `newtons` on the operator's forearm `along` metres from their elbow, as torques on
	// J2-J4, while linked. 0 (the default): none. It is on armOutput only, so
	// the external-torque estimate does not read it, and with it the arm's
	// weight that rests on it, as a push; it comes in at 10 N/s and fades above
	// 0.3 m/s of rise. It never turns itself off: with no arm on it, it lifts
	// the arm (lib/arm_support.h). When the link ends it is set to 0 and does
	// not come back by itself. Set before the link, it comes in with it. From
	// any thread.
	void setArmSupport(double newtons, double along) {
		supportAlong = along < arm_support::alongLeast() ? arm_support::alongLeast()
				: (along > arm_support::alongMost() ? arm_support::alongMost() : along);
		supportWant = newtons < 0.0 ? 0.0 : (newtons > arm_support::forceMost() ? arm_support::forceMost() : newtons);
	}
	double getArmSupport() const { return supportWant; }
	double getArmSupportAlong() const { return supportAlong; }
	// Where the operator's elbow is: m out along the forearm link from the
	// WAM's elbow (lib/arm_support.h, liftPerNewton()), 0 to 0.3.
	void setArmSupportElbow(double elbow) {
		supportElbow = elbow < 0.0 ? 0.0 : (elbow > arm_support::elbowMost() ? arm_support::elbowMost() : elbow);
	}
	double getArmSupportElbow() const { return supportElbow; }
	double armSupportNow() const { return supportForce; }
	// The force channel's low-pass in Hz, 0: off (teleop_law::parseForceFilter).
	void setForceFilter(double hz) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		forceCutoff = hz;
	}
	// The share of J1-J4's force channel kept above 2 Hz / share, all of it below 2 Hz (teleop_law::ForceShelf);
	// 1: off. From forceFastLeast() to 1.
	void setForceFast(int i, double share) {
		if (i < 0 || i > 3) {
			return;
		}
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		forceFast[i] = share < forceFastLeast() ? forceFastLeast() : (share > 1.0 ? 1.0 : share);
	}
	double getForceFast(int i) const { return forceFast[i < 0 ? 0 : (i > 3 ? 3 : i)]; }
	static double forceFastLeast() { return 0.1; }
	// The force channel's notch in Hz, 0: off (teleop_law::Notch).
	// J6's friction feedforward in Nm, 0: off (teleop_law::frictionFeedforward).
	// Position gains raised in contact (lib/contact_gains.h): this arm's
	// position controller, before the loop runs; then the factor, 1 (off) to
	// 2, from any thread. kp and kd of J1-J4 are scaled by 1 + level (factor -
	// 1) with the contact level the follower sends; the wrist is left as it is
	// (lib/follower.h, setContactController, has why). Only while linked.
	void setContactController(barrett::systems::PIDController<jp_type, jt_type>* pid) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		contactGains.attach(pid);
	}
	void setContactGain(double factor) { contactGains.setFactor(factor); }
	double getContactGain() const { return contactGains.getFactor(); }
	// The wrist beside it (lib/contact_gains.h, setWristFactor): kp alone of J6
	// and J7, with the follower's contact level, and at once for WRIST_HOLD
	// after it marks a contact (its onsets, or a hit let through). Raised by
	// the same factor as the follower's, the hand's share of a load on the
	// gripper stays what it is. 1 (the default): off. From any thread.
	void setContactGainWrist(double factor) { contactGains.setWristFactor(factor); }
	double getContactGainWrist() const { return contactGains.getWristFactor(); }
	// kd's own factor on J1-J4 in contact (lib/contact_gains.h, setKdFactor): 1
	// to 2; 0 (the default): kd goes with kp's factor. From any thread.
	void setContactGainKd(double factor) { contactGains.setKdFactor(factor); }
	double getContactGainKd() const { return contactGains.getKdFactor(); }
	// Where to put the follower's contact level each cycle (0 unless linked
	// with the link alive), for whatever else follows it: the cable model's
	// friction share in contact (CableDriveDynamics::contactLevelInput()).
	void setContactOutput(std::atomic<double>* out) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		contactOut = out;
	}
	// A transient on J6-J8 at each contact onset the follower marks
	// (lib/contact_pulse.h; the follower's --contact-onset): a decaying 60 Hz
	// burst of 40 ms, its size the approach speed times `gain` (Nm per m/s; 0,
	// the default: off) and never above `most` Nm on a joint, its direction
	// the contact's on the follower's wrist. Only while both arms are linked,
	// with the wrist coupled; it fades with the force channels (4C off: none).
	// From any thread.
	void setContactPulse(double gain, double most) { pulse.set(gain, most); }
	double getContactPulseGain() const { return pulse.getGain(); }
	// The least size of the transient, Nm, whatever the approach speed
	// (lib/contact_pulse.h, setLeast()); 0: by the speed alone. From any thread.
	void setContactPulseLeast(double nm) { pulse.setLeast(nm); }
	double getContactPulseLeast() const { return pulse.getLeast(); }
	double getContactPulseMost() const { return pulse.getCap(); }
	unsigned long getContactPulses() const { return pulse.playedCount(); }
	// Its shape, from the next pulse on: the burst's frequency in Hz (60, as
	// it started out, to 125), its decay time in s (0.012 down to 0.003) and
	// the lead of its sine in degrees (0 to 90: at 90 the first sample is the
	// largest). The most a joint may get follows the shape
	// (contact_pulse::Pulse::mostFor); `most` above is lowered to it if need
	// be. From any thread.
	void setContactPulseShape(double hz, double decaySeconds, double leadDegrees) { pulse.setShape(hz, decaySeconds, leadDegrees); }
	double getContactPulseHz() const { return pulse.getHz(); }
	double getContactPulseDecay() const { return pulse.getDecay(); }
	double getContactPulseLead() const { return pulse.getLead(); }
	double getContactPulseLimit() const { return pulse.getMost(); }
	void setJ6Friction(double nm) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		j6Friction = nm;
	}
	double getJ6Friction() const { return j6Friction; }
	void setForceNotch(double hz) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		notchHz = hz;
	}
	// The wrist's force channel: the gain on the wrist torques the follower's
	// force/torque sensor measured (follower --ft wrist), for J6, J7, J8;
	// 0: off. Like --force-gain on J1-J4, but on a measurement: 1 is the
	// follower's torque in full.
	void setWristForce(const double* gains) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		for (int k = 0; k < 3; ++k) {
			wristForceGain[k] = gains[k];
		}
	}
	void getWristForce(double* gains) const {
		for (int k = 0; k < 3; ++k) {
			gains[k] = wristForceGain[k];
		}
	}
	// Its low-pass in Hz (0: off) and the torque below which it stays out, Nm.
	void setWristForceFilter(double hz, double deadzoneNm) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		wristForceCutoff = hz;
		wristDeadzone = deadzoneNm;
	}
	// The wrist's position coupling as a tether: no pull on J6-J8 while the
	// follower's wrist is within this many radians (0: off, the plain
	// position coupling). With a wrist force gain set, the tether is only
	// slack while the follower's measured torques arrive: without them a
	// contact is felt through the position error, as before.
	void setWristDeadband(double rad) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		wristDeadband = rad;
	}
	double getWristDeadband() const { return wristDeadband; }
	// The most the wrist's force channel, the hit's twist and the contact
	// transient put on a wrist joint together, Nm (the position controller's
	// own limit is the configuration's). 0.8 as it always was unless set: the
	// wrist's motors can give several times that, so it is a matter of what
	// the hand should get, not of the motors.
	void setWristLimit(double nm) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		wristLimit = nm < wristLimitLeast() ? wristLimitLeast() : (nm > wristLimitMost() ? wristLimitMost() : nm);
		vibPower = 0.0;  // the vibration's guard measures against this limit: what was played under the old one does not count
	}
	double getWristLimit() const { return wristLimit; }
	static double wristLimitLeast() { return 0.2; }
	// The top of the range: 0.8 of the two differential motors' peak (0.96 Nm
	// each, 7.5077 : 1) when J7 and J8 both ask for it, 0.8 x 2 x 0.96 x 7.5077 / 2;
	// J6's one motor (8.7456 : 1) would allow more. On recorded hits
	// the twist and the transient together asked for 2.8 Nm at most, so
	// anything above about 3 Nm only changes what a fault could put on the hand
	// (5.8 Nm is 83 N at the handle).
	static double wristLimitMost() { return 5.8; }
	// The channel's damper: with a wrist force gain g a wrist joint also gets
	//     - b g highpass_5Hz(its own velocity),   at most WRIST_DAMP_LIMIT,
	// b in Nm s/rad per unit of gain. Why: the follower's wrist slots still
	// hold the gripper's own inertia about the wrist (0.015 kg m^2 on its J6,
	// free air), which is a torque against the angle, and the
	// channel's 15 Hz low-pass returns it 32 degrees late at 10 Hz: work on
	// this wrist every cycle. At g = 0.5 the leader's J7 swung 40 mrad at
	// 10 Hz for a second in two sliding contacts (30 to 49 mJ a cycle from the
	// channel, 19 to 29 taken out by the position controller, the contact
	// force still within 4 N). A damper of 0.3 g takes out what the channel
	// puts in at that frequency, whatever g is; 0.5 leaves a margin. Slow
	// motion passes the high-pass nearly free (a fifth of it at 1 Hz).
	void setWristDamping(double b) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		wristDamping = b < 0.0 ? 0.0 : (b > wristDampingMost() ? wristDampingMost() : b);
	}
	double getWristDamping() const { return wristDamping; }
	static double wristDampingDefault() { return 0.5; }
	static double wristDampingMost() { return 1.0; }
	// A force channel that feeds a swing of a joint (lib/feed_guard.h). With
	// something in the gripper that rings, or is rigid, both channels answer
	// late as stiff springs: once, with a pipe that rang at 11 to
	// 17 Hz, the wrist's ran the leader's J7 to 7.7 rad/s rms and the arm's
	// put 8 Nm rms on J4 at 13.7 Hz. First the joint is damped
	// (setFeedDamping()): what the channel is seen to put into the swing is
	// taken out again, up to what the joint's velocity loop is known to take
	// (feedGuardArmDampMost(), 1 Nm s/rad on the wrist), and the force is not
	// touched. If the swing still grows (setFeedGuard(): `armJoules` of
	// energy fed each way for J1-J4's channel, `wristJoules` for the wrist's;
	// 0: off), the channel's part faster than 0.3 Hz is held back on that
	// joint and comes back by itself; a steady force is never held back.
	// feedGuardShare(j) for j = 0..6 is J1-J4 then J6-J8.
	void setFeedGuard(double armJoules, double wristJoules) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		for (int j = 0; j < 4; ++j) {
			armGuard[j].setOn(armJoules);
		}
		for (int k = 0; k < 3; ++k) {
			wristGuard[k].setOn(wristJoules);
		}
	}
	double getFeedGuardArm() const { return armGuard[0].params().on; }
	double getFeedGuardWrist() const { return wristGuard[0].params().on; }
	double feedGuardShare(int j) const { return j < 4 ? armGuard[j < 0 ? 0 : j].share() : wristGuard[j > 6 ? 2 : j - 4].share(); }
	unsigned long feedGuardBouts(int j) const { return j < 4 ? armGuard[j < 0 ? 0 : j].bouts() : wristGuard[j > 6 ? 2 : j - 4].bouts(); }
	static double feedGuardArmDefault() { return feed_guard::arm().on; }
	static double feedGuardWristDefault() { return feed_guard::wrist().on; }
	static double feedGuardMost() { return 5.0; }
	void setFeedDamping(double armJoules, double wristJoules) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		for (int j = 0; j < 4; ++j) {
			armGuard[j].setDampOn(armJoules);
		}
		for (int k = 0; k < 3; ++k) {
			wristGuard[k].setDampOn(wristJoules);
		}
	}
	double getFeedDampingArm() const { return armGuard[0].params().dampOn; }
	double getFeedDampingWrist() const { return wristGuard[0].params().dampOn; }
	double feedGuardDamping(int j) const { return j < 4 ? armGuard[j < 0 ? 0 : j].damping() : wristGuard[j > 6 ? 2 : j - 4].damping(); }
	unsigned long feedGuardDampings(int j) const { return j < 4 ? armGuard[j < 0 ? 0 : j].dampings() : wristGuard[j > 6 ? 2 : j - 4].dampings(); }
	static double feedDampingArmDefault() { return feed_guard::arm().dampOn; }
	static double feedDampingWristDefault() { return feed_guard::wrist().dampOn; }
	// The damping from the first touch (lib/feed_guard.h, dampFloor): while
	// the follower's contact level is over GUARD_CONTACT a wrist joint is
	// damped by at least this much, Nm s/rad, on its motion above 3 Hz,
	// whether a swing has shown yet or not; what a swing shows is added as
	// before, and out of contact it goes within a second or so. k is the
	// follower's wrist joint (0, 1, 2: the leader's J6, J7, J8). On J7 by
	// default, 0.5: in the pipe runs the wrist's channel put
	// 17 to 37 mW into J7's motion above 6 Hz in contact and about 1 mW into
	// J6's and J8's, and the damping the guard found on J7 was 0.55 Nm s/rad
	// (median), but at the moment of only a third of the touches.
	void setFeedDampingFloor(int k, double least) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		if (k >= 0 && k < 3) {
			const double most = wristGuard[k].params().dampMost;  // setFeedDampingMost(): the floor is within it
			wristGuard[k].setDampFloor(least < 0.0 ? 0.0 : (least > most ? most : least));
		}
	}
	double getFeedDampingFloor(int k) const { return wristGuard[k < 0 ? 0 : (k > 2 ? 2 : k)].params().dampFloor; }
	static double feedDampingFloorDefault(int k) { return k == 1 ? 0.5 : 0.0; }
	static double feedDampingFloorMost() { return feed_guard::wrist().dampMost; }
	// The most the guard damps a wrist joint, Nm s/rad (k as above: the leader's
	// J6, J7, J8). The damping is made from the joint's own speed, so it reaches
	// the motor some 3 to 4 ms late, and above a level that goes with the joint's
	// inertia it does not damp: the joint rings at 50 to 65 Hz with the damper at
	// its bound. With 1 Nm s/rad on all three J8 rang whenever
	// the guard took its damping to 0.7 (2 rad/s rms for five seconds with the
	// follower moved by hand, 4 to 6 Nm at the motors) and J7 for half a second
	// at 0.94; in the wrist's model with that lateness the level is 0.6 to 0.7
	// for a joint of 0.0028 kg m2 (J8 in a firm hand), 0.2 to 0.3 for one of
	// 0.0015 (held lightly), 0.8 to 1 for 0.0035 (J7 in a hand), the channel's
	// damper at 0.2 beside it. So: J7 its floor's 0.5
	// and no more, J6 0.4, J8 none; what a swing still needs is the hold's.
	void setFeedDampingMost(int k, double most) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		if (k >= 0 && k < 3) {
			const double m = most < 0.0 ? 0.0 : (most > feedDampingFloorMost() ? feedDampingFloorMost() : most);
			wristGuard[k].setDampMost(m);
			if (wristGuard[k].params().dampFloor > m) {
				wristGuard[k].setDampFloor(m);
			}
		}
	}
	double getFeedDampingMost(int k) const { return wristGuard[k < 0 ? 0 : (k > 2 ? 2 : k)].params().dampMost; }
	static double feedGuardWristDampMost(int k) {
		static const double most[3] = {0.4, 0.5, 0.0};
		return most[k < 0 ? 0 : (k > 2 ? 2 : k)];
	}
	// The most damping on J1-J4, Nm s/rad: each joint's own kd in the teleop
	// gains (10, 8, 3.3, 1.2), and for J4 twice that, which is what it has run
	// in contact (a slight vibration was heard there).
	static double feedGuardArmDampMost(int j) {
		static const double most[4] = {10.0, 8.0, 3.3, 2.4};
		return most[j < 0 ? 0 : (j > 3 ? 3 : j)];
	}
	// The contact's vibration on the wrist motors (lib/ft_core.h, Vibration; the
	// follower's --vibration sends it in the packet's tail). The follower's
	// gauges read 2 to 5 N above 30 Hz in the first 0.1 s of a contact and 1
	// to 2 N while one is held, against 0.2 N with nothing touching, and none
	// of that reached the hand. With a gain g, J6-J8 get
	//     g x handScale x (the follower's wrist joint's share of it)
	// by the position map's signs, as the hit's twist is mapped, and J7 also
	// the part along the tool's axis; g = 1 is the handle's lever (what the
	// same vibration at the fingertips would put on a hand holding the
	// gripper there), more is louder. Each joint's share is held to `most` Nm
	// and, with the force channel, the pulse and the twist, to the wrist's
	// limit (setWristLimit()). It follows the 4C mode and the link like the
	// pulse, and a sample is dropped when no packet has come for VIB_STALE
	// cycles. 0, the default: off, and the torques are what they were.
	//
	// The guard. What is played comes back through the follower's wrist
	// controller (lib/ft_core.h: at most 0.13 to 0.3 of it at g = 1, by the
	// recordings). If it ever sustains itself the output sits at the most; a
	// contact's vibration is a burst, or small. So when the output's mean
	// square over VIB_GUARD_TIME passes that of VIB_GUARD_SHARE of the most
	// (or of the wrist's limit, if that is less)
	// (a tone at the most does in a third of a second, one cut off at the
	// most in 0.14 s), the channel switches itself off and stays off until
	// this is called again; getWristVibrationTrips() counts. A hard hit at a
	// gain of 4 holds the most for 40 ms: replayed on five recorded runs at
	// gains 1 to 4 and a most of 1 and 3 Nm the guard never trips (with
	// 0.15 s it did 77 times at a gain of 4).
	void setWristVibration(double gain, double most) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		vibGain = gain < 0.0 ? 0.0 : (gain > wristVibrationGainMost() ? wristVibrationGainMost() : gain);
		vibMost = most < wristVibrationMostLeast() ? wristVibrationMostLeast() : (most > wristVibrationMostMost() ? wristVibrationMostMost() : most);
		vibTripped = false;
		vibPower = 0.0;
	}
	double getWristVibration() const { return vibGain; }
	double getWristVibrationMost() const { return vibMost; }
	bool wristVibrationTripped() const { return vibTripped; }
	unsigned long getWristVibrationTrips() const { return vibTrips; }
	bool wristVibrationArriving() const { return theirTailOn; }
	static double wristVibrationGainMost() { return 4.0; }
	static double wristVibrationMostDefault() { return 1.0; }  // Nm on a wrist joint
	static double wristVibrationMostLeast() { return 0.1; }
	static double wristVibrationMostMost() { return 3.0; }
	// Where the part along the tool's axis is played. A push along the gripper
	// passes through the follower's wrist centre, so it belongs to no wrist
	// joint: by recordings it is nearly all of a contact's
	// vibration (J7 at its bound, J6 and J8 under 0.9 and 0.2 Nm), and it went
	// to J7 alone. Each of J6, J7, J8 gets this share of it (0 to 1); 0, 1, 0
	// is what it was. Above 80 Hz J8 turns 7 to 10 mrad for a Nm against 1.2 to
	// 2.0 for J7 and J6, and while the
	// follower's J7 is on the stick alone nothing J8 does goes back to the
	// follower. J7 and J8 share two motors: the wrist's limit already counts
	// on both asking at once (wristLimitMost()).
	void setWristVibrationAxial(double j6, double j7, double j8) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		const double a[3] = {j6, j7, j8};
		for (int j = 0; j < 3; ++j) {
			vibAxial[j] = !(a[j] > 0.0) ? 0.0 : (a[j] > 1.0 ? 1.0 : a[j]);
		}
		vibPower = 0.0;
	}
	double getWristVibrationAxial(int j) const { return (j >= 0 && j < 3) ? vibAxial[j] : 0.0; }
	// J6's friction under the vibration. J6 has about 0.3 Nm of friction each
	// way at its motor (J7 and J8 under 0.1), so a vibration smaller than that
	// does not turn it and the hand gets none of it. While J6 stands still
	// (its angle's steps over VIB_SPEED_TIME: under VIB_STUCK rad/s) the
	// vibration asked of it gets `nm` more, in its own direction, coming in
	// over VIB_FRICTION_KNEE of asked torque; as J6 moves (VIB_MOVING rad/s:
	// friction is broken, by the vibration or by the hand) it goes out again,
	// so a joint that does turn is given what was asked and no more. It is
	// part of the vibration: inside the most, the wrist's limit and the guard.
	// 0, the default: none.
	void setWristVibrationFriction(double nm) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		vibFriction = !(nm > 0.0) ? 0.0 : (nm > wristVibrationFrictionMost() ? wristVibrationFrictionMost() : nm);
	}
	double getWristVibrationFriction() const { return vibFriction; }
	static double wristVibrationFrictionMost() { return 0.4; }
	// What that adds to `ask` Nm on a joint whose speed measure is `speed` rad/s.
	static double wristVibrationBoost(double ask, double nm, double speed) {
		const double still = VIB_STUCK, moving = VIB_MOVING, knee = VIB_FRICTION_KNEE;
		const double stuck = std::max(0.0, std::min(1.0, (moving - speed) / (moving - still)));
		return nm * stuck * std::tanh(ask / knee);
	}
	// Wrist load scaling (lib/hand_reflect.h): at low frequency J6 and J7 feel
	// the follower's measured wrist torque times `scale` (the handle's lever
	// over the grasp point's), whatever the position coupling delivers.
	// gain 0..1; 0: off. Needs the follower's --ft wrist or all.
	void setHandReflect(double gain, double scale) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		handGain = gain;
		handScale = scale;
	}
	double getHandGain() const { return handGain; }
	double getHandScale() const { return handScale; }
	// 0..1: how far the follower's measured wrist torques are in use.
	double getWristUse() const { return wristUse; }
	static double wristForceLimit() { const double v = WRIST_FORCE_LIMIT; return v; }
	static double wristForceFilterDefault() { const double v = WRIST_FORCE_FILTER; return v; }
	static double wristForceDeadzoneDefault() { const double v = WRIST_FORCE_DEADZONE; return v; }
	// The mode (teleop_law::Mode): the law's terms fade to it. The change
	// also travels to the follower in this arm's packets (teleop_link.h).
	void setMode(teleop_law::Mode m) {
		mode = m;
		modeEpoch = modeEpoch.load() + 1;
	}
	teleop_law::Mode getMode() const { return static_cast<teleop_law::Mode>(mode.load()); }
	// Mode changes taken from the follower's packets so far.
	unsigned int getModeAdoptions() const { return modeAdoptions; }
	void unlink() {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		state = State::UNLINKED;
	}

	// Times the link dropped while linked (the loop no longer prints it).
	unsigned int getLinkLostEvents() const { return linkLostEvents; }
	// The follower's position extrapolated to this cycle with its sent
	// velocity and the packet's age (teleop_law::REFERENCE_AGE_LIMIT). Needs
	// both programs on one computer; otherwise, and when off, the reference
	// advances only in cycles without a new packet, as before.
	void setAgeReference(bool on) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		ageReference = on;
	}
	// The control thread's setup, done in its next cycle (rt_thread.h).
	void setRealtime(int fifoPriority, int cpu) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		rtPriority = fifoPriority;
		rtCpu = cpu;
		rtConfigured = false;
	}
	const rt_thread::Report& getRealtimeReport() const { return rtReport; }
	// One row per control cycle (recordColumns()); NULL: none.
	void setRecorder(TeleopRecorder* r) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		recorder = (r != NULL && r->columns() == recordColumns().size()) ? r : NULL;
	}
	teleop_link::Link<7>::Stats getLinkStats() const {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		return link.getStats();
	}

	static std::vector<std::string> recordColumns() {
		std::vector<std::string> c;
		c.push_back("t");
		c.push_back("cycle");
		c.push_back("dt");
		addColumns(&c, "q", 8);
		addColumns(&c, "dq", 8);
		addColumns(&c, "tau_grav", 8);
		addColumns(&c, "tau_pid", 8);
		addColumns(&c, "tau_ff", 8);
		addColumns(&c, "ref", 8);
		addColumns(&c, "ext", 4);
		addColumns(&c, "ext_sent", 4);
		addColumns(&c, "ext_rx", 4);
		addColumns(&c, "ext_used", 4);
		addColumns(&c, "dyn", 4);
		addColumns(&c, "wrist_ext_rx", 3);  // the follower's wrist slots (its J5-J7), as received
		addColumns(&c, "wrist_ff", 3);      // the wrist force channel's torque on J6-J8 (part of tau_ff)
		addColumns(&c, "wrist_ref", 3);     // the follower's wrist as J6-J8, before the deadband (ref: after)
		addColumns(&c, "hand_ff", 3);       // the wrist load scaling's torque on J6-J8 (part of tau_ff)
		const char* rest[] = {"wrist_use", "wrist_deadband", "tx_flags", "rx_flags",
				"rx_new", "rx_age", "rx_seq", "rx_lost", "link_alive", "state", "mode",
				"mix_force", "mix_own", "mix_dyn", "halted", "send_ok", "rec_dropped"};
		for (size_t i = 0; i < sizeof(rest) / sizeof(rest[0]); ++i) {
			c.push_back(rest[i]);
		}
		c.push_back("contact_rx");  // the follower's contact level as received, 0..1
		c.push_back("gain_scale");  // setContactGain(): the scale on kp and kd this cycle
		addColumns(&c, "pulse", 3);  // setContactPulse(): its torque on J6-J8 this cycle (part of tau_ff)
		c.push_back("onsets_rx");   // the follower's onset count as received (0: none sent, else 1..15; lib/contact_pulse.h)
		c.push_back("hit_rx");      // 0..1: how far the force channel's notch is left out this cycle (the follower's --hit-through)
		c.push_back("hit_wrist_rx");  // 0..1: the share of the hit's twist on J6 and J7 this cycle (the follower's --hit-wrist)
		addColumns(&c, "hit_ff", 2);  // ... and its torque on them (part of tau_ff), as the wrist force channel maps the follower's J5, J6
		c.push_back("gain_scale_wrist");  // setContactGainWrist(): the scale on J6's and J7's kp this cycle
		c.push_back("gain_scale_kd");     // setContactGainKd(): the scale on J1-J4's kd this cycle (gain_scale: on their kp)
		addColumns(&c, "wrist_damp", 3);  // the wrist force channel's damper on J6-J8 (part of tau_ff)
		c.push_back("wrist_limit");       // Nm: setWristLimit()
		addColumns(&c, "vib_rx", 4);      // Nm: the follower's vibration as received: on its J5-J7, and along the tool's axis
		addColumns(&c, "vib_ff", 3);      // setWristVibration(): its torque on J6-J8 this cycle (part of tau_ff)
		c.push_back("vib_trips");         // times its guard has switched it off
		c.push_back("vib_boost");         // setWristVibrationFriction(): what it added on J6 this cycle (in vib_ff)
		c.push_back("vib_speed6");        // rad/s: J6's speed as that sees it
		addColumns(&c, "guard_share", 7); // setFeedGuard(): the share of the force channel left on J1-J4, then of the wrist's on J6-J8
		addColumns(&c, "guard_fed", 7);   // J: its measure, the same joints
		addColumns(&c, "guard_damp", 7);  // Nm s/rad: setFeedDamping(): the damping on those joints
		addColumns(&c, "guard_tau", 7);   // Nm: its torque this cycle
		addColumns(&c, "guard_cut", 7);   // Nm: what holding the fast part back took off the channel's torque this cycle
		c.push_back("support");           // N: setArmSupport(): the upward force on the forearm link this cycle
		addColumns(&c, "support_tau", 4); // Nm: its torque on J1-J4 (on the arm, not in tau_cmd)
		return c;
	}

protected:
	typedef Eigen::Matrix<double, 7, 1> Message;
	typedef teleop_link::Link<7> Link;

	Output<jt_type>::Value* jtOutputValue;
	Output<jt_type>::Value* armOutputValue;

	virtual void operate() {
		// Receive first (referenceSource): the external torque estimate read
		// below runs the position controller, which must track this packet.
		referenceIn.valueDefined();

		// The inputs are connected after the constructor starts this system
		// being managed; until they are, output nothing (reading an
		// unconnected input dereferences a null output: a startup crash).
		if (!wamJPIn.valueDefined() || !wamJVIn.valueDefined() || !wamGravIn.valueDefined() ||
				!wamDynIn.valueDefined()) {
			control.setZero();
			jtOutputValue->setData(&control);
			armControl.setZero();
			armOutputValue->setData(&armControl);
			return;
		}
		const jp_type& jp = wamJPIn.getValue();
		const jv_type& jv = wamJVIn.getValue();
		const jt_type& grav = wamGravIn.getValue();
		const jt_type& dyn = wamDynIn.getValue();
		theirJp[4] = jp[4];  // passive J5: never commanded
		ownJp = jp;  // for receive() next cycle
		haveOwnJp = true;
		jt_type ext(0.0);
		if (extTorqueIn.valueDefined()) {
			ext = extTorqueIn.getValue();
		}

		// Send [J1-J4, follower J5-J7]; the wrist's external torque is zero.
		Message sendJp, sendJv, sendExt;
		Eigen::Matrix<double, 3, 1> wristJp, wristJv;
		wrist.toFollower(jp, &wristJp);
		wrist.velocityToFollower(jv, &wristJv);
		for (int i = 0; i < 4; ++i) {
			sendJp[i] = jp[i];
			sendJv[i] = jv[i];
			// The external torque only while linked (teleop_law::forceChannel).
			sendExt[i] = (sendExtTorque && state == State::LINKED) ? ext[i] : 0.0;
		}
		for (int k = 0; k < 3; ++k) {
			sendJp[4 + k] = wristJp[k];
			sendJv[4 + k] = wristJv[k];
			sendExt[4 + k] = 0.0;
		}
		sendFlags = state == State::LINKED ? teleop_link::FLAG_LINKED : 0u;
		if (halted) {
			state = State::UNLINKED;
		} else {
			// Stamped with the start of this cycle, when the joints were sampled.
			sendOk = link.send(sendJp, sendJv, sendExt, cycleStart, static_cast<uint32_t>(mode.load()),
					modeEpoch.load(), sendFlags);
			if (!linkAlive && state == State::LINKED) {
				++linkLostEvents;  // TeleopWatch prints it
				state = State::UNLINKED;
			}
		}

		const bool otherLinked = link.legacyPeer() ? teleop_law::sendsExternalTorque(theirExtTorque)
				: (theirFlags & teleop_link::FLAG_LINKED) != 0;
		jt_type theirExtIn = teleop_law::lowPass(
				teleop_law::forceChannel(theirExtTorque, state == State::LINKED, otherLinked, period, &fadeTime),
				forceCutoff, period, &forceFiltered);
		for (int i = 0; i < 4; ++i) {  // --force-fast; a hit let through (below) passes it too
			theirExtIn[i] = forceShelf[i].step(theirExtIn[i], forceFast[i], period);
		}
		jt_type theirExtUsed = forceNotch(theirExtIn, notchHz, period);
		// A hit let through (lib/ft_core.h, HitGate; the follower's --hit-through):
		// while the follower sends its fast chain it says how far that is in,
		// and the notch, which runs on as ever, is left out of J1-J4's force
		// channel by the same share.
		hitNow = (linkAlive && state == State::LINKED && (theirFlags & teleop_link::FLAG_MEASURED_ARM) != 0)
				? teleop_link::unpackHit(theirFlags) : 0.0;
		if (hitNow > 0.0) {
			for (int i = 0; i < 4; ++i) {
				theirExtUsed[i] += hitNow * (theirExtIn[i] - theirExtUsed[i]);
			}
		}
		mix.fade(getMode(), period);
		// setContactGain(): this arm's gains with the follower's contact level, while linked.
		const double contactLevel = (state == State::LINKED && linkAlive) ? theirContact : 0.0;
		// ... and the wrist's kp, which also comes in when the follower marks a contact
		const bool live = state == State::LINKED && linkAlive;
		const unsigned marksNow = live ? theirWord.count : wristMarks;
		const bool hitSeen = live && (teleop_link::unpackHit(theirFlags) > 0.0 || teleop_link::unpackHitWrist(theirFlags) > 0.0);
		if ((marksNow != wristMarks && marksNow != 0u) || hitSeen) {
			wristHold = WRIST_HOLD;
		} else if (wristHold > 0.0) {
			wristHold -= period;
		}
		wristMarks = marksNow;
		contactGains.step(contactLevel, 4, period, live ? std::max(contactLevel, wristHold > 0.0 ? 1.0 : 0.0) : 0.0);
		if (contactOut != NULL) {  // setContactOutput()
			contactOut->store(contactLevel, std::memory_order_relaxed);
		}
		jt_type extUsed(ext), dynUsed(dyn);
		for (int i = 0; i < 4; ++i) {
			theirExtUsed[i] *= forceScale[i] * mix.force;
			extUsed[i] *= mix.own;
			dynUsed[i] = grav[i] + mix.dyn * (dyn[i] - grav[i]);
		}
		if (state == State::LINKED) {
			control = teleop_law::compute(law, theirExtUsed, extUsed, grav, dynUsed);
		} else {
			control.setZero();
		}
		// setFeedGuard(), setFeedDamping(): the channel's own torque on each of J1-J4; the joint's damper, and
		// what holding the channel's fast part back takes off it.
		{
			const bool guardLive = state == State::LINKED && linkAlive && !halted;
			const jt_type none(0.0);
			const jt_type channelTorque = teleop_law::compute(law, theirExtUsed, none, none, none);
			for (int i = 0; i < 4; ++i) {
				armGuard[i].step(channelTorque[i], jp[i], period, guardLive, contactLevel > GUARD_CONTACT);
				guardCut[i] = guardLive ? armGuard[i].applied() - channelTorque[i] : 0.0;
				guardTau[i] = guardLive ? armGuard[i].dampTorque() : 0.0;
				control[i] += guardCut[i] + guardTau[i];
			}
		}
		if (!halted) {  // linked or not: J6's own bearing drag
			control[5] += teleop_law::frictionFeedforward(j6Friction, jv[5]);
		}

		// The wrist's force channel and tether (lib/ft_core.h). The follower's
		// wrist slots hold minus the torque from outside on its J5-J7, as its
		// J1-J4 slots do; they map to J6-J8 with the position map's signs
		// (equal work on both wrists). channel: both arms linked (the same
		// fade as J1-J4's force channel) and the mode at full.
		const bool measured = linkAlive && state == State::LINKED &&
				(theirFlags & teleop_link::FLAG_MEASURED_WRIST) != 0;
		const double rise = WRIST_RISE_TIME, fall = WRIST_FALL_TIME, limit = wristLimit;
		wristUse = ft_core::toward(wristUse, measured ? 1.0 : 0.0, period / (measured ? rise : fall));
		const double channel = (fadeTime / teleop_law::FORCE_FADE_TIME) * mix.force;
		const double kFilter = wristForceCutoff > 0.0 ? 1.0 - std::exp(-2.0 * M_PI * wristForceCutoff * period) : 1.0;
		bool anyGain = false;
		for (int k = 0; k < 3; ++k) {
			wristFf[k] = 0.0;
			const int s = wrist.source[k];
			if (s < 0) {
				continue;
			}
			const double raw = measured ? wrist.sign[k] * theirWristExt[k] : 0.0;
			wristFiltered[k] += kFilter * (raw - wristFiltered[k]);
			anyGain = anyGain || wristForceGain[k] > 0.0;
			if (state == State::LINKED && !halted) {
				wristFf[k] = channel * wristUse *
						ft_core::clamp(-wristForceGain[k] * ft_core::softDeadband(wristFiltered[k], wristDeadzone), limit);
			}
			// setFeedGuard(): its fast part held back while it feeds a swing of this joint (its damper below is not)
			{
				const bool guardLive = state == State::LINKED && linkAlive && !halted;
				const double asked = wristFf[k];
				wristGuard[k].step(asked, jp[s], period, guardLive, contactLevel > GUARD_CONTACT);
				if (guardLive) {
					wristFf[k] = wristGuard[k].applied();
				}
				guardCut[4 + k] = wristFf[k] - asked;
			}
			control[s] += wristFf[k];
		}
		// The channel's damper (setWristDamping()): nothing with the gain at 0.
		{
			const double a = std::exp(-2.0 * M_PI * WRIST_DAMP_HZ * period);
			for (int k = 0; k < 3; ++k) {
				wristDampFf[k] = 0.0;
				const int s = wrist.source[k];
				if (s < 0) {
					continue;
				}
				wristDampHp[k] = a * (wristDampHp[k] + jv[s] - wristDampPrev[k]);
				wristDampPrev[k] = jv[s];
				if (state == State::LINKED && !halted && wristForceGain[k] > 0.0 && wristDamping > 0.0) {
					wristDampFf[k] = ft_core::clamp(-channel * wristUse * wristDamping * wristForceGain[k] * wristDampHp[k], WRIST_DAMP_LIMIT);
					control[s] += wristDampFf[k];
				}
				// setFeedDamping(): the guard's damper on this joint, with the channel's own inside the same bound
				guardTau[4 + k] = 0.0;
				if (state == State::LINKED && linkAlive && !halted) {
					guardTau[4 + k] = ft_core::clamp(wristDampFf[k] + wristGuard[k].dampTorque(), WRIST_DAMP_LIMIT) - wristDampFf[k];
					control[s] += guardTau[4 + k];
				}
			}
		}
		// Wrist load scaling (lib/hand_reflect.h) on J6 and J7, whose
		// partners carry the grasp point's lever: at low frequency they feel
		// the follower's measured torque times handScale, in place of what the
		// position controller and the wrist force channel deliver. J8's
		// partner turns about the tool axis, on which the grasp point lies.
		// The sensed torque passes a deadzone, and the correction is limited
		// to a slack plus the sensed torque's size: lib/hand_reflect.h.
		double want[3] = {0.0, 0.0, 0.0}, delivered[3] = {0.0, 0.0, 0.0}, handLimit[3] = {0.0, 0.0, 0.0};
		if (measured && pidIn.valueDefined()) {
			const jt_type& pid = pidIn.getValue();
			for (int k = 0; k < 2; ++k) {
				const int s = wrist.source[k];
				if (s >= 0) {
					want[k] = handScale * -wrist.sign[k] * hand_reflect::deadzone(theirWristExt[k]);
					delivered[k] = pid[s] + wristFf[k];
					handLimit[k] = hand_reflect::allowed(wristFiltered[k], HAND_LIMIT);
				}
			}
		}
		double handOut[3];
		handCorrection.step(want, delivered, handGain, HAND_FILTER, period, handLimit, handOut);
		for (int k = 0; k < 3; ++k) {
			handFf[k] = 0.0;
			const int s = wrist.source[k];
			if (s >= 0 && state == State::LINKED && !halted) {
				handFf[k] = channel * wristUse * handOut[k];
				control[s] += handFf[k];
			}
		}
		// setContactPulse(): the transient at a contact onset (lib/contact_pulse.h),
		// on the wrist joints as the wrist's force channel maps them.
		{
			const bool live = state == State::LINKED && linkAlive && !halted && otherLinked && wrist.couplesAnything();
			const bool fresh = rxNew && !(rxAge > contact_pulse::Pulse::FRESH);  // an untimed packet counts as fresh
			int joint[3];
			for (int k = 0; k < 3; ++k) {
				joint[k] = wrist.source[k] >= 5 ? wrist.source[k] - 5 : -1;
			}
			const double* p = pulse.step(theirWord, fresh, live, channel, wrist.sign, joint, period);
			for (int k = 0; k < 3; ++k) {
				pulseFf[k] = p[k];
				control[5 + k] += p[k];
			}
		}
		// The hit's twist (the follower's --hit-wrist; lib/ft_core.h, HitGate). The
		// wrists are coupled in position only, so a hit that passes beside the
		// follower's wrist reaches this one late and small: by the time the
		// follower's wrist has been pushed off its reference (a tenth of the
		// twist's impulse after 10 ms on recordings, the most
		// 44 ms after the hit). While the follower's gate is open its wrist slots
		// carry the fast chain, and J6 and J7 here get, by the share it sends,
		//     handScale x (what the hit has added to the sensed torque since the
		//     gate opened)  -  (what this joint's position controller and the
		//     wrist's force channel have added)
		// so the wrist feels the twist at once and the term goes as the coupling
		// takes over. With the pulse and the wrist's force channel it stays
		// within the wrist's limit (setWristLimit()): with the channel off both
		// are as they were. J8's partner turns about the tool's axis: left as it is.
		{
			const double shareNow = (measured && !halted) ? teleop_link::unpackHitWrist(theirFlags) : 0.0;
			const bool havePid = pidIn.valueDefined();
			for (int k = 0; k < 2; ++k) {
				hitFf[k] = 0.0;
				const int s = wrist.source[k];
				if (s < 0) {
					continue;
				}
				const double pidNow = havePid ? pidIn.getValue()[s] : 0.0;
				if (shareNow > 0.0 && !(hitWristNow > 0.0)) {  // the gate has just opened: from here on
					hitBase[k] = wristPrev[k];
					hitPidBase[k] = hitPidPrev[k];
					hitFfBase[k] = wristFfPrev[k];
				}
				if (shareNow > 0.0) {
					const double want = handScale * -wrist.sign[k] * (theirWristExt[k] - hitBase[k]);
					const double delivered = (pidNow - hitPidBase[k]) + (wristFf[k] - hitFfBase[k]);
					const double room = std::max(0.0, limit - std::fabs(s >= 5 ? pulseFf[s - 5] : 0.0) - std::fabs(wristFf[k]));
					hitFf[k] = ft_core::clamp(channel * wristUse * shareNow * (want - delivered), room);
					control[s] += hitFf[k];
				}
				hitPidPrev[k] = pidNow;
				wristFfPrev[k] = wristFf[k];
			}
			hitWristNow = shareNow;
			for (int k = 0; k < 3; ++k) {
				wristPrev[k] = theirWristExt[k];
			}
		}
		// setWristVibration(): the contact's vibration (lib/ft_core.h, Vibration),
		// on the wrist joints as the hit's twist is mapped; the part along the
		// tool's axis where setWristVibrationAxial() puts it (J7 unless told).
		{
			const bool live = state == State::LINKED && linkAlive && !halted && otherLinked && wrist.couplesAnything();
			if (rxNew) {
				vibAge = 0;
			} else if (vibAge < 1000000) {
				++vibAge;
			}
			const double g = vibGain, most = vibMost;
			double want[3] = {0.0, 0.0, 0.0};  // J6, J7, J8
			if (live && theirTailOn && vibAge <= VIB_STALE && g > 0.0 && !vibTripped) {
				for (int k = 0; k < 3; ++k) {
					const int s = wrist.source[k];
					if (s >= 5) {
						want[s - 5] += handScale * -wrist.sign[k] * theirVib[k];
					}
				}
				for (int j = 0; j < 3; ++j) {  // setWristVibrationAxial()
					want[j] += vibAxial[j] * handScale * theirVib[3];
				}
			}
			// setWristVibrationFriction(): is J6 standing still?
			if (!vibHaveQ6) {
				vibQ6Prev = jp[5];
				vibHaveQ6 = true;
			}
			vibSpeed6 += (period / VIB_SPEED_TIME) * (std::fabs(jp[5] - vibQ6Prev) / period - vibSpeed6);
			vibQ6Prev = jp[5];
			vibBoost = 0.0;
			double largest = 0.0;
			for (int j = 0; j < 3; ++j) {
				double used = std::fabs(pulseFf[j]);
				for (int k = 0; k < 3; ++k) {
					if (wrist.source[k] == 5 + j) {
						used += std::fabs(wristFf[k]) + (k < 2 ? std::fabs(hitFf[k]) : 0.0);
					}
				}
				const double room = std::max(0.0, limit - used);
				double ask = channel * g * want[j];
				if (j == 0 && vibFriction > 0.0 && ask != 0.0) {
					const double before = ft_core::clamp(ask, std::min(most, room));
					ask += wristVibrationBoost(ask, vibFriction, vibSpeed6);
					vibBoost = ft_core::clamp(ask, std::min(most, room)) - before;
				}
				vibFf[j] = ft_core::clamp(ask, std::min(most, room));
				control[5 + j] += vibFf[j];
				largest = std::max(largest, std::fabs(vibFf[j]));
			}
			vibPower += (period / VIB_GUARD_TIME) * (largest * largest - vibPower);
			const double trip = VIB_GUARD_SHARE * std::min(most, limit);  // of what a joint can in fact be given
			if (!vibTripped && g > 0.0 && vibPower > trip * trip) {
				vibTripped = true;
				++vibTrips;
			}
		}
		// The tether's slack next cycle (receive()).
		deadbandNow = wristDeadband * channel * (anyGain ? wristUse : 1.0);
		jtOutputValue->setData(&control);
		// setArmSupport(): the operator's arm carried (lib/arm_support.h). On armOutput alone: wamJPOutput is what
		// the external-torque estimate is given, and the support must not be in it.
		{
			const double q4[4] = {jp[0], jp[1], jp[2], jp[3]};
			double lift[4];
			arm_support::liftPerNewton(q4, supportAlong, lift, NULL, supportElbow);
			double rise = 0.0;
			for (int j = 0; j < 4; ++j) {
				rise += lift[j] * jv[j];
			}
			const bool supportLive = state == State::LINKED && linkAlive && !halted;
			supportForce = support.step(supportWant, supportLive, rise, period);
			const bool linkedNow = state == State::LINKED;
			if (supportLinked && !linkedNow && supportWant > 0.0) {
				supportWant = 0.0;  // the link ended: off until it is set again
			}
			supportLinked = linkedNow;
			armControl = control;
			for (int j = 0; j < 4; ++j) {
				supportTau[j] = supportForce * lift[j];
				armControl[j] += supportTau[j];
			}
			armOutputValue->setData(&armControl);
		}

		if (recorder != NULL) {
			double* row = recorder->claim();
			if (row != NULL) {
				const double nan = std::numeric_limits<double>::quiet_NaN();
				RecorderRow r(row, recorder->columns());
				r.put(cycleStart);
				r.put(static_cast<double>(cycleCount));
				r.put(cycleDt);
				r.put(jp, 8);
				r.put(jv, 8);
				r.put(grav, 8);
				if (pidIn.valueDefined()) {
					r.put(pidIn.getValue(), 8);
				} else {
					for (int i = 0; i < 8; ++i) r.put(nan);
				}
				r.put(control, 8);
				r.put(theirJp, 8);
				r.put(ext, 4);
				r.put(sendExt, 4);
				r.put(theirExtTorque, 4);
				r.put(theirExtUsed, 4);
				r.put(dyn, 4);
				for (int k = 0; k < 3; ++k) r.put(theirWristExt[k]);
				for (int k = 0; k < 3; ++k) r.put(wristFf[k]);
				for (int k = 0; k < 3; ++k) r.put(wristRef[k]);
				for (int k = 0; k < 3; ++k) r.put(handFf[k]);
				r.put(wristUse);
				r.put(deadbandNow);
				r.put(static_cast<double>(sendFlags));
				r.put(static_cast<double>(theirFlags));
				const Link::Received& rx = link.latest();
				r.put(rxNew ? 1.0 : 0.0);
				r.put(rxAge);
				r.put(static_cast<double>(rx.sequence));
				r.put(static_cast<double>(link.getStats().lost));
				r.put(linkAlive ? 1.0 : 0.0);
				r.put(static_cast<double>(static_cast<int>(state)));
				r.put(static_cast<double>(mode.load()));
				r.put(mix.force);
				r.put(mix.own);
				r.put(mix.dyn);
				r.put(halted ? 1.0 : 0.0);
				r.put(sendOk ? 1.0 : 0.0);
				r.put(static_cast<double>(recorder->dropped()));
				r.put(theirContact);
				r.put(contactGains.scale());
				for (int k = 0; k < 3; ++k) r.put(pulseFf[k]);
				r.put(static_cast<double>(theirWord.count));
				r.put(hitNow);
				r.put(hitWristNow);
				for (int k = 0; k < 2; ++k) r.put(hitFf[k]);
				r.put(contactGains.wristScale());
				r.put(contactGains.kdScale());
				for (int k = 0; k < 3; ++k) r.put(wristDampFf[k]);
				r.put(wristLimit);
				for (int k = 0; k < 4; ++k) r.put(theirVib[k]);
				for (int k = 0; k < 3; ++k) r.put(vibFf[k]);
				r.put(static_cast<double>(vibTrips));
				r.put(vibBoost);
				r.put(vibSpeed6);
				for (int j = 0; j < 4; ++j) r.put(armGuard[j].share());
				for (int k = 0; k < 3; ++k) r.put(wristGuard[k].share());
				for (int j = 0; j < 4; ++j) r.put(armGuard[j].measure());
				for (int k = 0; k < 3; ++k) r.put(wristGuard[k].measure());
				for (int j = 0; j < 4; ++j) r.put(armGuard[j].damping());
				for (int k = 0; k < 3; ++k) r.put(wristGuard[k].damping());
				for (int j = 0; j < 7; ++j) r.put(guardTau[j]);
				for (int j = 0; j < 7; ++j) r.put(guardCut[j]);
				r.put(supportForce);
				for (int j = 0; j < 4; ++j) r.put(supportTau[j]);
				recorder->commit();
			}
		}
	}

	jp_type theirJp;
	jt_type theirExtTorque;
	jt_type control;
	jt_type armControl;                 // control with the arm support on J1-J4
	arm_support::Support support;       // setArmSupport()
	std::atomic<double> supportWant;    // N
	std::atomic<double> supportAlong;   // m from the operator's elbow
	std::atomic<double> supportElbow;   // m: the operator's elbow out from the WAM's
	bool supportLinked;                 // linked last cycle
	double supportForce, supportTau[4];

private:
	DISALLOW_COPY_AND_ASSIGN(LeaderWam8g);
	friend class TeleopReference<LeaderWam8g, jp_type>;

	static void addColumns(std::vector<std::string>* c, const char* name, int n) {
		for (int i = 1; i <= n; ++i) {
			c->push_back(std::string(name) + "_" + std::to_string(i));
		}
	}

	// referenceSource's: the newest packet (non-blocking), first thing each
	// cycle. theirJp[4], the passive J5, is set in operate().
	const jp_type* receive() {
		if (!rtConfigured) {
			rt_thread::configureThisThread(rtPriority, rtCpu, &rtReport);
			rtConfigured = true;
		}
		const double now = teleop_link::now();
		cycleDt = cycleCount > 0 ? now - cycleStart : 0.0;
		cycleStart = now;
		++cycleCount;
		rxNew = false;
		if (halted) {
			linkAlive = false;
			if (!haveOwnJp) {
				return NULL;
			}
			theirJp = ownJp;
			return &theirJp;
		}
		rxNew = link.poll(now);
		linkAlive = link.valid() && (now - link.latest().arrival <= TIMEOUT);
		if (!linkAlive) {
			return NULL;
		}
		const Link::Received& rx = link.latest();
		teleop_law::adoptMode(rx.mode, rx.modeEpoch, &mode, &modeEpoch, &modeAdoptions);
		rxAge = rx.timed ? now - rx.sampleTime : std::numeric_limits<double>::quiet_NaN();
		Message position;
		if (ageReference && rx.timed) {
			position = teleop_law::agedReference(rx.jp, rx.jv, rxAge);
		} else {
			reference.update(rx.jp, rx.jv, rx.arrival, period);
			position = reference.position;
		}
		for (int i = 0; i < 4; ++i) {
			theirJp[i] = position[i];
			theirExtTorque[i] = rx.extTorque[i];
		}
		theirFlags = rx.flags;
		theirWord = contact_pulse::unpack(rx.aux);  // the level, and the onsets beside it
		theirContact = theirWord.level;
		for (int k = 0; k < 3; ++k) {
			theirWristExt[k] = rx.extTorque[4 + k];
		}
		theirTailOn = rx.hasTail;  // the follower's vibration (setWristVibration())
		for (int k = 0; k < 4; ++k) {
			theirVib[k] = rx.hasTail ? rx.tail[k] : 0.0;
		}
		const Eigen::Matrix<double, 3, 1> theirWrist = position.tail<3>();
		wrist.toLeader(theirWrist, &theirJp);
		for (int k = 0; k < 3; ++k) {
			wristRef[k] = theirJp[5 + k];
		}
		// The tether (setWristDeadband()): within the slack the reference is
		// this arm's own wrist, so its position controller asks for nothing;
		// beyond it, the usual spring on what is beyond.
		if (deadbandNow > 0.0 && wamJPIn.valueDefined()) {
			const jp_type& own = wamJPIn.getValue();
			for (int k = 0; k < 3; ++k) {
				const int s = wrist.source[k];
				if (s >= 0) {
					theirJp[s] = own[s] + ft_core::softDeadband(theirJp[s] - own[s], deadbandNow);
				}
			}
		}
		return &theirJp;
	}

	Link link;
	const teleop_law::Law law;
	const wam8g_teleop::WristMap wrist;
	const bool sendExtTorque;
	const double TIMEOUT = 0.020;  // s without a packet: the link is lost
	State state;
	bool linkAlive;  // a packet within TIMEOUT (receive())
	std::atomic<bool> halted;  // halt()
	jp_type ownJp;  // this arm's position last cycle, its reference once halted
	bool haveOwnJp;
	double period;    // s, the execution manager's
	double fadeTime;  // s both arms have been linked (teleop_law::forceChannel)
	double forceScale[4];  // J1-J4: --force-gain / teleop_law::FORCE_GAIN
	double forceCutoff;  // Hz, 0: off (--force-filter)
	jt_type forceFiltered;
	double forceFast[4];  // J1-J4: the share kept above the shelf, 1: off (--force-fast)
	teleop_law::ForceShelf forceShelf[4];
	double notchHz;  // Hz, 0: off (--force-notch)
	double j6Friction;  // Nm, 0: off (--j6-friction)
	std::atomic<int> mode;  // teleop_law::Mode (setMode(), or the follower's packets)
	std::atomic<unsigned int> modeEpoch;  // its change counter (teleop_link.h)
	std::atomic<unsigned int> modeAdoptions;
	std::atomic<unsigned int> linkLostEvents;
	teleop_law::ModeMix mix;  // the law's terms, fading to the mode
	teleop_law::Notch<jt_type> forceNotch;
	teleop_law::ReferenceTracker<Message, double> reference;
	bool ageReference;  // setAgeReference()
	int rtPriority, rtCpu;  // setRealtime()
	bool rtConfigured;
	rt_thread::Report rtReport;
	TeleopRecorder* recorder;
	double cycleStart;  // s, CLOCK_MONOTONIC at receive(): this cycle's sample time
	double cycleDt;     // s since the previous cycle's
	unsigned long cycleCount;
	bool rxNew;         // a packet arrived this cycle
	double rxAge;       // s, this cycle's start minus the packet's sample time (NaN: not timed)
	bool sendOk;

	// The wrist's force channel and tether.
	static constexpr double WRIST_FORCE_LIMIT = 0.8;      // Nm on a wrist joint, whatever the follower sends
	static constexpr double WRIST_FORCE_FILTER = 15.0;    // Hz
	static constexpr double WRIST_DAMP_HZ = 5.0;          // Hz: the damper's high-pass on the joint's velocity
	// Nm: the most the damper puts on a joint. At 1.0, with a pipe in the gripper, the leader's J7 swung past
	// 2.5 rad/s, the damper stood at its bound while the channel went on to 2.5 Nm rms, and the swing ran away.
	static constexpr double WRIST_DAMP_LIMIT = 3.0;
	static constexpr double WRIST_FORCE_DEADZONE = 0.03;  // Nm
	static constexpr double WRIST_RISE_TIME = 0.5;        // s of measured torques to full use
	static constexpr double WRIST_FALL_TIME = 0.25;       // s to none without them
	static constexpr double HAND_FILTER = 1.0;            // Hz, the wrist load scaling (lib/hand_reflect.h)
	static constexpr double HAND_LIMIT = 3.0;             // Nm it adds on a wrist joint, whatever is measured
	double wristForceGain[3];   // J6-J8 (setWristForce())
	double wristForceCutoff, wristDeadzone;
	double wristLimit;          // Nm: setWristLimit()
	double wristDamping;        // Nm s/rad per unit of wrist force gain: setWristDamping()
	double wristDampHp[3], wristDampPrev[3], wristDampFf[3];  // its high-passed velocity, the velocity last cycle, its torque
	double wristDeadband;       // rad (setWristDeadband())
	double deadbandNow;         // rad, the slack in effect
	double wristUse;            // 0..1
	double theirWristExt[3];    // the follower's wrist slots (its J5-J7)
	double wristFiltered[3];    // ... mapped to J6-J8 and low-passed
	double wristFf[3];          // the torque applied on J6-J8
	double wristRef[3];         // the follower's wrist as J6-J8, before the deadband
	double handGain;            // 0..1 (setHandReflect())
	double handScale;           // the handle's lever over the grasp point's
	double handFf[3];           // the torque the wrist load scaling applies on J6-J8
	hand_reflect::Correction handCorrection;
	uint32_t theirFlags;        // teleop_link::FLAG_*, from the follower's last packet
	double theirContact;        // the follower's contact level, 0..1 (the packet's spare word)
	contact_pulse::Word theirWord;  // ... and the rest of that word
	contact_pulse::Pulse pulse;     // setContactPulse()
	double pulseFf[3];              // its torque on J6-J8 this cycle
	double hitNow;                  // 0..1: the notch left out of J1-J4's force channel this cycle
	static constexpr double WRIST_HOLD = 0.3;  // s the wrist's kp stays up after a mark (setContactGainWrist())
	unsigned wristMarks;            // the follower's onset count last cycle
	double wristHold;               // s left of that
	double hitWristNow;             // 0..1: the share of the hit's twist on the wrist this cycle
	double hitFf[2];                // its torque, for the follower's J5 and J6 (this arm's J6 and J7)
	double hitBase[2], hitPidBase[2];  // the follower's wrist slots and this arm's controller torque when the gate opened
	double hitPidPrev[2], wristPrev[3];  // ... as they were last cycle
	double hitFfBase[2], wristFfPrev[2];  // the wrist force channel's torque on those joints when the gate opened, and last cycle
	// The contact's vibration (setWristVibration()).
	static const int VIB_STALE = 2;                 // cycles without a new packet before it is dropped
	static constexpr double VIB_GUARD_TIME = 0.5;   // s: the guard's average of the output's square
	static constexpr double VIB_GUARD_SHARE = 0.5;  // ... and the share of the most at which it trips
	double vibGain, vibMost;        // setWristVibration(): the gain, and Nm on a joint
	bool theirTailOn;               // the follower's last packet had the tail
	double theirVib[4];             // ... its numbers: Nm on the follower's J5-J7, and along the tool's axis
	double vibFf[3];                // its torque on J6-J8 this cycle
	int vibAge;                     // cycles since a packet arrived
	double vibPower;                // Nm^2: the output's mean square, largest joint
	bool vibTripped;                // the guard has switched it off
	unsigned long vibTrips;
	static constexpr double VIB_SPEED_TIME = 0.020;     // s: the average of J6's steps (one encoder step a cycle is 0.09 rad/s)
	static constexpr double VIB_STUCK = 0.05;           // rad/s: below, J6 stands still (it reads 0.02 at rest)
	static constexpr double VIB_MOVING = 0.20;          // rad/s: from here it moves (J7 under its vibration: 0.5)
	static constexpr double VIB_FRICTION_KNEE = 0.10;   // Nm asked at which most of the friction's part is in
	double vibAxial[3];             // setWristVibrationAxial(): J6, J7, J8's share of the part along the tool's axis
	double vibFriction;             // setWristVibrationFriction(): Nm
	double vibBoost;                // ... what it added on J6 this cycle
	double vibSpeed6, vibQ6Prev;    // ... J6's speed (mean size of its angle's steps), and its angle last cycle
	bool vibHaveQ6;
	feed_guard::Guard armGuard[4];    // setFeedGuard(): J1-J4's force channel
	feed_guard::Guard wristGuard[3];  // ... and the wrist's, by follower wrist joint (as wristFf)
	static constexpr double GUARD_CONTACT = 0.1;  // the follower's contact level from which the damping found stays
	double guardTau[7];               // setFeedDamping(): the damper's torque this cycle, J1-J4 then by follower wrist joint
	double guardCut[7];               // setFeedGuard(): what the hold took off the channel's torque this cycle
	std::atomic<double>* contactOut;  // setContactOutput()
	ContactGains<barrett::systems::PIDController<jp_type, jt_type>, barrett::systems::PIDController<jp_type, jt_type>::unitless_type> contactGains;
	uint32_t sendFlags;         // ... in this arm's
};
