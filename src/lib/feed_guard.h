#pragma once

/* A force channel that feeds a swing is held back (leader_wam8g --feed-guard).
 *
 * The leader's force channels put a torque on a joint that depends, through
 * the follower and what it touches, on where that joint is, and it arrives
 * late (a low-pass, the packets, the follower's own response). Against
 * something that gives, the lateness costs little. With the gripper holding
 * something rigid it is a stiff spring that answers late, which does work on
 * the joint every cycle of a swing:
 *
 *   A pipe in the gripper, its base on the table. The wrist's
 *   channel on the leader's J7 was a spring of 26 Nm/rad about 60 degrees
 *   late at 11.7 Hz; it put in 0.4 to 0.55 Nm s/rad of negative damping
 *   against the 0.37 its damper takes out there, the swing passed the
 *   damper's 1 Nm bound and ran to 7.7 rad/s rms with 7 Nm on the motor.
 *   Once the arm's channel did the same on J4 at 13.7 Hz: 8 Nm rms within
 *   half a second.
 *
 * What tells a swing from the channel's ordinary work: the energy the
 * channel's alternating torque puts into the joint's alternating motion (both
 * above `hz`: a slow push and its release are a spring's work, and a steady
 * torque gives to one half of a swing what it takes from the other), counted
 * apart for the two directions of motion over about `window`. A contact's kick throws
 * the joint one way. A swing is fed both ways, so the smaller of the two
 * energies is the measure. On seven recorded runs it reached 2.9 J on the
 * wrist and 0.75 J on the arm with the pipe and stayed under 0.16 and 0.18 J
 * in the six without it.
 *
 * First, damping. What the gripper held there rings by itself: with the pipe 81 % of the sensed force's power between
 * 4 and 60 Hz was at 9 to 15 Hz, against 10 to 19 % on a table, and after a
 * hit the force rang on at 11 to 17 Hz with the joints all but still. A
 * channel that reflects such a ring late pumps it. Holding the channel back
 * stops that and costs the force. So from `dampOn` (a part of `on`) the joint
 * gets a damper instead, on its alternating speed only:
 *
 *     torque = -damping x speed above `hz`,   damping = margin x (energy fed) / (integral of that speed squared)
 *
 * which is the negative damping the channel is seen to have, times a margin:
 * what it puts into the swing is taken out again, and a steady or slowly
 * changing force is not touched. The damping rises at once, stays while the
 * gripper is in contact (it is a property of what is held: stiffness times
 * lateness) and dies away within a second or so once it is not.
 *
 * The damping is held to what the joint's own velocity loop is known to take
 * (dampMost: 2.4 on the arm's joints unless set, which is what J4 has run in
 * contact; 1 Nm s/rad on a wrist joint unless set, and the leader sets less,
 * joint by joint: LeaderWam8g::feedGuardWristDampMost() has why). A most of 0:
 * that joint is never damped here, and the hold below is free to act at once.
 * Then, if that is not enough: when the measure passes `on`, the
 * share of the channel's FAST part on that joint alone goes down (applied():
 * its torque below slowHz, 0.3 Hz, is never held back, so a push, a hold or a
 * load carried keeps its whole force), the faster the further past it is, to
 * `floor` at the least.
 *
 * A closed-loop model set to the recording, over 300
 * things to hold that ring anywhere from 3 to 45 Hz, lightly or heavily
 * damped, soft or stiff, with up to 20 ms more lateness and a steady push
 * through the channel: of the 97 (wrist) and 68 (arm) that swing or run away
 * without a guard, this steadies 96 and 64 with the steady push whole;
 * holding all of the channel back steadies 86 and 43 and passes a quarter of
 * the push; the damping alone 87 and 15; holding back from 1.5 Hz up 65 and
 * 62 (the split adds its own lateness just above it). It stays there for `hold` after the feeding has
 * stopped and then comes back over `back`; if the swing starts again while it
 * is coming back, the next hold is twice as long (to HOLD_MOST). Less of a
 * force channel is always the steadier side: at none of it the joint has its
 * position coupling alone.
 *
 * From the first touch (dampFloor). The damping above waits for a swing:
 * three half swings, each fed. In the pipe run that had it it was on at the moment of only 30 of 90 touches; where
 * it was, the leader's J7 moved a third less per newton, the ring was down to
 * 30 % in 0.15 s against 0.23 s, and the follower took energy out of the pipe
 * (-1.7 mW) instead of putting it in (+3.3).
 * Nothing about the channel changes between a first touch and a third swing:
 * what the gripper touches makes it a spring that answers late from the
 * moment of contact. So with a floor the damping is at least that much while
 * the gripper is in contact, whether a swing has shown yet or not, and what
 * is found above it is added as before. Measured on the same recordings the
 * controllers of both arms together are -0.25 Nm s/rad on the leader's J7 with
 * the pipe and -0.10 on a table; the guard's damping on J7 ran at 0.55
 * Nm s/rad (median) for 57 s of that run. The floor is for the
 * joint the channel feeds: J7 had 17 to 37 mW from it in contact, J6 and J8
 * about 1, so the leader sets it on J7
 * alone. Out of contact it goes as the rest does, within a second or so; the
 * channel's force is not touched by it.
 *
 * No library, no ROS: test/test_contact_pulse.cpp (testFeedGuard). */

#include <algorithm>
#include <cmath>

namespace feed_guard {

struct Params {
	double hz;      // Hz: the joint's speed is high-passed here
	double window;  // s: the energies are those of about this long
	double on;      // J: fed energy, each way, from which the channel is held back; 0: the guard is off
	double floor;   // the least share the channel is held back to
	double cut;     // s from all of it to none at `on` (up to CUT_FASTEST times as fast above it)
	double hold;    // s it stays held back after the feeding has stopped
	double back;    // s from none of it to all, afterwards
	double dampOn;    // J: fed energy, each way, from which the joint is damped; 0: no damping
	double dampMost;  // Nm s/rad: the most damping
	double margin;    // the damping is this times the negative damping seen
	double quiet;     // rad/s: a speed below which the damping seen is not trusted (the integral's floor)
	double dampBound; // Nm: the most the damper puts on the joint
	double slowHz;    // Hz: the channel's torque below this is never held back (apply()); 0: all of it is
	double smoothHz;  // Hz: two poles on the speed the damper uses; 0: none
	double dampFloor; // Nm s/rad: in contact the damping is at least this, from the first touch; 0: only what a swing shows
};

/* The thresholds are from a replay of this file on nine recorded runs.
 * J1-J4's force channel: at 0.15 J nothing in the eight runs without the pipe, and in the pipe's the swing of
 * J4 is taken 0.4 s after it starts; 0.10 J would also take one bounce of a run at force gain 0.8. */
inline Params arm() {
	Params p;
	p.hz = 2.0; p.window = 0.4;
	p.on = 0.15; p.floor = 0.3; p.cut = 0.15; p.hold = 2.0; p.back = 3.0;
	p.dampOn = 0.03; p.dampMost = 2.4; p.margin = 1.5; p.quiet = 0.02; p.dampBound = 6.0;
	p.slowHz = 0.3; p.smoothHz = 60.0;
	p.dampFloor = 0.0;
	return p;
}
/* The wrist's force channel: a light joint, less energy for the same swing. At 0.05 J the pipe's three swings are
 * taken as they start, and in the eight runs without it five rings after a hit (two of them since the damper has
 * its present size); 0.08 J misses the swing that went on for 1.4 s before the one that ran away. A short first
 * hold: a ring after a tap is over in half a second. */
inline Params wrist() {
	Params p;
	p.hz = 3.0; p.window = 0.4;
	p.on = 0.05; p.floor = 0.2; p.cut = 0.15; p.hold = 1.0; p.back = 2.0;
	p.dampOn = 0.01; p.dampMost = 1.0; p.margin = 1.5; p.quiet = 0.05; p.dampBound = 3.0;
	p.slowHz = 0.3; p.smoothHz = 0.0;
	p.dampFloor = 0.0;  // per joint: the leader sets it on the joint its channel feeds (LeaderWam8g::feedDampingFloorDefault())
	return p;
}

class Guard {
public:
	static constexpr double CUT_FASTEST = 4.0;  // times `cut`'s rate, far past `on`
	static constexpr double HOLD_MOST = 30.0;   // s
	static constexpr double CALM = 10.0;        // s at all of it before the hold is the first one's again
	static constexpr double BOUT_GAP = 0.25;    // s without feeding before the next counts as a new bout
	static constexpr double DAMP_STAYS = 120.0; // s: the damping's time constant while the gripper is in contact (it is what is held that needs it)
	static constexpr double DAMP_GOES = 1.0;    // s: ... and once it is not
	static constexpr double DAMP_RISE = 0.02;   // s from none to the most
	// A contact's kick throws the joint one way, and the high-passes answer its end with a tail the other way, so
	// the joint's way back can look fed as well: two half swings. A swing is fed half swing after half swing.
	static const int DAMP_HALVES = 3;           // half swings in a row, each fed, before the damping or the hold comes on

	Guard() : p(arm()) { reset(); }
	explicit Guard(const Params& params) : p(params) { reset(); }

	void set(const Params& params) { p = params; }
	const Params& params() const { return p; }
	/* The threshold alone; 0 switches the guard off (the share goes back to all of it at once). */
	void setOn(double joules) {
		p.on = joules > 0.0 ? joules : 0.0;
		if (p.on <= 0.0) {
			shareNow = 1.0;
			since = sinceOver = 1e9;
			recovering = false;
		}
	}
	/* Hz below which the channel's torque is never held back; 0: all of it is held back alike. */
	void setSlowHz(double hz) {
		p.slowHz = hz > 0.0 ? hz : 0.0;
		haveSlow = false;
	}
	/* The most damping, Nm s/rad: what the joint's own velocity loop is known to take. */
	void setDampMost(double most) {
		p.dampMost = most > 0.0 ? most : 0.0;
		if (dampNow > p.dampMost) {
			dampNow = p.dampMost;
		}
	}
	/* Nm s/rad: the least damping while the gripper is in contact (within the most); 0: only what a swing shows.
	 * Taking it down takes the damping down with it at once (a swing that is being fed brings its own back). */
	void setDampFloor(double least) {
		p.dampFloor = least > 0.0 ? least : 0.0;
		if (dampNow > p.dampFloor) {
			dampNow = p.dampFloor;
		}
	}
	/* The damping's threshold alone; 0: no damping (what there is goes at once), the floor's with it. */
	void setDampOn(double joules) {
		p.dampOn = joules > 0.0 ? joules : 0.0;
		if (p.dampOn <= 0.0) {
			dampNow = 0.0;
		}
	}

	void reset() {
		have = false;
		prevAngle = prevSpeed = hp = 0.0;
		prevTorque = torqueHp = 0.0;
		way = 0;
		halfEnergy = sinceTurn = 0.0;
		fedHalves = 0;
		ePlus = eMinus = 0.0;
		shareNow = 1.0;
		dampNow = 0.0;
		smooth1 = smooth2 = 0.0;
		slow = 0.0;
		haveSlow = false;
		moved = 0.0;
		dampCount = 0;
		damping_ = false;
		since = sinceOver = 1e9;
		holdNow = p.hold;
		calm = 0.0;
		recovering = false;
		boutCount = 0;
	}

	/* One control cycle. torque: what the channel asks of the joint before
	 * this guard's share; angle: the joint's (its speed is taken from the
	 * angle's steps here: the library's is low-passed and late at the swing's
	 * frequency); live false (not linked, the channel off): the energies are
	 * forgotten and the share comes back as after a hold. inContact: the
	 * gripper touches or holds something (the follower's contact level), so
	 * the damping found stays even while the channel's torque is small.
	 * Returns the share to apply this cycle. */
	double step(double torque, double angle, double dt, bool live = true, bool inContact = false) {
		if (!(dt > 0.0) || !std::isfinite(torque) || !std::isfinite(angle)) {
			return shareNow;
		}
		if (!have) {
			prevAngle = angle;
			have = true;
		}
		const double speed = (angle - prevAngle) / dt;
		prevAngle = angle;
		const double a = std::exp(-2.0 * 3.14159265358979323846 * p.hz * dt);
		hp = a * (hp + speed - prevSpeed);
		prevSpeed = speed;
		const double ks = p.smoothHz > 0.0 ? 1.0 - std::exp(-2.0 * 3.14159265358979323846 * p.smoothHz * dt) : 1.0;
		smooth1 += ks * (hp - smooth1);
		smooth2 += ks * (smooth1 - smooth2);
		// the channel's slow part, which apply() never holds back
		if (!haveSlow) {
			slow = torque;
			haveSlow = true;
		}
		if (p.slowHz > 0.0) {
			slow += (1.0 - std::exp(-2.0 * 3.14159265358979323846 * p.slowHz * dt)) * (torque - slow);
		} else {
			slow = 0.0;
		}
		lastTorque = torque;
		const double applied = slow + shareNow * (torque - slow);
		// the same high-pass as the speed's, so that a spring that answers on time gives nothing either way
		torqueHp = a * (torqueHp + applied - prevTorque);
		prevTorque = applied;
		const double leak = dt / p.window;
		const double power = live ? torqueHp * hp : 0.0;
		ePlus += (hp > 0.0 ? power * dt : 0.0) - leak * ePlus;
		eMinus += (hp < 0.0 ? power * dt : 0.0) - leak * eMinus;
		moved += hp * hp * dt - leak * moved;
		// half swing by half swing: the joint turns when its alternating speed is clearly the other way
		halfEnergy += power * dt;
		sinceTurn += dt;
		const int now = hp > p.quiet ? 1 : (hp < -p.quiet ? -1 : 0);
		if (now != 0 && now != way) {
			if (way != 0) {
				fedHalves = halfEnergy > 0.05 * p.dampOn ? fedHalves + 1 : 0;
			}
			way = now;
			halfEnergy = 0.0;
			sinceTurn = 0.0;
		} else if (sinceTurn > 1.0 / p.hz) {
			fedHalves = 0;  // no swing as slow as that is counted
			way = 0;
			halfEnergy = 0.0;
			sinceTurn = 0.0;
		}
		if (!live) {
			fedHalves = 0;
		}
		if (!live) {
			ePlus = eMinus = 0.0;
		}
		const double m = measure();
		// The damper: the negative damping the channel is seen to have, times the margin.
		if (p.dampOn > 0.0 && p.dampMost > 0.0 && live && m > p.dampOn && (fedHalves >= DAMP_HALVES || damping_)) {
			const double floorMoved = p.quiet * p.quiet * p.window;
			const double seen = (ePlus + eMinus) / std::max(moved, floorMoved);
			const double want = std::min(p.dampMost, p.margin * std::max(0.0, seen));
			if (want > dampNow) {
				dampNow = std::min(want, dampNow + p.dampMost * dt / dampRise());
			}
			if (!damping_) {
				damping_ = true;
				++dampCount;
			}
		} else {
			if (m < 0.5 * p.dampOn) {
				damping_ = false;
			}
			// It stays while the gripper is on what needed it, and while the channel still feeds a little.
			const double tau = (live && (inContact || m > 0.25 * p.dampOn)) ? dampStays() : dampGoes();
			dampNow -= dampNow * dt / tau;
			if (dampNow < 1e-6) {
				dampNow = 0.0;
			}
		}
		// The floor: in contact at least this much, from the first touch (it rises as the rest does).
		if (p.dampOn > 0.0 && p.dampFloor > 0.0 && live && inContact) {
			const double least = std::min(p.dampFloor, p.dampMost);
			if (dampNow < least) {
				dampNow = std::min(least, dampNow + p.dampMost * dt / dampRise());
			}
		}
		if (sinceOver < 1e8) {
			sinceOver += dt;
		}
		// The hold: only for a swing (half swing after half swing, as the damping), and only once the damping has
		// had its chance: it is at its most, or off, or the swing is already well past the threshold.
		const bool swinging = fedHalves >= DAMP_HALVES || sinceOver < BOUT_GAP;
		const bool dampSpent = p.dampOn <= 0.0 || dampNow >= 0.95 * p.dampMost || m > 2.0 * p.on;
		if (p.on > 0.0 && m > p.on && swinging && dampSpent) {
			if (sinceOver > BOUT_GAP) {  // a new bout
				++boutCount;
				if (recovering) {
					holdNow = std::min(holdMost(), 2.0 * holdNow);
				}
			}
			since = sinceOver = 0.0;
			recovering = false;
			const double fastest = CUT_FASTEST;
			shareNow -= (dt / p.cut) * std::min(fastest, m / p.on);
			if (shareNow < p.floor) {
				shareNow = p.floor;
			}
		} else if (p.on > 0.0 && m > 0.5 * p.on) {
			since = 0.0;  // still feeding: no way back yet
		} else {
			if (since < 1e8) {
				since += dt;
			}
			if (shareNow < 1.0 && since > holdNow) {
				recovering = true;
				shareNow = std::min(1.0, shareNow + dt / p.back);
			}
		}
		if (shareNow >= 1.0) {
			recovering = false;
			calm += dt;
			if (calm > calmTime()) {
				holdNow = p.hold;
			}
		} else {
			calm = 0.0;
		}
		return shareNow;
	}

	double share() const { return shareNow; }
	/* Nm: the channel's torque as it is to be applied this cycle (after step()): its slow part whole, the rest
	 * times the share. A push, a hold or a load carried is not what feeds a swing, and is not held back. */
	double applied() const { return slow + shareNow * (lastTorque - slow); }
	/* Nm s/rad: the damper's coefficient now. */
	double damping() const { return dampNow; }
	/* Nm: the damper's torque for this cycle: against the joint's alternating speed (smoothed), within dampBound. */
	double dampTorque() const {
		const double t = -dampNow * smooth2;
		return t > p.dampBound ? p.dampBound : (t < -p.dampBound ? -p.dampBound : t);
	}
	/* rad/s: the joint's speed above `hz`, as the guard sees it (from the angle's steps). */
	double speed() const { return hp; }
	unsigned long dampings() const { return dampCount; }
	/* J: the smaller of the energies fed each way; 0 while either is taken out. */
	double measure() const { return std::max(0.0, std::min(ePlus, eMinus)); }
	unsigned long bouts() const { return boutCount; }
	double holdTime() const { return holdNow; }

private:
	static double holdMost() { const double v = HOLD_MOST; return v; }
	static double calmTime() { const double v = CALM; return v; }
	static double dampStays() { const double v = DAMP_STAYS; return v; }
	static double dampGoes() { const double v = DAMP_GOES; return v; }
	static double dampRise() { const double v = DAMP_RISE; return v; }

	Params p;
	bool have;
	double prevAngle, prevSpeed, hp;  // the angle and the speed last cycle, the speed high-passed
	double prevTorque, torqueHp;      // the torque applied last cycle, and high-passed
	int way;                          // +1, -1: which way the joint's alternating motion goes (0: not known yet)
	double halfEnergy, sinceTurn;     // J fed since it last turned, and s since then
	int fedHalves;                    // half swings in a row, each fed
	double ePlus, eMinus;             // J fed while the joint moved one way, and the other
	double shareNow;
	double dampNow;                   // Nm s/rad
	double smooth1, smooth2;          // the alternating speed through two poles, for the damper's torque
	double slow, lastTorque;          // the channel's torque below slowHz, and as asked this cycle
	bool haveSlow;
	double moved;                     // rad^2/s: the integral of the alternating speed squared, over the window
	unsigned long dampCount;
	bool damping_;
	double since;                     // s since the measure was last over half of `on`
	double sinceOver;                 // s since it was last over `on`
	double holdNow;                   // s: this hold's length
	double calm;                      // s at all of it
	bool recovering;                  // on its way back
	unsigned long boutCount;
};

}  // namespace feed_guard
