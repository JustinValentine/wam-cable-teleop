/*
 * leader_wam8g.cpp
 *
 * Teleop leader on the eight-joint wam8g (CANopen libbarrett: J1-J4 arm,
 * passive J5, Alberta wrist J6-J8), paired with a seven-joint P2 follower
 * started with --sync wam8g. Both arms' position controllers track each
 * other, and lib/teleop_law.h adds the feedforward on J1-J4.
 *
 * Usage: leader_wam8g [--law u1|u2|u4|u6] [--model legacy|cable] [--wrist] [--check]
 *                     [remoteHost] [recPort] [sendPort]
 *   --law    feedforward on J1-J4 (lib/teleop_law.h), default u6. u2, u4 and
 *            u6 need the wam8g fit in lib/leader_beta_wam8g.h; before it, run
 *            with --law u1.
 *   --wrist  couple the wrist (lib/wam8g_wrist_map.h). Without it both
 *            wrists hold their sync angles and only J1-J4 are coupled.
 *   --model  the dynamics model behind the external-torque estimate and the
 *            feedforward: legacy (lib/leader_beta_wam8g.h, the default) or
 *            cable (lib/cable_drive_dynamics.h: rigid body, inertia, the cable
 *            drive's friction elements, the wrist's gravity; ident/).
 *   --wrist-force, --wrist-deadband  the wrist with the follower's
 *            force/torque sensor (lib/ft_core.h; docs/force-torque-sensor.md).
 *   --check  check the configuration and print the settings, without
 *            opening the CAN bus.
 *   Defaults: remoteHost 127.0.0.1, recPort 5555, sendPort 5554.
 *
 * The position gains for J1-J4 are the Ares leader's (lib/wam8g_teleop.h);
 * J5-J8 keep the robot's configured gains.
 */

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <barrett/detail/stl_utils.h>
#include <barrett/os.h>
#include <barrett/products/product_manager.h>
#include <barrett/systems.h>
#include <barrett/units.h>

#define BARRETT_SMF_VALIDATE_ARGS
// The eight-joint wam8g only, through the guarded Wam8g view; configure_pm
// checks its calibration flags before any puck is woken.
#define BARRETT_SMF_WAM8G
#define BARRETT_SMF_CONFIGURE_PM
#include <barrett/standard_main_function.h>

#include "lib/background_state_publisher.h"
#include "lib/cable_drive_dynamics.h"
#include "lib/cable_params_leader.h"
#include "lib/clean_exit.h"
#include "lib/cpu_latency.h"
#include "lib/teleop_mode.h"
#include "lib/safety_watch.h"
#include "lib/dynamic_external_torque.h"
#include "lib/estimator_systems.h"
#include "lib/joy_button_ros.h"
#include "lib/leader_beta_wam8g.h"
#include "lib/leader_wam8g.h"
#include "lib/teleop_app.h"
#include "lib/teleop_recorder.h"
#include "lib/live_view.h"
#include "lib/wam8g_config.h"
#include "lib/wam8g_teleop.h"

using namespace barrett;
using detail::waitForEnter;

namespace {

const char* const PROGRAM = "leader_wam8g";

/* The safety board's velocity fault limit, rad/s per joint (warning at 90%).
 * The board powers up with 1.0 (warning 0.5) and the library leaves it, so it
 * is set at every start. At 3.0 (Barrett's advice) a fast forearm roll faulted
 * the leader at 3.3 rad/s on J3. */
const double VELOCITY_LIMIT = 4.0;

struct Options {
	teleop_law::Law law;
	teleop_law::ForceGains forceGain;  // 0.5 on J1-J4
	double forceFilter;
	double forceFast[4];  // --force-fast: the share of J1-J4's force channel kept above the shelf; 1: off
	double forceNotch;
	double velocityLimit;
	double j6Friction;
	bool cableModel;   // --model cable
	double ffFriction;  // --ff-friction: share of the friction elements in the feedforward
	double ffInertia;   // --ff-inertia: share of the inertial torque in the feedforward
	double ffFrictionRest;  // --ff-friction-rest: the friction share of a joint that is nearly still; negative: the same
	double ffFrictionContact;  // --ff-friction-contact: the part of the friction share kept in contact; 1: all of it
	bool wristGravity;  // --no-wrist-gravity clears it
	bool wrist;
	double wristForce[3];     // --wrist-force: J6-J8
	double wristForceFilter;  // --wrist-force-filter, Hz
	double wristForceDeadzone;  // --wrist-force-deadzone, Nm
	double wristDeadbandDeg;  // --wrist-deadband
	double wristLimit;        // --wrist-limit, Nm
	double wristDamping;      // --wrist-damping, Nm s/rad per unit of --wrist-force
	double wristVibration[2]; // --wrist-vibration: its gain (0: off), and --wrist-vibration-most: Nm on a joint
	double wristVibrationAxial[3];  // --wrist-vibration-axial: J6, J7, J8's share of the part along the tool's axis
	double wristVibrationFriction;  // --wrist-vibration-j6-friction: Nm added on a J6 that stands still
	double feedGuard[2];            // --feed-guard: J of fed energy from which J1-J4's force channel, and the wrist's, are held back; 0: off
	double feedDamping[2];          // --feed-damping: J of fed energy from which a joint is damped instead, arm and wrist; 0: off
	double feedDampingFloor[3];     // --feed-damping-floor: Nm s/rad on J6, J7, J8 from the first touch, while in contact; 0: off
	double feedDampingMost[3];      // --feed-damping-most: the most the guard damps J6, J7, J8, Nm s/rad; 0: that joint is never damped
	double wristGain[3];      // --wrist-gain: the configured kp and kd of J6-J8, times this
	double handReflect;       // --hand-reflect: 0 to 1 (lib/hand_reflect.h)
	double contactGain;       // --contact-gain: kp and kd in contact, times up to this; 1: off (lib/contact_gains.h)
	double contactGainWrist;  // --contact-gain-wrist: kp of J6 and J7 in contact and at a mark, times up to this; 1: off
	double contactGainKd;     // --contact-gain-kd: kd of J1-J4 in contact, times up to this (1 to 2); 0: with kp, as --contact-gain
	double contactPulse[2];   // --contact-pulse: Nm per m/s of approach speed (0: off), and the most on a joint, Nm
	double contactPulseShape[3];  // --contact-pulse-hz, -decay (ms), -lead (degrees): the burst's shape
	double contactPulseLeast;     // --contact-pulse-least: Nm, the least size of a pulse whatever the approach speed; 0: by the speed alone
	double armSupport[3];         // --arm-support n, --arm-support-at m, --arm-support-elbow m: N upward on the operator's forearm, m
	                              // from their elbow, and their elbow m out along the forearm link from the WAM's; 0: none
	double armSupportButton;      // --arm-support-button: the navigation controller's button for it (1: its circle); -1: none
	double armSupportSteps[2];    // --arm-support-steps first,step: N at the button's first tap, and more per tap after it
	double handLever;         // --hand-lever: wrist centre to the handle, m
	double graspLever;        // --grasp-lever: the follower's wrist centre to its grasp point, m
	bool check;
	teleop_app::Options app;  // the low-latency options (lib/teleop_app.h)
	std::string remoteHost;
	int recPort;
	int sendPort;
	Options()
		: law(teleop_law::U6), forceFilter(0.0), forceNotch(0.0), velocityLimit(VELOCITY_LIMIT),
		  j6Friction(0.0), cableModel(false), ffFriction(0.0), ffInertia(0.0), ffFrictionRest(-1.0), ffFrictionContact(1.0), wristGravity(true),
		  wrist(false), wristForceFilter(LeaderWam8g::wristForceFilterDefault()),
		  wristForceDeadzone(LeaderWam8g::wristForceDeadzoneDefault()), wristDeadbandDeg(0.0),
		  wristLimit(LeaderWam8g::wristForceLimit()), wristDamping(LeaderWam8g::wristDampingDefault()),
		  handReflect(0.0), handLever(0.07), graspLever(0.21),
		  check(false), remoteHost("127.0.0.1"),
		  recPort(5555), sendPort(5554) {
		wristForce[0] = wristForce[1] = wristForce[2] = 0.0;
		wristGain[0] = wristGain[1] = wristGain[2] = 1.0;
		contactGain = 1.0;
		contactGainWrist = 1.0;
		contactGainKd = 0.0;
		contactPulse[0] = 0.0;
		contactPulse[1] = 0.4;
		contactPulseLeast = 0.0;
		armSupport[0] = 0.0;
		armSupport[1] = arm_support::alongDefault();
		armSupport[2] = 0.0;
		armSupportButton = -1.0;
		armSupportSteps[0] = arm_support::firstDefault();
		armSupportSteps[1] = arm_support::stepDefault();
		wristVibration[0] = 0.0;
		wristVibration[1] = LeaderWam8g::wristVibrationMostDefault();
		wristVibrationAxial[0] = 0.0;
		wristVibrationAxial[1] = 1.0;
		wristVibrationAxial[2] = 0.0;
		wristVibrationFriction = 0.0;
		feedGuard[0] = LeaderWam8g::feedGuardArmDefault();
		feedGuard[1] = LeaderWam8g::feedGuardWristDefault();
		feedDamping[0] = LeaderWam8g::feedDampingArmDefault();
		feedDamping[1] = LeaderWam8g::feedDampingWristDefault();
		for (int k = 0; k < 3; ++k) {
			feedDampingFloor[k] = LeaderWam8g::feedDampingFloorDefault(k);
			feedDampingMost[k] = LeaderWam8g::feedGuardWristDampMost(k);
		}
		for (int i = 0; i < 4; ++i) {
			forceFast[i] = 1.0;
		}
		contactPulseShape[0] = contact_pulse::Pulse::HZ;
		contactPulseShape[1] = 1e3 * contact_pulse::Pulse::DECAY;
		contactPulseShape[2] = 0.0;
	}
	bool wristForceOn() const { return wristForce[0] > 0.0 || wristForce[1] > 0.0 || wristForce[2] > 0.0; }
};

void printUsage() {
	printf("Usage: %s [--law u1|u2|u4|u6] [--force-gain g] [--force-filter hz] [--force-notch hz]\n"
			"       [--force-fast j1,j2,j3,j4] [--velocity-limit v] [--j6-friction nm] [--model legacy|cable]\n"
			"       [--ff-friction s [--ff-friction-rest s] [--ff-friction-contact s]] [--ff-inertia s] [--no-wrist-gravity]\n"
			"       [--wrist] [--check]\n"
			"       [--wrist-force g] [--wrist-deadband deg] [--wrist-force-filter hz] [--wrist-force-deadzone nm]\n"
			"       [--wrist-limit nm] [--wrist-damping b]\n"
			"       [--wrist-vibration g [--wrist-vibration-most nm] [--wrist-vibration-axial j6,j7,j8]\n"
			"        [--wrist-vibration-j6-friction nm]] [--feed-guard arm,wrist] [--feed-damping arm,wrist]\n"
			"       [--feed-damping-floor j6,j7,j8] [--feed-damping-most j6,j7,j8]\n"
			"       [--hand-reflect g] [--hand-lever m] [--grasp-lever m] [--wrist-gain s]\n"
			"       [--contact-gain f] [--contact-gain-wrist f] [--contact-gain-kd f]\n"
			"       [--contact-pulse nm_per_m/s [--contact-pulse-most nm] [--contact-pulse-least nm]]\n"
			"       [--arm-support n [--arm-support-at m] [--arm-support-elbow m]] [--arm-support-button n [--arm-support-steps first,step]]\n"
			"       [--contact-pulse-hz hz] [--contact-pulse-decay ms] [--contact-pulse-lead deg]\n"
			"       [remoteHost] [recPort] [sendPort]\n"
			"  --law    feedforward on J1-J4, default u6:\n"
			"             u1  position-position\n"
			"             u2  + dynamics compensation\n"
			"             u4  4C: + force channels\n"
			"             u6  4C + local force feedback\n"
			"           u2, u4 and u6 need the wam8g fit in lib/leader_beta_wam8g.h.\n"
			"  --force-gain  the force channel's gain in u4 and u6 (0 to 1), one for J1-J4\n"
			"           or four comma-separated (e.g. 0.4,0.4,0.2,0.4), default 0.5\n"
			"  --force-filter  a low-pass on the force channel in Hz, default 0 (off)\n"
			"  --force-fast  per arm joint J1-J4, the share of its force channel kept above 2 Hz / share; all of it\n"
			"           below 2 Hz, a steady force whole (0.1 to 1), default 1,1,1,1 (off); 'F' changes J4's share\n"
			"  --force-notch  a notch on the force channel in Hz (Q 0.7), default 0 (off)\n"
			"  --velocity-limit  the safety board's velocity fault limit in rad/s per joint\n"
			"           (0 to 5], default 4 (warning at 90%%)\n"
			"  --j6-friction  J6's friction feedforward in Nm (0 to 2), default 0 (off);\n"
			"           wam8g_j6_friction measures J6's friction, 'f' changes it live\n"
			"  --model  the dynamics model of the external-torque estimate and the feedforward:\n"
			"           legacy (lib/leader_dynamics.h, default) or cable (the cable-drive model,\n"
			"           lib/cable_params_leader.h, from `wam cal model leader`)\n"
			"  --ff-friction  with --model cable: the share (0 to 1) of the cable friction in the\n"
			"           feedforward, default 0 (the estimate always uses all of it); 'm' changes it live\n"
			"  --ff-friction-rest  with it: the share on a joint that is nearly still (under 20 mrad/s;\n"
			"           the full share from 80 mrad/s), so that the arm stays where the hand leaves it\n"
			"           (lib/cable_drive_model.h, speedShare). Default: the same at every speed\n"
			"  --ff-friction-contact  with it: the part (0 to 1) of that share kept while the follower's\n"
			"           gripper is in contact (its contact level; lib/cable_drive_model.h, contactShare): the\n"
			"           friction left to the arm then damps the slow swing of a held press. Default 1 (no change)\n"
			"  --ff-inertia  with --model cable: the share (0 to 1) of the inertial torque in the\n"
			"           feedforward, default 0\n"
			"  --no-wrist-gravity  with --model cable: leave out the wrist's gravity correction\n"
			"  --wrist  couple the wrist (wam8g J6, J7, J8 -> P2 J5, J6, J7)\n"
			"  --wrist-force  with --wrist and the follower's --ft wrist|all: the gain (0 to 1) on the wrist\n"
			"           torques its force/torque sensor measured, one for J6-J8 or three comma-separated;\n"
			"           default 0 (off). 'w' changes it live\n"
			"  --wrist-deadband  with --wrist: the wrist's position coupling pulls only beyond this many\n"
			"           degrees (0 to 10), default 0 (off: the plain coupling). With --wrist-force it is in\n"
			"           effect only while the follower's measured torques arrive. 'w' changes it live\n"
			"  --wrist-force-filter  the wrist force channel's low-pass in Hz (0: off), default 15\n"
			"  --wrist-force-deadzone  the measured wrist torque below which it stays out, Nm, default 0.03\n"
			"  --wrist-limit  the most the wrist's force channel, the hit's twist and the contact transient put on\n"
			"           a wrist joint together, Nm (0.2 to 5.8: 0.8 of what the J7/J8 motors can give), default 0.8.\n"
			"           The third number of 'w' changes it live\n"
			"  --wrist-damping  with --wrist-force: each wrist joint is also damped above 5 Hz, by this many Nm s/rad\n"
			"           per unit of its gain (0 to 1, default 0.5; 0: off), 1 Nm at most: without it the channel\n"
			"           returns the gripper's own inertia late and the wrist swings at 10 Hz (2026-11-24, gain 0.5).\n"
			"           The fourth number of 'w' changes it live\n"
			"  --wrist-vibration  with --wrist and the follower's --vibration: what the follower's sensor reads above\n"
			"           80 Hz (a contact's first instants, a slide, a contact that grows) is played on J6-J8 as it\n"
			"           comes, with this gain: 1 is the handle's lever, more is louder (0 to 4; default 0, off).\n"
			"           It switches itself off if it sustains itself. 'v' changes it live\n"
			"  --wrist-vibration-most  the most it puts on a wrist joint, Nm (0.1 to 3, default 1), within --wrist-limit\n"
			"  --feed-damping  a force channel that feeds a swing of a joint (something in the gripper that rings, or is\n"
			"           rigid: lib/feed_guard.h): the joint's fast motion is damped by as much as the channel is seen to\n"
			"           put in, up to what the joint is known to take (10, 8, 3.3, 2.4 Nm s/rad on J1-J4, 1 on J6-J8),\n"
			"           and the force is left as it is. J of energy fed each way from which this starts, for J1-J4's\n"
			"           channel and the wrist's. Default 0.03,0.01; 0 switches that one off. 'G' changes them live\n"
			"  --feed-damping-floor  ... and on the wrist from the first touch: while the gripper is in contact J6, J7,\n"
			"           J8 are damped by at least this much, Nm s/rad, above 3 Hz, before any swing has shown (0 to 1).\n"
			"           Default 0,0.5,0: J7, the joint the wrist's channel feeds. 'D' changes J7's live\n"
			"  --feed-damping-most  the most the guard damps J6, J7, J8, Nm s/rad (0 to 1; 0: that joint is never damped,\n"
			"           its channel is held back at once). Default 0.4,0.5,0: more than a wrist joint's own loop takes\n"
			"           rings it at 50-65 Hz (J8 at 0.7, J7 at 0.94 on 2026-11-26). 1,1,1: as until then. The numbers\n"
			"           after J7's floor in 'D' change them live. A floor is held to its joint's most\n"
			"  --feed-guard  ... and if the swing still grows: the channel's part faster than 0.3 Hz is held back on that\n"
			"           joint (to 0.3, or 0.2 on the wrist, at the least) and comes back by itself; a steady force is\n"
			"           never held back. J of energy fed each way from which this starts. Default 0.15,0.05; 0: off\n"
			"  --wrist-vibration-axial  where the part along the gripper's axis is played, which is most of a\n"
			"           contact's vibration and belongs to no wrist joint: the share (0 to 1) of it on J6, J7, J8.\n"
			"           Default 0,1,0 (J7 alone, as before). J8 turns five times as far for a Nm as J7. 'V' changes it live\n"
			"  --wrist-vibration-j6-friction  Nm (0 to 0.4, default 0) added to the vibration on J6 while J6 stands\n"
			"           still, so that its friction (about 0.3 Nm) does not swallow a small one; the second of 'V'\n"
			"  --hand-reflect  with --wrist and the follower's --ft wrist|all: below 1 Hz, J6 and J7 feel the\n"
			"           follower's measured wrist torque scaled by the two levers (lib/hand_reflect.h), in\n"
			"           place of what the position coupling delivers. Gain 0 to 1, default 0 (off).\n"
			"           'h' changes it live\n"
			"  --hand-lever, --grasp-lever  the handle's distance from this wrist's centre and the grasp\n"
			"           point's from the follower's along its tool axis, as its sensor sees it\n"
			"           (scripts/grasp_lever.py), m; defaults 0.07 and 0.21\n"
			"  --wrist-gain  the position coupling of J6-J8 as a share (0.2 to 1) of the configured kp and kd, one\n"
			"           value or three comma-separated; default 1. The wrist coupling passes torque one to\n"
			"           one, and the handle is closer to its wrist's axes than the gripper to the\n"
			"           follower's (0.07 against about 0.165 m), so at 1 the hand holds about 2.4 times the\n"
			"           force at the gripper: 0.4 makes them equal. The follower's wrist follows as\n"
			"           before; a contact felt through the wrist is softer by the same share\n"
			"  --contact-pulse  with --wrist and the follower's --contact-onset: at each contact onset the\n"
			"           follower marks, J6-J8 play a decaying 60 Hz burst of 40 ms (lib/contact_pulse.h), its\n"
			"           size this many Nm per m/s of approach speed (0 to 3; default 0, off; 1.2 gives 0.15 Nm,\n"
			"           2 N at the handle, at a 0.13 m/s tap) and never above --contact-pulse-most Nm on a\n"
			"           joint (0 to 0.5, default 0.4). 'o' changes both live\n"
			"  --contact-gain-kd f  kd of J1-J4 in contact times up to f (1 to 2) in place of --contact-gain's factor, which\n"
			"           then scales kp alone; 0 (the default): kd goes with kp. With both doubled the two arms hum at\n"
			"           50-57 Hz in a firm contact. The same on the follower. The third number of 'k' changes it live\n"
			"  --arm-support n  the operator's own arm carried: n newtons upward (0 to 40; default 0, none) on the forearm\n"
			"           link, --arm-support-at metres from the operator's elbow (0 to 0.30, default 0.16), as torques on\n"
			"           J2-J4 while linked (lib/arm_support.h). 20 to 30 N carry an arm strapped along the forearm.\n"
			"           --arm-support-elbow: where the operator's elbow is, m out along the forearm link from the WAM's\n"
			"           (0 to 0.30, default 0); with their shoulder in front of the WAM's it is past the WAM's elbow.\n"
			"           It comes in at 10 N/s, is kept out of the external-torque estimate, fades above 0.3 m/s of\n"
			"           rise. It never turns itself off: with no arm on it, it lifts the arm. 's' sets them live.\n"
			"           When the link ends it is off until it is set again\n"
			"  --arm-support-button n  the navigation controller's button n (1: its circle) sets it, with neither trigger\n"
			"           down: a tap turns it on at --arm-support-steps' first newtons (12) and each tap after it adds the\n"
			"           step (4), up to 40 N; held for 0.6 s it is off. Only while linked. Needs ROS (the joystick's\n"
			"           messages, as the follower's --j7-stick). -1 (default): no button\n"
			"  --contact-pulse-least nm  the least size of that burst, Nm (0 to 0.8; never above the most), whatever the\n"
			"           approach speed: a contact made slowly or through something held then still gives a tick.\n"
			"           Default 0 (by the speed alone). 'O' changes it live\n"
			"  --contact-gain-wrist f  kp alone of J6 and J7 times up to f (1 to 2) with the follower's contact level, and\n"
			"           at once for 0.3 s from each contact it marks (lib/contact_gains.h). With the follower's own\n"
			"           --contact-gain-wrist at the same factor the hand's share of a load stays what it is. Default 1\n"
			"           (off); the second number of 'k' changes it live. The follower's --hit-wrist (the hit's twist on J6\n"
			"           and J7) and --hit-through (the notch left out for a hit) need nothing set here\n"
			"  --contact-pulse-hz, --contact-pulse-decay, --contact-pulse-lead  the burst's shape: its frequency\n"
			"           (60 to 125 Hz, default 60), its decay time (3 to 12 ms, default 12) and the lead of its sine\n"
			"           (0 to 90 degrees, default 0; at 90 the first sample is the largest instead of 0). A faster,\n"
			"           shorter burst is a tick where the default is a shove. With another shape than the default\n"
			"           --contact-pulse-most may go up to 0.8 Nm as far as the burst's impulse, absolute and net,\n"
			"           stays within the default's at 0.5 Nm (lib/contact_pulse.h, mostFor). 'o' changes them live\n"
			"  --check  check the configuration without opening the CAN bus\n"
			"%s"
			"  Defaults: remoteHost=127.0.0.1, recPort=5555, sendPort=5554\n", PROGRAM, teleop_app::usage());
}

bool parseOptions(int argc, char** argv, Options* o) {
	std::vector<std::string> positional;
	for (int i = 1; i < argc; ++i) {
		const std::string a(argv[i]);
		const int app = teleop_app::parse(argc, argv, &i, &o->app, PROGRAM);
		if (app < 0) {
			return false;
		} else if (app > 0) {
			continue;
		}
		if (a == "--law") {
			if (i + 1 >= argc || !teleop_law::parse(argv[i + 1], &o->law)) {
				printf("%s: --law takes u1, u2, u4 or u6.\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--force-gain") {
			if (i + 1 >= argc || !teleop_law::parseForceGain(argv[i + 1], &o->forceGain)) {
				printf("%s: --force-gain takes one number from 0 to 1, or four comma-separated.\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--force-filter") {
			if (i + 1 >= argc || !teleop_law::parseForceFilter(argv[i + 1], &o->forceFilter)) {
				printf("%s: --force-filter takes Hz from 0 (off) to 100.\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--force-fast") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 4, LeaderWam8g::forceFastLeast(), 1.0, o->forceFast)) {
				printf("%s: --force-fast takes four shares, for J1,J2,J3,J4 (%.1f to 1; 1: off).\n", PROGRAM,
						LeaderWam8g::forceFastLeast());
				return false;
			}
			++i;
		} else if (a == "--force-notch") {
			if (i + 1 >= argc || !teleop_law::parseForceFilter(argv[i + 1], &o->forceNotch)) {
				printf("%s: --force-notch takes Hz from 0 (off) to 100.\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--velocity-limit") {
			char* end = NULL;
			const double v = i + 1 < argc ? std::strtod(argv[i + 1], &end) : 0.0;
			if (i + 1 >= argc || end == argv[i + 1] || *end != '\0' || !(v > 0.0 && v <= 5.0)) {
				printf("%s: --velocity-limit takes rad/s per joint, above 0 and up to 5.\n", PROGRAM);
				return false;
			}
			o->velocityLimit = v;
			++i;
		} else if (a == "--j6-friction") {
			char* end = NULL;
			const double v = i + 1 < argc ? std::strtod(argv[i + 1], &end) : -1.0;
			if (i + 1 >= argc || end == argv[i + 1] || *end != '\0' || !(v >= 0.0 && v <= 2.0)) {
				printf("%s: --j6-friction takes Nm from 0 (off) to 2.\n", PROGRAM);
				return false;
			}
			o->j6Friction = v;
			++i;
		} else if (a == "--model") {
			const std::string m = i + 1 < argc ? argv[i + 1] : "";
			if (m != "legacy" && m != "cable") {
				printf("%s: --model takes legacy or cable.\n", PROGRAM);
				return false;
			}
			o->cableModel = (m == "cable");
			++i;
		} else if (a == "--ff-friction" || a == "--ff-inertia" || a == "--ff-friction-rest" || a == "--ff-friction-contact") {
			char* end = NULL;
			const double v = i + 1 < argc ? std::strtod(argv[i + 1], &end) : -1.0;
			if (i + 1 >= argc || end == argv[i + 1] || *end != '\0' || !(v >= 0.0 && v <= 1.0)) {
				printf("%s: %s takes a share from 0 to 1.\n", PROGRAM, a.c_str());
				return false;
			}
			(a == "--ff-friction" ? o->ffFriction : a == "--ff-inertia" ? o->ffInertia :
					a == "--ff-friction-rest" ? o->ffFrictionRest : o->ffFrictionContact) = v;
			++i;
		} else if (a == "--no-wrist-gravity") {
			o->wristGravity = false;
		} else if (a == "--wrist") {
			o->wrist = true;
		} else if (a == "--wrist-force") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 3, 0.0, 1.0, o->wristForce)) {
				printf("%s: --wrist-force takes one gain from 0 to 1, or three comma-separated (J6,J7,J8).\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--wrist-deadband") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 10.0, &o->wristDeadbandDeg)) {
				printf("%s: --wrist-deadband takes degrees from 0 (off) to 10.\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--wrist-force-filter") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 100.0, &o->wristForceFilter)) {
				printf("%s: --wrist-force-filter takes Hz from 0 (off) to 100.\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--wrist-limit") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, LeaderWam8g::wristLimitLeast(), LeaderWam8g::wristLimitMost(),
			                           &o->wristLimit)) {
				printf("%s: --wrist-limit takes Nm from %.1f to %.1f.\n", PROGRAM, LeaderWam8g::wristLimitLeast(), LeaderWam8g::wristLimitMost());
				return false;
			}
			++i;
		} else if (a == "--wrist-vibration") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, LeaderWam8g::wristVibrationGainMost(), &o->wristVibration[0])) {
				printf("%s: --wrist-vibration takes a gain from 0 (off) to %.0f.\n", PROGRAM, LeaderWam8g::wristVibrationGainMost());
				return false;
			}
			++i;
		} else if (a == "--wrist-vibration-most") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, LeaderWam8g::wristVibrationMostLeast(),
			                           LeaderWam8g::wristVibrationMostMost(), &o->wristVibration[1])) {
				printf("%s: --wrist-vibration-most takes Nm from %.1f to %.1f.\n", PROGRAM, LeaderWam8g::wristVibrationMostLeast(),
						LeaderWam8g::wristVibrationMostMost());
				return false;
			}
			++i;
		} else if (a == "--feed-damping") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 2, 0.0, LeaderWam8g::feedGuardMost(), o->feedDamping)) {
				printf("%s: --feed-damping takes two energies in J, for J1-J4's force channel and the wrist's (0 to %.0f; 0: off).\n",
						PROGRAM, LeaderWam8g::feedGuardMost());
				return false;
			}
			++i;
		} else if (a == "--feed-damping-floor") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 3, 0.0, LeaderWam8g::feedDampingFloorMost(), o->feedDampingFloor)) {
				printf("%s: --feed-damping-floor takes three dampings in Nm s/rad, for J6,J7,J8 (0 to %.0f; 0: off).\n",
						PROGRAM, LeaderWam8g::feedDampingFloorMost());
				return false;
			}
			++i;
		} else if (a == "--feed-damping-most") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 3, 0.0, LeaderWam8g::feedDampingFloorMost(), o->feedDampingMost)) {
				printf("%s: --feed-damping-most takes three dampings in Nm s/rad, for J6,J7,J8 (0 to %.0f).\n",
						PROGRAM, LeaderWam8g::feedDampingFloorMost());
				return false;
			}
			++i;
		} else if (a == "--feed-guard") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 2, 0.0, LeaderWam8g::feedGuardMost(), o->feedGuard)) {
				printf("%s: --feed-guard takes two energies in J, for J1-J4's force channel and the wrist's (0 to %.0f; 0: off).\n",
						PROGRAM, LeaderWam8g::feedGuardMost());
				return false;
			}
			++i;
		} else if (a == "--wrist-vibration-axial") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 3, 0.0, 1.0, o->wristVibrationAxial)) {
				printf("%s: --wrist-vibration-axial takes three shares from 0 to 1, for J6,J7,J8 (0,1,0: J7 alone).\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--wrist-vibration-j6-friction") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, LeaderWam8g::wristVibrationFrictionMost(),
			                           &o->wristVibrationFriction)) {
				printf("%s: --wrist-vibration-j6-friction takes Nm from 0 to %.1f.\n", PROGRAM, LeaderWam8g::wristVibrationFrictionMost());
				return false;
			}
			++i;
		} else if (a == "--wrist-damping") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, LeaderWam8g::wristDampingMost(), &o->wristDamping)) {
				printf("%s: --wrist-damping takes Nm s/rad per unit of gain from 0 (off) to %.1f.\n", PROGRAM, LeaderWam8g::wristDampingMost());
				return false;
			}
			++i;
		} else if (a == "--wrist-force-deadzone") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 0.5, &o->wristForceDeadzone)) {
				printf("%s: --wrist-force-deadzone takes Nm from 0 to 0.5.\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--wrist-gain") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 3, 0.2, 1.0, o->wristGain)) {
				printf("%s: --wrist-gain takes a share from 0.2 to 1, one value or three comma-separated (J6,J7,J8).\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--contact-gain-wrist") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 1.0, 2.0, &o->contactGainWrist)) {
				printf("%s: --contact-gain-wrist takes a factor from 1 (off) to 2.\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--contact-gain") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 1.0, 2.0, &o->contactGain)) {
				printf("%s: --contact-gain takes a factor from 1 (off) to 2.\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--contact-gain-kd") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 2.0, &o->contactGainKd) ||
					(o->contactGainKd > 0.0 && o->contactGainKd < 1.0)) {
				printf("%s: --contact-gain-kd takes a factor from 1 to 2, or 0 (kd with kp).\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--contact-pulse") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, contact_pulse::Pulse::gainMost(), &o->contactPulse[0])) {
				printf("%s: --contact-pulse takes Nm per m/s of approach speed, 0 (off) to %.0f.\n", PROGRAM,
						contact_pulse::Pulse::gainMost());
				return false;
			}
			++i;
		} else if (a == "--arm-support") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, arm_support::forceMost(), &o->armSupport[0])) {
				printf("%s: --arm-support takes newtons from 0 (none) to %.0f.\n", PROGRAM, arm_support::forceMost());
				return false;
			}
			++i;
		} else if (a == "--arm-support-button") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, -1.0, 31.0, &o->armSupportButton) ||
					o->armSupportButton != std::floor(o->armSupportButton)) {
				printf("%s: --arm-support-button takes a joystick button number (1: the navigation controller's circle; -1: none).\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--arm-support-steps") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 2, 1.0, arm_support::forceMost(), o->armSupportSteps)) {
				printf("%s: --arm-support-steps takes first,step in newtons, each from 1 to %.0f.\n", PROGRAM, arm_support::forceMost());
				return false;
			}
			++i;
		} else if (a == "--arm-support-elbow") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, arm_support::elbowMost(), &o->armSupport[2])) {
				printf("%s: --arm-support-elbow takes metres out from the WAM's elbow, 0 to %.2f.\n", PROGRAM, arm_support::elbowMost());
				return false;
			}
			++i;
		} else if (a == "--arm-support-at") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, arm_support::alongLeast(), arm_support::alongMost(), &o->armSupport[1])) {
				printf("%s: --arm-support-at takes metres from the operator's elbow, %.0f to %.2f.\n", PROGRAM, arm_support::alongLeast(), arm_support::alongMost());
				return false;
			}
			++i;
		} else if (a == "--contact-pulse-least") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, contact_pulse::Pulse::peakMost(), &o->contactPulseLeast)) {
				printf("%s: --contact-pulse-least takes Nm from 0 to %.1f.\n", PROGRAM, contact_pulse::Pulse::peakMost());
				return false;
			}
			++i;
		} else if (a == "--contact-pulse-most") {
			// its upper end depends on the shape, which may come later on the line: checked after the loop
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, contact_pulse::Pulse::peakMost(), &o->contactPulse[1])) {
				printf("%s: --contact-pulse-most takes Nm from 0 to %.1f (to %.1f with another shape than the default).\n", PROGRAM,
						contact_pulse::Pulse::most(), contact_pulse::Pulse::peakMost());
				return false;
			}
			++i;
		} else if (a == "--contact-pulse-hz") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, contact_pulse::Pulse::hzLeast(), contact_pulse::Pulse::hzMost(),
					&o->contactPulseShape[0])) {
				printf("%s: --contact-pulse-hz takes %.0f to %.0f Hz.\n", PROGRAM, contact_pulse::Pulse::hzLeast(), contact_pulse::Pulse::hzMost());
				return false;
			}
			++i;
		} else if (a == "--contact-pulse-decay") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 1e3 * contact_pulse::Pulse::decayLeast(),
					1e3 * contact_pulse::Pulse::decayMost(), &o->contactPulseShape[1])) {
				printf("%s: --contact-pulse-decay takes %.0f to %.0f ms.\n", PROGRAM, 1e3 * contact_pulse::Pulse::decayLeast(),
						1e3 * contact_pulse::Pulse::decayMost());
				return false;
			}
			++i;
		} else if (a == "--contact-pulse-lead") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, contact_pulse::Pulse::leadMost(), &o->contactPulseShape[2])) {
				printf("%s: --contact-pulse-lead takes 0 to %.0f degrees.\n", PROGRAM, contact_pulse::Pulse::leadMost());
				return false;
			}
			++i;
		} else if (a == "--hand-reflect") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 1.0, &o->handReflect)) {
				printf("%s: --hand-reflect takes a gain from 0 (off) to 1.\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--hand-lever") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.01, 0.30, &o->handLever)) {
				printf("%s: --hand-lever takes metres from 0.01 to 0.30.\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--grasp-lever") {
			if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.01, 0.60, &o->graspLever)) {
				printf("%s: --grasp-lever takes metres from 0.01 to 0.60.\n", PROGRAM);
				return false;
			}
			++i;
		} else if (a == "--check") {
			o->check = true;
		} else if (a.find(":=") != std::string::npos) {
			// a ROS remapping argument; ros::init() takes it
		} else if (!a.empty() && a[0] == '-') {
			return false;
		} else {
			positional.push_back(a);
		}
	}
	if (positional.size() > 3) {
		return false;
	}
	if (!o->wrist && (o->wristForceOn() || o->wristDeadbandDeg > 0.0 || o->handReflect > 0.0)) {
		printf("%s: --wrist-force, --wrist-deadband and --hand-reflect act on the coupled wrist: add --wrist.\n", PROGRAM);
		return false;
	}
	if (o->handLever > o->graspLever) {
		printf("%s: --hand-lever is longer than --grasp-lever: the scaling is for a handle closer to its wrist.\n", PROGRAM);
		return false;
	}
	{
		// --contact-pulse-most against what the chosen shape may have (lib/contact_pulse.h, mostFor)
		const double limit = contact_pulse::Pulse::mostFor(o->contactPulseShape[0], 1e-3 * o->contactPulseShape[1],
				o->contactPulseShape[2] * M_PI / 180.0, 0.002);
		if (o->contactPulse[1] > limit + 1e-9) {
			printf("%s: --contact-pulse-most takes Nm from 0 to %.2f with this shape (%.0f Hz, %.1f ms, lead %.0f degrees).\n", PROGRAM, limit,
					o->contactPulseShape[0], o->contactPulseShape[1], o->contactPulseShape[2]);
			return false;
		}
	}
	if (positional.size() >= 1) o->remoteHost = positional[0];
	if (positional.size() >= 2) o->recPort = std::atoi(positional[1].c_str());
	if (positional.size() >= 3) o->sendPort = std::atoi(positional[2].c_str());
	return true;
}

void printSettings(const Options& o) {
	if (o.contactPulse[0] > 0.0) {  // --contact-pulse: nothing is printed without it
		printf("Contact transient asked for: %.2f Nm per m/s, %.2f Nm at most, %.0f Hz, decay %.1f ms, lead %.0f degrees%s\n",
				o.contactPulse[0], o.contactPulse[1], o.contactPulseShape[0], o.contactPulseShape[1], o.contactPulseShape[2],
				o.wrist ? "" : " (needs --wrist)");
	}
	printf("Law: %s, force gain %s, force filter ", teleop_law::name(o.law), teleop_law::forceGainText(o.forceGain).c_str());
	if (o.forceFilter > 0.0) {
		printf("%.1f Hz", o.forceFilter);
	} else {
		printf("off");
	}
	if (o.forceNotch > 0.0) {
		printf(", force notch %.1f Hz\n", o.forceNotch);
	} else {
		printf(", force notch off\n");
	}
	if (o.forceFast[0] < 1.0 || o.forceFast[1] < 1.0 || o.forceFast[2] < 1.0 || o.forceFast[3] < 1.0) {
		printf("Force channel's fast part: J1-J4 keep %.2f, %.2f, %.2f, %.2f of it above 2 Hz / that share, all of it\n"
				"       below 2 Hz; a steady force whole (--force-fast; 'F' for J4's).\n",
				o.forceFast[0], o.forceFast[1], o.forceFast[2], o.forceFast[3]);
	} else {
		printf("Force channel's fast part: whole on J1-J4 (--force-fast; 'F' for J4's).\n");
	}
	printf("Safety board velocity limits to set (rad/s per joint): warning %.2f, fault %.2f\n",
			0.9 * o.velocityLimit, o.velocityLimit);
	if (o.j6Friction > 0.0) {
		printf("J6 friction feedforward: %.2f Nm (from the first link)\n", o.j6Friction);
	} else {
		printf("J6 friction feedforward: off\n");
	}
	printf("wam8g dynamics fit (lib/leader_beta_wam8g.h): %s\n",
			LEADER_BETA_WAM8G_FITTED ? "yes" : "not yet (the follower is sent zero external torque)");
	if (o.cableModel) {
		printf("Model: cable (lib/cable_params_leader.h: %s); feedforward shares: friction %.2f, inertia %.2f;\n"
				"       wrist gravity correction %s\n", cable_params_leader::source(), o.ffFriction, o.ffInertia, o.wristGravity ? "on" : "off");
		if (o.ffFrictionRest >= 0.0 && o.ffFrictionRest < o.ffFriction) {
			printf("       friction share %.2f on a joint that is nearly still (under %.0f mrad/s), %.2f from %.0f mrad/s\n",
					o.ffFrictionRest, 1e3 * cable_model::REST_SPEED, o.ffFriction, 1e3 * cable_model::MOVING_SPEED);
		}
		if (o.ffFrictionContact < 1.0) {
			printf("       in contact (the follower's contact level): %.2f of that share (--ff-friction-contact)\n", o.ffFrictionContact);
		}
	} else {
		printf("Model: legacy (lib/leader_beta_wam8g.h)\n");
	}
	if (o.wrist) {
		const wam8g_teleop::WristMap m = wam8g_teleop::WristMap::coupled();
		printf("Wrist: coupled, wam8g J6 -> P2 J5%s, J7 -> P2 J6%s, J8 -> P2 J7%s\n",
				m.sign[0] < 0 ? " (reversed)" : "", m.sign[1] < 0 ? " (reversed)" : "",
				m.sign[2] < 0 ? " (reversed)" : "");
		if (o.wristForceOn()) {
			printf("Wrist force channel: gain %.2f, %.2f, %.2f (J6-J8) on the follower's measured wrist torques\n"
					"       (its --ft wrist|all), low-pass %.0f Hz, nothing below %.2f Nm, at most %.1f Nm\n",
					o.wristForce[0], o.wristForce[1], o.wristForce[2], o.wristForceFilter, o.wristForceDeadzone,
					o.wristLimit);
		} else {
			printf("Wrist force channel: off\n");
		}
		printf("Wrist torque limit: the force channel, the hit's twist and the contact transient together put at most\n"
				"       %.2f Nm on a wrist joint (--wrist-limit; the third number of 'w').\n", o.wristLimit);
		printf("Wrist force channel's damper: %.2f Nm s/rad per unit of its gain, above 5 Hz (--wrist-damping; the fourth\n"
				"       number of 'w'); nothing while the gain is 0.\n", o.wristDamping);
		printf("Feed guard: a joint whose swing a force channel feeds is damped by that much (the force as it is): J1-J4 from\n"
				"       %.2f J fed each way%s, the wrist from %.2f J%s (--feed-damping; 'G'). If the swing still grows, the\n"
				"       channel's part faster than 0.3 Hz is held back there and comes back by itself: from %.2f J%s and %.2f J%s\n"
				"       (--feed-guard). A steady force is never held back.\n",
				o.feedDamping[0], o.feedDamping[0] > 0.0 ? "" : " (off)", o.feedDamping[1], o.feedDamping[1] > 0.0 ? "" : " (off)",
				o.feedGuard[0], o.feedGuard[0] > 0.0 ? "" : " (off)", o.feedGuard[1], o.feedGuard[1] > 0.0 ? "" : " (off)");
		printf("       From the first touch, while the gripper is in contact: J6, J7, J8 damped by at least %.2f, %.2f, %.2f\n"
				"       Nm s/rad above 3 Hz (--feed-damping-floor; 'D' for J7's)%s.\n",
				std::min(o.feedDampingFloor[0], o.feedDampingMost[0]), std::min(o.feedDampingFloor[1], o.feedDampingMost[1]),
				std::min(o.feedDampingFloor[2], o.feedDampingMost[2]), o.feedDamping[1] > 0.0 ? "" : "; off with the wrist's damping");
		printf("       The guard's damping on J6, J7, J8 is held to %.2f, %.2f, %.2f Nm s/rad (--feed-damping-most; after J7's\n"
				"       floor in 'D'): more than the joint's own loop takes rings it at 50-65 Hz. 0: never damped, held back at once.\n",
				o.feedDampingMost[0], o.feedDampingMost[1], o.feedDampingMost[2]);
		if (o.wristVibration[0] > 0.0) {
			printf("Contact vibration on J6-J8: gain %.2f (1: the handle's lever), at most %.2f Nm on a joint, while the\n"
					"       follower sends it (its --vibration); it switches itself off if it sustains itself\n"
					"       (--wrist-vibration; 'v').\n", o.wristVibration[0], o.wristVibration[1]);
			printf("       The part along the gripper's axis: %.2f, %.2f, %.2f of it on J6, J7, J8 (--wrist-vibration-axial; 'V').\n"
					"       On a J6 that stands still: %.2f Nm more, against its friction (--wrist-vibration-j6-friction).\n",
					o.wristVibrationAxial[0], o.wristVibrationAxial[1], o.wristVibrationAxial[2], o.wristVibrationFriction);
		} else {
			printf("Contact vibration on J6-J8: off (--wrist-vibration; 'v').\n");
		}
		if (o.wristDeadbandDeg > 0.0) {
			printf("Wrist position coupling: a tether, no pull within %.1f degrees%s\n", o.wristDeadbandDeg,
					o.wristForceOn() ? " while the follower's measured torques arrive" : " (always: no wrist force channel)");
		} else {
			printf("Wrist position coupling: as before (no deadband)\n");
		}
		if (o.wristGain[0] != 1.0 || o.wristGain[1] != 1.0 || o.wristGain[2] != 1.0) {
			printf("Wrist coupling gains: %.2f, %.2f, %.2f of the configured kp and kd on J6, J7, J8 (--wrist-gain)\n",
					o.wristGain[0], o.wristGain[1], o.wristGain[2]);
		}
		printf("Wrist load scaling: gain %.2f ('h' changes it); below 1 Hz J6 and J7 feel %.2f of the follower's\n"
				"       measured wrist torque (handle %.3f m, grasp point %.3f m). It needs the follower's --ft wrist|all.\n",
				o.handReflect, o.handLever / o.graspLever, o.handLever, o.graspLever);
	} else {
		printf("Wrist: not coupled; both wrists hold their sync angles\n");
	}
	teleop_app::print(o.app);
	if (!o.app.record.empty()) {
		printf("Recording: %s (one row per control cycle)\n", o.app.record.c_str());
	}
	printf("Sync pose J1-J8 (rad):");
	for (int i = 0; i < 8; ++i) {
		printf(" %.3f", wam8g_teleop::SYNC_POSE[i]);
	}
	printf(" (J5 passive)\nFollower: %s, sending to port %d, receiving on %d\n",
			o.remoteHost.c_str(), o.sendPort, o.recPort);
}

void printGains(const char* label, const double* v) {
	printf("  %-6s", label);
	for (int i = 0; i < 8; ++i) {
		printf(" %7.4g", v[i]);
	}
	printf("\n");
}

/* A libconfig number, integer or float. */
double number(const libconfig::Setting& s) {
	switch (s.getType()) {
	case libconfig::Setting::TypeInt: return (int) s;
	case libconfig::Setting::TypeInt64: return (double) (long long) s;
	default: return s;
	}
}

/* The configured J1-J8 values of wam8g.joint_position_control.<name>, J1-J4
 * replaced by the Ares values. False if the setting is missing. */
bool teleopGains(const libconfig::Config& config, const char* name, const double* ares, double* out) {
	const std::string path = std::string("wam8g.joint_position_control.") + name;
	if (!config.exists(path)) {
		return false;
	}
	const libconfig::Setting& s = config.lookup(path);
	if (s.getLength() != 8) {
		return false;
	}
	for (int i = 0; i < 8; ++i) {
		out[i] = i < 4 ? ares[i] : number(s[i]);
	}
	return true;
}

int preflight(const Options& o) {
	libconfig::Config config;
	const bool ready = wam8g_config::loadAndCheck(config, PROGRAM);
	printSettings(o);
	printf("Teleop position gains J1-J8 (J1-J4 Ares leader, J5-J8 configured):\n");
	const char* names[4] = {"kp", "ki", "kd", "control_signal_limit"};
	const char* labels[4] = {"kp", "ki", "kd", "limit"};
	const double* ares[4] = {wam8g_teleop::ARES_KP, wam8g_teleop::ARES_KI, wam8g_teleop::ARES_KD,
			wam8g_teleop::ARES_CONTROL_SIGNAL_LIMIT};
	for (int g = 0; g < 4; ++g) {
		double v[8];
		try {
			if (teleopGains(config, names[g], ares[g], v)) {
				if (g == 0 || g == 2) {  // kp, kd: --wrist-gain
					for (int i = 0; i < 3; ++i) v[5 + i] *= o.wristGain[i];
				}
				printGains(labels[g], v);
			} else {
				printf("  %-6s (wam8g.joint_position_control.%s missing)\n", labels[g], names[g]);
			}
		} catch (const libconfig::SettingException& e) {
			printf("  %-6s unreadable: %s\n", labels[g], e.what());
		}
	}
	printf(ready ? "Ready. Nothing was sent to the robot.\n"
			: "Not ready (see above). Nothing was sent to the robot.\n");
	return ready ? 0 : 2;
}

/* J1-J4 get the Ares leader's position gains; J5-J8 keep the configured
 * ones, J6-J8's kp and kd times wristGain (--wrist-gain). */
template <size_t DOF>
void applyTeleopGains(systems::Wam<DOF>& wam, systems::ExecutionManager* em, double kiScale, const double* wristGain) {
	BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);
	BARRETT_SCOPED_LOCK(em->getMutex());
	v_type kp = wam.jpController.getKp();
	v_type ki = wam.jpController.getKi();
	v_type kd = wam.jpController.getKd();
	v_type integratorLimit = wam.jpController.getIntegratorLimit();
	jt_type controlSignalLimit = wam.jpController.getControlSignalLimit();
	for (size_t i = 0; i < 4; ++i) {
		kp[i] = wam8g_teleop::ARES_KP[i];
		ki[i] = kiScale * wam8g_teleop::ARES_KI[i];
		kd[i] = wam8g_teleop::ARES_KD[i];
		integratorLimit[i] = wam8g_teleop::ARES_INTEGRATOR_LIMIT[i];
		controlSignalLimit[i] = wam8g_teleop::ARES_CONTROL_SIGNAL_LIMIT[i];
	}
	for (size_t i = 5; i < DOF && i < 8; ++i) {
		kp[i] *= wristGain[i - 5];
		kd[i] *= wristGain[i - 5];
	}
	wam.jpController.setKp(kp);
	wam.jpController.setKi(ki);
	wam.jpController.setKd(kd);
	wam.jpController.setIntegratorLimit(integratorLimit);
	wam.jpController.setControlSignalLimit(controlSignalLimit);
}

template <size_t DOF>
void printControllerGains(systems::Wam<DOF>& wam) {
	double v[4][8];
	for (size_t i = 0; i < DOF && i < 8; ++i) {
		v[0][i] = wam.jpController.getKp()[i];
		v[1][i] = wam.jpController.getKi()[i];
		v[2][i] = wam.jpController.getKd()[i];
		v[3][i] = wam.jpController.getControlSignalLimit()[i];
	}
	printf("Teleop position gains J1-J8:\n");
	printGains("kp", v[0]);
	printGains("ki", v[1]);
	printGains("kd", v[2]);
	printGains("limit", v[3]);
}

}  // namespace

bool validate_args(int argc, char** argv) {
	Options o;
	if (!parseOptions(argc, argv, &o)) {
		printUsage();
		return false;
	}
	if (teleop_law::usesModel(o.law) && !LEADER_BETA_WAM8G_FITTED) {
		printf("%s: %s needs the wam8g dynamics fit in lib/leader_beta_wam8g.h, which\n"
				"is not filled in yet. Until then run with --law u1.\n", PROGRAM, teleop_law::name(o.law));
		return false;
	}
	if (o.app.matched && !LEADER_BETA_WAM8G_FITTED) {
		printf("%s: --estimator matched needs the wam8g dynamics fit (lib/leader_beta_wam8g.h).\n", PROGRAM);
		return false;
	}
	if (o.armSupportButton >= 0.0 && !o.app.ros) {
		printf("%s: --arm-support-button needs ROS (the joystick's messages): not with --no-ros.\n", PROGRAM);
		return false;
	}
	if (o.check) {
		std::exit(preflight(o));
	}
	return true;
}

bool configure_pm(int, char** argv, ProductManager& pm) {
	// Refuse an unflagged calibration before wake/zero/ACTIVE.
	return wam8g_config::configReady(pm.getConfig(), argv[0]);
}

template <size_t DOF>
int wam_main(int argc, char** argv, ProductManager& pm, systems::Wam<DOF>& wam) {
	static_assert(DOF == 8, "leader_wam8g drives the eight-joint wam8g");
	BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);
	systems::ExecutionManager* em = pm.getExecutionManager();
	CpuLatencyHold cpuLatency;  // until the program ends

	Options o;
	parseOptions(argc, argv, &o);  // checked in validate_args()
	teleop_app::QuietStart quiet;  // --quiet-start: from here to the first prompt into a file
	quiet.begin(o.app.quietStart, teleop_app::QuietStart::fileFor(o.app.record, "leader"));
	printSettings(o);
	SafetyModule* safety = pm.getSafetyModule();
	safety->setVelocityLimit(o.velocityLimit);  // warning at 90%
	printf("Safety board velocity limits (rad/s per joint): warning %.2f, fault %.2f\n",
			safety->getPuck()->getProperty(Puck::VL1) / 4096.0, safety->getPuck()->getProperty(Puck::VL2) / 4096.0);
	applyTeleopGains(wam, em, o.app.kiScale, o.wristGain);
	printControllerGains(wam);

	// The sync pose; J5 is passive, so its measured angle is kept.
	jp_type syncPos = wam.getJointPositions();
	for (size_t i = 0; i < DOF; ++i) {
		if (i != 4) {
			syncPos[i] = wam8g_teleop::SYNC_POSE[i];
		}
	}

	// The loop's pages stay in memory (the CANopen library locks them too).
	if (!rt_thread::lockMemory()) {
		printf("Warning: cannot lock the program's memory (mlockall): page faults can delay the loop.\n");
	}

	// ROS: the joint_states/gravity publisher (the source of the ROS
	// recording; a 500 Hz thread that takes the control loop's lock) and the
	// mode topic. --no-ros-state drops the publisher, --no-ros everything.
	teleop_app::Lazy<BackgroundStatePublisher<DOF> > state_publisher;
	if (o.app.ros) {
		ros::init(argc, argv, "leader");
		if (o.app.rosState) {
			state_publisher.emplace(em, wam);
		}
	}

	systems::Summer<jt_type, 3> customjtSum;
	em->startManaging(customjtSum);

	// The fitted model without the acceleration (as before: LeaderDynamics'
	// acceleration input was zero), on fixed arrays.
	RegressorDynamics<DOF> leaderDynamics(initialize_leader_beta(), 0.0);
	DynamicExternalTorque<DOF> dynamicExternalTorque(em);

	// Joint acceleration for the dynamics model: high-passed velocity, then
	// low-passed.
	double h_omega_p = 25.0;
	systems::FirstOrderFilter<jv_type> hp1;
	hp1.setHighPass(jv_type(h_omega_p), jv_type(h_omega_p));
	systems::Gain<jv_type, double, ja_type> jaWAM(1.0);
	em->startManaging(hp1);

	systems::FirstOrderFilter<ja_type> jaFilter;
	ja_type l_omega_p = ja_type::Constant(50.0);
	jaFilter.setLowPass(l_omega_p);
	em->startManaging(jaFilter);

	LeaderWam8g leader(em, o.remoteHost, o.recPort, o.sendPort, o.law,
			o.wrist ? wam8g_teleop::WristMap::coupled() : wam8g_teleop::WristMap::held(),
			LEADER_BETA_WAM8G_FITTED != 0);
	leader.setForceGain(o.forceGain);
	// --contact-gain: the teleop's own gains (applyTeleopGains above) are the ones scaled.
	leader.setContactController(&wam.jpController);
	leader.setContactGain(o.contactGain);
	leader.setContactGainWrist(o.wrist ? o.contactGainWrist : 1.0);
	leader.setContactGainKd(o.contactGainKd);
	if (o.contactGainWrist > 1.0) {
		printf("Wrist gains in contact: kp of J6 and J7 times up to %.2f with the follower's contact level, and for 0.3 s from each\n"
		       "       contact it marks (--contact-gain-wrist; the second number of 'k').\n", leader.getContactGainWrist());
	}
	if (o.contactGain > 1.0) {
		if (o.contactGainKd > 0.0) {
			printf("Position gains in contact: kp of J1-J4 times up to %.2f with the follower's contact level (--contact-gain; 'k'),\n"
			       "       their kd times up to %.2f (--contact-gain-kd; the third number of 'k').\n", o.contactGain, o.contactGainKd);
		} else {
			printf("Position gains in contact: kp and kd times up to %.2f with the follower's contact level (--contact-gain; 'k').\n", o.contactGain);
		}
	}
	// --contact-pulse: the transient on J6-J8 at the follower's contact onsets (lib/contact_pulse.h).
	leader.setContactPulseShape(o.contactPulseShape[0], 1e-3 * o.contactPulseShape[1], o.contactPulseShape[2]);  // before the most: it bounds it
	leader.setContactPulse(o.wrist ? o.contactPulse[0] : 0.0, o.contactPulse[1]);
	leader.setContactPulseLeast(o.contactPulseLeast);
	leader.setArmSupport(o.armSupport[0], o.armSupport[1]);
	leader.setArmSupportElbow(o.armSupport[2]);
	if (o.armSupport[0] > 0.0) {
		printf("Arm support: %.0f N upward on the operator's forearm %.2f m from their elbow, which is %.2f m past the WAM's,\n"
				"       while linked (--arm-support; 's').\n", o.armSupport[0], o.armSupport[1], o.armSupport[2]);
	} else {
		printf("Arm support: none; the point %.2f m from the operator's elbow, which is %.2f m past the WAM's ('s' sets the\n"
				"       newtons that carry their arm; --arm-support, --arm-support-at, --arm-support-elbow).\n", o.armSupport[1], o.armSupport[2]);
	}
	// --arm-support-button: the navigation controller's circle (lib/joy_button_ros.h). Its thread calls these.
	std::unique_ptr<JoyButtonThread> supportButton;
	if (o.armSupportButton >= 0.0) {
		const double first = o.armSupportSteps[0], step = o.armSupportSteps[1];
		supportButton.reset(new JoyButtonThread(static_cast<int>(o.armSupportButton),
				4, 5,  // L1 and L2: with either the circle is the gripper's (config/robotiq_nav_controller.yaml)
				[&leader, first, step]() {
					if (!leader.isLinked()) {
						printf("\nArm support: not linked, nothing set.\n>>> ");
					} else {
						const double now = leader.getArmSupport();
						const double next = arm_support::stepUp(now, first, step);
						leader.setArmSupport(next, leader.getArmSupportAlong());
						printf("\nArm support: %.0f N%s.\n>>> ", next, next >= arm_support::forceMost() ? ", the most" : "");
					}
					fflush(stdout);
				},
				[&leader]() {
					leader.setArmSupport(0.0, leader.getArmSupportAlong());
					printf("\nArm support: off.\n>>> ");
					fflush(stdout);
				}));
		printf("Arm support button: the navigation controller's button %d, with neither trigger down: a tap turns the\n"
				"       support on at %.0f N and each tap after it adds %.0f N (%.0f at most); held for %.1f s: off. Only\n"
				"       while linked (--arm-support-button, --arm-support-steps).\n",
				static_cast<int>(o.armSupportButton), first, step, arm_support::forceMost(), JoyButtonThread::holdDefault());
	}
	if (o.contactPulse[0] > 0.0) {
		if (o.wrist) {
			printf("Contact transient on J6-J8: %.2f Nm per m/s of approach speed, %.2f Nm at most, %.0f Hz for %.0f ms\n"
					"       (--contact-pulse; 'o'); it needs the follower's --contact-onset.\n", o.contactPulse[0], o.contactPulse[1],
					leader.getContactPulseHz(), 1e3 * contact_pulse::Pulse::LENGTH);
			if (leader.getContactPulseHz() != contact_pulse::Pulse::HZ || leader.getContactPulseDecay() != contact_pulse::Pulse::DECAY ||
					leader.getContactPulseLead() != 0.0) {
				printf("       its shape: decay %.1f ms, lead %.0f degrees; with it a joint may get %.2f Nm at most.\n",
						1e3 * leader.getContactPulseDecay(), leader.getContactPulseLead(), leader.getContactPulseLimit());
			}
		} else {
			printf("Contact transient: off (--contact-pulse needs the coupled wrist, --wrist).\n");
		}
	}
	leader.setForceFilter(o.forceFilter);
	for (int i = 0; i < 4; ++i) {
		leader.setForceFast(i, o.forceFast[i]);
	}
	leader.setForceNotch(o.forceNotch);
	leader.setJ6Friction(o.j6Friction);
	leader.setWristForce(o.wristForce);
	leader.setWristForceFilter(o.wristForceFilter, o.wristForceDeadzone);
	leader.setWristDeadband(o.wristDeadbandDeg * M_PI / 180.0);
	leader.setWristLimit(o.wristLimit);
	leader.setWristDamping(o.wristDamping);
	leader.setWristVibration(o.wrist ? o.wristVibration[0] : 0.0, o.wristVibration[1]);
	leader.setWristVibrationAxial(o.wristVibrationAxial[0], o.wristVibrationAxial[1], o.wristVibrationAxial[2]);
	leader.setWristVibrationFriction(o.wristVibrationFriction);
	leader.setFeedGuard(o.feedGuard[0], o.feedGuard[1]);
	leader.setFeedDamping(o.feedDamping[0], o.feedDamping[1]);
	for (int k = 0; k < 3; ++k) {
		leader.setFeedDampingMost(k, o.feedDampingMost[k]);  // before the floor, which is held to it
		leader.setFeedDampingFloor(k, o.feedDampingFloor[k]);
	}
	leader.setHandReflect(o.handReflect, o.handLever / o.graspLever);
	leader.setRealtime(o.app.rtPriority, o.app.rtCpu);
	leader.setAgeReference(o.app.ageReference);
	// 'c' (4C off/on) or 'p' (P-P on/off) here or in the other arm's program,
	// or `wam 4c|pp on|off`: the mode on both arms (lib/teleop_mode.h). The
	// message ends with this program's prompt, where `wam stop` looks for it,
	// unless the key was typed here (the loop prints it then).
	std::atomic<bool> ownMode(false);
	std::unique_ptr<TeleopModeSwitch> modeSwitch;
	if (o.app.ros) modeSwitch.reset(new TeleopModeSwitch([&leader, &o, &ownMode](teleop_law::Mode m) {
		if (m == leader.getMode()) {
			printf("\nMode already %s.\n", teleop_law::modeText(m, o.law).c_str());
		} else {
			printf("\nMode %s; the change fades in over %.0f s.\n", teleop_law::modeText(m, o.law).c_str(),
			       teleop_law::MODE_FADE_TIME);
		}
		if (!ownMode.exchange(false)) {
			printf(">>> ");
		}
		fflush(stdout);
		leader.setMode(m);  // after the message: the keys wait for this
	}));

	systems::connect(wam.jvOutput, hp1.input);
	systems::connect(hp1.output, jaWAM.input);
	systems::connect(jaWAM.output, jaFilter.input);

	systems::connect(wam.jpOutput, leader.wamJPIn);
	systems::connect(wam.jvOutput, leader.wamJVIn);
	systems::connect(dynamicExternalTorque.wamExternalTorqueOut, leader.extTorqueIn);
	systems::connect(wam.supervisoryController.output, leader.pidIn);  // the recording, the wrist load scaling

	systems::connect(wam.jpOutput, leaderDynamics.jpInput);
	systems::connect(wam.jvOutput, leaderDynamics.jvInput);

	systems::connect(leader.wamJPOutput, customjtSum.getInput(0));
	systems::connect(wam.gravity.output, customjtSum.getInput(1));
	systems::connect(wam.supervisoryController.output, customjtSum.getInput(2));

	systems::connect(customjtSum.output, dynamicExternalTorque.wamTorqueSumIn);
	systems::connect(leaderDynamics.dynamicsFeedFWD, dynamicExternalTorque.wamDynamicsIn);

	systems::connect(wam.gravity.output, leader.wamGravIn);
	systems::connect(leaderDynamics.dynamicsFeedFWD, leader.wamDynIn);

	// --model cable: the cable-drive model (lib/cable_drive_dynamics.h) in
	// place of LeaderDynamics, for the estimate and the feedforward. Its
	// inertia uses the real acceleration (jaFilter); the feedforward's share
	// of it is --ff-inertia (0: none, as with the legacy model above).
	arm_gravity::Model armGravity;
	std::unique_ptr<CableDriveDynamics<DOF> > cable;
	if (o.cableModel) {
		// Loaded even with --no-wrist-gravity: the model's base tilt (2026-12-09) uses it.
		if (!armGravity.load(pm.getConfig().lookup("wam8g"), PROGRAM)) {
			printf("%s: continuing without the wrist gravity correction and the base tilt.\n", PROGRAM);
		}
		const bool useGravity = o.wristGravity && armGravity.getDof() == (int) DOF;
		cable.reset(new CableDriveDynamics<DOF>(em, cable_params_leader::params(), useGravity ? &armGravity : NULL, 4,
				o.ffInertia, o.ffFriction));
		cable->setFeedforwardRest(o.ffFrictionRest);
		cable->setFeedforwardContact(o.ffFrictionContact);
		cable->setTiltGravity(armGravity.getDof() == (int) DOF ? &armGravity : NULL);
		leader.setContactOutput(cable->contactLevelInput());  // --ff-friction-contact: the level it follows
		systems::connect(wam.jpOutput, cable->jpInput);
		systems::connect(wam.jvOutput, cable->jvInput);
		systems::connect(jaFilter.output, cable->jaInput);
		systems::forceConnect(cable->modelOutput, dynamicExternalTorque.wamDynamicsIn);
		systems::forceConnect(cable->feedforwardOutput, leader.wamDynIn);
		printf("Model: cable; wrist gravity correction %s; base tilt %s.\n", useGravity ? "on" : "off", cable->hasTilt() ? "on" : "off");
	}

	// --estimator matched: the commanded torque and the model's other terms
	// through the same filter as the model's acceleration, so the arm's own
	// inertial torque cancels at every frequency (lib/estimator_core.h). The
	// feedforward is not touched.
	MatchedAcceleration<DOF> matchedAcceleration(o.app.estimatorHp, o.app.estimatorLp, em->getPeriod());
	MatchedExternalTorque<DOF> matchedExternalTorque(o.app.estimatorHp, o.app.estimatorLp, em->getPeriod());
	if (o.app.matched) {
		systems::connect(wam.jvOutput, matchedAcceleration.jvInput);
		systems::connect(customjtSum.output, matchedExternalTorque.wamTorqueSumIn);
		if (cable) {
			systems::connect(matchedAcceleration.output, cable->jaEstimatorInput);
			systems::connect(cable->staticOutput, matchedExternalTorque.staticIn);
			systems::connect(cable->estimatorInertiaOutput, matchedExternalTorque.inertiaIn);
		} else {
			systems::connect(matchedAcceleration.output, leaderDynamics.jaEstimatorInput);
			systems::connect(leaderDynamics.staticOutput, matchedExternalTorque.staticIn);
			systems::connect(leaderDynamics.estimatorInertiaOutput, matchedExternalTorque.inertiaIn);
		}
		systems::forceConnect(matchedExternalTorque.wamExternalTorqueOut, leader.extTorqueIn);
	}

	// --record: one row per control cycle, written by the loop itself
	// (lib/teleop_recorder.h); scripts/teleop_log.py reads it.
	// --live-view: a thinned copy of the rows for a viewer (lib/live_view.h), fed by the
	// recorder's writer thread; declared first so that the recorder, and its writer, go first.
	std::unique_ptr<live_view::LiveView> liveView;
	std::unique_ptr<TeleopRecorder> recorder;
	if (!o.app.liveView.empty() && o.app.record.empty()) {
		printf("NO live view: it sends the recording's rows, so it needs --record.\n");
	}
	if (!o.app.record.empty()) {
		const std::string file = teleop_app::recordFile(o.app.record, "leader");
		std::string note = "leader_wam8g";
		for (int i = 1; i < argc; ++i) {
			note += std::string(" ") + argv[i];
		}
		try {
			recorder.reset(new TeleopRecorder(file, LeaderWam8g::recordColumns(), note));
			leader.setRecorder(recorder.get());
			printf("Recording to %s\n", file.c_str());
		} catch (const std::exception& e) {
			printf("NOT recording: %s\n", e.what());
		}
		if (recorder && !o.app.liveView.empty()) {
			try {
				liveView.reset(new live_view::LiveView(o.app.liveView, live_view::LEADER, LeaderWam8g::recordColumns(), note,
				                                       o.app.liveViewEvery, o.app.liveViewCpuFirst, o.app.liveViewCpuLast));
				recorder->setTap(liveView.get());
				printf("Live view to %s, one row in %d\n", o.app.liveView.c_str(), o.app.liveViewEvery);
			} catch (const std::exception& e) {
				printf("NO live view: %s\n", e.what());
			}
		}
	}

	quiet.end();

	// What the loop no longer prints itself (lib/teleop_app.h).
	// Messages end with the prompt, where `wam stop` looks for it.
	bool recorderWarned = false;
	unsigned int lostSeen = 0, adoptedSeen = 0;
	unsigned long vibTripsSeen = 0;
	unsigned long guardSeen[7] = {0, 0, 0, 0, 0, 0, 0};
	teleop_app::Watch watch([&]() {
		const unsigned int lost = leader.getLinkLostEvents();
		if (lost != lostSeen) {
			lostSeen = lost;
			printf("\nlost link\n>>> ");
			fflush(stdout);
		}
		const unsigned long vibTrips = leader.getWristVibrationTrips();
		if (vibTrips != vibTripsSeen) {
			vibTripsSeen = vibTrips;
			printf("\nCONTACT VIBRATION OFF: it sustained itself (gain %.2f). 'v' sets it again; try a lower gain.\n>>> ",
					leader.getWristVibration());
			fflush(stdout);
		}
		for (int j = 0; j < 7; ++j) {  // setFeedGuard(): say so when a channel is held back
			const unsigned long bouts = leader.feedGuardBouts(j);
			if (bouts != guardSeen[j]) {
				guardSeen[j] = bouts;
				quiet.say(teleop_app::text("J%d: the fast part of its force is held back (to %.2f); it comes back by itself.\n",
								j < 4 ? j + 1 : j + 2, leader.feedGuardShare(j)),
						teleop_app::text("FORCE CHANNEL'S FAST PART HELD BACK on J%d (%s): it fed a swing there that the damping (%.2f Nm s/rad) did not\n"
								"stop. Now %.2f of it; a steady force is whole; it comes back by itself.\n",
								j < 4 ? j + 1 : j + 2, j < 4 ? "the arm's" : "the wrist's", leader.feedGuardDamping(j), leader.feedGuardShare(j)),
						true);
			}
		}
		const unsigned int adopted = leader.getModeAdoptions();
		if (adopted != adoptedSeen) {
			adoptedSeen = adopted;
			printf("\nMode %s (from the follower); the change fades in over %.0f s.\n>>> ",
					teleop_law::modeText(leader.getMode(), o.law).c_str(), teleop_law::MODE_FADE_TIME);
			fflush(stdout);
		}
		if (recorder && !recorderWarned && (recorder->writeFailed() || recorder->dropped() > 0)) {
			recorderWarned = true;
			printf("\nRECORDING PROBLEM: %s (%lu rows dropped so far). The teleop is not affected.\n>>> ",
					recorder->writeFailed() ? "the file cannot be written (disk full?)" : "the disk is too slow",
					recorder->dropped());
			fflush(stdout);
		}
	});

	wam.gravityCompensate();

	// From the first link: when this arm leaves ACTIVE, stop the teleop
	// (lib/safety_watch.h).
	std::unique_ptr<SafetyWatch> safetyWatch;

	std::string line;
	v_type gainTmp;
	bool going = true;

	// Ctrl-C, SIGTERM or the end of the input end the teleop as 'x' does
	// (lib/clean_exit.h).
	clean_exit::install();

	// What the control thread is now (lib/rt_thread.h), once it has run a cycle.
	for (int i = 0; i < 100 && !leader.getRealtimeReport().done; ++i) {
		btsleep(0.01);
	}
	{
		// said on the terminal only if it is not what was asked for
		const std::string thread = rt_thread::describe("Leader", leader.getRealtimeReport());
		quiet.say(rt_thread::asAsked(leader.getRealtimeReport()) ? "" : thread, thread);
	}

	while (going) {
		printf(">>> ");
		if (!clean_exit::readLine(&line)) {
			going = false;
			continue;
		}
		if (line.empty()) {
			printf("\n");
			continue;
		}

		switch (line[0]) {
		case 'l':
			if (leader.isHalted()) {
				printf("The teleop has stopped (above); restart both programs to link again.\n");
			} else if (leader.isLinked()) {
				leader.unlink();
				printf("Unlinked: no feedforward; the arm still follows the other WAM's position.\n");
			} else {
				wam.moveTo(syncPos, true);
				printf("Press [Enter] to link with the other WAM.");
				waitForEnter();
				if (clean_exit::requested()) {  // a stop, not Enter: no link
					going = false;
					break;
				}
				leader.tryLink();
				wam.trackReferenceSignal(leader.theirJPOutput);
				systems::forceConnect(leader.armOutput, wam.input);  // wamJPOutput and the arm support, if any

				btsleep(0.1);  // wait an execution cycle or two
				if (leader.isLinked()) {
					printf("Linked with remote WAM.\n");
					if (!safetyWatch) {
						safetyWatch.reset(new SafetyWatch(safety, [&leader, &quiet]() {
							leader.halt();
							quiet.say("\nLeader not active (a fault, E-stop or idle): the teleop has stopped. Restart both programs.\n",
									"\nThe leader is not active (a fault, E-stop or idle): teleop stopped. It\n"
									"sends nothing more, so the follower holds. Restart both programs to link again.\n");
						}));
					}
				} else {
					printf("WARNING: Linking was unsuccessful.\n");
				}
			}
			break;

		case 't': {
			if (leader.getContactGain() > 1.0 || leader.getContactGainWrist() > 1.0) {
				std::cout << "\tGains in contact are on (k): set both factors to 1 before changing the gains." << std::endl;
				break;
			}
			size_t jointNumber;
			std::cout << "\tJoint: ";
			std::cin >> jointNumber;
			const size_t jointIndex = jointNumber - 1;
			if (jointIndex >= DOF || jointIndex == 4) {
				std::cout << "\tBad joint number (J5 is passive): " << jointNumber << std::endl;
				break;
			}

			std::cout << "\tGain identifier (p, i, or d): ";
			std::cin >> line;
			const char gainId = line[0];
			if (gainId != 'p' && gainId != 'i' && gainId != 'd') {
				std::cout << "\tBad gain identifier." << std::endl;
				break;
			}
			{
				BARRETT_SCOPED_LOCK(em->getMutex());
				gainTmp = gainId == 'p' ? wam.jpController.getKp()
						: gainId == 'i' ? wam.jpController.getKi() : wam.jpController.getKd();
			}
			std::cout << "\tCurrent value: " << gainTmp[jointIndex] << std::endl;
			std::cout << "\tNew value: ";
			std::cin >> gainTmp[jointIndex];
			{
				BARRETT_SCOPED_LOCK(em->getMutex());
				switch (gainId) {
				case 'p': wam.jpController.setKp(gainTmp); break;
				case 'i': wam.jpController.setKi(gainTmp); break;
				case 'd': wam.jpController.setKd(gainTmp); break;
				}
			}
			} break;

		case 'f': {
			std::cout << "\tJ6 friction feedforward (Nm), now " << leader.getJ6Friction() << "; new value: ";
			double nm = -1.0;
			std::cin >> nm;
			if (!std::cin || nm < 0.0 || nm > 2.0) {
				std::cin.clear();
				std::cout << "\tKept it: 0 (off) to 2 Nm." << std::endl;
			} else {
				leader.setJ6Friction(nm);
			}
			std::getline(std::cin, line);  // the rest of the line
			} break;

		case 'h': {
			if (!o.wrist) {
				std::cout << "\tThe wrist is not coupled (--wrist)." << std::endl;
				break;
			}
			printf("\tWrist load scaling gain now %.2f (scale %.2f); the follower's measured wrist torques are %s.\n"
					"\tNew gain (0: off, to 1): ",
					leader.getHandGain(), leader.getHandScale(),
					leader.getWristUse() > 0.99 ? "in use" : leader.getWristUse() > 0.0 ? "fading" : "not arriving");
			double g = -1.0;
			std::cin >> g;
			if (!std::cin || g < 0.0 || g > 1.0) {
				std::cin.clear();
				std::cout << "\tKept it." << std::endl;
			} else {
				leader.setHandReflect(g, leader.getHandScale());
			}
			std::getline(std::cin, line);  // the rest of the line
			} break;

		case 'w': {
			if (!o.wrist) {
				std::cout << "\tThe wrist is not coupled (--wrist)." << std::endl;
				break;
			}
			double gains[3];
			leader.getWristForce(gains);
			printf("\tWrist force gain now %.2f, %.2f, %.2f (J6-J8), deadband %.1f degrees; the follower's measured\n"
					"\twrist torques are %s. With the hit's twist and the contact transient it puts at most %.2f Nm\n"
					"\ton a wrist joint; its damper is %.2f Nm s/rad per unit of gain. New gain (0 to 1, all three) and\n"
					"\tdeadband (0 to 10 degrees) and, if wanted, after them on the same line that limit (%.1f to %.1f Nm)\n"
					"\tand the damper (0 to %.1f): ",
					gains[0], gains[1], gains[2], leader.getWristDeadband() * 180.0 / M_PI,
					leader.getWristUse() > 0.99 ? "in use" : leader.getWristUse() > 0.0 ? "fading" : "not arriving",
					leader.getWristLimit(), leader.getWristDamping(), LeaderWam8g::wristLimitLeast(), LeaderWam8g::wristLimitMost(),
					LeaderWam8g::wristDampingMost());
			double g = -1.0, deg = -1.0;
			std::cin >> g >> deg;
			if (!std::cin || g < 0.0 || g > 1.0 || deg < 0.0 || deg > 10.0) {
				std::cin.clear();
				std::cout << "\tKept them." << std::endl;
				std::getline(std::cin, line);  // the rest of the line
			} else {
				gains[0] = gains[1] = gains[2] = g;
				leader.setWristForce(gains);
				leader.setWristDeadband(deg * M_PI / 180.0);
				std::getline(std::cin, line);  // the rest of the line: the limit, if given
				char* end = NULL;
				const double most = std::strtod(line.c_str(), &end);
				if (end != line.c_str()) {
					if (most >= LeaderWam8g::wristLimitLeast() && most <= LeaderWam8g::wristLimitMost()) {
						leader.setWristLimit(most);
					} else {
						printf("\tThe limit: kept (%.1f to %.1f Nm).\n", LeaderWam8g::wristLimitLeast(), LeaderWam8g::wristLimitMost());
					}
					char* end2 = NULL;
					const double damp = std::strtod(end, &end2);
					if (end2 != end) {
						if (damp >= 0.0 && damp <= LeaderWam8g::wristDampingMost()) {
							leader.setWristDamping(damp);
						} else {
							std::cout << "\tThe damper: kept." << std::endl;
						}
					}
				}
				printf("\tWrist force gain %.2f, deadband %.1f degrees; at most %.2f Nm on a wrist joint with the twist and the transient;\n"
						"\tdamper %.2f Nm s/rad per unit of gain (%.3f Nm s/rad now).\n",
						g, deg, leader.getWristLimit(), leader.getWristDamping(), leader.getWristDamping() * g);
			}
			} break;

		case 'v': {
			// The contact's vibration on the wrist (lib/ft_core.h, Vibration).
			if (!o.wrist) {
				std::cout << "\tThe contact vibration is played on J6-J8: it needs the coupled wrist (--wrist)." << std::endl;
				break;
			}
			printf("\tContact vibration on J6-J8: gain %.2f now (0: off; 1: the handle's lever), at most %.2f Nm on a joint.\n"
					"\tThe follower %s it%s; its guard has switched it off %lu time(s).\n"
					"\tNew gain (0 to %.0f) and, if wanted, after it on the same line the most (%.1f to %.1f Nm): ",
					leader.getWristVibration(), leader.getWristVibrationMost(),
					leader.wristVibrationArriving() ? "is sending" : "is NOT sending",
					leader.wristVibrationArriving() ? "" : " (its key 'v' or --vibration)",
					leader.getWristVibrationTrips(), LeaderWam8g::wristVibrationGainMost(),
					LeaderWam8g::wristVibrationMostLeast(), LeaderWam8g::wristVibrationMostMost());
			if (leader.wristVibrationTripped()) {
				printf("\n\t(It is off now: the guard switched it off. Any gain given here starts it again.) ");
			}
			double g = -1.0;
			std::cin >> g;
			if (!std::cin || g < 0.0 || g > LeaderWam8g::wristVibrationGainMost()) {
				std::cin.clear();
				std::cout << "\tKept it." << std::endl;
				std::getline(std::cin, line);  // the rest of the line
			} else {
				double most = leader.getWristVibrationMost();
				std::getline(std::cin, line);  // the rest of the line: the most, if given
				char* end = NULL;
				const double m = std::strtod(line.c_str(), &end);
				if (end != line.c_str()) {
					if (m >= LeaderWam8g::wristVibrationMostLeast() && m <= LeaderWam8g::wristVibrationMostMost()) {
						most = m;
					} else {
						printf("\tThe most: kept (%.1f to %.1f Nm).\n", LeaderWam8g::wristVibrationMostLeast(),
								LeaderWam8g::wristVibrationMostMost());
					}
				}
				leader.setWristVibration(g, most);
				printf("\tContact vibration: gain %.2f, at most %.2f Nm on a joint%s.\n", leader.getWristVibration(),
						leader.getWristVibrationMost(), g > 0.0 ? "" : " (off)");
			}
			} break;

		case 'G': {
			// The feed guard (lib/feed_guard.h).
			printf("\tFeed guard. Damping of a joint whose swing a force channel feeds: from %.2f J (J1-J4) and %.2f J (wrist) fed\n"
					"\teach way; now %.2f %.2f %.2f %.2f Nm s/rad on J1-J4 and %.2f %.2f %.2f on J6-J8 (it came on %lu times).\n"
					"\tThe channel's fast part held back if that is not enough: from %.2f J and %.2f J; shares now %.2f %.2f %.2f %.2f\n"
					"\tand %.2f %.2f %.2f (0: off).\n"
					"\tNew: the damping's two thresholds and, if wanted, after them the hold's two (0 to %.0f J each; 0: off): ",
					leader.getFeedDampingArm(), leader.getFeedDampingWrist(), leader.feedGuardDamping(0), leader.feedGuardDamping(1),
					leader.feedGuardDamping(2), leader.feedGuardDamping(3), leader.feedGuardDamping(4), leader.feedGuardDamping(5),
					leader.feedGuardDamping(6),
					leader.feedGuardDampings(0) + leader.feedGuardDampings(1) + leader.feedGuardDampings(2) + leader.feedGuardDampings(3) +
							leader.feedGuardDampings(4) + leader.feedGuardDampings(5) + leader.feedGuardDampings(6),
					leader.getFeedGuardArm(), leader.getFeedGuardWrist(), leader.feedGuardShare(0), leader.feedGuardShare(1),
					leader.feedGuardShare(2), leader.feedGuardShare(3), leader.feedGuardShare(4), leader.feedGuardShare(5),
					leader.feedGuardShare(6), LeaderWam8g::feedGuardMost());
			double da = -1.0, dw = -1.0;
			std::cin >> da >> dw;
			if (!std::cin || da < 0.0 || da > LeaderWam8g::feedGuardMost() || dw < 0.0 || dw > LeaderWam8g::feedGuardMost()) {
				std::cin.clear();
				std::cout << "\tKept them." << std::endl;
				std::getline(std::cin, line);  // the rest of the line
			} else {
				leader.setFeedDamping(da, dw);
				std::getline(std::cin, line);  // the rest of the line: the hold's thresholds, if given
				double ga = -1.0, gw = -1.0;
				if (std::sscanf(line.c_str(), "%lf %lf", &ga, &gw) == 2) {
					if (ga >= 0.0 && ga <= LeaderWam8g::feedGuardMost() && gw >= 0.0 && gw <= LeaderWam8g::feedGuardMost()) {
						leader.setFeedGuard(ga, gw);
					} else {
						printf("\tThe hold's thresholds: kept (0 to %.0f J).\n", LeaderWam8g::feedGuardMost());
					}
				}
				printf("\tFeed guard: damping from %.2f J%s (J1-J4) and %.2f J%s (wrist); the fast part held back from %.2f J%s and %.2f J%s.\n",
						leader.getFeedDampingArm(), leader.getFeedDampingArm() > 0.0 ? "" : " (off)", leader.getFeedDampingWrist(),
						leader.getFeedDampingWrist() > 0.0 ? "" : " (off)", leader.getFeedGuardArm(), leader.getFeedGuardArm() > 0.0 ? "" : " (off)",
						leader.getFeedGuardWrist(), leader.getFeedGuardWrist() > 0.0 ? "" : " (off)");
			}
			} break;

		case 'D': {
			// J7's damping from the first touch (lib/feed_guard.h, dampFloor).
			printf("\tJ7 in contact: damped by at least %.2f Nm s/rad above 3 Hz from the first touch (the guard's damping on\n"
					"\tJ6-J8 now: %.2f %.2f %.2f; at most %.2f %.2f %.2f). New least for J7 (0 to %.0f Nm s/rad; 0: only what a\n"
					"\tswing shows) and, if wanted, after it on the same line the most for J6 J7 J8 (three numbers, 0 to %.0f): ",
					leader.getFeedDampingFloor(1), leader.feedGuardDamping(4), leader.feedGuardDamping(5), leader.feedGuardDamping(6),
					leader.getFeedDampingMost(0), leader.getFeedDampingMost(1), leader.getFeedDampingMost(2),
					LeaderWam8g::feedDampingFloorMost(), LeaderWam8g::feedDampingFloorMost());
			double least = -1.0;
			std::cin >> least;
			if (!std::cin || least < 0.0 || least > LeaderWam8g::feedDampingFloorMost()) {
				std::cin.clear();
				std::cout << "\tKept it." << std::endl;
				std::getline(std::cin, line);  // the rest of the line
			} else {
				std::getline(std::cin, line);  // the rest of the line: the most for J6 J7 J8, if given
				double most[3];
				int given = 0;
				bool inRange = true;
				const char* at = line.c_str();
				for (; given < 3; ++given) {
					char* end = NULL;
					most[given] = std::strtod(at, &end);
					if (end == at) {
						break;
					}
					inRange = inRange && most[given] >= 0.0 && most[given] <= LeaderWam8g::feedDampingFloorMost();
					at = end;
				}
				if (given == 3 && inRange) {
					for (int k = 0; k < 3; ++k) {
						leader.setFeedDampingMost(k, most[k]);
					}
				} else if (given > 0) {
					std::cout << "\tThe most: kept (three numbers, 0 to 1)." << std::endl;
				}
				leader.setFeedDampingFloor(1, least);
				printf("\tJ7 in contact: damped by at least %.2f Nm s/rad%s; the guard's damping on J6 J7 J8 at most %.2f %.2f %.2f.\n",
						leader.getFeedDampingFloor(1), leader.getFeedDampingFloor(1) > 0.0 ? "" : " (off: only what a swing shows)",
						leader.getFeedDampingMost(0), leader.getFeedDampingMost(1), leader.getFeedDampingMost(2));
			}
			} break;

		case 'F': {
			// J4's force channel above the shelf (teleop_law::ForceShelf).
			printf("\tJ4 keeps %.2f of its force channel above %.0f Hz (all of it below 2 Hz; J1-J3: %.2f %.2f %.2f).\n"
					"\tNew share for J4 (%.1f to 1; 1: off): ", leader.getForceFast(3), 2.0 / leader.getForceFast(3),
					leader.getForceFast(0), leader.getForceFast(1), leader.getForceFast(2), LeaderWam8g::forceFastLeast());
			double share = -1.0;
			std::cin >> share;
			if (!std::cin || share < LeaderWam8g::forceFastLeast() || share > 1.0) {
				std::cin.clear();
				std::cout << "\tKept it." << std::endl;
			} else {
				leader.setForceFast(3, share);
				printf("\tJ4 keeps %.2f of its force channel above %.0f Hz%s.\n", leader.getForceFast(3), 2.0 / leader.getForceFast(3),
						leader.getForceFast(3) < 1.0 ? "" : " (off: all of it)");
			}
			std::getline(std::cin, line);  // the rest of the line
			} break;

		case 'V': {
			// Where the vibration's part along the gripper's axis is played, and J6's friction under it.
			if (!o.wrist) {
				std::cout << "\tThe contact vibration is played on J6-J8: it needs the coupled wrist (--wrist)." << std::endl;
				break;
			}
			printf("\tThe vibration's part along the gripper's axis: %.2f, %.2f, %.2f of it on J6, J7, J8 now;\n"
					"\ton a J6 that stands still %.2f Nm more, against its friction.\n"
					"\tNew shares for J6 J7 J8 (three numbers, 0 to 1) and, if wanted, after them J6's friction (0 to %.1f Nm): ",
					leader.getWristVibrationAxial(0), leader.getWristVibrationAxial(1), leader.getWristVibrationAxial(2),
					leader.getWristVibrationFriction(), LeaderWam8g::wristVibrationFrictionMost());
			double a6 = -1.0, a7 = -1.0, a8 = -1.0;
			std::cin >> a6 >> a7 >> a8;
			if (!std::cin || a6 < 0.0 || a6 > 1.0 || a7 < 0.0 || a7 > 1.0 || a8 < 0.0 || a8 > 1.0) {
				std::cin.clear();
				std::cout << "\tKept them." << std::endl;
				std::getline(std::cin, line);  // the rest of the line
			} else {
				std::getline(std::cin, line);  // the rest of the line: J6's friction, if given
				char* end = NULL;
				const double f = std::strtod(line.c_str(), &end);
				if (end != line.c_str()) {
					if (f >= 0.0 && f <= LeaderWam8g::wristVibrationFrictionMost()) {
						leader.setWristVibrationFriction(f);
					} else {
						printf("\tJ6's friction: kept (0 to %.1f Nm).\n", LeaderWam8g::wristVibrationFrictionMost());
					}
				}
				leader.setWristVibrationAxial(a6, a7, a8);
				printf("\tAlong the gripper's axis: %.2f, %.2f, %.2f on J6, J7, J8; J6's friction under the vibration %.2f Nm.\n",
						leader.getWristVibrationAxial(0), leader.getWristVibrationAxial(1), leader.getWristVibrationAxial(2),
						leader.getWristVibrationFriction());
			}
			} break;

		case 'm': {
			if (!cable) {
				std::cout << "\tThe feedforward shares need --model cable." << std::endl;
				break;
			}
			std::cout << "\tFeedforward shares now: friction " << cable->getFeedforwardFriction() << ", inertia "
			          << cable->getFeedforwardInertia() << "; friction at rest ";
			if (cable->getFeedforwardRest() >= 0.0) {
				std::cout << cable->getFeedforwardRest();
			} else {
				std::cout << "the same";
			}
			std::cout << "; in contact " << cable->getFeedforwardContact() << " of the friction share";
			std::cout << ".\n\tNew friction and inertia shares (0 to 1), and if wanted the friction share at rest\n"
			             "\t(a third number; -1: the same as in motion) and the part of it kept in contact\n"
			             "\t(a fourth, 0 to 1; 1: all of it): ";
			double fs = -1.0, is = -1.0;
			std::cin >> fs >> is;
			if (!std::cin || fs < 0.0 || fs > 1.0 || is < 0.0 || is > 1.0) {
				std::cin.clear();
				std::cout << "\tKept them." << std::endl;
				std::getline(std::cin, line);  // the rest of the line
			} else {
				cable->setFeedforward(is, fs);
				std::getline(std::cin, line);  // the rest of the line: the share at rest and in contact, if given
				char* end = NULL;
				const double rest = std::strtod(line.c_str(), &end);
				if (end != line.c_str()) {
					if (rest <= 1.0) {
						cable->setFeedforwardRest(rest < 0.0 ? -1.0 : rest);
					} else {
						std::cout << "\tThe share at rest: kept (0 to 1, or -1)." << std::endl;
					}
					char* end2 = NULL;
					const double keep = std::strtod(end, &end2);
					if (end2 != end) {
						if (keep >= 0.0 && keep <= 1.0) {
							cable->setFeedforwardContact(keep);
						} else {
							std::cout << "\tThe part kept in contact: kept (0 to 1)." << std::endl;
						}
					}
				}
			}
			} break;

		case 'k': {
			// Position gains raised with the follower's contact level (lib/contact_gains.h).
			printf("\tPosition gains in contact: kp and kd of J1-J4 times up to %.2f now (1: off); kp of J6 and J7 times up to %.2f\n"
			       "\t(1: off; also for 0.3 s from each contact the follower marks). kd of J1-J4: ",
			       leader.getContactGain(), leader.getContactGainWrist());
			if (leader.getContactGainKd() > 0.0) {
				printf("its own factor, %.2f.\n", leader.getContactGainKd());
			} else {
				printf("with kp.\n");
			}
			printf("\tNew factor (1 to 2) and, if wanted, after it on the same line the wrist's (1 to 2; the follower's own)\n"
			       "\tand kd's own (1 to 2; 0: with kp): ");
			double factor = -1.0;
			std::cin >> factor;
			if (!std::cin || factor < 1.0 || factor > 2.0) {
				std::cin.clear();
				std::cout << "\tKept them." << std::endl;
				std::getline(std::cin, line);  // the rest of the line
			} else {
				std::getline(std::cin, line);  // the rest of the line: the wrist's factor, if given
				char* end = NULL;
				const double wristFactor = std::strtod(line.c_str(), &end);
				if (end != line.c_str()) {
					if (wristFactor >= 1.0 && wristFactor <= 2.0 && (o.wrist || wristFactor == 1.0)) {
						leader.setContactGainWrist(wristFactor);
					} else {
						std::cout << "\tThe wrist's factor: kept (1 to 2, with the coupled wrist)." << std::endl;
					}
					char* end2 = NULL;
					const double kdFactor = std::strtod(end, &end2);
					if (end2 != end) {  // kd's own factor, if given
						if (kdFactor == 0.0 || (kdFactor >= 1.0 && kdFactor <= 2.0)) {
							leader.setContactGainKd(kdFactor);
						} else {
							std::cout << "\tkd's factor: kept (1 to 2, or 0 for kd with kp)." << std::endl;
						}
					}
				}
				leader.setContactGain(factor);
				if (leader.getContactGainKd() > 0.0) {
					printf("\tIn contact: J1-J4's kp times up to %.2f and their kd times up to %.2f, J6's and J7's kp times up to %.2f.\n",
					       leader.getContactGain(), leader.getContactGainKd(), leader.getContactGainWrist());
				} else {
					printf("\tIn contact: J1-J4's kp and kd times up to %.2f, J6's and J7's kp times up to %.2f.\n", leader.getContactGain(),
					       leader.getContactGainWrist());
				}
			}
			} break;

		case 'o': {
			// The transient at the follower's contact onsets (lib/contact_pulse.h).
			if (!o.wrist) {
				std::cout << "\tThe contact transient is played on J6-J8: it needs the coupled wrist (--wrist)." << std::endl;
				break;
			}
			printf("\tContact transient on J6-J8: %.2f Nm per m/s of approach speed now (0: off), %.2f Nm at most; %lu played so far.\n"
					"\tIts shape: %.0f Hz, decay %.1f ms, lead %.0f degrees; with it a joint may get %.2f Nm at most.\n"
					"\tNew size (0 to %.0f Nm per m/s; 1.2 is 0.15 Nm at a 0.13 m/s tap) and, if given, after it on the same line:\n"
					"\tthe most (Nm), the frequency (%.0f to %.0f Hz), the decay (%.0f to %.0f ms), the lead (0 to %.0f degrees): ",
					leader.getContactPulseGain(), leader.getContactPulseMost(), leader.getContactPulses(),
					leader.getContactPulseHz(), 1e3 * leader.getContactPulseDecay(), leader.getContactPulseLead(), leader.getContactPulseLimit(),
					contact_pulse::Pulse::gainMost(), contact_pulse::Pulse::hzLeast(), contact_pulse::Pulse::hzMost(),
					1e3 * contact_pulse::Pulse::decayLeast(), 1e3 * contact_pulse::Pulse::decayMost(), contact_pulse::Pulse::leadMost());
			double size = -1.0;
			std::cin >> size;
			if (!std::cin || size < 0.0 || size > contact_pulse::Pulse::gainMost()) {
				std::cin.clear();
				std::cout << "\tKept it." << std::endl;
				std::getline(std::cin, line);
			} else {
				std::getline(std::cin, line);  // the rest of the line: the most, then the shape, as far as given
				double v[4] = {leader.getContactPulseMost(), leader.getContactPulseHz(), 1e3 * leader.getContactPulseDecay(),
						leader.getContactPulseLead()};
				const double lo[4] = {0.0, contact_pulse::Pulse::hzLeast(), 1e3 * contact_pulse::Pulse::decayLeast(), 0.0};
				const double hi[4] = {contact_pulse::Pulse::peakMost(), contact_pulse::Pulse::hzMost(), 1e3 * contact_pulse::Pulse::decayMost(),
						contact_pulse::Pulse::leadMost()};
				const char* p = line.c_str();
				bool bad = false;
				int given = 0;
				for (; given < 4; ++given) {
					char* end = NULL;
					const double x = std::strtod(p, &end);
					if (end == p) {
						break;  // no more numbers
					}
					if (!(x >= lo[given] && x <= hi[given])) {
						bad = true;
						break;
					}
					v[given] = x;
					p = end;
				}
				if (bad) {
					std::cout << "\tOut of range: kept everything as it was." << std::endl;
				} else {
					// the shape first: the most a joint may get depends on it, and is held to it
					leader.setContactPulseShape(v[1], 1e-3 * v[2], v[3]);
					leader.setContactPulse(size, v[0]);
					printf("\tContact transient: %.2f Nm per m/s, %.2f Nm at most%s; %.0f Hz, decay %.1f ms, lead %.0f degrees%s.\n",
							leader.getContactPulseGain(), leader.getContactPulseMost(),
							v[0] > leader.getContactPulseMost() + 1e-9 ? " (held to what this shape may have)" : "",
							leader.getContactPulseHz(), 1e3 * leader.getContactPulseDecay(), leader.getContactPulseLead(),
							size > 0.0 ? " (the follower sends the onsets with its key o)" : ": off");
				}
			}
			} break;

		case 's': {
			// The operator's arm carried (lib/arm_support.h).
			printf("\tArm support: %.0f N set (%.0f N now), on the operator's forearm %.2f m from their elbow, %.2f m past the WAM's.\n"
					"\tNew force (0 to %.0f N; 0: none) and, if wanted, after it the distance from their elbow (0 to %.2f m)\n"
					"\tand after that where their elbow is, m past the WAM's (0 to %.2f m): ",
					leader.getArmSupport(), leader.armSupportNow(), leader.getArmSupportAlong(), leader.getArmSupportElbow(),
					arm_support::forceMost(), arm_support::alongMost(), arm_support::elbowMost());
			double newtons = -1.0;
			std::cin >> newtons;
			if (!std::cin || newtons < 0.0 || newtons > arm_support::forceMost()) {
				std::cin.clear();
				std::cout << "\tKept it." << std::endl;
				std::getline(std::cin, line);  // the rest of the line
			} else {
				std::getline(std::cin, line);  // the rest of the line: the distances, if given
				char* end = NULL;
				const double along = std::strtod(line.c_str(), &end);
				double at = leader.getArmSupportAlong();
				if (end != line.c_str()) {
					if (along >= arm_support::alongLeast() && along <= arm_support::alongMost()) {
						at = along;
					} else {
						std::cout << "\tThe distance from their elbow: kept (0 to 0.30 m)." << std::endl;
					}
					char* end2 = NULL;
					const double elbow = std::strtod(end, &end2);
					if (end2 != end) {
						if (elbow >= 0.0 && elbow <= arm_support::elbowMost()) {
							leader.setArmSupportElbow(elbow);
						} else {
							std::cout << "\tWhere their elbow is: kept (0 to 0.30 m)." << std::endl;
						}
					}
				}
				leader.setArmSupport(newtons, at);
				printf("\tArm support: %.0f N at %.2f m from their elbow, %.2f m past the WAM's%s.\n", leader.getArmSupport(), leader.getArmSupportAlong(),
						leader.getArmSupportElbow(),
						newtons > 0.0 ? (leader.isLinked() ? "; it comes in over a few seconds" : "; it comes in once the arms are linked") : " (none)");
			}
			} break;

		case 'O': {
			// The least size of the transient (lib/contact_pulse.h, setLeast()).
			if (!o.wrist) {
				std::cout << "\tThe contact transient is played on J6-J8: it needs the coupled wrist (--wrist)." << std::endl;
				break;
			}
			printf("\tContact transient: %.2f Nm per m/s of approach speed, %.2f Nm at most, at least %.2f Nm whatever the speed.\n"
					"\tNew least (0 to %.1f Nm; 0: by the speed alone): ",
					leader.getContactPulseGain(), leader.getContactPulseMost(), leader.getContactPulseLeast(), contact_pulse::Pulse::peakMost());
			double nm = -1.0;
			std::cin >> nm;
			if (!std::cin || nm < 0.0 || nm > contact_pulse::Pulse::peakMost()) {
				std::cin.clear();
				std::cout << "\tKept it." << std::endl;
			} else {
				leader.setContactPulseLeast(nm);
				printf("\tContact transient: at least %.2f Nm%s.\n", leader.getContactPulseLeast(),
						leader.getContactPulseLeast() > leader.getContactPulseMost() ? " (the most holds it lower)" : "");
			}
			std::getline(std::cin, line);  // the rest of the line
			} break;

		case 'g': {
			// The force channel's gain on J1-J4, live: with the follower's local
			// force term (its key f) raised by the same amount, the hand still
			// holds the contact force and the pair is stiffer.
			printf("\tForce gain on J1-J4, now %s; new value for all four (0 to 1; change it in free air): ",
					teleop_law::forceGainText(o.forceGain).c_str());
			double g = -1.0;
			std::cin >> g;
			if (!std::cin || g < 0.0 || g > 1.0) {
				std::cin.clear();
				std::cout << "\tKept it." << std::endl;
			} else {
				for (int i = 0; i < 4; ++i) {
					o.forceGain.g[i] = g;
				}
				leader.setForceGain(o.forceGain);
			}
			std::getline(std::cin, line);  // the rest of the line
			} break;

		case 'c':
		case 'p': {
			teleop_law::Mode target = line[0] == 'c'
					? (leader.getMode() == teleop_law::FULL ? teleop_law::NO_4C : teleop_law::FULL)
					: (leader.getMode() == teleop_law::PP ? teleop_law::FULL : teleop_law::PP);
			if (modeSwitch) {
				ownMode = true;
				modeSwitch->publish(target);
				for (int i = 0; i < 50 && leader.getMode() != target; ++i) {
					btsleep(0.01);  // its message first, then the prompt
				}
			} else {  // no ROS: the follower takes it from this arm's packets
				leader.setMode(target);
				printf("Mode %s; the change fades in over %.0f s.\n", teleop_law::modeText(target, o.law).c_str(),
						teleop_law::MODE_FADE_TIME);
			}
			} break;

		case 'x':
			going = false;
			break;

		default:
			printf("\n");
			printf("    'l' to go to the sync pose and link with the other WAM (again: unlink)\n");
			printf("    'c' 4C off/on, 'p' P-P on/off: on both arms, fading over 1 s\n");
			printf("    't' to tune the position gains\n");
			printf("    'f' to set J6's friction feedforward\n");
			printf("    'g' to set the force gain on J1-J4\n");
			printf("    'k' to raise kp and kd in contact (factor; 1: off)\n");
			printf("    'o' to set the transient played on the wrist at a contact onset (Nm per m/s; 0: off) and its shape\n");
			printf("    'O' to set its least size, whatever the approach speed (Nm; 0: by the speed alone)\n");
			printf("    's' to set the force that carries the operator's own arm (N on the forearm link; 0: none)\n");
			printf("    'w' to set the wrist's force gain, position deadband, torque limit and damper\n");
			printf("    'v' to set the contact vibration played on the wrist (gain; 0: off)\n");
			printf("    'V' to set which of J6, J7, J8 play its part along the gripper's axis, and J6's friction under it\n");
			printf("    'G' to set the feed guard (a joint whose swing a force channel feeds is damped; thresholds in J, 0: off)\n");
			printf("    'D' to set J7's damping from the first touch, while the gripper is in contact (Nm s/rad; 0: off)\n");
			printf("    'F' to set the share of J4's force channel kept above the shelf (1: all of it, off)\n");
			printf("    'h' to set the wrist load scaling's gain\n");
			printf("    'm' to set the cable model's feedforward shares (friction, inertia)\n");
			printf("    'x' to exit\n");
			break;
		}
	}

	// The teleop ends here: nothing more is sent (the follower holds) and the
	// arm holds where it is.
	if (safetyWatch) {
		safetyWatch->stop();
	}
	leader.halt();
	leader.setContactOutput(NULL);  // the cable model goes away before the leader does
	wam.moveTo(wam.getJointPositions());

	// The session's link and recording, for the pane's log.
	watch.stop();
	const teleop_link::Link<7>::Stats link = leader.getLinkStats();
	quiet.say(teleop_app::text("Link: %llu packets lost; it dropped %u time(s).\n", (unsigned long long) link.lost, leader.getLinkLostEvents()),
			teleop_app::text("Link: %llu packets sent (%llu refused), %llu received, %llu lost on the way, %llu arrived two in one "
					"cycle, %llu rejected; the link dropped %u time(s).\n",
					(unsigned long long) link.sent, (unsigned long long) link.sendErrors, (unsigned long long) link.received,
					(unsigned long long) link.lost, (unsigned long long) link.skipped, (unsigned long long) link.rejected,
					leader.getLinkLostEvents()));
	if (leader.getWristVibrationTrips() > 0) {
		printf("Contact vibration: its guard switched it off %lu time(s).\n", leader.getWristVibrationTrips());
	}
	{
		unsigned long held = 0;
		for (int k = 0; k < 7; ++k) {
			held += leader.feedGuardBouts(k);
		}
		unsigned long damped = 0;
		for (int k = 0; k < 7; ++k) {
			damped += leader.feedGuardDampings(k);
		}
		if (held > 0 || damped > 0) {
			quiet.say(teleop_app::text("Guard: a joint was damped %lu time(s), force held back %lu time(s).\n", damped, held),
					teleop_app::text("Feed guard: a joint was damped %lu time(s) (J1-J4 %lu %lu %lu %lu, J6-J8 %lu %lu %lu); a channel's fast part was held\n"
							"back %lu time(s) (J1-J4 %lu %lu %lu %lu, J6-J8 %lu %lu %lu).\n", damped,
							leader.feedGuardDampings(0), leader.feedGuardDampings(1), leader.feedGuardDampings(2), leader.feedGuardDampings(3),
							leader.feedGuardDampings(4), leader.feedGuardDampings(5), leader.feedGuardDampings(6), held,
							leader.feedGuardBouts(0), leader.feedGuardBouts(1), leader.feedGuardBouts(2), leader.feedGuardBouts(3),
							leader.feedGuardBouts(4), leader.feedGuardBouts(5), leader.feedGuardBouts(6)));
		}
	}
	if (recorder) {
		leader.setRecorder(NULL);
		btsleep(0.01);  // the cycle in progress finishes its row
		recorder->close();
		if (liveView) {
			quiet.say(teleop_app::text("Live view: %lu rows dropped.\n", liveView->dropped()),
			          teleop_app::text("Live view: %lu rows sent, %lu dropped.\n", liveView->sent(), liveView->dropped()));
			liveView.reset();
		}
		const std::string file = recorder->getPath();
		quiet.say(teleop_app::text("Recording: %s, %lu rows dropped%s.\n", file.substr(file.find_last_of('/') + 1).c_str(), recorder->dropped(),
						recorder->writeFailed() ? "; THE FILE COULD NOT BE WRITTEN" : ""),
				teleop_app::text("Recording: %lu rows in %s (%lu dropped%s).\n", recorder->written(), file.c_str(),
						recorder->dropped(), recorder->writeFailed() ? "; THE FILE COULD NOT BE WRITTEN" : ""));
	}

	clean_exit::waitUntilNotActive(pm.getSafetyModule());

	return 0;
}

int wam_main(int argc, char** argv, ProductManager& pm, systems::Wam8g& wam) {
	// Wam8g's own gravityCompensate() re-checks both calibration flags; the
	// teleop then runs on the eight-joint Wam<8> view (J5 is an inert slot).
	wam.gravityCompensate();
	return wam_main<8>(argc, argv, pm, wam);
}
