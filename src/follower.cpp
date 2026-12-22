/*
 * ex11_master_master.cpp
 *
 *  Created on: Feb 22, 2010
 *      Author: Christopher Dellin
 *      Author: Dan Cody
 *      Author: Brian Zenowich
 */

// A version of 7-DOF follower.

#include "lib/external_torque.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <iostream>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <poll.h>
#include <unistd.h>

#include <boost/thread.hpp>

#include <barrett/detail/stl_utils.h>
#include <barrett/os.h>
#include <barrett/products/product_manager.h>
#include <barrett/systems.h>
#include <barrett/units.h>

#define BARRETT_SMF_VALIDATE_ARGS
// --align-loop starts the control loop itself, in configure_pm(): the one
// place the library's main gives this program before it builds the WAM.
#define BARRETT_SMF_CONFIGURE_PM
#include <barrett/standard_main_function.h>

#include "lib/follower.h"
#include "lib/ft_barrett.h"
#include "lib/ft_systems.h"
#include "lib/ft_cal_poses.h"
#include "lib/background_state_publisher.h"
#include "lib/clean_exit.h"
#include "lib/cpu_latency.h"
#include "lib/teleop_mode.h"
#include "lib/safety_watch.h"
// The follower's 30 dynamics parameters. One arm per build: slax (F/T sensor
// and Robotiq gripper) here; lib/follower_beta_zeus_hand.h is zeus with its hand.
#include "lib/follower_beta_slax_20261112.h"
#include "lib/estimator_systems.h"
#include "lib/teleop_app.h"
#include "lib/teleop_recorder.h"
#include "lib/live_view.h"
#include "lib/cable_drive_dynamics.h"
// The cable-drive model of --model cable, written by `wam cal model follower`.
#include "lib/cable_params_follower.h"
#include "lib/dynamic_external_torque.h"
#include "lib/teleop_law.h"
#include "lib/wam8g_teleop.h"
#include "lib/j7_stick_ros.h"
#include "lib/link_phase.h"
#include "lib/loop_align.h"
#include "lib/loop_probe.h"

#ifdef FOLLOWER_HAND
#include "lib/hand_teleop_ros.h"

// follower --hand: the hand's pucks at startup, where the hand does not move;
// HI, the fist and the command thread at the link pose (startHand), where the
// spread has room to swing. NULL/nullptr (and a message) if the hand is not
// usable; the teleop works without it.
barrett::Hand* findHand(barrett::ProductManager& pm) {
    try {
        barrett::Hand* hand = pm.getHand();
        printf("Hand: found; it is initialized at the link pose ('l').\n");
        return hand;
    } catch (const std::exception& e) {
        printf("Hand: %s\nHand: continuing without the hand.\n", e.what());
        return NULL;
    }
}

std::unique_ptr<HandTeleopThread> startHand(barrett::Hand& hand, const std::function<bool()>& armStopped,
                                            bool spreadPoses) {
    printf("BarrettHand: [Enter] to initialize it here (HI: the fingers open fully and the\n"
           "spread swings through its range; keep clear), or 's' [Enter] to skip HI when it\n"
           "was initialized since it was powered on. Either way it then closes to a fist: ");
    std::string line;
    if (!clean_exit::readLine(&line)) {  // stopped: not now
        printf("Hand: left as it is.\n");
        return nullptr;
    }
    try {
        HandTeleop::Params params;
        params.poses = spreadPoses;
        std::unique_ptr<HandTeleopThread> t = startHandTeleop(hand, line != "s", armStopped, params);
        printf("Hand: in a fist at spread 0%%, listening on follower/hand/velocity_setpoint (the grasp)\n"
               "and follower/hand/next_pose (the spread: 0%% -> 50%% pinch -> 100%%; L2 + cross).\n");
        return t;
    } catch (const std::exception& e) {
        printf("Hand: %s\nHand: continuing without the hand.\n", e.what());
        try {
            hand.idle();
        } catch (const std::exception&) {
        }
        return nullptr;
    }
}
#endif

using namespace barrett;
using detail::waitForEnter;

void printUsage(const std::string& programName, const std::string& remoteHost, int recPort, int sendPort) {
    std::cout << "Usage: " << programName << " [--law u1|u2|u4|u6] [--force-gain g] [--force-filter hz] [--force-notch hz] [--velocity-limit v] [--sync wam8g] [--hand [--no-spread-poses]]"
              << " [--model legacy|cable [--ff-friction s [--ff-friction-rest s] [--ff-friction-contact s]] [--ff-inertia s] [--no-wrist-gravity]]"
              << " [--ft log|wrist|arm|all [--ft-tool file] [--ft-filter hz] [--ft-inertia s]] [--wrist-friction nm]"
              << " [--wrist-friction-model s] [--j7-stick rad/s [--j7-limits lo,hi] [--j7-range rad] [--j7-axis n] [--j7-buttons f,s] [--j7-gain kp,kd] [--j7-wrist s[,hz]]]"
              << " [--align-loop [--align-phase ms]]"
              << " [remoteHost] [recPort] [sendPort]"
              << std::endl;
    std::cout << "       Defaults: remoteHost=" << remoteHost << ", recPort=" << recPort << ", sendPort=" << sendPort
              << std::endl;
    std::cout << "       --law: feedforward on J1-J4 (lib/teleop_law.h), default u4." << std::endl;
    std::cout << "       --force-gain: the force channel's gain in u4 (0 to 1), one for J1-J4 or four" << std::endl;
    std::cout << "           comma-separated (e.g. 0.4,0.4,0.2,0.4), default 0.5." << std::endl;
    std::cout << "       --force-filter: a low-pass on the force channel in Hz, default 0 (off)." << std::endl;
    std::cout << "       --force-notch: a notch on the force channel in Hz (Q 0.7), default 0 (off)." << std::endl;
    std::cout << "       --velocity-limit: the safety module's velocity fault limit in m/s (0 to 5]," << std::endl;
    std::cout << "           default 3 (warning at 90%); the limits in effect are printed at startup." << std::endl;
    std::cout << "       --sync wam8g: the sync pose for the wam8g leader (leader_wam8g)." << std::endl;
    std::cout << "       --hand: drive the BarrettHand on this bus (pucks 11-14) from" << std::endl;
    std::cout << "               follower/hand/velocity_setpoint (the grasp) and follower/hand/next_pose (the" << std::endl;
    std::cout << "               spread: 0% -> 50% pinch -> 100%; launch/hand_nav_controller.launch)." << std::endl;
    std::cout << "       --no-spread-poses: with --hand, the grasp only; the spread stays at 0%." << std::endl;
    std::cout << "       --model: the dynamics model of the external-torque estimate and the feedforward:" << std::endl;
    std::cout << "           legacy (lib/follower_dynamics.h, default) or cable (the cable-drive model," << std::endl;
    std::cout << "           lib/cable_params_follower.h, from `wam cal model follower`)." << std::endl;
    std::cout << "       --ff-friction, --ff-inertia: with --model cable, the feedforward's shares (0 to 1) of" << std::endl;
    std::cout << "           the cable friction (default 0) and of the inertial torque (default 0.25, as legacy);" << std::endl;
    std::cout << "           the estimate always uses all of both. 'm' changes them live." << std::endl;
    std::cout << "       --ff-friction-rest: with --ff-friction, the share on a joint that is nearly still (under 20 mrad/s;" << std::endl;
    std::cout << "           the full share from 80 mrad/s), so that the arm stays where it is left" << std::endl;
    std::cout << "           (lib/cable_drive_model.h, speedShare). Default: the same at every speed. 'm' changes it live." << std::endl;
    std::cout << "       --ff-friction-contact: with --ff-friction, the part (0 to 1) of that share kept while the gripper is in" << std::endl;
    std::cout << "           contact (the contact level of --contact-gain; lib/cable_drive_model.h, contactShare): the friction" << std::endl;
    std::cout << "           left to the arm then damps the slow swing of a held press. Default 1 (no change). 'm' changes it live." << std::endl;
    std::cout << "       --no-wrist-gravity: with --model cable, leave out the wrist's gravity correction." << std::endl;
    std::cout << "       --ft: the force/torque sensor on this bus (lib/ft_core.h), read every cycle without waiting:" << std::endl;
    std::cout << "           log    read and record it (--record), nothing else: the teleop is unchanged;" << std::endl;
    std::cout << "           wrist  + send the wrist torques it measures to the leader (its --wrist-force);" << std::endl;
    std::cout << "           arm    + J1-J4's external torque sent to the leader is the sensor's, not the model's;" << std::endl;
    std::cout << "           all    wrist and arm." << std::endl;
    std::cout << "           Its zero is taken at the link pose ('l') and by 'z': nothing may touch the gripper then." << std::endl;
    std::cout << "       --ft-tool: the gripper's mass, centre of mass and the sensor's axes, from" << std::endl;
    std::cout << "           scripts/ft_tool_cal.py on a recording made with --ft log. wrist, arm and all need it:" << std::endl;
    std::cout << "           without it the gripper's own weight would reach the leader as the wrist turns." << std::endl;
    std::cout << "       --ft-cal: no teleop: the arm goes to the sync pose and turns the gripper through its" << std::endl;
    std::cout << "           calibration poses by itself (lib/ft_cal_poses.h), recording the sensor (--record)" << std::endl;
    std::cout << "           for scripts/ft_tool_cal.py; `wam cal gripper` runs both." << std::endl;
    std::cout << "       --ft-filter: the low-pass on the measured wrench in Hz (0: off), default 40." << std::endl;
    std::cout << "       --ft-inertia: take the gripper's own inertial reaction out of the sensor's torques (lib/ft_core.h," << std::endl;
    std::cout << "           ToolInertia): the sensor sits before the gripper and reads it as a push whenever the arm" << std::endl;
    std::cout << "           accelerates. 1: the calibrated gripper (--ft-tool); up to 2 with something carried; default 0" << std::endl;
    std::cout << "           (off). The sensor's torques then pass the two low-passes of the loop's acceleration as" << std::endl;
    std::cout << "           well and arrive about 60 ms later. 'i' changes it live." << std::endl;
    std::cout << "       --ft-accel: also read the sensor's own accelerometer every cycle (lib/ft_barrett.h) and record" << std::endl;
    std::cout << "           it (--record: ft_acc_1..3, m/s^2 in the sensor's axes). The teleop does not use it. It is no" << std::endl;
    std::cout << "           longer asked for if it does not answer, or if the force and torque readings stop coming" << std::endl;
    std::cout << "           every cycle while it is. 'a' switches it live." << std::endl;
    std::cout << "       --ft-accel-cal FILE: the accelerometer's axes, scale, offset and the gripper's inertial mass" << std::endl;
    std::cout << "           (scripts/ft_accel_check.py --write, from a recording made with --ft-accel)." << std::endl;
    std::cout << "       --ft-accel-inertia s: take the gripper's inertia out of the sensor's torques with the accelerometer" << std::endl;
    std::cout << "           (lib/ft_core.h, AccelInertia) instead of --ft-inertia's slow path: the torques are then not" << std::endl;
    std::cout << "           low-passed, so a contact reaches the leader about 40 ms sooner. s scales the calibration's" << std::endl;
    std::cout << "           mass: 1, or 0.5 to 2; 0 (default) off. Needs --ft-accel-cal and --ft wrist, arm or all; reads" << std::endl;
    std::cout << "           the accelerometer (--ft-accel). If the accelerometer stops answering, --ft-inertia's path" << std::endl;
    std::cout << "           takes over. 'A' changes it live. --ft-accel-filter hz: its low-pass, 5 to 100, default 20." << std::endl;
    std::cout << "       --force-local s: this arm's own motors push back against the torque the sensor measures on J1-J4," << std::endl;
    std::cout << "           by this share (0 to 0.3; lib/follower.h, setForceLocal). Meant with the leader's --force-gain" << std::endl;
    std::cout << "           higher than this arm's by the same amount (leader 0.5, follower 0.4, local 0.1): the hand" << std::endl;
    std::cout << "           then holds the contact force as before and the pair is stiffer. Needs --ft arm or all. 'f'" << std::endl;
    std::cout << "           changes it live." << std::endl;
    std::cout << "       --contact-gain f: this arm's kp and kd on J1-J4 times up to f (1 to 2) while the gripper is in" << std::endl;
    std::cout << "           contact (lib/contact_gains.h): 1 + level (f - 1), with the contact level of lib/ft_core.h" << std::endl;
    std::cout << "           (ContactLevel), which needs the accelerometer and its calibration (--ft-accel-cal). The level" << std::endl;
    std::cout << "           also goes to the leader, for its own --contact-gain. Default 1 (off). 'k' changes it live." << std::endl;
    std::cout << "           With lever_mass and lever_x, _y, _z in the calibration file the level also takes out what the" << std::endl;
    std::cout << "           gripper's turning puts in the force (lib/ft_core.h, GripperTurning): without it a wrist swung" << std::endl;
    std::cout << "           briskly in free air counted as a contact. --no-contact-lever leaves it out; 'L' switches it live." << std::endl;
    std::cout << "       --contact-gain-kd f: kd of J1-J4 in contact times up to f (1 to 2) in place of --contact-gain's factor, which then" << std::endl;
    std::cout << "           scales kp alone; 0 (the default): kd goes with kp. With both doubled the two arms hum at 50-57 Hz in a" << std::endl;
    std::cout << "           firm contact. The same on the leader. The third number of 'k' changes it live." << std::endl;
    std::cout << "       --contact-gain-wrist f: beside it, kp alone of J5 and J6 times up to f (1 to 2) with the contact level, and" << std::endl;
    std::cout << "           at once for 0.3 s after a contact is marked (a hit knocks this wrist off its reference before the" << std::endl;
    std::cout << "           level is in). kd is left. Default 1 (off). The second number of 'k' changes it live." << std::endl;
    std::cout << "       --contact-onset: mark the moment of each contact (lib/ft_core.h, ContactOnset) and send it to the" << std::endl;
    std::cout << "           leader, with the approach speed and the direction on the wrist, for its --contact-pulse" << std::endl;
    std::cout << "           (lib/contact_pulse.h). Needs the lever in the calibration file. The leader must be this build." << std::endl;
    std::cout << "           Default off. 'o' switches it live." << std::endl;
    std::cout << "       --contact-onset-fast n: beside it, mark a hard contact from the sensor's force before its rate limit" << std::endl;
    std::cout << "           and low-pass (lib/ft_core.h, FastOnset), one to three cycles sooner: n is its threshold in N" << std::endl;
    std::cout << "           (4 to 15; 6 is the tuned one), 0 (the default): off. What is under the threshold is marked as" << std::endl;
    std::cout << "           before. Needs what --contact-onset needs. 'O' changes it live." << std::endl;
    std::cout << "       --contact-grow e,s: marks again for a contact that grows, each 0 (off, the default) or 1. e, the escalation:" << std::endl;
    std::cout << "           a contact already marked that goes on to twice as much (a light first touch, then the hit) is" << std::endl;
    std::cout << "           marked again from 30 ms after the first; it needs --contact-onset-fast. s, the steps: a rise of" << std::endl;
    std::cout << "           4 N and half of what is there, on top of a contact that is held or slid. 'g' changes them live." << std::endl;
    std::cout << "       --vibration: send the leader the contact's vibration for its wrist (lib/ft_core.h, Vibration): what the" << std::endl;
    std::cout << "           sensor reads above --vibration-hz (40 to 150, default 80), as it comes, once it is over" << std::endl;
    std::cout << "           --vibration-gate newtons (0 to 5, default 0.5; under it nothing is sent). Nothing decides whether" << std::endl;
    std::cout << "           a contact happened. Needs --ft arm|wrist|all, and a leader_wam8g of this build with" << std::endl;
    std::cout << "           --wrist-vibration (an older one drops the packets). 'v' changes it live." << std::endl;
    std::cout << "       --hit-through s: let a hit through (lib/ft_core.h, HitGate). For --hit-window ms (4 to 40, default 24)" << std::endl;
    std::cout << "           after a contact is marked, J1-J4's torques sent to the leader take the sensor's wrench with wide" << std::endl;
    std::cout << "           limits (150 N, 20000 N/s) in place of the usual ones (60 N, 2000 N/s), and the leader leaves its" << std::endl;
    std::cout << "           force channel's notch out; then both fade back over 10 ms. s is the share of that, 0 (the" << std::endl;
    std::cout << "           default: off) to 1. --hit-most nm: the most it may add to J2's sensed torque (2 to 40, default" << std::endl;
    std::cout << "           20; 0.6, 0.5 and 0.25 of it on J1, J3, J4). Needs --ft arm|all and what --contact-onset needs;" << std::endl;
    std::cout << "           the leader must be this build. 'h' changes all three live." << std::endl;
    std::cout << "       --hit-wrist s: the same gate on the wrist's slots (needs --ft all): the leader's J6 and J7 get the hit's" << std::endl;
    std::cout << "           twist, scaled for its handle's lever, by the share s (0, the default: off, to 1) while the gate is" << std::endl;
    std::cout << "           open. --hit-inertia s: at a marked hit, with the accelerometer held at its rail, the gripper's own" << std::endl;
    std::cout << "           stop (its mass times the velocity it had) is put in by the share s (0: off, to 1); it needs" << std::endl;
    std::cout << "           --ft-accel-hold. 'H' changes both live." << std::endl;
    std::cout << "       --ft-accel-hold ms: while the accelerometer reads its rail (2 g) and for ms after (1 to 50; 10 is the" << std::endl;
    std::cout << "           one to try), its reading is kept out of the inertia term, and a contact mark's speed and" << std::endl;
    std::cout << "           direction are taken from the gauges and the joint rates alone. 0, the default: off. The second" << std::endl;
    std::cout << "           number of 'A' changes it live." << std::endl;
    std::cout << "       --ft-turning s: the gripper's turning (its mass at the calibration's lever) also taken out of the torques" << std::endl;
    std::cout << "           sent to the leader, by the share s (0, the default: off, to 1): without it a brisk swing of the wrist" << std::endl;
    std::cout << "           in free air pushes the leader's arm. It needs --ft-accel-inertia and the lever in the calibration." << std::endl;
    std::cout << "           The third number of 'A' changes it live." << std::endl;
    std::cout << "       --ft-turning-wrist p: the part (0 to 1) of that share on the wrist's own torques, J5 to J7's. 0, the default:" << std::endl;
    std::cout << "           the term is for the arm; on the wrist it is late and feeds a swing of the leader's J7 against" << std::endl;
    std::cout << "           something held. 1: as it ran on 2026-11-24 and 25. The fourth number of 'A' changes it live." << std::endl;
    std::cout << "       --wrist-friction: a friction feedforward on this arm's J5-J7 in Nm (0 to 0.5), one value or" << std::endl;
    std::cout << "           three comma-separated, in the direction the leader's wrist turns; default 0 (off)." << std::endl;
    std::cout << "       --wrist-friction-model: a share (0 to 0.8) of the wrist's friction as modelled at its three" << std::endl;
    std::cout << "           motors (lib/wrist_friction_model.h, fitted on slax), fed forward on J5-J7 along the way" << std::endl;
    std::cout << "           the leader leads the wrist; default 0 (off). Start at 0.5; 'w' changes it live. If the" << std::endl;
    std::cout << "           wrist runs ahead after a reversal or trembles at rest, it is too much. Instead of" << std::endl;
    std::cout << "           --wrist-friction, not with it." << std::endl;
    std::cout << "       --j7-stick: with --sync wam8g, J7 turns with the navigation controller's stick, not with the" << std::endl;
    std::cout << "           leader's J8, which then holds its sync angle (lib/joint_jog.h). The value is J7's speed at" << std::endl;
    std::cout << "           full stick in rad/s, up to 2; negative turns it the other way; default 0 (off). The" << std::endl;
    std::cout << "           stick is read from /nav_controller_teleop/joy (launch/robotiq_nav_controller.launch)." << std::endl;
    std::cout << "           The controller's right and left arrows make that speed faster and slower, a factor 1.4 per" << std::endl;
    std::cout << "           press (held: more), from 0.1 to 2 rad/s (--j7-buttons faster,slower: their numbers in the" << std::endl;
    std::cout << "           joystick messages, default 11,10; -1,-1: none). A J7 that is held back (a stop, a cable," << std::endl;
    std::cout << "           something grasped) is not left behind by the stick's reference: it is pushed with 1.5 Nm" << std::endl;
    std::cout << "           of the controller's stiffness at most, and not at all once the stick is let go; the pane" << std::endl;
    std::cout << "           says so. Under the stick J7's controller gives 3 Nm at most (the configuration file's" << std::endl;
    std::cout << "           5 Nm is where the safety board's torque fault comes)." << std::endl;
    std::cout << "       --j7-wrist s[,hz]: with --j7-stick, the leader's J8 turns J7 as well: J7's reference is the stick's plus" << std::endl;
    std::cout << "           the share s (0 to 1) of the angle the leader's J8 is from its rest, and the leader's J8 follows" << std::endl;
    std::cout << "           J7 there instead of holding. The wam8g's J8 has 0.37 rad either way, so it is a fine turn on top" << std::endl;
    std::cout << "           of the stick's. Its part is low-passed (hz, 3 to 40, default 15: what the leader's wrist motors" << std::endl;
    std::cout << "           play on J8 must not become J7's reference), turns J7 at 3 rad/s at most and stays inside" << std::endl;
    std::cout << "           --j7-limits. Default 0: the stick alone. 'j' changes it live." << std::endl;
    std::cout << "       --j7-limits: the lowest and highest angle the stick takes J7 to, lo,hi in rad as this arm" << std::endl;
    std::cout << "           counts them; default -2.8,2.8. They belong to the arm: where its J7 really stops, less a" << std::endl;
    std::cout << "           margin (slax: a stop at -1.38 rad). The sync pose's J7 has to lie between them." << std::endl;
    std::cout << "       --j7-range: how far the stick turns J7 from its angle at the link, either way, in rad" << std::endl;
    std::cout << "           (0.1 to 6); default 6: as far as --j7-limits go." << std::endl;
    std::cout << "       --j7-axis: the joystick axis that turns J7, default 0 (the stick's left/right; 1: up/down)." << std::endl;
    std::cout << "       --zero-button n: with --j7-stick and --ft, the navigation controller's button n (0: its cross) takes the" << std::endl;
    std::cout << "           sensor's zero as the key z does, when held for 0.3 s with neither trigger down (with L1 or L2" << std::endl;
    std::cout << "           the cross is the gripper's). Not taken while the sensor reads over 10 N: a zero taken in a" << std::endl;
    std::cout << "           contact or with a load is a false force afterwards. Default -1: none." << std::endl;
    std::cout << "       --j7-gain: with --j7-stick, J7's position gains kp,kd (Nm/rad 1 to 60, Nm s/rad 0.01 to 0.6)" << std::endl;
    std::cout << "           in place of the configuration file's, which are low for the coupling with the leader's J8:" << std::endl;
    std::cout << "           the stick's J7 is a plain position servo and can hold its angle more stiffly." << std::endl;
    std::cout << "       --align-loop: start this program's control loop at the phase after the leader's that makes the" << std::endl;
    std::cout << "           link delay 2 ms both ways on every start, not 2 or 4 ms as the two programs happen to start" << std::endl;
    std::cout << "           (lib/link_phase.h, lib/loop_align.h); default off. The leader has to run first: this program" << std::endl;
    std::cout << "           waits for its packets before it asks for this arm's Shift-activate, and says what it found" << std::endl;
    std::cout << "           and did. At each link it prints the delay to expect. Both programs on one computer." << std::endl;
    std::cout << "       --align-phase: with it (and switching it on), the phase to start at, in ms after the leader's" << std::endl;
    std::cout << "           cycle start; default the middle of those that give 2 ms (0.68; they are 0.05 to 1.30)." << std::endl;
    std::cout << teleop_app::usage();
    std::cout << "       -h or --help: Display this help message." << std::endl;
}

struct FollowerOptions {
    teleop_law::Law law = teleop_law::U4;
    teleop_law::ForceGains forceGain;  // 0.5 on J1-J4
    double forceFilter = 0.0;  // Hz, 0: off
    double forceNotch = 0.0;  // Hz, 0: off
    double velocityLimit = 3.0;  // m/s (--velocity-limit)
    bool wam8g = false;
    bool hand = false;
    bool spreadPoses = true;  // --no-spread-poses: the grasp only
    bool cableModel = false;  // --model cable
    double ffFriction = 0.0;  // --ff-friction
    double ffInertia = 0.25;  // --ff-inertia (legacy: the acceleration x0.25 in FollowerDynamics)
    double ffFrictionRest = -1.0;  // --ff-friction-rest: the friction share of a joint that is nearly still; negative: the same
    double ffFrictionContact = 1.0;  // --ff-friction-contact: the part of the friction share kept in contact; 1: all of it
    bool wristGravity = true;  // --no-wrist-gravity clears it
    bool ft = false;           // --ft: read (and record) the force/torque sensor
    bool ftWrist = false;      // --ft wrist|all
    bool ftArm = false;        // --ft arm|all
    bool ftCal = false;        // --ft-cal: no teleop; the arm turns the gripper through its calibration poses
    std::string ftToolFile;    // --ft-tool
    ft_core::Tool ftTool;      // ... loaded
    double ftFilter = ft_core::Limits().filterHz;  // --ft-filter, Hz
    double ftInertia = 0.0;    // --ft-inertia: the gripper's inertia taken out, times this; 0: off
    bool ftAccel = false;      // --ft-accel: the sensor's accelerometer read and recorded as well
    std::string ftAccelCalFile;  // --ft-accel-cal
    ft_core::AccelCal ftAccelCal;  // ... loaded
    double ftAccelInertia = 0.0;   // --ft-accel-inertia: the gripper's inertia from the accelerometer, times this; 0: off
    double ftAccelFilter = 20.0;   // --ft-accel-filter, Hz
    double forceLocal = 0.0;       // --force-local: the follower's local force term, a share
    double contactGain = 1.0;      // --contact-gain: kp and kd in contact, times up to this; 1: off
    double contactGainWrist = 1.0; // --contact-gain-wrist: kp of J5 and J6 in contact and at a mark, times up to this; 1: off
    double contactGainKd = 0.0;    // --contact-gain-kd: kd of J1-J4 in contact, times up to this (1 to 2); 0: with kp, as --contact-gain
    bool contactLever = true;      // --no-contact-lever clears it: the gripper's turning in the contact signals
    bool contactOnset = false;     // --contact-onset: contact onsets sent to the leader
    double contactOnsetFast = 0.0; // --contact-onset-fast: the fast trigger's threshold, N; 0: off
    double contactGrow[2] = {0.0, 0.0};  // --contact-grow e,s: marks again for a contact that grows (escalation, steps); 0: off
    bool vibration = false;        // --vibration: the contact's vibration sent to the leader (lib/ft_core.h, Vibration)
    double vibrationHz = ft_core::Vibration::hzDefault();      // --vibration-hz
    double vibrationGate = ft_core::Vibration::gateDefault();  // --vibration-gate, N
    double hitThrough = 0.0;       // --hit-through: the share of the fast chain after a contact is marked, 0 (off) to 1
    double hitWindow = 1e3 * ft_core::HitGate::windowDefault();  // --hit-window, ms
    double hitMost = -1.0;         // --hit-most, Nm on J2; below 0: FtTorques' own
    double hitWrist = 0.0;         // --hit-wrist: the fast chain's share in the wrist's slots while the gate is open
    double hitInertia = 0.0;       // --hit-inertia: the share of the gripper's own stop at a marked hit
    double ftAccelHold = 0.0;      // --ft-accel-hold: ms the accelerometer stays out of its term after reading its rail; 0: off
    double ftTurning = 0.0;        // --ft-turning: the share of the gripper's turning in the torques sent; 0: off
    double ftTurningWrist = 0.0;   // --ft-turning-wrist: the part of that share on J5 to J7's torques; 0: the arm's alone
    double wristFriction[3] = {0.0, 0.0, 0.0};     // --wrist-friction, Nm on J5-J7
    double wristFrictionModel = 0.0;               // --wrist-friction-model, a share
    double j7Stick = 0.0;      // --j7-stick, rad/s at full stick; 0: off
    double j7Range = 6.0;      // --j7-range, rad either way from the link angle; 6: the whole joint
    double j7Limits[2] = {-2.8, 2.8};    // --j7-limits lo,hi: the angles the stick takes J7 to at most, rad
    bool j7LimitsGiven = false;
    double j7Axis = 0.0;       // --j7-axis
    double j7Buttons[2] = {11.0, 10.0};  // --j7-buttons: faster, slower (the arrows right and left)
    double zeroButton = -1.0;  // --zero-button: the navigation controller's button that takes the sensor's zero; -1: none
    double j7Gain[2] = {0.0, 0.0};       // --j7-gain kp,kd; 0: the configuration file's
    double j7Wrist[2] = {0.0, 0.0};      // --j7-wrist s[,hz]: the leader's J8 on top of the stick; hz 0: the default
    bool alignLoop = false;    // --align-loop: the control loop is started at a phase after the leader's
    double alignPhase = -1.0;  // --align-phase, ms after the leader's cycle start; negative: the best
    teleop_app::Options app;  // the low-latency options (lib/teleop_app.h)
    std::vector<std::string> positional;
};

// --ft-inertia: the scale on the calibrated gripper's inertia. In simulation
// 0.8 to 1.2 of the true one made no difference to the force gain's limit.
const double FT_INERTIA_LEAST = 0.5, FT_INERTIA_MOST = 2.0;
// --force-local: the follower's local force term (lib/follower.h, setForceLocal, which bounds it the same).
const double FORCE_LOCAL_MOST = 0.3;
// --ft-accel-inertia: the corner above which the accelerometer's acceleration is used (lib/ft_core.h, AccelInertia).
const double FT_ACCEL_HIGH_PASS = 0.05;  // Hz

// --wrist-friction-model: the most of the modelled friction that is fed
// forward. In simulation the whole of it, or a model stiffer than the joint,
// rang against a stiff surface with a loose grip; up to 0.7 stayed quiet.
const double WRIST_MODEL_MOST = 0.8;

// A share from 0 to 1 (--ff-friction, --ff-inertia).
bool parseShare(const std::string& s, double* v) {
    char* end = NULL;
    const double x = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0' || !(x >= 0.0 && x <= 1.0)) {
        return false;
    }
    *v = x;
    return true;
}

// --velocity-limit: the P2 safety module's velocity fault limit in m/s (it
// limits the arm's Cartesian speed, not a joint's); the library reloads the
// module's defaults at every start, so it is set again after startup.
bool parseVelocityLimit(const std::string& s, double* v) {
    char* end = NULL;
    const double x = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0' || !(x > 0.0 && x <= 5.0)) {
        return false;
    }
    *v = x;
    return true;
}

bool parseOptions(int argc, char** argv, FollowerOptions* o) {
    for (int i = 1; i < argc; ++i) {
        const std::string a(argv[i]);
        const int app = teleop_app::parse(argc, argv, &i, &o->app, "follower");
        if (app < 0) {
            return false;
        } else if (app > 0) {
            continue;
        }
        if (a == "--law" && i + 1 < argc && teleop_law::parse(argv[i + 1], &o->law)) {
            ++i;
        } else if (a == "--force-gain" && i + 1 < argc && teleop_law::parseForceGain(argv[i + 1], &o->forceGain)) {
            ++i;
        } else if (a == "--force-filter" && i + 1 < argc && teleop_law::parseForceFilter(argv[i + 1], &o->forceFilter)) {
            ++i;
        } else if (a == "--force-notch" && i + 1 < argc && teleop_law::parseForceFilter(argv[i + 1], &o->forceNotch)) {
            ++i;
        } else if (a == "--velocity-limit" && i + 1 < argc && parseVelocityLimit(argv[i + 1], &o->velocityLimit)) {
            ++i;
        } else if (a == "--sync" && i + 1 < argc && std::string(argv[i + 1]) == "wam8g") {
            o->wam8g = true;
            ++i;
        } else if (a == "--model" && i + 1 < argc && (std::string(argv[i + 1]) == "legacy" || std::string(argv[i + 1]) == "cable")) {
            o->cableModel = std::string(argv[i + 1]) == "cable";
            ++i;
        } else if (a == "--ff-friction" && i + 1 < argc && parseShare(argv[i + 1], &o->ffFriction)) {
            ++i;
        } else if (a == "--ff-inertia" && i + 1 < argc && parseShare(argv[i + 1], &o->ffInertia)) {
            ++i;
        } else if (a == "--ff-friction-rest" && i + 1 < argc && parseShare(argv[i + 1], &o->ffFrictionRest)) {
            ++i;
        } else if (a == "--ff-friction-contact" && i + 1 < argc && parseShare(argv[i + 1], &o->ffFrictionContact)) {
            ++i;
        } else if (a == "--no-wrist-gravity") {
            o->wristGravity = false;
        } else if (a == "--ft") {
            const std::string v(i + 1 < argc ? argv[i + 1] : "");
            if (v != "log" && v != "wrist" && v != "arm" && v != "all") {
                printf("follower: --ft takes log, wrist, arm or all.\n");
                return false;
            }
            o->ft = true;
            o->ftWrist = (v == "wrist" || v == "all");
            o->ftArm = (v == "arm" || v == "all");
            ++i;
        } else if (a == "--ft-cal") {
            o->ftCal = true;
            o->ft = true;  // read and record the sensor, as --ft log
        } else if (a == "--ft-tool") {
            std::string error;
            if (i + 1 >= argc || !o->ftTool.load(argv[i + 1], &error)) {
                printf("follower: --ft-tool: %s\n", i + 1 < argc ? error.c_str() : "takes the file ft_tool_cal.py wrote");
                return false;
            }
            o->ftToolFile = argv[i + 1];
            ++i;
        } else if (a == "--ft-filter") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 250.0, &o->ftFilter)) {
                printf("follower: --ft-filter takes Hz from 0 (off) to 250.\n");
                return false;
            }
            ++i;
        } else if (a == "--ft-inertia") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, FT_INERTIA_MOST, &o->ftInertia) ||
                (o->ftInertia > 0.0 && o->ftInertia < FT_INERTIA_LEAST)) {
                printf("follower: --ft-inertia takes 0 (off) or a scale from %.1f to %.1f (1: the calibrated gripper).\n",
                       FT_INERTIA_LEAST, FT_INERTIA_MOST);
                return false;
            }
            ++i;
        } else if (a == "--ft-accel") {
            o->ftAccel = true;
        } else if (a == "--ft-accel-cal") {
            std::string error;
            if (i + 1 >= argc || !o->ftAccelCal.load(argv[i + 1], &error)) {
                printf("follower: --ft-accel-cal: %s\n", i + 1 < argc ? error.c_str() : "takes the file ft_accel_check.py --write made");
                return false;
            }
            o->ftAccelCalFile = argv[++i];
        } else if (a == "--ft-accel-inertia") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, FT_INERTIA_MOST, &o->ftAccelInertia) ||
                (o->ftAccelInertia > 0.0 && o->ftAccelInertia < FT_INERTIA_LEAST)) {
                printf("follower: --ft-accel-inertia takes 0 (off) or a scale from %.1f to %.1f (1: the calibration's mass).\n",
                       FT_INERTIA_LEAST, FT_INERTIA_MOST);
                return false;
            }
            ++i;
        } else if (a == "--ft-accel-filter") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 5.0, 100.0, &o->ftAccelFilter)) {
                printf("follower: --ft-accel-filter takes Hz from 5 to 100.\n");
                return false;
            }
            ++i;
        } else if (a == "--contact-gain") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 1.0, 2.0, &o->contactGain)) {
                printf("follower: --contact-gain takes a factor from 1 (off) to 2.\n");
                return false;
            }
            ++i;
        } else if (a == "--contact-gain-wrist") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 1.0, 2.0, &o->contactGainWrist)) {
                printf("follower: --contact-gain-wrist takes a factor from 1 (off) to 2.\n");
                return false;
            }
            ++i;
        } else if (a == "--contact-gain-kd") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 2.0, &o->contactGainKd) ||
                (o->contactGainKd > 0.0 && o->contactGainKd < 1.0)) {
                printf("follower: --contact-gain-kd takes a factor from 1 to 2, or 0 (kd with kp).\n");
                return false;
            }
            ++i;
        } else if (a == "--no-contact-lever") {
            o->contactLever = false;
        } else if (a == "--contact-onset") {
            o->contactOnset = true;
        } else if (a == "--vibration") {
            o->vibration = true;
        } else if (a == "--vibration-hz") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, ft_core::Vibration::hzLeast(), ft_core::Vibration::hzMost(),
                                       &o->vibrationHz)) {
                printf("follower: --vibration-hz takes Hz from %.0f to %.0f.\n", ft_core::Vibration::hzLeast(), ft_core::Vibration::hzMost());
                return false;
            }
            ++i;
        } else if (a == "--vibration-gate") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, ft_core::Vibration::gateMost(), &o->vibrationGate)) {
                printf("follower: --vibration-gate takes newtons from 0 (no gate) to %.0f.\n", ft_core::Vibration::gateMost());
                return false;
            }
            ++i;
        } else if (a == "--contact-grow") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 2, 0.0, 1.0, o->contactGrow) ||
                (o->contactGrow[0] != 0.0 && o->contactGrow[0] != 1.0) || (o->contactGrow[1] != 0.0 && o->contactGrow[1] != 1.0)) {
                printf("follower: --contact-grow takes two numbers, each 0 or 1: the escalation, the steps.\n");
                return false;
            }
            ++i;
        } else if (a == "--contact-onset-fast") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, ft_core::FastOnset::onMost(), &o->contactOnsetFast) ||
                (o->contactOnsetFast > 0.0 && o->contactOnsetFast < ft_core::FastOnset::onLeast())) {
                printf("follower: --contact-onset-fast takes its threshold in N, %.0f to %.0f, or 0 (off).\n",
                       ft_core::FastOnset::onLeast(), ft_core::FastOnset::onMost());
                return false;
            }
            ++i;
        } else if (a == "--hit-through") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 1.0, &o->hitThrough)) {
                printf("follower: --hit-through takes a share from 0 (off) to 1.\n");
                return false;
            }
            ++i;
        } else if (a == "--hit-window") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 1e3 * ft_core::HitGate::windowLeast(),
                                       1e3 * ft_core::HitGate::windowMost(), &o->hitWindow)) {
                printf("follower: --hit-window takes ms, %.0f to %.0f.\n", 1e3 * ft_core::HitGate::windowLeast(),
                       1e3 * ft_core::HitGate::windowMost());
                return false;
            }
            ++i;
        } else if (a == "--hit-most") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, FtTorques<7>::hitMostLeast(), FtTorques<7>::hitMostMost(),
                                       &o->hitMost)) {
                printf("follower: --hit-most takes Nm on J2, %.0f to %.0f.\n", FtTorques<7>::hitMostLeast(), FtTorques<7>::hitMostMost());
                return false;
            }
            ++i;
        } else if (a == "--hit-wrist") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 1.0, &o->hitWrist)) {
                printf("follower: --hit-wrist takes a share from 0 (off) to 1.\n");
                return false;
            }
            ++i;
        } else if (a == "--hit-inertia") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 1.0, &o->hitInertia)) {
                printf("follower: --hit-inertia takes a share from 0 (off) to 1.\n");
                return false;
            }
            ++i;
        } else if (a == "--ft-turning") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 1.0, &o->ftTurning)) {
                printf("follower: --ft-turning takes a share from 0 (off) to 1.\n");
                return false;
            }
            ++i;
        } else if (a == "--ft-turning-wrist") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 1.0, &o->ftTurningWrist)) {
                printf("follower: --ft-turning-wrist takes a part from 0 (the arm's torques alone) to 1.\n");
                return false;
            }
            ++i;
        } else if (a == "--ft-accel-hold") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 1e3 * FtTorques<7>::accelHoldMost(), &o->ftAccelHold) ||
                (o->ftAccelHold > 0.0 && o->ftAccelHold < 1.0)) {
                printf("follower: --ft-accel-hold takes ms, 1 to %.0f, or 0 (off).\n", 1e3 * FtTorques<7>::accelHoldMost());
                return false;
            }
            ++i;
        } else if (a == "--force-local") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, FORCE_LOCAL_MOST, &o->forceLocal)) {
                printf("follower: --force-local takes a share from 0 to %.1f.\n", FORCE_LOCAL_MOST);
                return false;
            }
            ++i;
        } else if (a == "--wrist-friction") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 3, 0.0, 0.5, o->wristFriction)) {
                printf("follower: --wrist-friction takes Nm from 0 to 0.5, one value or three comma-separated (J5,J6,J7).\n");
                return false;
            }
            ++i;
        } else if (a == "--wrist-friction-model") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, WRIST_MODEL_MOST, &o->wristFrictionModel)) {
                printf("follower: --wrist-friction-model takes a share from 0 (off) to %.1f.\n", WRIST_MODEL_MOST);
                return false;
            }
            ++i;
        } else if (a == "--j7-stick") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, -2.0, 2.0, &o->j7Stick)) {
                printf("follower: --j7-stick takes J7's speed at full stick in rad/s, from -2 to 2 (0: off).\n");
                return false;
            }
            ++i;
        } else if (a == "--j7-range") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.1, 6.0, &o->j7Range)) {
                printf("follower: --j7-range takes rad from 0.1 to 6.\n");
                return false;
            }
            ++i;
        } else if (a == "--j7-limits") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 2, -6.0, 6.0, o->j7Limits) ||
                o->j7Limits[1] - o->j7Limits[0] < 0.2) {
                printf("follower: --j7-limits takes lo,hi in rad (-6 to 6, hi at least 0.2 above lo).\n");
                return false;
            }
            o->j7LimitsGiven = true;
            ++i;
        } else if (a == "--zero-button") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, -1.0, 31.0, &o->zeroButton) ||
                o->zeroButton != std::floor(o->zeroButton)) {
                printf("follower: --zero-button takes a joystick button number (0: the navigation controller's cross; -1: none).\n");
                return false;
            }
            ++i;
        } else if (a == "--j7-buttons") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 2, -1.0, 31.0, o->j7Buttons) ||
                o->j7Buttons[0] != std::floor(o->j7Buttons[0]) || o->j7Buttons[1] != std::floor(o->j7Buttons[1])) {
                printf("follower: --j7-buttons takes two joystick button numbers, faster,slower (-1: none).\n");
                return false;
            }
            ++i;
        } else if (a == "--j7-wrist") {
            const char* v = i + 1 < argc ? argv[i + 1] : NULL;
            double w[2] = {0.0, 0.0};
            const bool two = v != NULL && std::strchr(v, ',') != NULL;
            const double hzLeast = joint_jog::Trim::HZ_LEAST, hzMost = joint_jog::Trim::HZ_MOST;
            if (!teleop_app::parseList(v, two ? 2 : 1, 0.0, 40.0, w) || w[0] > 1.0 || (two && (w[1] < hzLeast || w[1] > hzMost))) {
                printf("follower: --j7-wrist takes the share of the leader's J8 (0 to 1) and, if wanted, after a comma its\n"
                       "low-pass in Hz (%.0f to %.0f).\n", hzLeast, hzMost);
                return false;
            }
            o->j7Wrist[0] = w[0];
            o->j7Wrist[1] = two ? w[1] : 0.0;
            ++i;
        } else if (a == "--j7-gain") {
            const char* v = i + 1 < argc ? argv[i + 1] : NULL;
            double g[2];
            if (!teleop_app::parseList(v, 2, 0.01, 60.0, g) || g[0] < 1.0 || g[1] > 0.6) {
                printf("follower: --j7-gain takes kp,kd for J7: kp 1 to 60 Nm/rad, kd 0.01 to 0.6 Nm s/rad.\n");
                return false;
            }
            o->j7Gain[0] = g[0];
            o->j7Gain[1] = g[1];
            ++i;
        } else if (a == "--j7-axis") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 7.0, &o->j7Axis) ||
                o->j7Axis != std::floor(o->j7Axis)) {
                printf("follower: --j7-axis takes a joystick axis number, 0 to 7.\n");
                return false;
            }
            ++i;
        } else if (a == "--align-loop") {
            o->alignLoop = true;
        } else if (a == "--align-phase") {
            if (!teleop_app::parseList(i + 1 < argc ? argv[i + 1] : NULL, 1, 0.0, 1.99, &o->alignPhase)) {
                printf("follower: --align-phase takes ms after the leader's cycle start, from 0 to 1.99.\n");
                return false;
            }
            o->alignLoop = true;
            ++i;
        } else if (a == "--hand") {
            o->hand = true;
        } else if (a == "--no-spread-poses") {
            o->spreadPoses = false;
        } else if (a.find(":=") != std::string::npos) {
            // a ROS remapping argument; ros::init() takes it
        } else if (!a.empty() && a[0] == '-') {
            return false;
        } else {
            o->positional.push_back(a);
        }
    }
    if (o->hand && !o->app.ros) {
        printf("follower: --hand takes its commands over ROS; not with --no-ros.\n");
        return false;
    }
    if (o->wristFrictionModel > 0.0 &&
        (o->wristFriction[0] > 0.0 || o->wristFriction[1] > 0.0 || o->wristFriction[2] > 0.0)) {
        printf("follower: --wrist-friction-model and --wrist-friction both feed the wrist's friction forward: one of them.\n");
        return false;
    }
    if (o->j7Stick != 0.0 && !o->app.ros) {
        printf("follower: --j7-stick reads the joystick over ROS; not with --no-ros.\n");
        return false;
    }
    if (o->zeroButton >= 0.0 && (o->j7Stick == 0.0 || !o->ft)) {
        printf("follower: --zero-button needs the joystick (--j7-stick) and the sensor (--ft).\n");
        return false;
    }
    if (o->j7Stick != 0.0 && !o->wam8g) {
        printf("follower: --j7-stick is for the wam8g leader, whose J8 then holds: add --sync wam8g.\n");
        return false;
    }
    if (o->j7LimitsGiven && o->j7Stick == 0.0) {
        printf("follower: --j7-limits is for a J7 on the stick (--j7-stick).\n");
        return false;
    }
    if (o->j7Wrist[0] > 0.0 && o->j7Stick == 0.0) {
        printf("follower: --j7-wrist puts the leader's J8 on top of the stick: it needs --j7-stick.\n");
        return false;
    }
    if (o->j7Gain[0] > 0.0 && o->j7Stick == 0.0) {
        printf("follower: --j7-gain is for a J7 on the stick (--j7-stick): coupled to the leader's J8 it keeps the\n"
               "configuration file's gains.\n");
        return false;
    }
    if ((o->ftWrist || o->ftArm) && !o->ftTool.calibrated) {
        printf("follower: --ft wrist, arm and all need --ft-tool (the gripper's calibration): without it the\n"
               "gripper's own weight would push the leader as the wrist turns. Record with --ft log, then run\n"
               "scripts/ft_tool_cal.py on the recording.\n");
        return false;
    }
    if (o->ftInertia > 0.0 && !(o->ftWrist || o->ftArm)) {
        printf("follower: --ft-inertia acts on the sensor's torques sent to the leader: with --ft wrist, arm or all.\n");
        return false;
    }
    if (o->ftCal && o->app.record.empty()) {
        printf("follower: --ft-cal needs --record FILE: the recording is what scripts/ft_tool_cal.py fits.\n");
        return false;
    }
    if (o->ftCal && o->hand) {
        printf("follower: --ft-cal runs without --hand (the gripper stays as it is).\n");
        return false;
    }
    if (!o->ft && !o->ftToolFile.empty()) {
        printf("follower: --ft-tool without --ft.\n");
        return false;
    }
    if (!o->ft && o->ftAccel) {
        printf("follower: --ft-accel reads the force/torque sensor's accelerometer: with --ft or --ft-cal.\n");
        return false;
    }
    if (o->ftAccelInertia > 0.0 && (!o->ftAccelCal.loaded || !(o->ftWrist || o->ftArm))) {
        printf("follower: --ft-accel-inertia needs --ft-accel-cal FILE and --ft wrist, arm or all.\n");
        return false;
    }
    if (o->ftAccelCal.loaded && !o->ft) {
        printf("follower: --ft-accel-cal without --ft.\n");
        return false;
    }
    if (o->contactGain > 1.0 && !o->ftAccelCal.loaded) {
        printf("follower: --contact-gain needs the contact level, which needs --ft-accel-cal FILE.\n");
        return false;
    }
    if (o->contactOnset && (!o->ftAccelCal.haveLever || !o->contactLever)) {
        printf("follower: --contact-onset needs --ft-accel-cal FILE with lever_mass and lever_x, lever_y, lever_z in it,\n"
               "          and not --no-contact-lever.\n");
        return false;
    }
    if (o->vibration && !(o->ftArm || o->ftWrist)) {
        printf("follower: --vibration needs the sensor in use: --ft arm, wrist or all.\n");
        return false;
    }
    if ((o->contactGrow[0] > 0.0 || o->contactGrow[1] > 0.0) && (!o->ftAccelCal.haveLever || !o->contactLever)) {
        printf("follower: --contact-grow needs --ft-accel-cal FILE with the lever in it, and the lever on.\n");
        return false;
    }
    if (o->contactGrow[0] > 0.0 && !(o->contactOnsetFast > 0.0)) {
        printf("follower: the escalation of --contact-grow needs the fast trigger (--contact-onset-fast n).\n");
        return false;
    }
    if (o->contactOnsetFast > 0.0 && (!o->ftAccelCal.haveLever || !o->contactLever)) {
        printf("follower: --contact-onset-fast needs --ft-accel-cal FILE with lever_mass and lever_x, lever_y, lever_z in it,\n"
               "          and not --no-contact-lever.\n");
        return false;
    }
    if (o->hitThrough > 0.0 && (!o->ftArm || !o->ftAccelCal.haveLever || !o->contactLever)) {
        printf("follower: --hit-through needs --ft arm or all, --ft-accel-cal FILE with lever_mass and lever_x, lever_y, lever_z\n"
               "          in it, and not --no-contact-lever.\n");
        return false;
    }
    if (o->hitWrist > 0.0 && (!o->ftWrist || !o->ftAccelCal.haveLever || !o->contactLever)) {
        printf("follower: --hit-wrist needs --ft wrist or all, --ft-accel-cal FILE with the lever in it, and not --no-contact-lever.\n");
        return false;
    }
    if (o->hitInertia > 0.0 && (!(o->ftAccelHold > 0.0) || !o->ftAccelCal.haveLever || !o->contactLever || !(o->ftArm || o->ftWrist))) {
        printf("follower: --hit-inertia needs --ft-accel-hold ms, --ft wrist, arm or all, --ft-accel-cal FILE with the lever in it,\n"
               "          and not --no-contact-lever.\n");
        return false;
    }
    if (o->ftAccelHold > 0.0 && !o->ftAccelCal.loaded) {
        printf("follower: --ft-accel-hold needs --ft-accel-cal FILE.\n");
        return false;
    }
    if (o->ftTurning > 0.0 && (!o->ftAccelCal.haveLever || !(o->ftAccelInertia > 0.0))) {
        printf("follower: --ft-turning needs --ft-accel-inertia and --ft-accel-cal FILE with the lever in it.\n");
        return false;
    }
    if (o->forceLocal > 0.0 && !o->ftArm) {
        printf("follower: --force-local feeds back the sensor's J1-J4 torques: with --ft arm or all.\n");
        return false;
    }
    if (o->alignLoop && o->ftCal) {
        printf("follower: --align-loop waits for the leader, and --ft-cal runs without one: not both.\n");
        return false;
    }
    return o->positional.size() <= 3;
}

bool validate_args(int argc, char** argv) {
    FollowerOptions o;
    if (!parseOptions(argc, argv, &o)) {
        printUsage(argv[0], "127.0.0.1", 5554, 5555);
        return 0;
    }

    return true;
}

// --align-loop: the probe (lib/loop_probe.h) as the only system of the
// execution manager, so that it runs first thing in every cycle.
class LoopProbeSystem : public systems::System {
  public:
    LoopProbeSystem(const std::string& remoteHost, int recPort, int sendPort)
        : System("LoopProbe"), probe(remoteHost, sendPort, recPort) {}
    virtual ~LoopProbeSystem() { this->mandatoryCleanUp(); }

    bool sharedClock() const { return probe.sharedClock(); }
    // From the main thread, between the loop's cycles.
    void clear() {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        probe.clear();
    }
    int take(loop_align::Sample* out, int capacity, int* untimed) const {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        return probe.take(out, capacity, untimed);
    }

  protected:
    virtual void operate() { probe.cycle(); }

  private:
    LoopProbe<7> probe;

    DISALLOW_COPY_AND_ASSIGN(LoopProbeSystem);
};

// ... and the execution manager as the loop lib/loop_align.h starts and
// stops. Each start is a new thread with a new timer (the library's
// PeriodicLoopTimer, armed when the thread begins).
struct ExecutionLoop {
    systems::RealTimeExecutionManager* em;
    LoopProbeSystem* probe;

    void start() {
        if (!em->isRunning()) {
            em->start();
        }
    }
    void stop() {
        if (em->isRunning()) {
            em->stop();
        }
    }
    double now() { return teleop_link::now(); }
    void sleepUntil(double t) { loop_align::sleepUntil(t); }
    void clear() { probe->clear(); }
    int take(loop_align::Sample* out, int capacity, int* untimed) { return probe->take(out, capacity, untimed); }
    // [Enter] at the terminal (or its end): go on without the leader.
    bool skipRequested() {
        struct pollfd in = {STDIN_FILENO, POLLIN, 0};
        if (poll(&in, 1, 0) <= 0) {
            return false;
        }
        std::string line;
        std::getline(std::cin, line);
        return true;
    }
};

// --align-loop: starts the control loop here, at the phase after the leader's
// that gives a link delay of one period (lib/link_phase.h), instead of leaving
// the start to the library, which starts the loop when it builds the WAM if it
// is not running by then. At this point the loop has no arm system in it: what
// is stopped and started again here reads no joints and sends no torques, and
// the arm is idle. The library then puts the WAM's systems into the running
// loop and waits for Shift-activate as always. Whatever happens here, the
// program goes on; it only says what the link delay will be.
// --align-loop's own account when the terminal is kept brief (--quiet-start): wam_main() puts it in the settings' file.
static std::string alignReport;

void alignLoop(ProductManager& pm, const FollowerOptions& options) {
    std::string remoteHost = "127.0.0.1";  // as in wam_main()
    int rec_port = 5554;
    int send_port = 5555;
    if (options.positional.size() >= 1) {
        remoteHost = options.positional[0];
    }
    if (options.positional.size() >= 2) {
        rec_port = std::atoi(options.positional[1].c_str());
    }
    if (options.positional.size() >= 3) {
        send_port = std::atoi(options.positional[2].c_str());
    }

    // The arm found and idle first, as the library's main is about to ask
    // again. If it had to look for the pucks after the loop was started (an
    // arm in E-stop when the program began), it would delete that loop and
    // start one of its own later.
    pm.waitForWam(false);

    CpuLatencyHold cpuLatency;  // the loop wakes as it will in the teleop
    systems::RealTimeExecutionManager* em = pm.getExecutionManager();
    if (em->isRunning()) {
        printf("Loop phase: not set: the control loop is running already.\n");
        return;
    }
    try {
        LoopProbeSystem probe(remoteHost, rec_port, send_port);
        if (!probe.sharedClock()) {
            printf("Loop phase: not set: the leader is on another computer (%s), whose clock is not this one's.\n",
                   remoteHost.c_str());
            return;
        }
        em->startManaging(probe);
        ExecutionLoop loop = {em, &probe};
        const double period = em->getPeriod();
        const loop_align::Settings settings(period, options.alignPhase >= 0.0
                                                        ? link_phase::wrap(1e-3 * options.alignPhase, period)
                                                        : link_phase::bestPhase(period));
        if (options.app.quietStart) {  // the terminal kept brief; the whole of it goes to the settings' file (wam_main)
            printf("Waiting for the leader: start and Shift-activate it. Do NOT activate this arm yet.\n"
                   "[Enter] here goes on without the leader.\n");
        } else {
            printf("Loop phase (--align-loop): measuring this program's control loop against the leader's packets.\n"
                   "       If the leader is not running yet: start it and Shift-activate it. Do NOT activate this arm\n"
                   "       yet; it is asked for afterwards. [Enter] here goes on without the leader.\n");
        }
        fflush(stdout);
        const loop_align::Result result = loop_align::align(loop, settings);
        if (options.app.quietStart) {
            alignReport = loop_align::report(result, settings);
            printf("%s", loop_align::brief(result, settings).c_str());
        } else {
            printf("%s", loop_align::report(result, settings).c_str());
        }
        fflush(stdout);
    } catch (const std::exception& e) {  // the port is taken, or the loop did not start
        printf("Loop phase: not set: %s\n", e.what());
    }
}

// The library's main calls this once the bus is open, before it looks for the
// WAM. Without --align-loop nothing happens here.
bool configure_pm(int argc, char** argv, ProductManager& pm) {
    FollowerOptions options;
    parseOptions(argc, argv, &options);  // checked in validate_args()
    if (options.alignLoop) {
        alignLoop(pm, options);
    }
    return true;
}

// --align-loop, at each link: the link delay to expect, from how old the
// leader's packets are at this arm now (lib/link_phase.h). atCycleStart: this
// arm has linked before, and reads them at its cycle start already.
template <size_t DOF> void printExpectedDelay(const Follower<DOF>& follower, bool atCycleStart, double period,
                                              const teleop_app::QuietStart& quiet) {
    std::vector<double> ages;
    for (int i = 0; i < 150 && ages.size() < 100; ++i) {
        double age = 0.0;
        if (follower.getPacketAge(&age)) {
            ages.push_back(age);
        }
        btsleep(0.002);
    }
    if (ages.size() < 50) {
        printf("Link delay: not known: no packets with a sample time from the leader.\n");
        return;
    }
    const double age = link_phase::center(ages.data(), static_cast<int>(ages.size()), period);
    const double phase = atCycleStart ? link_phase::phaseLinked(age, period) : link_phase::phaseBeforeLink(age, period);
    const link_phase::Expected e = link_phase::expected(phase, period);
    quiet.say(teleop_app::text("Link delay: %.0f ms both ways.\n", 1e3 * e.periods * period),
              teleop_app::text("Link delay: the leader's packets are %.2f ms old here now; linked, %s.\n",
                               1e3 * (atCycleStart ? e.followerAge : e.followerAgeBefore), loop_align::delayText(phase, period).c_str()));
    if (e.periods != 1) {
        printf("       The two loops are not at the phase this one was started for (was the leader started again\n"
               "       since?). For 2 ms: end this program and start it again while the leader runs.\n");
    }
}

template <size_t DOF> int wam_main(int argc, char **argv, ProductManager &pm, systems::Wam<DOF> &wam) {
    BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);
    CpuLatencyHold cpuLatency;  // until the program ends

    FollowerOptions options;
    parseOptions(argc, argv, &options); // checked in validate_args()
    teleop_app::QuietStart quiet;  // --quiet-start: from here to the first prompt into a file
    quiet.begin(options.app.quietStart, teleop_app::QuietStart::fileFor(options.app.record, "follower"));
    if (!alignReport.empty()) {  // --align-loop's own account, of which the terminal had one line
        printf("%s", alignReport.c_str());
    }

    SafetyModule* safety = pm.getSafetyModule();
    if (safety != NULL) {
        safety->setVelocityLimit(options.velocityLimit);  // warning at 90%
        printf("Safety velocity limits (m/s): warning %.2f, fault %.2f\n",
               safety->getPuck()->getProperty(Puck::VL1) / 4096.0, safety->getPuck()->getProperty(Puck::VL2) / 4096.0);
    }

    jp_type SYNC_POS; // the position each WAM should move to before linking
    if (DOF == 7) {
        SYNC_POS[0] = 0.0;
        SYNC_POS[1] = -1.70;
        SYNC_POS[2] = 0.0;
        SYNC_POS[3] = 2.97;
        SYNC_POS[4] = 0.0;
        SYNC_POS[5] = 0.0;
        SYNC_POS[6] = 0.0;
        if (options.wam8g) {
            // the wam8g leader's sync pose (lib/wam8g_teleop.h)
            for (size_t i = 0; i < DOF; ++i) {
                SYNC_POS[i] = wam8g_teleop::FOLLOWER_SYNC_POSE[i];
            }
        }

    } else {
        printf("Error: 7 DOF supported\n");
        return false;
    }

#ifdef FOLLOWER_HAND
    if (options.hand && !pm.foundHand()) {
        printf("Error: --hand, but no BarrettHand (pucks 11-14) on this bus.\n");
        return 1;
    }
#else
    if (options.hand) {
        printf("Error: --hand: this follower was built without gripper_ros_common.\n");
        return 1;
    }
#endif

    std::string remoteHost = "127.0.0.1";
    int rec_port = 5554;
    int send_port = 5555;

    if (options.positional.size() >= 1) {
        remoteHost = options.positional[0];
    }
    if (options.positional.size() >= 2) {
        rec_port = std::atoi(options.positional[1].c_str());
    }
    if (options.positional.size() >= 3) {
        send_port = std::atoi(options.positional[2].c_str());
    }

    // --ft: the force/torque sensor (puck 8). Opening it wakes and tares it.
    ForceTorqueSensor* fts = NULL;
    if (options.ft) {
        if (!pm.foundForceTorqueSensor()) {
            printf("Error: --ft, but no force/torque sensor (puck 8) on this bus.\n");
            return 1;
        }
        fts = pm.getForceTorqueSensor();
    }

    // The legacy library neither makes the control thread real-time nor locks
    // the program's memory: the loop does the first itself (lib/rt_thread.h,
    // follower.setRealtime below), and the memory is locked here.
    if (!rt_thread::lockMemory()) {
        printf("Warning: cannot lock the program's memory (mlockall): page faults can delay the loop.\n");
    }

    // ROS: the joint_states/gravity publisher (the source of the ROS
    // recording; a 500 Hz thread that takes the control loop's lock), the mode
    // topic and the hand's commands. --no-ros-state drops the publisher,
    // --no-ros everything.
    teleop_app::Lazy<BackgroundStatePublisher<DOF> > state_publisher;
    if (options.app.ros) {
        ros::init(argc, argv, "follower");
        if (options.app.rosState) {
            state_publisher.emplace(pm.getExecutionManager(), wam);
        }
    }

    barrett::systems::Summer<jt_type, 3> customjtSum;
    pm.getExecutionManager()->startManaging(customjtSum);

    // The fitted model with a quarter of the acceleration (as
    // FollowerDynamics), on fixed arrays.
    RegressorDynamics<DOF> followerDynamics(initialize_follower_beta(), 0.25);

    ExternalTorque<DOF> externalTorque(pm.getExecutionManager());

    DynamicExternalTorque<DOF> dynamicExternalTorque(pm.getExecutionManager());
    
    barrett::systems::FirstOrderFilter<jt_type> extFilter;
    jt_type omega_p(180.0);
    extFilter.setLowPass(omega_p);
    pm.getExecutionManager()->startManaging(extFilter);

    ja_type ja;
    ja.setConstant(0.0);
    systems::Constant<ja_type> zeroAcceleration(ja);
    pm.getExecutionManager()->startManaging(zeroAcceleration);

    Follower<DOF> follower(pm.getExecutionManager(), remoteHost, rec_port, send_port);
    follower.setLaw(options.law);
    follower.setForceGain(options.forceGain);
    follower.setForceFilter(options.forceFilter);
    follower.setForceNotch(options.forceNotch);
    follower.setRealtime(options.app.rtPriority, options.app.rtCpu);
    follower.setAgeReference(options.app.ageReference);
    if (options.app.kiScale != 1.0) {  // --ki-scale: J1-J4's integral gain
        BARRETT_SCOPED_LOCK(pm.getExecutionManager()->getMutex());
        v_type ki = wam.jpController.getKi();
        for (size_t i = 0; i < 4 && i < DOF; ++i) {
            ki[i] *= options.app.kiScale;
        }
        wam.jpController.setKi(ki);
    }

    // 'c' (4C off/on) or 'p' (P-P on/off) here or in the other arm's program,
    // or `wam 4c|pp on|off`: the mode on both arms (lib/teleop_mode.h). The
    // message ends with this program's prompt, where `wam stop` looks for it,
    // unless the key was typed here (the loop prints it then).
    std::atomic<bool> ownMode(false);
    std::unique_ptr<TeleopModeSwitch> modeSwitch;
    if (options.app.ros) modeSwitch.reset(new TeleopModeSwitch([&follower, &options, &ownMode](teleop_law::Mode m) {
        if (m == follower.getMode()) {
            printf("\nMode already %s.\n", teleop_law::modeText(m, options.law).c_str());
        } else {
            printf("\nMode %s; the change fades in over %.0f s.\n", teleop_law::modeText(m, options.law).c_str(),
                   teleop_law::MODE_FADE_TIME);
        }
        if (!ownMode.exchange(false)) {
            printf(">>> ");
        }
        fflush(stdout);
        follower.setMode(m);  // after the message: the keys wait for this
    }));
    printf("Law: %s, force gain %s, ", teleop_law::name(options.law), teleop_law::forceGainText(options.forceGain).c_str());
    if (options.forceFilter > 0.0) {
        printf("force filter %.1f Hz", options.forceFilter);
    } else {
        printf("force filter off");
    }
    if (options.forceNotch > 0.0) {
        printf(", force notch %.1f Hz", options.forceNotch);
    } else {
        printf(", force notch off");
    }
    printf("%s\n", options.wam8g ? "; sync pose for the wam8g leader" : "");
    teleop_app::print(options.app);

    // --j7-stick: J7's reference from the navigation controller's stick
    // (lib/joint_jog.h, lib/j7_stick_ros.h). The leader is told J7 stays at
    // its sync angle, so its J8 holds.
    const double J7_SLOWEST = 0.1, J7_FASTEST = 2.0;  // rad/s at full stick, what the arrows reach
    const double J7_PUSH = 1.5;   // Nm of the controller's stiffness the stick's reference leads a held J7 by
    // Nm, the most J7's position controller gives under the stick. The
    // configuration file's 5 Nm is where the safety board's torque fault
    // comes on: once J7 ran into its stop, the controller went to its limit,
    // and the board cut the arm as the command passed 4.8 Nm.
    const double J7_TORQUE = 3.0;
    // --zero-button: the stick's thread asks, the watch below takes the zero (it waits for it)
    std::atomic<bool> zeroAsked(false);
    const double ZERO_BUTTON_MOST = 10.0;  // N: over this the sensor is touching or carrying something
    std::unique_ptr<J7StickThread> j7Stick;
    if (options.j7Stick != 0.0 && DOF != 7) {
        printf("J7 stick: this arm has %zu joints, not 7: --j7-stick ignored.\n", DOF);
    } else if (options.j7Stick != 0.0) {
        const double sync = SYNC_POS[6];
        double j7Lo = options.j7Limits[0], j7Hi = options.j7Limits[1];
        if (!(j7Lo < sync && sync < j7Hi)) {
            printf("J7 stick: --j7-limits %.2f,%.2f do not have the sync pose's J7 (%.2f rad) between them: -2.8,2.8 used.\n",
                   j7Lo, j7Hi, sync);
            j7Lo = -2.8;
            j7Hi = 2.8;
        }
        {
            BARRETT_SCOPED_LOCK(pm.getExecutionManager()->getMutex());
            const double before = wam.jpController.getControlSignalLimit()[6];
            if (before > J7_TORQUE) {
                wam.jpController.getControlSignalLimit()[6] = J7_TORQUE;
            }
            printf("J7 torque: its position controller gives %.1f Nm at most under the stick (the configuration file's: %.1f).\n",
                   wam.jpController.getControlSignalLimit()[6], before);
        }
        if (options.j7Gain[0] > 0.0) {  // --j7-gain
            BARRETT_SCOPED_LOCK(pm.getExecutionManager()->getMutex());
            v_type kp = wam.jpController.getKp(), kd = wam.jpController.getKd();
            printf("J7 gains: kp %.1f Nm/rad, kd %.3f Nm s/rad (--j7-gain; the configuration file's: %.1f, %.3f).\n",
                   options.j7Gain[0], options.j7Gain[1], kp[6], kd[6]);
            kp[6] = options.j7Gain[0];
            kd[6] = options.j7Gain[1];
            wam.jpController.setKp(kp);
            wam.jpController.setKd(kd);
        }
        const double stiffness = wam.jpController.getKp()[6];
        const double lead = stiffness > 0.0 ? J7_PUSH / stiffness : 0.0;
        follower.setJ7Stick(true, options.j7Range, j7Lo, j7Hi, sync, lead);
        follower.setJ7Wrist(options.j7Wrist[0], options.j7Wrist[1]);
        j7Stick.reset(new J7StickThread(static_cast<int>(options.j7Axis), options.j7Stick,
                                        [&follower](double rate) { follower.setJ7Rate(rate); },
                                        static_cast<int>(options.j7Buttons[0]), static_cast<int>(options.j7Buttons[1]),
                                        J7_SLOWEST, J7_FASTEST,
                                        [&follower](double* angle) { return follower.getJ7Hold(angle); }, J7_PUSH,
                                        J7StickThread::joyTopic(), static_cast<int>(options.zeroButton),
                                        4, 5,  // L1 and L2: with either the cross is the gripper's (config/robotiq_nav_controller.yaml)
                                        [&zeroAsked]() { zeroAsked = true; }));
        if (options.zeroButton >= 0.0) {
            printf("Sensor zero: the navigation controller's button %d, held for 0.3 s with neither trigger down, takes it\n"
                   "       as 'z' does; not while the sensor reads over %.0f N (--zero-button).\n",
                   static_cast<int>(options.zeroButton), ZERO_BUTTON_MOST);
        }
        printf("J7: from the navigation controller's stick (axis %d), %.2f rad/s at full stick, %.0f rad/s^2;\n"
               "       from its angle at the link (%.2f rad at the sync pose) to %.2f and %.2f rad at most%s.\n"
               "       The arrows right and left: faster and slower, %.1f to %.1f rad/s. Held back (a stop,\n"
               "       something in the way), J7 is pushed with %.1f Nm at most by the stick (its reference stops\n"
               "       %.3f rad ahead of it) and not at all once the stick is let go; this pane says when.\n"
               "       %s\n",
               static_cast<int>(options.j7Axis), options.j7Stick, Follower<DOF>::j7Acceleration(), sync,
               std::max(sync - options.j7Range, j7Lo), std::min(sync + options.j7Range, j7Hi),
               options.j7LimitsGiven ? " (--j7-limits)" : "", J7_SLOWEST, J7_FASTEST, J7_PUSH, lead,
               options.j7Wrist[0] > 0.0 ? "The leader's J8 turns it as well (--j7-wrist; 'j'):" : "The leader's J8 does not turn it and holds its sync angle ('j' lets it).");
        if (options.j7Wrist[0] > 0.0) {
            printf("       the share %.2f of its angle from rest, low-passed at %.0f Hz, at 3 rad/s at most, inside the same\n"
                   "       limits; the leader's J8 then follows J7 instead of holding.\n", follower.getJ7Wrist(), follower.getJ7WristHz());
        }
    }

    jt_type maxRate; // Nm · s-1 per joint
    maxRate << 50, 50, 50, 50;
    systems::RateLimiter<jt_type> wamJPOutputRamp(maxRate, "ffRamp");

    systems::PrintToStream<jt_type> printdynamicextTorque(pm.getExecutionManager(), "dynamicextTorque: ");
    systems::PrintToStream<jt_type> printSC(pm.getExecutionManager(), "SC: ");

    // systems::PrintToStream<jt_type> printcustomjtSum(pm.getExecutionManager(), "customjtSum: ");

    double h_omega_p = 25.0;
    barrett::systems::FirstOrderFilter<jv_type> hp1;
    hp1.setHighPass(jv_type(h_omega_p), jv_type(h_omega_p));
    systems::Gain<jv_type, double, ja_type> jaWAM(1.0);
    pm.getExecutionManager()->startManaging(hp1);

    barrett::systems::FirstOrderFilter<ja_type> jaFilter;
    ja_type l_omega_p = ja_type::Constant(50.0);
    jaFilter.setLowPass(l_omega_p);
    pm.getExecutionManager()->startManaging(jaFilter);


    systems::connect(wam.jvOutput, hp1.input);
    systems::connect(hp1.output, jaWAM.input);
    systems::connect(jaWAM.output, jaFilter.input);
    systems::connect(jaFilter.output, followerDynamics.jaInput);

    systems::connect(wam.jpOutput, follower.wamJPIn);
    systems::connect(wam.jvOutput, follower.wamJVIn);
    // systems::connect(extFilter.output, follower.extTorqueIn);
    systems::connect(dynamicExternalTorque.wamExternalTorqueOut, follower.extTorqueIn);
    systems::connect(wam.supervisoryController.output, follower.pidIn);  // for the recording

    systems::connect(wam.jpOutput, followerDynamics.jpInput);
    systems::connect(wam.jvOutput, followerDynamics.jvInput);

    systems::connect(follower.wamJPOutput, customjtSum.getInput(0));
    systems::connect(wam.gravity.output, customjtSum.getInput(1));
    systems::connect(wam.supervisoryController.output, customjtSum.getInput(2));

    systems::connect(customjtSum.output, dynamicExternalTorque.wamTorqueSumIn);
    systems::connect(followerDynamics.dynamicsFeedFWD, dynamicExternalTorque.wamDynamicsIn);

    systems::connect(wam.gravity.output, follower.wamGravIn);
    systems::connect(followerDynamics.dynamicsFeedFWD, follower.wamDynIn);

    systems::connect(dynamicExternalTorque.wamExternalTorqueOut, extFilter.input);

    // --model cable: the cable-drive model (lib/cable_drive_dynamics.h) in
    // place of FollowerDynamics, for the estimate and the feedforward.
    arm_gravity::Model armGravity;
    std::unique_ptr<CableDriveDynamics<DOF> > cable;
    if (options.cableModel) {
        // The calibrated gravity model: for the wrist correction and for the base's tilt.
        if (!armGravity.load(pm.getConfig().lookup(pm.getWamDefaultConfigPath()), "follower")) {
            printf("follower: continuing without the wrist gravity correction and the base tilt.\n");
        }
        const bool useGravity = options.wristGravity && armGravity.getDof() == (int) DOF;
        cable.reset(new CableDriveDynamics<DOF>(pm.getExecutionManager(), cable_params_follower::params(),
                                                useGravity ? &armGravity : NULL, 4, options.ffInertia,
                                                options.ffFriction));
        cable->setTiltGravity(armGravity.getDof() == (int) DOF ? &armGravity : NULL);
        cable->setFeedforwardRest(options.ffFrictionRest);
        cable->setFeedforwardContact(options.ffFrictionContact);
        follower.setContactOutput(cable->contactLevelInput());  // --ff-friction-contact: the level it follows
        systems::connect(wam.jpOutput, cable->jpInput);
        systems::connect(wam.jvOutput, cable->jvInput);
        systems::connect(jaFilter.output, cable->jaInput);
        systems::forceConnect(cable->modelOutput, dynamicExternalTorque.wamDynamicsIn);
        systems::forceConnect(cable->feedforwardOutput, follower.wamDynIn);
        printf("Model: cable (lib/cable_params_follower.h: %s); feedforward shares: friction %.2f, inertia %.2f;\n"
               "       wrist gravity correction %s; base tilt %.2f, %.2f deg about x, y%s.\n", cable_params_follower::source(), options.ffFriction, options.ffInertia, useGravity ? "on" : "off",
               cable->getTiltX() * 180.0 / M_PI, cable->getTiltY() * 180.0 / M_PI, cable->hasTilt() ? "" : " (NOT applied)");
        if (options.ffFrictionRest >= 0.0 && options.ffFrictionRest < options.ffFriction) {
            printf("       friction share %.2f on a joint that is nearly still (under %.0f mrad/s), %.2f from %.0f mrad/s.\n",
                   options.ffFrictionRest, 1e3 * cable_model::REST_SPEED, options.ffFriction, 1e3 * cable_model::MOVING_SPEED);
        }
        if (options.ffFrictionContact < 1.0) {
            printf("       in contact (the contact level; it needs --ft and --ft-accel-cal): %.2f of that share (--ff-friction-contact).\n",
                   options.ffFrictionContact);
        }
    } else {
        printf("Model: legacy (lib/follower_beta_slax_20261112.h: slax, F/T sensor, gripper and calibration of 2026-11-12; its own excitation runs).\n");
    }

    // --estimator matched: the commanded torque and the model's other terms
    // through the same filter as the model's acceleration, so the arm's own
    // inertial torque cancels at every frequency (lib/estimator_core.h). The
    // feedforward is not touched.
    const double emPeriod = pm.getExecutionManager()->getPeriod();
    MatchedAcceleration<DOF> matchedAcceleration(options.app.estimatorHp, options.app.estimatorLp, emPeriod);
    MatchedExternalTorque<DOF> matchedExternalTorque(options.app.estimatorHp, options.app.estimatorLp, emPeriod);
    if (options.app.matched) {
        systems::connect(wam.jvOutput, matchedAcceleration.jvInput);
        systems::connect(customjtSum.output, matchedExternalTorque.wamTorqueSumIn);
        if (cable) {
            systems::connect(matchedAcceleration.output, cable->jaEstimatorInput);
            systems::connect(cable->staticOutput, matchedExternalTorque.staticIn);
            systems::connect(cable->estimatorInertiaOutput, matchedExternalTorque.inertiaIn);
        } else {
            systems::connect(matchedAcceleration.output, followerDynamics.jaEstimatorInput);
            systems::connect(followerDynamics.staticOutput, matchedExternalTorque.staticIn);
            systems::connect(followerDynamics.estimatorInertiaOutput, matchedExternalTorque.inertiaIn);
        }
        systems::forceConnect(matchedExternalTorque.wamExternalTorqueOut, follower.extTorqueIn);
    }

    // --ft: the sensor in the loop (lib/ft_barrett.h: never waited for) and
    // its wrench as joint torques (lib/ft_systems.h), pulled by the follower
    // every cycle.
    std::unique_ptr<BarrettFtSource> ftSource;
    teleop_app::Lazy<FtTorques<DOF> > ftTorques;
    if (fts != NULL) {
        ft_core::Limits limits;
        limits.filterHz = options.ftFilter;
        ftSource.reset(new BarrettFtSource(fts));
        ftTorques.emplace(ftSource.get(), options.ftTool, limits, emPeriod);
        systems::connect(wam.kinematicsBase.kinOutput, ftTorques->kinInput);
        systems::connect(ftTorques->output, follower.ftTorqueIn);
        // --ft-inertia: on the acceleration the estimate's chain above makes
        // (hp1, jaFilter), so the same two corners.
        systems::connect(wam.jvOutput, ftTorques->jvInput);
        ftTorques->configureToolInertia(h_omega_p, l_omega_p[0]);
        ftTorques->setToolInertia(options.ftInertia);
        follower.setFt(&ftTorques->report(), options.ftArm, options.ftWrist);
        printf("Force/torque sensor: read every cycle%s%s%s.\n",
               options.ftWrist ? "; its wrist torques go to the leader (leader --wrist-force)" : "",
               options.ftArm ? "; J1-J4's external torque sent to the leader is the sensor's" : "",
               !options.ftWrist && !options.ftArm ? "; recorded only, the teleop is unchanged" : "");
        if (options.ftTool.calibrated) {
            printf("       gripper (%s): %.3f kg, centre of mass %.3f, %.3f, %.3f m, sign %+.0f; low-pass %.0f Hz.\n",
                   options.ftToolFile.c_str(), options.ftTool.mass, options.ftTool.com[0], options.ftTool.com[1],
                   options.ftTool.com[2], options.ftTool.sign, options.ftFilter);
            printf("       the gripper's own inertia in its torques: %s ('i' changes it).\n",
                   options.ftInertia > 0.0 ? "taken out (--ft-inertia), and the torques pass the acceleration's two low-passes"
                                           : "left in (--ft-inertia 1 takes it out)");
        } else {
            printf("       no --ft-tool: the gripper's weight is not removed (the recording's raw readings\n"
                   "       are what scripts/ft_tool_cal.py needs).\n");
        }
        printf("       Its zero is taken at the link pose ('l'); 'z' takes it again.\n");
        ftSource->setAccel(options.ftAccel || options.ftAccelInertia > 0.0);
        printf("       its accelerometer: %s ('a' switches it).\n",
               options.ftAccel || options.ftAccelInertia > 0.0 ? "read every cycle and recorded"
                                                               : "not read (--ft-accel reads and records it)");
        if (options.ftAccelCal.loaded) {
            ftTorques->setAccelCal(options.ftAccelCal, FT_ACCEL_HIGH_PASS, options.ftAccelFilter);
            ftTorques->setAccelInertia(options.ftAccelInertia);
            ftTorques->setAccelHold(1e-3 * options.ftAccelHold);  // --ft-accel-hold
            ftTorques->setTurning(options.ftTurning);              // --ft-turning
            ftTorques->setTurningWrist(options.ftTurningWrist);    // --ft-turning-wrist
            printf("       accelerometer calibration (%s): inertial mass %.3f kg, scale %.4f; the gripper's inertia from it: %s\n"
                   "       ('A' changes it; above %.2f Hz, low-pass %.0f Hz).\n",
                   options.ftAccelCalFile.c_str(), options.ftAccelCal.mass, options.ftAccelCal.scale,
                   options.ftAccelInertia > 0.0 ? "ON (--ft-accel-inertia): the sensor's torques are not low-passed" : "off",
                   FT_ACCEL_HIGH_PASS, options.ftAccelFilter);
            if (options.ftAccelHold > 0.0) {
                printf("       held out of that term while it reads its rail and for %.0f ms after; contact marks then take their\n"
                       "       speed and direction from the gauges and the joint rates (--ft-accel-hold; the second number of 'A').\n",
                       1e3 * ftTorques->getAccelHold());
            }
            printf("       the gripper's turning in the torques sent: share %.2f (--ft-turning; the third number of 'A'); of that\n"
                   "       on the wrist's own torques, J5 to J7's: %.2f (--ft-turning-wrist; the fourth number of 'A').\n",
                   ftTorques->getTurning(), ftTorques->getTurningWrist());
        }
        // --contact-gain: this arm's position gains with the contact level.
        follower.setContactController(&wam.jpController);
        follower.setContactGain(options.contactGain);
        follower.setContactGainWrist(options.ftAccelCal.loaded ? options.contactGainWrist : 1.0);
        follower.setContactGainKd(options.contactGainKd);
        if (options.ftAccelCal.loaded) {
            if (options.contactGain > 1.0 || (options.cableModel && options.ffFrictionContact < 1.0)) {
                ftSource->setAccel(true);  // the level needs the readings
            }
            printf("       position gains in contact: kp and kd of J1-J4 times up to %.2f ('k' changes it; --contact-gain);\n"
                   "       kp of J5 and J6 times up to %.2f, also for 0.3 s from a contact mark (its second number; --contact-gain-wrist).\n",
                   options.contactGain, follower.getContactGainWrist());
            if (options.contactGainKd > 0.0) {
                printf("       kd of J1-J4 has its own factor there: times up to %.2f (the third number of 'k'; --contact-gain-kd).\n",
                       options.contactGainKd);
            }
            if (options.contactGainWrist > 1.0) {
                ftSource->setAccel(true);  // the level and the marks need the readings
            }
        }
        // The gripper's turning in the contact level, and the contact onsets
        // for the leader's transient (lib/ft_core.h, ContactSignals).
        ftTorques->setContactLever(options.contactLever);
        follower.setContactOnset(options.contactOnset);
        if (options.ftAccelCal.haveLever) {
            if (options.contactOnset) {
                ftSource->setAccel(true);  // the onsets need the readings
            }
            printf("       the gripper's turning (%.2f kg at %.3f, %.3f, %.3f m from the accelerometer) in the contact level: %s\n"
                   "       ('L' switches it); contact onsets to the leader: %s ('o' switches it; --contact-onset).\n",
                   options.ftAccelCal.leverMass, options.ftAccelCal.lever[0], options.ftAccelCal.lever[1],
                   options.ftAccelCal.lever[2], options.contactLever ? "taken out" : "left in (--no-contact-lever)",
                   options.contactOnset ? "SENT" : "not sent");
            // --contact-onset-fast: the fast trigger beside the onsets (lib/ft_core.h, FastOnset).
            ftTorques->setContactOnsetFast(options.contactOnsetFast);
            if (options.contactOnsetFast > 0.0) {
                ftSource->setAccel(true);  // it needs the readings
                printf("       fast trigger for hard contacts: ON at %.1f N on the unfiltered force ('O' changes it; --contact-onset-fast).\n",
                       ftTorques->getContactOnsetFast());
            }
            // --contact-grow: marks again for a contact that grows (lib/ft_core.h, ContactSignals::setGrowth).
            ftTorques->setContactGrowth(options.contactGrow[0] > 0.0, options.contactGrow[1] > 0.0);
            printf("       a contact that grows: marked again when it goes on to twice as much: %s; at a step on top of it: %s\n"
                   "       ('g' changes them; --contact-grow).\n",
                   ftTorques->getContactEscalation() ? "ON" : "off", ftTorques->getContactSteps() ? "ON" : "off");
            // --vibration: the contact's vibration for the leader's wrist (lib/ft_core.h, Vibration).
            ftTorques->setVibrationShape(options.vibrationHz, options.vibrationGate);
            ftTorques->setVibration(options.vibration && (options.ftArm || options.ftWrist));
            printf("       the contact's vibration for the leader's wrist: %s, above %.0f Hz, gate %.2f N ('v' changes it; --vibration).\n",
                   ftTorques->getVibration() ? "SENT" : "not sent", ftTorques->getVibrationHz(), ftTorques->getVibrationGate());
            // --hit-through: a hit let through (lib/ft_core.h, HitGate).
            ftTorques->setHitWindow(1e-3 * options.hitWindow);
            if (options.hitMost > 0.0) {
                ftTorques->setHitMost(options.hitMost);
            }
            ftTorques->setHitThrough(options.ftArm ? options.hitThrough : 0.0);
            if (options.ftArm) {
                if (options.hitThrough > 0.0) {
                    ftSource->setAccel(true);  // the marks need the readings
                }
                printf("       a hit let through: share %.2f, for %.0f ms after a contact is marked, at most %.0f Nm more on J2\n"
                       "       ('h' changes them; --hit-through).\n",
                       ftTorques->getHitThrough(), 1e3 * ftTorques->getHitWindow(), ftTorques->getHitMost());
            }
            // --hit-wrist, --hit-inertia: the wrist's slots through the same gate; the gripper's own stop.
            ftTorques->setHitWrist(options.ftWrist ? options.hitWrist : 0.0);
            ftTorques->setHitInertia(options.hitInertia);
            if (options.hitWrist > 0.0 || options.hitInertia > 0.0) {
                ftSource->setAccel(true);  // the marks need the readings
            }
            if (options.ftWrist || options.ftArm) {
                printf("       the hit's twist to the leader's wrist: share %.2f; the gripper's own stop at a hit: share %.2f\n"
                       "       ('H' changes them; --hit-wrist, --hit-inertia).\n",
                       ftTorques->getHitWrist(), ftTorques->getHitInertia());
            }
        } else if (options.ftAccelCal.loaded) {
            printf("       no lever in the calibration file: the contact level is the accelerometer's alone, no contact onsets.\n");
        }
        // --force-local: the slow path's copy for this arm's own motors.
        systems::connect(ftTorques->slowOutput, follower.ftSlowIn);
        ftTorques->setSlowCopy(options.forceLocal > 0.0);
        follower.setForceLocal(options.forceLocal);
        if (options.ftArm && options.ftTool.calibrated) {
            printf("       local force term on J1-J4: %.2f ('f' changes it; --force-local).\n", options.forceLocal);
        }
    }
    follower.setWristFriction(options.wristFriction);
    follower.setWristFrictionModel(DOF == 7 ? options.wristFrictionModel : 0.0);
    if (options.wristFrictionModel > 0.0 && DOF != 7) {
        printf("Wrist friction model: this arm has %zu joints, not 7: --wrist-friction-model ignored.\n", DOF);
    } else if (DOF == 7) {
        const wrist_friction::Model model;
        printf("Wrist friction model (lib/wrist_friction_model.h): share %.2f ('w' changes it); the whole of it is at most\n"
               "       %.2f Nm on J5 and J6 and %.2f Nm on J7, along the way the leader leads the wrist.\n",
               options.wristFrictionModel, model.limit(0), model.limit(2));
    }
    if (options.wristFriction[0] > 0.0 || options.wristFriction[1] > 0.0 || options.wristFriction[2] > 0.0) {
        printf("Wrist friction feedforward: %.2f, %.2f, %.2f Nm (J5-J7), in the direction the leader's wrist turns.\n",
               options.wristFriction[0], options.wristFriction[1], options.wristFriction[2]);
    }
    // The sensor's zero: the average of half a second with nothing touching
    // the gripper. False (and a message) if the sensor did not answer.
    auto zeroFt = [&]() -> bool {
        if (!ftTorques) {
            return true;
        }
        fputs(quiet.brief() ? "Sensor zero, keep clear of the gripper ... " : "Force/torque sensor: taking its zero; keep clear of the gripper ... ",
              stdout);
        fflush(stdout);
        btsleep(0.3);  // the arm settles
        const int before = ftTorques->zerosDone();
        ftTorques->startZero(0.5);
        for (int i = 0; i < 500 && ftTorques->zerosDone() == before; ++i) {  // 250 readings: 0.5 s at one a cycle
            btsleep(0.01);
        }
        if (ftTorques->zerosDone() == before) {
            printf("NOT DONE: the sensor is not answering (%lu readings so far, %lu timeouts).\n"
                   "The teleop goes on without it.\n", ftTorques->readingCount(), ftSource->getTimeouts());
            return false;
        }
        printf("done.\n");
        return true;
    };

    // --record: one row per control cycle, written by the loop itself
    // (lib/teleop_recorder.h); scripts/teleop_log.py reads it.
    // --live-view: a thinned copy of the rows for a viewer (lib/live_view.h), fed by the
    // recorder's writer thread; declared first so that the recorder, and its writer, go first.
    std::unique_ptr<live_view::LiveView> liveView;
    std::unique_ptr<TeleopRecorder> recorder;
    if (!options.app.liveView.empty() && options.app.record.empty()) {
        printf("NO live view: it sends the recording's rows, so it needs --record.\n");
    }
    if (!options.app.record.empty()) {
        const std::string file = teleop_app::recordFile(options.app.record, "follower");
        std::string note = "follower";
        for (int i = 1; i < argc; ++i) {
            note += std::string(" ") + argv[i];
        }
        try {
            recorder.reset(new TeleopRecorder(file, Follower<DOF>::recordColumns(), note));
            follower.setRecorder(recorder.get());
            printf("Recording to %s\n", file.c_str());
        } catch (const std::exception& e) {
            printf("NOT recording: %s\n", e.what());
        }
        if (recorder && !options.app.liveView.empty()) {
            try {
                liveView.reset(new live_view::LiveView(options.app.liveView, live_view::FOLLOWER, Follower<DOF>::recordColumns(), note,
                                                       options.app.liveViewEvery, options.app.liveViewCpuFirst, options.app.liveViewCpuLast));
                recorder->setTap(liveView.get());
                printf("Live view to %s, one row in %d\n", options.app.liveView.c_str(), options.app.liveViewEvery);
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
    unsigned long ftTimeoutsSeen = 0;
    int ftQuiet = 0;
    int ftAccelSeen = ftSource ? static_cast<int>(ftSource->accelState()) : 0;
    teleop_app::Watch watch([&]() {
        if (zeroAsked.exchange(false) && ftTorques) {  // --zero-button
            const double* f = ftTorques->report().force;
            const double size = std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
            if (size > ZERO_BUTTON_MOST) {
                quiet.say(teleop_app::text("Zero button: NOT taken, the sensor reads %.0f N. Let go of what it holds, or use 'z'.\n", size),
                          teleop_app::text("Zero button: NOT taken. The sensor reads %.0f N: let go of what the gripper touches or carries,\n"
                                           "then press again ('z' takes it whatever it reads).\n", size), true);
            } else {
                printf(quiet.brief() ? "\nZero button (read %.1f N). " : "\nZero button (the sensor read %.1f N). ", size);
                zeroFt();
                printf(">>> ");
            }
            fflush(stdout);
        }
        if (ftSource) {  // the accelerometer gave way (lib/ft_barrett.h): said once
            const int state = static_cast<int>(ftSource->accelState());
            if (state != ftAccelSeen) {
                ftAccelSeen = state;
                if (state == BarrettFtSource::ACCEL_SILENT) {
                    printf("\nThe sensor's accelerometer does not answer (%lu requests): no longer asked. The teleop"
                           " is not affected.\n>>> ", ftSource->getAccelTimeouts());
                    fflush(stdout);
                } else if (state == BarrettFtSource::ACCEL_COSTS_FT) {
                    printf("\nThe force and torque readings stopped coming every cycle while the accelerometer was"
                           " asked: it is no longer asked ('a' tries again).\n>>> ");
                    fflush(stdout);
                }
            }
        }
        if (ftSource) {  // at most one message every 5 s
            const unsigned long timeouts = ftSource->getTimeouts() + ftSource->getBusErrors() + ftSource->getSendErrors();
            if (ftQuiet > 0) {
                --ftQuiet;
            } else if (timeouts != ftTimeoutsSeen) {
                printf("\nForce/torque sensor: %lu requests unanswered or failed so far; the teleop does without it"
                       " meanwhile.\n>>> ", timeouts);
                fflush(stdout);
                ftTimeoutsSeen = timeouts;
                ftQuiet = 50;
            }
        }
        const unsigned int lost = follower.getLinkLostEvents();
        if (lost != lostSeen) {
            lostSeen = lost;
            printf("\nlost link\n>>> ");
            fflush(stdout);
        }
        const unsigned int adopted = follower.getModeAdoptions();
        if (adopted != adoptedSeen) {
            adoptedSeen = adopted;
            printf("\nMode %s (from the leader); the change fades in over %.0f s.\n>>> ",
                   teleop_law::modeText(follower.getMode(), options.law).c_str(), teleop_law::MODE_FADE_TIME);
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

    // systems::connect(extFilter.output, printdynamicextTorque.input);
    // systems::connect(dynamicExternalTorque.wamExternalTorqueOut, printdynamicextTorque.input);
    // systems::connect(wam.supervisoryController.output, printSC.input);
    // systems::connect(extFilter.output, printcustomjtSum.input);

    wam.gravityCompensate();

#ifdef FOLLOWER_HAND
    // The hand moves only at the link pose ('l').
    barrett::Hand* hand = options.hand ? findHand(pm) : NULL;
    std::unique_ptr<HandTeleopThread> handThread;
#endif

    // From the first link: when this arm leaves ACTIVE, stop the teleop and the
    // hand (lib/safety_watch.h).
    std::atomic<bool> armInactive(false);
    std::unique_ptr<SafetyWatch> safetyWatch;

    std::string line;
    v_type gainTmp;

    bool going = true;
    // From the first link on this arm's torque is the first thing the WAM
    // pulls each cycle, so the leader's packet is read at the cycle start,
    // before the joints (printExpectedDelay()).
    bool readsAtCycleStart = false;

    // Ctrl-C, SIGTERM or the end of the input end the teleop as 'x' does
    // (lib/clean_exit.h).
    clean_exit::install();

    // What the control thread is now (lib/rt_thread.h), once it has run a cycle.
    for (int i = 0; i < 100 && !follower.getRealtimeReport().done; ++i) {
        btsleep(0.01);
    }
    {
        // said on the terminal only if it is not what was asked for
        const std::string thread = rt_thread::describe("Follower", follower.getRealtimeReport());
        quiet.say(rt_thread::asAsked(follower.getRealtimeReport()) ? "" : thread, thread);
    }

    // --ft-cal: no teleop. The arm goes to the sync pose and turns the gripper
    // through the directions of gravity by itself (lib/ft_cal_poses.h), holding
    // still in each pose, while --record writes the sensor's raw readings; then
    // it comes back to where it started. scripts/ft_tool_cal.py (`wam cal gripper`)
    // fits the gripper from that recording: nothing can have touched it.
    int ftCalResult = 0;  // the program's exit code: 3 if the run did not finish
    if (options.ftCal && DOF == 7) {
        going = false;  // skips the teleop's prompt below
        ftCalResult = 3;
        const jp_type startPos = wam.getJointPositions();
        SafetyModule* sm = pm.getSafetyModule();
        // While the run may go on: no stop asked for, the arm still active.
        auto mayGoOn = [&]() -> bool {
            if (clean_exit::requested()) {
                return false;
            }
            try {
                return sm == NULL || sm->getMode() == SafetyModule::ACTIVE;
            } catch (const std::exception&) {
                return true;  // a lost reply: asked again a tenth of a second later
            }
        };
        // A move, then `hold` seconds at rest; false if the run was stopped.
        auto moveAndHold = [&](const jp_type& target, double hold) -> bool {
            wam.moveTo(target, false, ft_cal::MOVE_VELOCITY, ft_cal::MOVE_ACCELERATION);
            while (!wam.moveIsDone()) {
                if (!mayGoOn()) {
                    return false;
                }
                btsleep(0.1);
            }
            for (double waited = 0.0; waited < hold; waited += 0.1) {
                if (!mayGoOn()) {
                    return false;
                }
                btsleep(0.1);
            }
            return true;
        };
        double turnLo[3] = {0.0, 0.0, 0.0}, turnHi[3] = {0.0, 0.0, 0.0};  // the table's turns from the sync pose
        for (int k = 0; k < ft_cal::POSES; ++k) {
            for (int j = 0; j < 3; ++j) {
                turnLo[j] = std::min(turnLo[j], ft_cal::WRIST[k][j] - SYNC_POS[4 + j]);
                turnHi[j] = std::max(turnHi[j], ft_cal::WRIST[k][j] - SYNC_POS[4 + j]);
            }
        }
        printf("\nGripper calibration (--ft-cal). The arm moves BY ITSELF: to the sync pose, then the wrist alone\n"
               "through %d poses (from the sync pose: J5 %+.2f to %+.2f rad, J6 %+.2f to %+.2f, J7 %+.2f to %+.2f),\n"
               "%.1f s still in each, then back to where it is now; about %d s in all. Nothing may touch the\n"
               "gripper, and its cable needs slack for those turns. Keep the E-stop at hand; Ctrl-C stops the\n"
               "run and the arm holds.\n"
               "[Enter] starts it, x [Enter] leaves: ",
               ft_cal::POSES, turnLo[0], turnHi[0], turnLo[1], turnHi[1], turnLo[2], turnHi[2], ft_cal::HOLD_SECONDS,
               (int) (ft_cal::POSES * (ft_cal::HOLD_SECONDS + 3.0)) + 20);
        fflush(stdout);
        if (clean_exit::readLine(&line) && (line.empty() || line[0] != 'x') && !clean_exit::requested()) {
            printf("  to the sync pose ...");
            fflush(stdout);
            bool ok = moveAndHold(SYNC_POS, 1.0);
            printf(ok ? " there.\n" : " stopped.\n");
            for (int k = 0; ok && k < ft_cal::POSES; ++k) {
                jp_type pose = SYNC_POS;
                for (int j = 0; j < 3; ++j) {
                    pose[4 + j] = ft_cal::WRIST[k][j];
                }
                printf("  pose %d of %d (J5 %.2f, J6 %.2f, J7 %.2f) ...", k + 1, ft_cal::POSES, ft_cal::WRIST[k][0],
                       ft_cal::WRIST[k][1], ft_cal::WRIST[k][2]);
                fflush(stdout);
                ok = moveAndHold(pose, ft_cal::HOLD_SECONDS);
                printf(ok ? " held.\n" : " stopped.\n");
            }
            if (ok) {
                printf("  back to the start ...");
                fflush(stdout);
                ok = moveAndHold(SYNC_POS, 0.0) && moveAndHold(startPos, 0.5);
                printf(ok ? " there.\n" : " stopped.\n");
            }
            if (ok) {
                ftCalResult = 0;
                printf("All %d poses are recorded.\n", ft_cal::POSES);
            } else {
                printf("The run was stopped before its end: the recording is not complete.\n");
            }
        } else {
            printf("Not started.\n");
        }
    }

    while (going) {
        printf(">>> ");
        if (!clean_exit::readLine(&line)) {
            going = false;
            continue;
        }

        switch (line[0]) {
        case 'l':
            if (follower.isHalted()) {
                printf("The teleop has stopped (above); restart both programs to link again.\n");
            } else if (follower.isLinked()) {
                follower.unlink();
            } else {
                wam.moveTo(SYNC_POS, true);
#ifdef FOLLOWER_HAND
                if (hand != NULL && !handThread) {  // the first link
                    handThread = startHand(*hand, [&armInactive]() { return armInactive.load(); },
                                           options.spreadPoses);
                    if (!handThread) {
                        hand = NULL;
                    }
                }
#endif

                zeroFt();  // at the link pose, the hand as it will be
                if (options.alignLoop) {
                    printExpectedDelay(follower, readsAtCycleStart, emPeriod, quiet);
                }
                printf("Press [Enter] to link with the other WAM.");
                waitForEnter();
                if (clean_exit::requested()) {  // a stop, not Enter: no link
                    going = false;
                    break;
                }
                follower.tryLink();
                wam.trackReferenceSignal(follower.theirJPOutput);
                systems::connect(follower.wamJPOutput, wam.input);
                readsAtCycleStart = true;
                // connect(follower.wamJPOutput, wamJPOutputRamp.input); // one of the problem with the joint limiter is that it adds delay in applying external torque to the robot.
                // connect(wamJPOutputRamp.output, wam.input);
                // systems::forceConnect(wam.jtSum.output, externalTorque.wamTorqueSumIn);

                btsleep(0.1); // wait an execution cycle or two
                if (follower.isLinked()) {
                    printf("Linked with remote WAM.\n");
                    if (!safetyWatch) {
                        safetyWatch.reset(new SafetyWatch(pm.getSafetyModule(), [&follower, &armInactive, &quiet]() {
                            armInactive = true;
                            follower.halt();
                            quiet.say("\nFollower not active (a fault, E-stop or idle): the teleop has stopped. Restart both programs.\n",
                                      "\nThe follower is not active (a fault, E-stop or idle): teleop stopped. It\n"
                                      "sends nothing more, so the leader holds. Restart both programs to link again.\n");
                        }));
                    }
                } else {
                    printf("WARNING: Linking was unsuccessful.\n");
                }
            }

            break;

        case 't':
            if (follower.getContactGain() > 1.0 || follower.getContactGainWrist() > 1.0) {
                std::cout << "\tGains in contact are on (k): set both factors to 1 before changing the gains." << std::endl;
                break;
            }
            size_t jointIndex;
            {
                size_t jointNumber;
                std::cout << "\tJoint: ";
                std::cin >> jointNumber;
                jointIndex = jointNumber - 1;

                if (jointIndex >= DOF) {
                    std::cout << "\tBad joint number: " << jointNumber;
                    break;
                }
            }

            char gainId;
            std::cout << "\tGain identifier (p, i, or d): ";
            std::cin >> line;
            gainId = line[0];

            std::cout << "\tCurrent value: ";
            switch (gainId) {
            case 'p':
                gainTmp = wam.jpController.getKp();
                break;
            case 'i':
                gainTmp = wam.jpController.getKi();
                break;
            case 'd':
                gainTmp = wam.jpController.getKd();
                break;

            default:
                std::cout << "\tBad gain identifier.";
            }
            std::cout << gainTmp[jointIndex] << std::endl;

            std::cout << "\tNew value: ";
            std::cin >> gainTmp[jointIndex];
            switch (gainId) {
            case 'p':
                wam.jpController.setKp(gainTmp);
                break;
            case 'i':
                wam.jpController.setKi(gainTmp);
                break;
            case 'd':
                wam.jpController.setKd(gainTmp);
                break;

            default:
                std::cout << "\tBad gain identifier.";
            }

            break;
        case 'c':
        case 'p': {
            teleop_law::Mode target = line[0] == 'c'
                    ? (follower.getMode() == teleop_law::FULL ? teleop_law::NO_4C : teleop_law::FULL)
                    : (follower.getMode() == teleop_law::PP ? teleop_law::FULL : teleop_law::PP);
            if (modeSwitch) {
                ownMode = true;
                modeSwitch->publish(target);
                for (int i = 0; i < 50 && follower.getMode() != target; ++i) {
                    btsleep(0.01);  // its message first, then the prompt
                }
            } else {  // no ROS: the leader takes it from this arm's packets
                follower.setMode(target);
                printf("Mode %s; the change fades in over %.0f s.\n", teleop_law::modeText(target, options.law).c_str(),
                       teleop_law::MODE_FADE_TIME);
            }
            } break;

        case 'z':
            if (!ftTorques) {
                printf("No force/torque sensor (--ft).\n");
            } else {  // linked or not: its torques fade out and back in around it
                zeroFt();
            }
            break;

        case 'a': {
            if (!ftSource) {
                printf("No force/torque sensor (--ft).\n");
                break;
            }
            const bool on = ftSource->accelState() != BarrettFtSource::ACCEL_ON;
            ftSource->setAccel(on);
            printf("\tThe sensor's accelerometer: %s (%lu readings so far, %lu requests unanswered).\n",
                   on ? "read every cycle and recorded; the teleop does not use it" : "no longer read",
                   ftSource->getAccelReadings(), ftSource->getAccelTimeouts());
            } break;

        case 'A': {
            if (!ftTorques || !ftTorques->hasAccelCal() || !(options.ftArm || options.ftWrist)) {
                std::cout << "\tThe gripper's inertia from the accelerometer needs --ft-accel-cal FILE and --ft wrist, arm or all." << std::endl;
                break;
            }
            printf("\tInertia from the accelerometer: scale now %.2f (0: off, --ft-inertia's path then); held out for %.0f ms after\n"
                   "\treading its rail (0: not held; it has been held %.0f times); the gripper's turning in the torques sent:\n"
                   "\tshare %.2f, of that on the wrist's own torques %.2f. New scale (0, or %.1f to %.1f; 1: the calibration's\n"
                   "\tmass) and, if wanted, after it on the same line the hold in ms (0: off, or 1 to %.0f; 10 is the one to try),\n"
                   "\tthe turning's share (0 to 1) and its part on the wrist's torques (0 to 1; 0: the arm's alone): ",
                   ftTorques->getAccelInertia(), 1e3 * ftTorques->getAccelHold(), ftTorques->report().accelHolds, ftTorques->getTurning(),
                   ftTorques->getTurningWrist(), FT_INERTIA_LEAST, FT_INERTIA_MOST, 1e3 * FtTorques<DOF>::accelHoldMost());
            double scale = -1.0;
            std::cin >> scale;
            if (!std::cin || scale < 0.0 || scale > FT_INERTIA_MOST || (scale > 0.0 && scale < FT_INERTIA_LEAST)) {
                std::cin.clear();
                std::cout << "\tKept it." << std::endl;
                std::getline(std::cin, line);  // the rest of the line
            } else {
                if (scale > 0.0) {
                    ftSource->setAccel(true);  // it needs the readings
                }
                ftTorques->setAccelInertia(scale);
                std::getline(std::cin, line);  // the rest of the line: the hold, if given
                char* end = NULL;
                const double ms = std::strtod(line.c_str(), &end);
                if (end != line.c_str()) {
                    if (ms == 0.0 || (ms >= 1.0 && ms <= 1e3 * FtTorques<DOF>::accelHoldMost())) {
                        ftTorques->setAccelHold(1e-3 * ms);
                        if (ms == 0.0 && ftTorques->getHitInertia() > 0.0) {
                            ftTorques->setHitInertia(0.0);  // it stands in for the held accelerometer
                            std::cout << "\tThe gripper's own stop at a hit: off (it needs the hold)." << std::endl;
                        }
                        printf("\tThe accelerometer at its rail: %s.\n", ms > 0.0 ? "held out of the inertia term; marks sized from the gauges and the joint rates"
                                                                                 : "used as it reads");
                    } else {
                        std::cout << "\tThe hold: kept." << std::endl;
                    }
                    char* end2 = NULL;
                    const double turn = std::strtod(end, &end2);
                    if (end2 != end) {
                        if (turn >= 0.0 && turn <= 1.0 && (turn == 0.0 || (ftTorques->hasLever() && scale > 0.0))) {
                            ftTorques->setTurning(turn);
                            printf("\tThe gripper's turning in the torques sent: share %.2f.\n", ftTorques->getTurning());
                        } else {
                            std::cout << "\tThe turning's share: kept (0 to 1; it needs the lever in the calibration and the scale above 0)." << std::endl;
                        }
                        char* end3 = NULL;
                        const double wristPart = std::strtod(end2, &end3);
                        if (end3 != end2) {
                            if (wristPart >= 0.0 && wristPart <= 1.0) {
                                ftTorques->setTurningWrist(wristPart);
                                printf("\t... of that on the wrist's own torques (J5 to J7's): %.2f.\n", ftTorques->getTurningWrist());
                            } else {
                                std::cout << "\tIts part on the wrist's torques: kept (0 to 1)." << std::endl;
                            }
                        }
                    }
                }
            }
            } break;

        case 'H': {
            // The wrist's share of a hit let through, and the gripper's own stop (lib/ft_core.h).
            if (!ftTorques || !ftTorques->hasLever() || !ftTorques->getContactLever() || !(options.ftArm || options.ftWrist)) {
                std::cout << "\tThese need --ft wrist, arm or all, a calibration file (--ft-accel-cal) with the lever in it, and the lever on (L)." << std::endl;
                break;
            }
            printf("\tThe hit's twist to the leader's wrist: share %.2f now (0: off)%s. The gripper's own stop at a hit: share %.2f now\n"
                   "\t(0: off; %.0f put in so far)%s.\n"
                   "\tNew share for the wrist (0 to 1) and, if wanted, after it on the same line the share of the gripper's stop (0 to 1): ",
                   ftTorques->getHitWrist(), options.ftWrist ? "" : " (it needs --ft wrist or all)", ftTorques->getHitInertia(),
                   ftTorques->report().stops, ftTorques->getAccelHold() > 0.0 ? "" : "; it needs the accelerometer's hold: A, second number");
            double share = -1.0;
            std::cin >> share;
            if (!std::cin || share < 0.0 || share > 1.0) {
                std::cin.clear();
                std::cout << "\tKept them." << std::endl;
                std::getline(std::cin, line);  // the rest of the line
            } else {
                std::getline(std::cin, line);  // the rest of the line: the gripper's stop, if given
                if (options.ftWrist) {
                    ftTorques->setHitWrist(share);
                } else if (share > 0.0) {
                    std::cout << "\tThe wrist: kept at 0 (the wrist's slots are not sent without --ft wrist or all)." << std::endl;
                }
                char* end = NULL;
                const double stop = std::strtod(line.c_str(), &end);
                if (end != line.c_str()) {
                    if (stop >= 0.0 && stop <= 1.0 && (stop == 0.0 || ftTorques->getAccelHold() > 0.0)) {
                        ftTorques->setHitInertia(stop);
                    } else {
                        std::cout << "\tThe gripper's stop: kept (0 to 1, and only with the accelerometer's hold on: A, second number)." << std::endl;
                    }
                }
                if (ftTorques->getHitWrist() > 0.0 || ftTorques->getHitInertia() > 0.0) {
                    ftSource->setAccel(true);  // the marks need the readings
                }
                printf("\tThe hit's twist to the leader's wrist: share %.2f. The gripper's own stop: share %.2f.\n", ftTorques->getHitWrist(),
                       ftTorques->getHitInertia());
            }
            } break;

        case 'k': {
            if (!ftTorques || !ftTorques->hasAccelCal()) {
                std::cout << "\tGains in contact need the contact level: --ft and --ft-accel-cal FILE." << std::endl;
                break;
            }
            printf("\tPosition gains in contact: kp and kd of J1-J4 times up to %.2f now (1: off); kp of J5 and J6 times up to %.2f\n"
                   "\t(1: off; also for 0.3 s from a contact mark). Contact level now %.2f. kd of J1-J4: ",
                   follower.getContactGain(), follower.getContactGainWrist(), ftTorques->report().contact);
            if (follower.getContactGainKd() > 0.0) {
                printf("its own factor, %.2f.\n", follower.getContactGainKd());
            } else {
                printf("with kp.\n");
            }
            printf("\tNew factor (1 to 2) and, if wanted, after it on the same line the wrist's (1 to 2; first 1.3)\n"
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
                    if (wristFactor >= 1.0 && wristFactor <= 2.0) {
                        follower.setContactGainWrist(wristFactor);
                    } else {
                        std::cout << "\tThe wrist's factor: kept (1 to 2)." << std::endl;
                    }
                    char* end2 = NULL;
                    const double kdFactor = std::strtod(end, &end2);
                    if (end2 != end) {  // kd's own factor, if given
                        if (kdFactor == 0.0 || (kdFactor >= 1.0 && kdFactor <= 2.0)) {
                            follower.setContactGainKd(kdFactor);
                        } else {
                            std::cout << "\tkd's factor: kept (1 to 2, or 0 for kd with kp)." << std::endl;
                        }
                    }
                }
                if (factor > 1.0 || follower.getContactGainWrist() > 1.0) {
                    ftSource->setAccel(true);  // the level and the marks need the readings
                }
                follower.setContactGain(factor);
                if (follower.getContactGainKd() > 0.0) {
                    printf("\tIn contact: J1-J4's kp times up to %.2f and their kd times up to %.2f, J5's and J6's kp times up to %.2f.\n",
                           follower.getContactGain(), follower.getContactGainKd(), follower.getContactGainWrist());
                } else {
                    printf("\tIn contact: J1-J4's kp and kd times up to %.2f, J5's and J6's kp times up to %.2f.\n", follower.getContactGain(),
                           follower.getContactGainWrist());
                }
            }
            } break;

        case 'L': {
            if (!ftTorques || !ftTorques->hasLever()) {
                std::cout << "\tThe gripper's turning needs --ft and a calibration file (--ft-accel-cal) with the lever in it." << std::endl;
                break;
            }
            const bool on = !ftTorques->getContactLever();
            if (!on && follower.getContactOnset()) {
                follower.setContactOnset(false);  // no onsets without it
                std::cout << "\tContact onsets to the leader: no longer sent." << std::endl;
            }
            if (!on && ftTorques->getContactOnsetFast() > 0.0) {
                ftTorques->setContactOnsetFast(0.0);  // nor the fast trigger
                std::cout << "\tFast trigger for hard contacts: off." << std::endl;
            }
            if (!on && (ftTorques->getHitThrough() > 0.0 || ftTorques->getHitWrist() > 0.0 || ftTorques->getHitInertia() > 0.0)) {
                ftTorques->setHitThrough(0.0);  // nor a hit let through: nothing marks one
                ftTorques->setHitWrist(0.0);
                ftTorques->setHitInertia(0.0);
                std::cout << "\tA hit let through, its twist and the gripper's stop: off." << std::endl;
            }
            ftTorques->setContactLever(on);
            printf("\tThe gripper's turning in the contact level: %s.\n",
                   on ? "taken out" : "left in (a briskly swung wrist then counts as a contact)");
            } break;

        case 'g': {
            // Marks again for a contact that grows (lib/ft_core.h, ContactSignals::setGrowth).
            if (!ftTorques || !ftTorques->hasLever() || !ftTorques->getContactLever()) {
                std::cout << "\tThese need --ft, a calibration file (--ft-accel-cal) with the lever in it, and the lever on (L)." << std::endl;
                break;
            }
            printf("\tA contact that grows, marked again: when it goes on to twice as much (the escalation) %s; at a step on top\n"
                   "\tof it (the steps) %s; %.0f of the %.0f onsets so far were of these.\n"
                   "\tNew: the escalation and the steps, each 0 or 1 (for example  1 0): ",
                   ftTorques->getContactEscalation() ? "ON" : "off", ftTorques->getContactSteps() ? "ON" : "off",
                   ftTorques->report().onsetsAgain, ftTorques->report().onsets);
            double e = -1.0, s = -1.0;
            std::cin >> e >> s;
            if (!std::cin || (e != 0.0 && e != 1.0) || (s != 0.0 && s != 1.0)) {
                std::cin.clear();
                std::cout << "\tKept them." << std::endl;
            } else if (e > 0.0 && !(ftTorques->getContactOnsetFast() > 0.0)) {
                std::cout << "\tKept them: the escalation needs the fast trigger (key O)." << std::endl;
            } else {
                if (e > 0.0 || s > 0.0) {
                    ftSource->setAccel(true);  // the marks need the readings
                }
                ftTorques->setContactGrowth(e > 0.0, s > 0.0);
                printf("\tA contact that grows: the escalation %s, the steps %s.\n", ftTorques->getContactEscalation() ? "ON" : "off",
                       ftTorques->getContactSteps() ? "ON" : "off");
            }
            std::getline(std::cin, line);  // the rest of the line
            } break;

        case 'j': {
            // The leader's J8 on top of the stick (lib/joint_jog.h, Trim).
            if (!follower.getJ7Stick()) {
                std::cout << "\tThe leader's J8 goes on top of the stick: it needs --j7-stick." << std::endl;
                break;
            }
            printf("\tThe leader's J8 on J7, on top of the stick: share %.2f now (0: the stick alone, J8 holds), low-pass %.0f Hz.\n"
                   "\tNew share (0 to 1) and, if wanted, after it on the same line the low-pass (%.0f to %.0f Hz): ",
                   follower.getJ7Wrist(), follower.getJ7WristHz(), Follower<DOF>::j7WristHzLeast(), Follower<DOF>::j7WristHzMost());
            double sh = -1.0;
            std::cin >> sh;
            if (!std::cin || sh < 0.0 || sh > 1.0) {
                std::cin.clear();
                std::cout << "\tKept it." << std::endl;
                std::getline(std::cin, line);  // the rest of the line
            } else {
                double hz = 0.0;
                std::getline(std::cin, line);  // the rest of the line: the low-pass, if given
                char* end = NULL;
                const double h = std::strtod(line.c_str(), &end);
                if (end != line.c_str()) {
                    if (h >= Follower<DOF>::j7WristHzLeast() && h <= Follower<DOF>::j7WristHzMost()) {
                        hz = h;
                    } else {
                        printf("\tThe low-pass: kept (%.0f to %.0f Hz).\n", Follower<DOF>::j7WristHzLeast(), Follower<DOF>::j7WristHzMost());
                    }
                }
                follower.setJ7Wrist(sh, hz);
                printf("\tThe leader's J8 on J7: share %.2f%s, low-pass %.0f Hz; it comes in or goes out over a second.\n",
                       follower.getJ7Wrist(), sh > 0.0 ? "" : " (the stick alone)", follower.getJ7WristHz());
            }
            } break;

        case 'v': {
            // The contact's vibration for the leader's wrist (lib/ft_core.h, Vibration).
            if (!ftTorques || !(options.ftArm || options.ftWrist)) {
                std::cout << "\tThe vibration is taken from the sensor: it needs --ft arm, wrist or all." << std::endl;
                break;
            }
            printf("\tThe contact's vibration for the leader's wrist: %s; above %.0f Hz, gate %.2f N. Now the force's part up\n"
                   "\tthere is %.2f N and the gate is %s. The leader must be this build (an older one drops the packets).\n"
                   "\tNew: 1 (send) or 0 (stop) and, if wanted, after it on the same line the frequency (%.0f to %.0f Hz) and\n"
                   "\tthe gate (0 to %.0f N): ",
                   ftTorques->getVibration() ? "SENT" : "not sent", ftTorques->getVibrationHz(), ftTorques->getVibrationGate(),
                   ftTorques->report().vibSize, ftTorques->report().vibOpen > 0.0 ? "open" : "shut",
                   ft_core::Vibration::hzLeast(), ft_core::Vibration::hzMost(), ft_core::Vibration::gateMost());
            double on = -1.0;
            std::cin >> on;
            if (!std::cin || (on != 0.0 && on != 1.0)) {
                std::cin.clear();
                std::cout << "\tKept it." << std::endl;
                std::getline(std::cin, line);  // the rest of the line
            } else {
                double hz = ftTorques->getVibrationHz(), gate = ftTorques->getVibrationGate();
                std::getline(std::cin, line);  // the rest of the line: the frequency and the gate, if given
                char* end = NULL;
                const double h = std::strtod(line.c_str(), &end);
                if (end != line.c_str()) {
                    if (h >= ft_core::Vibration::hzLeast() && h <= ft_core::Vibration::hzMost()) {
                        hz = h;
                    } else {
                        printf("\tThe frequency: kept (%.0f to %.0f Hz).\n", ft_core::Vibration::hzLeast(), ft_core::Vibration::hzMost());
                    }
                    char* end2 = NULL;
                    const double g = std::strtod(end, &end2);
                    if (end2 != end) {
                        if (g >= 0.0 && g <= ft_core::Vibration::gateMost()) {
                            gate = g;
                        } else {
                            printf("\tThe gate: kept (0 to %.0f N).\n", ft_core::Vibration::gateMost());
                        }
                    }
                }
                ftTorques->setVibrationShape(hz, gate);
                ftTorques->setVibration(on > 0.0);
                printf("\tThe contact's vibration: %s, above %.0f Hz, gate %.2f N.\n", ftTorques->getVibration() ? "SENT" : "not sent",
                       ftTorques->getVibrationHz(), ftTorques->getVibrationGate());
            }
            } break;

        case 'O': {
            // The fast trigger beside the contact onsets (lib/ft_core.h, FastOnset).
            if (!ftTorques || !ftTorques->hasLever() || !ftTorques->getContactLever()) {
                std::cout << "\tThe fast trigger needs --ft, a calibration file (--ft-accel-cal) with the lever in it, and the lever on (L)." << std::endl;
                break;
            }
            printf("\tFast trigger for hard contacts: threshold %.1f N now (0: off); %.0f of the %.0f onsets so far were its own.\n"
                   "\tNew threshold (0: off, or %.0f to %.0f N; %.0f is the tuned one): ",
                   ftTorques->getContactOnsetFast(), ftTorques->report().onsetsFast, ftTorques->report().onsets,
                   ft_core::FastOnset::onLeast(), ft_core::FastOnset::onMost(), ft_core::FastOnset::onDefault());
            double n = -1.0;
            std::cin >> n;
            if (!std::cin || n < 0.0 || n > ft_core::FastOnset::onMost() || (n > 0.0 && n < ft_core::FastOnset::onLeast())) {
                std::cin.clear();
                std::cout << "\tKept it." << std::endl;
            } else {
                if (n > 0.0) {
                    ftSource->setAccel(true);  // it needs the readings
                }
                ftTorques->setContactOnsetFast(n);
                if (n > 0.0) {
                    printf("\tFast trigger: ON at %.1f N%s.\n", ftTorques->getContactOnsetFast(),
                           follower.getContactOnset() ? "" : " (the onsets are not sent to the leader: key o)");
                } else {
                    std::cout << "\tFast trigger: off; the onsets are marked as before." << std::endl;
                }
            }
            std::getline(std::cin, line);  // the rest of the line
            } break;

        case 'h': {
            // A hit let through (lib/ft_core.h, HitGate).
            if (!ftTorques || !options.ftArm || !ftTorques->hasLever() || !ftTorques->getContactLever()) {
                std::cout << "\tLetting a hit through needs --ft arm or all, a calibration file (--ft-accel-cal) with the lever in it,"
                             " and the lever on (L)." << std::endl;
                break;
            }
            printf("\tA hit let through: share %.2f now (0: off), for %.0f ms after a contact is marked, at most %.0f Nm more on J2;\n"
                   "\tthe gate has opened %.0f times, and is %s.\n"
                   "\tNew share (0 to 1; first 0.3) and, if wanted, after it on the same line the window (%.0f to %.0f ms)\n"
                   "\tand the most on J2 (%.0f to %.0f Nm): ",
                   ftTorques->getHitThrough(), 1e3 * ftTorques->getHitWindow(), ftTorques->getHitMost(), ftTorques->report().hits,
                   ftTorques->report().hit > 0.0 ? "open now" : "shut",
                   1e3 * ft_core::HitGate::windowLeast(), 1e3 * ft_core::HitGate::windowMost(), FtTorques<DOF>::hitMostLeast(),
                   FtTorques<DOF>::hitMostMost());
            double share = -1.0;
            std::cin >> share;
            if (!std::cin || share < 0.0 || share > 1.0) {
                std::cin.clear();
                std::cout << "\tKept it." << std::endl;
                std::getline(std::cin, line);  // the rest of the line
            } else {
                std::getline(std::cin, line);  // the rest of the line: the window and the most, if given
                char* end = NULL;
                const double window = std::strtod(line.c_str(), &end);
                if (end != line.c_str()) {
                    if (window >= 1e3 * ft_core::HitGate::windowLeast() && window <= 1e3 * ft_core::HitGate::windowMost()) {
                        ftTorques->setHitWindow(1e-3 * window);
                    } else {
                        std::cout << "\tThe window: kept." << std::endl;
                    }
                    char* end2 = NULL;
                    const double most = std::strtod(end, &end2);
                    if (end2 != end) {
                        if (most >= FtTorques<DOF>::hitMostLeast() && most <= FtTorques<DOF>::hitMostMost()) {
                            ftTorques->setHitMost(most);
                        } else {
                            std::cout << "\tThe most: kept." << std::endl;
                        }
                    }
                }
                if (share > 0.0) {
                    ftSource->setAccel(true);  // the marks need the readings
                }
                ftTorques->setHitThrough(share);
                printf("\tA hit let through: share %.2f, %.0f ms, at most %.0f Nm more on J2%s.\n", ftTorques->getHitThrough(),
                       1e3 * ftTorques->getHitWindow(), ftTorques->getHitMost(),
                       share > 0.0 && ftTorques->getContactOnsetFast() <= 0.0
                               ? " (the fast trigger is off, so hard hits are marked a few ms later: key O)" : "");
            }
            } break;

        case 'o': {
            if (!ftTorques || !ftTorques->hasLever() || !ftTorques->getContactLever()) {
                std::cout << "\tContact onsets need --ft, a calibration file (--ft-accel-cal) with the lever in it, and the lever on (L)." << std::endl;
                break;
            }
            const bool on = !follower.getContactOnset();
            if (on) {
                ftSource->setAccel(true);  // the onsets need the readings
            }
            follower.setContactOnset(on);
            printf("\tContact onsets to the leader: %s (%.0f marked so far; the leader plays them with its --contact-pulse, key o).\n",
                   on ? "SENT" : "no longer sent", ftTorques->report().onsets);
            } break;

        case 'f': {
            if (!ftTorques || !options.ftTool.calibrated || !options.ftArm) {
                std::cout << "\tThe local force term feeds back the sensor's J1-J4 torques: that needs --ft arm or all." << std::endl;
                break;
            }
            printf("\tLocal force term: share now %.2f; new share (0 to %.1f; with the leader's force gain that much above this"
                   " arm's): ", follower.getForceLocal(), FORCE_LOCAL_MOST);
            double share = -1.0;
            std::cin >> share;
            if (!std::cin || share < 0.0 || share > FORCE_LOCAL_MOST) {
                std::cin.clear();
                std::cout << "\tKept it." << std::endl;
            } else {
                if (share > 0.0) {
                    ftTorques->setSlowCopy(true);  // stays on: its filters keep running
                }
                follower.setForceLocal(share);
            }
            std::getline(std::cin, line);  // the rest of the line
            } break;

        case 'i': {
            if (!ftTorques || !options.ftTool.calibrated || !(options.ftArm || options.ftWrist)) {
                std::cout << "\tThe gripper's inertia is taken out of the sensor's torques: that needs --ft wrist, arm or all." << std::endl;
                break;
            }
            printf("\tGripper inertia scale now %.2f (0: left in); new scale (0, or %.1f to %.1f; 1: the calibrated gripper): ",
                   ftTorques->getToolInertia(), FT_INERTIA_LEAST, FT_INERTIA_MOST);
            double scale = -1.0;
            std::cin >> scale;
            if (!std::cin || scale < 0.0 || scale > FT_INERTIA_MOST || (scale > 0.0 && scale < FT_INERTIA_LEAST)) {
                std::cin.clear();
                std::cout << "\tKept it." << std::endl;
            } else {
                ftTorques->setToolInertia(scale);
            }
            std::getline(std::cin, line);  // the rest of the line
            } break;

        case 'w': {
            if (DOF != 7) {
                std::cout << "\tThe wrist friction model needs the seven-joint arm." << std::endl;
                break;
            }
            printf("\tWrist friction model share now %.2f; new share (0: off, to %.1f): ", follower.getWristFrictionModel(),
                   WRIST_MODEL_MOST);
            double share = -1.0;
            std::cin >> share;
            if (!std::cin || share < 0.0 || share > WRIST_MODEL_MOST) {
                std::cin.clear();
                std::cout << "\tKept it." << std::endl;
            } else if (share > 0.0 && (options.wristFriction[0] > 0.0 || options.wristFriction[1] > 0.0 ||
                                       options.wristFriction[2] > 0.0)) {
                std::cout << "\tKept it: --wrist-friction is on, and the two do the same thing." << std::endl;
            } else {
                follower.setWristFrictionModel(share);
            }
            std::getline(std::cin, line);  // the rest of the line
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
                            if (keep < 1.0) {
                                if (ftSource && ftTorques && ftTorques->hasAccelCal()) {
                                    ftSource->setAccel(true);  // the level needs the readings
                                } else {
                                    std::cout << "\tIt follows the contact level, which needs --ft and --ft-accel-cal FILE: no effect without." << std::endl;
                                }
                            }
                        } else {
                            std::cout << "\tThe part kept in contact: kept (0 to 1)." << std::endl;
                        }
                    }
                }
            }
            } break;

        case 'x':
            going = false;
            break;

        default:
            printf("\n");
            printf("    'l' to toggle linking with other WAM\n");
            printf("    'c' 4C off/on, 'p' P-P on/off: on both arms, fading over 1 s\n");
            printf("    't' to tune control gains\n");
            printf("    'z' to zero the force/torque sensor (nothing touching the gripper)\n");
            printf("    'm' to set the cable model's feedforward shares (friction, inertia)\n");
            printf("    'w' to set the wrist friction model's share\n");
            printf("    'i' to take the gripper's own inertia out of the sensor's torques (scale; 0: leave it in)\n");
            printf("    'a' to read and record the sensor's accelerometer, or stop\n");
            printf("    'A' to take the gripper's inertia out with the accelerometer instead (scale; 0: off)\n");
            printf("    'f' to set the local force term (this arm pushing back against the sensed torque; share)\n");
            printf("    'k' to raise kp and kd in contact (factor; 1: off)\n");
            printf("    'L' to take the gripper's turning out of the contact level, or leave it in\n");
            printf("    'o' to send contact onsets to the leader for its transient, or stop\n");
            printf("    'O' to set the fast trigger for hard contacts beside them (threshold in N; 0: off)\n");
            printf("    'g' to mark a contact again when it grows (the escalation and the steps, each 0 or 1)\n");
            printf("    'v' to send the leader the contact's vibration for its wrist, or stop (1 or 0; its frequency and gate)\n");
            printf("    'j' to let the leader's J8 turn J7 on top of the stick (share 0 to 1; 0: the stick alone)\n");
            printf("    'h' to let a hit through: wide limits and no notch for a few ms after a contact (share; 0: off)\n");
            printf("    'H' to give the leader's wrist the hit's twist, and to put in the gripper's own stop (shares; 0: off)\n");
            printf("    'x' to exit\n");

            break;
        }
    }

    // The teleop ends here: nothing more is sent (the leader holds) and the arm
    // holds where it is.
    if (safetyWatch) {
        safetyWatch->stop();
    }
    follower.setContactGain(1.0);  // the position controller's gains are its own again
    follower.setContactGainWrist(1.0);
    follower.setContactOutput(NULL);  // the cable model goes away before the follower does
    follower.halt();
    wam.moveTo(wam.getJointPositions());

    // The session's link and recording, for the pane's log.
    watch.stop();
    follower.setFt(NULL, false, false);
    const typename teleop_link::Link<DOF>::Stats link = follower.getLinkStats();
    quiet.say(teleop_app::text("Link: %llu packets lost; it dropped %u time(s).\n", (unsigned long long) link.lost, follower.getLinkLostEvents()),
              teleop_app::text("Link: %llu packets sent (%llu refused), %llu received, %llu lost on the way, %llu arrived two in one "
                               "cycle, %llu rejected; the link dropped %u time(s).\n",
                               (unsigned long long) link.sent, (unsigned long long) link.sendErrors, (unsigned long long) link.received,
                               (unsigned long long) link.lost, (unsigned long long) link.skipped, (unsigned long long) link.rejected,
                               follower.getLinkLostEvents()));
    if (ftTorques) {
        // on the terminal only what went wrong
        const unsigned long unanswered = ftSource->getTimeouts(), busErrors = ftSource->getBusErrors() + ftSource->getSendErrors();
        quiet.say(unanswered + busErrors > 0 ? teleop_app::text("Sensor: %lu requests unanswered, %lu bus errors.\n", unanswered, busErrors) : "",
                  teleop_app::text("Force/torque sensor: %lu readings, %lu requests unanswered, %lu bus errors; reading it took the loop "
                                   "at most %.0f us in a cycle.\n", ftTorques->readingCount(), unanswered, busErrors,
                                   1e6 * ftTorques->worstPollSeconds()));
        if (ftSource->getAccelReadings() + ftSource->getAccelTimeouts() > 0) {
            const BarrettFtSource::AccelState state = ftSource->accelState();
            const char* const ended = state == BarrettFtSource::ACCEL_SILENT ? "; it stopped answering and was no longer asked"
                                      : state == BarrettFtSource::ACCEL_COSTS_FT ? "; stopped because the force and torque readings thinned out"
                                      : "";
            quiet.say(ended[0] != '\0' ? teleop_app::text("Sensor's accelerometer:%s.\n", ended + 1) : "",
                      teleop_app::text("       its accelerometer: %lu readings, %lu requests unanswered%s.\n", ftSource->getAccelReadings(),
                                       ftSource->getAccelTimeouts(), ended));
        }
    }
    if (recorder) {
        follower.setRecorder(NULL);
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

#ifdef FOLLOWER_HAND
    handThread.reset();  // stops the hand, closes it to a fist, idles it
#endif

    clean_exit::waitUntilNotActive(pm.getSafetyModule());

    return ftCalResult;
}