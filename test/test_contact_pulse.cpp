/* The contact signals of the follower and the leader's contact transient,
 * without arms or libbarrett: lib/ft_core.h (GripperTurning, ContactOnset,
 * ContactSignals, the lever in the calibration file) and lib/contact_pulse.h
 * (the packet's spare word, the pulse).
 *
 *   1. The gripper's turning: a wrist swung in free air reads as a contact
 *      without the lever and as nothing with it; a press still comes in.
 *   2. The onset: a tap is marked once, within 20 ms, with its direction and
 *      approach speed; a swing, a twitch of the turning term alone, a slow
 *      press, a second tap too soon, an unusable sensor: not marked.
 *   3. The spare word: the level alone is what it was; count, speed and
 *      direction survive the trip.
 *   4. The pulse: off unless asked for; its size, direction, length, bounds;
 *      nothing while unlinked, stale, or with the force channels off.
 *   5. The pulse's shape: as it starts out, sample for sample what the first
 *      build played; frequency, decay and lead held to their bounds; whatever
 *      the shape, peak and absolute impulse within theirs; a change applies to
 *      the next pulse; every rule of 4 holds with another shape.
 *   6. The fast trigger: off, the onsets are exactly what they were; on, a
 *      hard tap is marked sooner and once; a soft one is left to the onset;
 *      a knock during a brisk swing, a buzz that builds up, a release: not
 *      marked.
 *
 *   7. A hit let through: the processor's fast chain (wide limits, the same
 *      low-pass) beside the limited one; the gate, open from the mark's own
 *      cycle for its window and then fading; what it adds held back as a
 *      whole.
 *   8. The contact's vibration (ft_core::Vibration): a load that is carried
 *      or swung gives nothing; what is above its frequency passes and what
 *      is at the arms' modes mostly does not; the gate is shut on noise,
 *      opens within the first sample of a tap and lets go afterwards; an
 *      unusable sensor gives nothing and the filter starts again.
 *
 * `contact_pulse_tests vib IN OUT HZ GATE` replays a recording through
 * ft_core::Vibration: in rows of 6 doubles (the wrench, tool axes), out rows
 * of 8 (the 6 through it, its size, the gate).
 *
 * With a file name as its argument it replays a recording instead (rows of
 * doubles, one row per cycle)
 * through the same structs and writes what they give, for comparison with
 * the Python copy of the law: contact_pulse_tests IN OUT LEVER(0|1). */

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "contact_pulse.h"
#include "feed_guard.h"
#include "ft_core.h"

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

ft_core::AccelCal calibration(bool lever) {
	ft_core::AccelCal cal;  // axes as the tool's, no offset
	cal.scale = 1.0;
	cal.mass = 1.389;       // the mass that fits without a lever
	cal.loaded = true;
	if (lever) {
		cal.leverMass = 1.18;
		cal.lever[0] = 0.0;
		cal.lever[1] = 0.027;
		cal.lever[2] = 0.099;
		cal.haveLever = true;
	}
	return cal;
}

/* A gripper of 1.18 kg whose centre of mass is the lever beyond the
 * accelerometer, on a wrist that swings about the tool's x axis while the
 * sensor itself is shaken along y: what the sensor (through its 40 Hz
 * low-pass) and the accelerometer read, cycle by cycle, plus a push. */
struct Rig {
	ft_core::AccelCal truth;
	ft_core::AccelInertia<4> accel;
	ft_core::ContactSignals signals;
	ft_core::AccelCal cal;
	double force[3];      // the sensor's force after its low-pass
	double push[3];       // N, from the surroundings
	double tipVelocity[3];
	double swing;         // rad/s, the wrist's swing (amplitude of omega_x at 2 Hz)
	double shake;         // m/s^2, the sensor's own acceleration along y at 3 Hz
	bool usable, leverOn;
	long cycle;
	int marks;
	double worstLevel, lastMarkAt;
	explicit Rig(bool lever) : truth(calibration(true)), cal(calibration(lever)), swing(0.0), shake(0.0), usable(true), leverOn(true),
	                           cycle(0), marks(0), worstLevel(0.0), lastMarkAt(-1.0) {
		for (int i = 0; i < 3; ++i) force[i] = push[i] = tipVelocity[i] = 0.0;
		signals.configure(2.0, 6.0, 0.2, 0.5, T);
	}
	void omegaAt(double t, double* w) const {  // the swing comes in over the first half second
		const double in = t < 0.5 ? 0.5 - 0.5 * std::cos(M_PI * t / 0.5) : 1.0;
		w[0] = in * swing * std::sin(2.0 * M_PI * 2.0 * t);
		w[1] = w[2] = 0.0;
	}
	bool step() {
		++cycle;
		const double t = cycle * T;
		double w[3], w0[3], alpha[3], ar[3], wr[3], wwr[3];
		omegaAt(t, w);
		omegaAt(t - T, w0);
		for (int i = 0; i < 3; ++i) alpha[i] = (w[i] - w0[i]) / T;
		ft_core::cross(alpha, truth.lever, ar);
		ft_core::cross(w, truth.lever, wr);
		ft_core::cross(w, wr, wwr);
		const double as[3] = {0.0, shake * std::sin(2.0 * M_PI * 3.0 * t), 0.0};
		const double k40 = 1.0 - std::exp(-2.0 * M_PI * 40.0 * T);
		for (int i = 0; i < 3; ++i) {
			const double raw = -truth.leverMass * (as[i] + ar[i] + wwr[i]) + push[i];
			force[i] += k40 * (raw - force[i]);
		}
		// the accelerometer: acceleration at the sensor (the tool at rest in
		// gravity's view: gravityDirection 0 here)
		const double g[3] = {0.0, 0.0, 0.0};
		const double eye[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
		const double jc[12] = {0};
		double unused[4];
		accel.step(as, cal, g, eye, jc, unused);
		const bool mark = signals.step(force, accel, cal, usable, leverOn, w, tipVelocity);
		if (mark) {
			++marks;
			lastMarkAt = t;
		}
		if (signals.level.c > worstLevel) worstLevel = signals.level.c;
		return mark;
	}
	void run(double seconds) {
		for (int n = 0; n < static_cast<int>(seconds / T + 0.5); ++n) step();
	}
};

void testTurning() {
	printf("the gripper's turning in the contact level\n");
	// the term by itself against its definition
	ft_core::GripperTurning turning;
	const double lever[3] = {0.0, 0.027, 0.099};
	double worst = 0.0, largest = 0.0, a1[3] = {0, 0, 0}, a2[3] = {0, 0, 0};
	const double k20 = 1.0 - std::exp(-2.0 * M_PI * 20.0 * T);
	for (int n = 1; n <= 1500; ++n) {
		const double t = n * T, hz = 2.0, amp = 8.0;
		const double w[3] = {amp * std::sin(2.0 * M_PI * hz * t), 0.3 * amp * std::cos(2.0 * M_PI * hz * t), 0.0};
		const double al[3] = {amp * 2.0 * M_PI * hz * std::cos(2.0 * M_PI * hz * (t - 0.5 * T)),
		                      -0.3 * amp * 2.0 * M_PI * hz * std::sin(2.0 * M_PI * hz * (t - 0.5 * T)), 0.0};
		double ar[3], wr[3], wwr[3];
		ft_core::cross(al, lever, ar);
		ft_core::cross(w, lever, wr);
		ft_core::cross(w, wr, wwr);
		turning.step(w, 1.18, lever);
		for (int i = 0; i < 3; ++i) {
			a1[i] += k20 * (1.18 * (ar[i] + wwr[i]) - a1[i]);
			a2[i] += k20 * (a1[i] - a2[i]);
			if (n > 500) {
				worst = std::max(worst, std::fabs(turning.force[i] - a2[i]));
				largest = std::max(largest, std::fabs(a2[i]));
			}
		}
	}
	check(largest > 8.0 && worst < 0.02 * largest, "the term is mass x (alpha x r + omega x (omega x r)) through its two low-passes (a swing at 8 rad/s: 10 N and more)");
	check(turning.turn > 0.95 * largest && turning.turn < 1.6 * largest, "turn: its largest size of the last 0.1 s");
	const double still[3] = {0.0, 0.0, 0.0};
	for (int n = 0; n < 500; ++n) turning.step(still, 1.18, lever);
	check(turning.turn < 1e-6 && std::fabs(turning.force[1]) < 1e-6, "at rest: nothing");

	// in the level
	Rig without(false), with(true);
	without.swing = with.swing = 8.0;
	without.shake = with.shake = 3.0;
	without.run(4.0);
	with.run(4.0);
	check(without.worstLevel > 0.8, "a wrist swung at 8 rad/s in free air, no lever in the calibration: the level takes it for a contact (as on 2026-11-23)");
	printf("       level at most: %.3f without the lever, %.4f with it; turning term up to %.1f N\n", without.worstLevel, with.worstLevel,
	       with.signals.turning.turn);
	check(with.worstLevel < 0.02, "the same with the lever: no contact");
	check(with.marks == 0 && without.marks == 0, "and no onset marked, with it or without");
	check(with.signals.turning.turn > 8.0, "(the turning term is 8 N and more there)");
	Rig off(true);
	off.leverOn = false;
	off.swing = 8.0;
	off.shake = 3.0;
	off.run(4.0);
	check(off.worstLevel == without.worstLevel, "switched off: exactly the level without the lever");

	// a press on top of a slow swing still comes in
	Rig press(true);
	press.swing = 1.0;
	press.run(2.0);
	check(press.worstLevel < 1e-3, "a slow swing: nothing");
	press.push[2] = -10.0;
	press.run(0.1);
	const double at100 = press.signals.level.c;
	press.run(0.9);
	check(at100 > 0.25 && at100 < 0.5 && press.signals.level.c > 0.98, "a 10 N press: in over 0.2 s as before (a little later: one more low-pass)");
	press.push[2] = 0.0;
	press.run(3.0);
	check(press.signals.level.c < 0.02, "released: out");
	// the margin: a contact during a brisk swing needs more force
	Rig busy(true);
	busy.swing = 8.0;
	busy.run(2.0);
	busy.push[0] = 3.5;
	busy.run(1.0);
	const double small = busy.signals.level.c;
	busy.push[0] = 12.0;
	busy.run(1.0);
	check(small < 0.05 && busy.signals.level.c > 0.5, "during a brisk swing 3.5 N is within the margin, 12 N is a contact");
}

void testOnset() {
	printf("the contact onset\n");
	Rig r(true);
	r.swing = 0.5;
	r.shake = 1.0;
	r.tipVelocity[2] = 0.15;  // the fingertip moving along +z, the surface pushes back along -z
	r.run(1.0);
	check(r.marks == 0, "free motion: no onset");
	const double start = r.cycle * T;
	double at = -1.0;
	for (int n = 0; n < 250; ++n) {
		const double s = n * T;
		r.push[2] = -8.0 * (s < 0.010 ? s / 0.010 : 1.0);  // 8 N in 10 ms
		if (r.step() && at < 0.0) at = r.cycle * T - start;
	}
	check(r.marks == 1 && at > 0.0 && at <= 0.020, "a tap (8 N in 10 ms): marked once, within 20 ms");
	printf("       marked %.0f ms after the force began to rise; approach speed %.3f m/s; jump %.2f %.2f %.2f N\n", 1e3 * at,
	       r.signals.onset.speed, r.signals.onset.jump[0], r.signals.onset.jump[1], r.signals.onset.jump[2]);
	check(std::fabs(r.signals.onset.speed - 0.15) < 0.01, "its approach speed: the fingertip's, against the force");
	// the same tap met while moving across the force, and while moving along it
	for (int way = 0; way < 2; ++way) {
		Rig g(true);
		g.tipVelocity[way == 0 ? 0 : 2] = way == 0 ? 0.2 : -0.2;
		g.run(1.0);
		g.push[2] = -8.0;
		g.run(0.1);
		check(g.marks == 1 && std::fabs(g.signals.onset.speed - (way == 0 ? 0.1 : 0.0)) < 0.005,
		      way == 0 ? "a glancing one (moving across the force at 0.2 m/s): half the speed" : "the fingertip moving along the force: no approach speed");
	}
	check(r.signals.onset.jump[2] < -2.5 && std::fabs(r.signals.onset.jump[0]) < 0.5 && std::fabs(r.signals.onset.jump[1]) < 1.0,
	      "its direction: the force's");
	// held, then a step while pressing: marked (the level before it was steady), but the tip is still: speed 0
	r.tipVelocity[2] = 0.0;
	r.run(0.5);
	r.push[2] = -14.0;
	r.run(0.3);
	check(r.marks == 2 && r.signals.onset.speed == 0.0, "a 6 N step while pressing at rest: marked, with no approach speed (no pulse comes of it)");
	r.tipVelocity[2] = -0.2;  // pulling away
	r.push[2] = 0.0;
	r.run(1.0);
	check(r.marks == 2, "letting go (14 N to nothing, the fingertip pulling away): not an onset");
	r.tipVelocity[2] = 0.15;
	r.run(0.2);
	r.push[2] = -8.0;
	r.run(0.3);
	check(r.marks == 3 && std::fabs(r.signals.onset.speed - 0.15) < 0.01, "the next tap is marked again");

	// two taps 0.1 s apart: the second is within the refractory time
	Rig twice(true);
	twice.run(1.0);
	twice.push[0] = 6.0;
	twice.run(0.04);
	twice.push[0] = 0.0;
	twice.run(0.06);
	twice.push[0] = 6.0;
	twice.run(0.04);
	check(twice.marks == 1, "a second tap 0.1 s after the first: not marked");

	// a press that creeps up
	Rig slow(true);
	slow.run(1.0);
	for (int n = 0; n < 1000; ++n) {
		slow.push[1] = 10.0 * n / 1000.0;  // 5 N/s
		slow.step();
	}
	check(slow.marks == 0, "a press that creeps up at 5 N/s: no onset (there is no moment to mark)");

	// the turning term twitching with nothing in the force
	Rig twitch(true);
	twitch.run(1.0);
	ft_core::ContactSignals s;
	s.configure(2.0, 6.0, 0.2, 0.5, T);
	int marks = 0;
	const double zero[3] = {0.0, 0.0, 0.0};
	ft_core::AccelInertia<4> quiet;
	const ft_core::AccelCal cal = calibration(true);
	for (int n = 0; n < 1000; ++n) {
		const double w[3] = {0.0, 0.0, (n >= 600 && n < 603) ? 0.4 : 0.0};  // J7 twitching: 200 rad/s^2 for a cycle
		marks += s.step(zero, quiet, cal, true, true, w, zero) ? 1 : 0;
	}
	check(marks == 0 && s.turning.turn >= 0.0, "the turning term jumping with nothing in the force: no onset");

	// not usable: nothing, and not at once afterwards
	Rig blind(true);
	blind.usable = false;
	blind.run(1.0);
	blind.push[0] = 8.0;
	blind.run(0.2);
	check(blind.marks == 0, "the accelerometer silent: no onset");
	blind.push[0] = 0.0;
	blind.run(0.1);
	blind.usable = true;
	blind.run(0.1);
	blind.push[0] = 8.0;
	blind.run(0.1);
	check(blind.marks == 0, "usable again for 0.1 s only: not yet (0.2 s of calm are needed first)");
	blind.push[0] = 0.0;
	blind.run(1.0);
	const int base = blind.marks;
	blind.push[0] = 8.0;
	blind.run(0.1);
	check(blind.marks == base + 1, "after a second of it: marked again");

	// no lever in the calibration: never
	Rig none(false);
	none.run(1.0);
	none.push[0] = 8.0;
	none.run(0.2);
	check(none.marks == 0 && none.signals.onset.count == 0, "no lever in the calibration: no onsets at all");
}

void testCalibrationFile() {
	printf("the lever in the calibration file\n");
	const char* path = "/tmp/contact_pulse_accel_cal.conf";
	const char* head = "scale = 0.9866\nmass = 1.3885\nrot_xx = 0\nrot_xy = -1\nrot_xz = 0\nrot_yx = 1\nrot_yy = 0\nrot_yz = 0\n"
	                   "rot_zx = 0\nrot_zy = 0\nrot_zz = -1\n";
	std::string error;
	FILE* f = fopen(path, "w");
	fprintf(f, "%s", head);
	fclose(f);
	ft_core::AccelCal plain;
	check(plain.load(path, &error) && plain.loaded && !plain.haveLever, "a file without the lever: read as before, no lever");
	f = fopen(path, "w");
	fprintf(f, "%slever_mass = 1.18\nlever_x = 0.0\nlever_y = 0.027\nlever_z = 0.099  # m\n", head);
	fclose(f);
	ft_core::AccelCal with;
	check(with.load(path, &error) && with.haveLever && with.leverMass == 1.18 && with.lever[1] == 0.027 && with.lever[2] == 0.099 &&
	      with.mass == 1.3885, "with it: read, the other mass untouched");
	f = fopen(path, "w");
	fprintf(f, "%slever_mass = 1.18\nlever_z = 0.099\n", head);
	fclose(f);
	ft_core::AccelCal partial;
	check(!partial.load(path, &error), "half a lever is refused");
	f = fopen(path, "w");
	fprintf(f, "%slever_mass = 1.18\nlever_x = 0.0\nlever_y = 0.027\nlever_z = 0.9\n", head);
	fclose(f);
	ft_core::AccelCal far;
	check(!far.load(path, &error), "a lever beyond 0.5 m is refused");
}

void testWord() {
	printf("the packet's spare word\n");
	bool same = true;
	for (int n = 0; n <= 1000; ++n) {
		const double c = n / 1000.0;
		same = same && contact_pulse::packLevel(c) == static_cast<uint32_t>(1000.0 * c + 0.5);
	}
	check(same && contact_pulse::packLevel(1.7) == 1000 && contact_pulse::packLevel(-0.2) == 0,
	      "the level alone: the word is what it was before the onsets (0..1000)");
	const contact_pulse::Word old = contact_pulse::unpack(437);
	check(old.level == 0.437 && old.count == 0 && old.speed == 0.0 && old.wrist[0] == 0.0 && old.wrist[2] == 0.0,
	      "a word from a follower without onsets: the level, and nothing else");
	check(contact_pulse::unpack(1000).level == 1.0, "... a full level too");
	contact_pulse::Word w;
	w.level = 0.812;
	w.count = 13;
	w.speed = 0.234;
	w.wrist[0] = 0.5;
	w.wrist[1] = -1.0;
	w.wrist[2] = 0.1;
	const contact_pulse::Word back = contact_pulse::unpack(contact_pulse::pack(w));
	check(std::fabs(back.level - 0.812) < 1e-12 && back.count == 13, "level and count survive");
	check(std::fabs(back.speed - 0.23) < 1e-12, "the speed to a centimetre a second");
	check(std::fabs(back.wrist[0] - 4.0 / 7.0) < 1e-12 && back.wrist[1] == -1.0 && std::fabs(back.wrist[2] - 1.0 / 7.0) < 1e-12,
	      "the direction in sevenths, signs kept");
	w.speed = 2.0;
	w.count = 16 + 3;
	w.wrist[0] = 5.0;
	const contact_pulse::Word held = contact_pulse::unpack(contact_pulse::pack(w));
	check(std::fabs(held.speed - 0.63) < 1e-12 && held.count == 3 && held.wrist[0] == 1.0 && std::fabs(held.level - 0.812) < 1e-12,
	      "values beyond their range are held to it and do not spill into their neighbours");
}

struct PulseRig {
	contact_pulse::Pulse pulse;
	contact_pulse::Word word;
	double sign[3];
	int joint[3];
	double peak[3], sumAbs[3], sum[3];
	int nonzero;
	PulseRig() : nonzero(0) {
		sign[0] = 1.0;
		sign[1] = -1.0;
		sign[2] = 1.0;
		for (int k = 0; k < 3; ++k) {
			joint[k] = k;
			peak[k] = sumAbs[k] = sum[k] = 0.0;
		}
	}
	void clear() {
		nonzero = 0;
		for (int k = 0; k < 3; ++k) peak[k] = sumAbs[k] = sum[k] = 0.0;
	}
	void run(int cycles, bool fresh = true, bool live = true, double channel = 1.0) {
		for (int n = 0; n < cycles; ++n) {
			const double* out = pulse.step(word, fresh, live, channel, sign, joint, T);
			bool any = false;
			for (int k = 0; k < 3; ++k) {
				if (std::fabs(out[k]) > std::fabs(peak[k])) peak[k] = out[k];
				sumAbs[k] += std::fabs(out[k]) * T;
				sum[k] += out[k] * T;
				any = any || out[k] != 0.0;
			}
			nonzero += any ? 1 : 0;
		}
	}
	void onset(double speed, double w5, double w6, double w7) {
		word.count = word.count % 15u + 1u;
		word.speed = speed;
		word.wrist[0] = w5;
		word.wrist[1] = w6;
		word.wrist[2] = w7;
	}
};

void testPulse() {
	printf("the pulse on the leader's wrist\n");
	PulseRig off;
	off.word.count = 4;
	off.run(100);
	off.onset(0.3, 0.0, 1.0, 0.0);
	off.run(100);
	check(off.nonzero == 0 && off.pulse.playedCount() == 0, "off (the default): an onset plays nothing");

	{
		// setLeast(): a slow contact still gives a tick; a fast one is as it was; the most holds it
		PulseRig l;
		l.pulse.set(1.2, 0.4);
		check(l.pulse.getLeast() == 0.0, "least: none unless set");
		l.word.count = 5;
		l.run(200);
		l.onset(0.05, 0.0, 1.0, 0.0);
		l.run(61);
		const bool bySpeed = std::fabs(l.peak[1] + 0.06) < 1e-9;
		l.pulse.setLeast(0.3);
		l.clear();
		l.run(100);
		l.onset(0.05, 0.0, 1.0, 0.0);
		l.run(61);
		check(bySpeed && std::fabs(l.peak[1] + 0.3) < 1e-9 && l.peak[0] == 0.0 && l.peak[2] == 0.0,
		      "least 0.3 Nm: a touch at 0.05 m/s gives 0.3 Nm (0.06 by its speed alone), on the same joint with the same sign");
		l.clear();
		l.run(100);
		l.onset(0.0, 0.6, 0.0, -0.8);
		l.run(61);
		check(std::fabs(std::sqrt(l.peak[0] * l.peak[0] + l.peak[1] * l.peak[1] + l.peak[2] * l.peak[2]) - 0.3) < 1e-9 && l.peak[1] == 0.0,
		      "least: a mark with no speed at all: 0.3 Nm over its joints together, in the contact's direction");
		l.clear();
		l.run(100);
		l.onset(0.3, 0.0, 1.0, 0.0);
		l.run(61);
		check(std::fabs(l.peak[1] + 0.36) < 1e-9, "least: a touch at 0.3 m/s is by its speed, as before (0.36 Nm)");
		l.pulse.setLeast(0.7);
		l.clear();
		l.run(100);
		l.onset(0.05, 0.0, 1.0, 0.0);
		l.run(61);
		check(std::fabs(l.peak[1] + 0.4) < 1e-9, "least above the most: the most holds it (0.4 Nm)");
		l.pulse.setLeast(5.0);
		const bool top = l.pulse.getLeast() == contact_pulse::Pulse::peakMost();
		l.pulse.setLeast(-1.0);
		check(top && l.pulse.getLeast() == 0.0, "least: the setter keeps to 0 to 0.8 Nm");
	}

	PulseRig r;
	r.pulse.set(1.2, 0.4);
	r.word.count = 5;  // whatever the follower's count is when the link comes up
	r.run(200);
	check(r.nonzero == 0, "the first count after the link only sets the count: no pulse");
	r.onset(0.2, 0.0, 1.0, 0.0);  // a torque from outside on the follower's J6: the leader's J7, reversed
	r.run(1);
	check(r.pulse.playing() && r.nonzero == 0, "an onset: the pulse starts in the cycle it arrives (its first sample is the sine's zero)");
	r.run(60);
	check(std::fabs(r.peak[1] + 0.24) < 1e-9 && r.peak[0] == 0.0 && r.peak[2] == 0.0,
	      "its largest sample: speed x gain (0.2 m/s x 1.2 = 0.24 Nm), on J7, with the position map's sign");
	check(r.nonzero == 19 && !r.pulse.playing(), "40 ms long (19 samples after the zero), then nothing");
	printf("       J7: impulse of its size %.2e Nm s, net %.2e Nm s (peak 0.24 Nm)\n", r.sumAbs[1], r.sum[1]);
	check(r.sumAbs[1] < 0.24 * 0.012 && std::fabs(r.sum[1]) < 0.24 * 0.004, "its impulse is bounded: under 12 ms x its peak in size, 4 ms x its peak net");

	r.clear();
	r.run(40);   // 0.2 s after the first one's start
	r.onset(0.2, 1.0, 0.0, 0.0);
	r.run(20);
	check(r.nonzero == 0 && r.pulse.droppedCount() == 1, "a second onset 0.2 s after the first one's start: not played (0.25 s between pulses)");
	r.run(100);
	r.onset(1.0, 0.6, 0.0, -0.8);
	r.run(40);
	check(std::fabs(std::sqrt(r.peak[0] * r.peak[0] + r.peak[2] * r.peak[2]) - 0.4) < 1e-9 && r.peak[0] > 0.0 && r.peak[2] < 0.0 && r.peak[1] == 0.0,
	      "a fast approach (1 m/s): held to the most (0.4 Nm), shared between the joints by the direction");

	r.clear();
	r.run(150);
	r.onset(0.25, 0.0, 0.0, 0.0);  // a push along the tool's axis: no torque on the wrist
	r.run(40);
	check(std::fabs(r.peak[1] - 0.30) < 1e-9 && r.peak[0] == 0.0 && r.peak[2] == 0.0, "a contact with no torque on the wrist: played on J7");
	r.clear();
	r.run(150);
	r.onset(0.25, 0.5, 0.0, 0.0);  // half of it on the wrist's J5
	r.run(40);
	check(r.peak[0] > 0.0 && r.peak[1] > 0.0 && std::fabs(std::sqrt(r.peak[0] * r.peak[0] + r.peak[1] * r.peak[1]) - 0.30) < 1e-9,
	      "half on the wrist: shared with J7, the size the same");

	// gates
	r.clear();
	r.run(150);
	r.onset(0.25, 0.0, 1.0, 0.0);
	r.run(40, false);
	check(r.nonzero == 0, "an onset in a stale packet (or none new this cycle): not played");
	r.run(150);
	check(r.nonzero == 0, "nor when fresh packets come again 80 ms later: nobody knows how old it is");
	r.onset(0.25, 0.0, 1.0, 0.0);
	r.run(1, false);
	r.run(40);
	check(r.nonzero == 19, "one cycle without a packet, then the onset: played");
	r.clear();
	r.run(150);
	r.onset(0.25, 0.0, 1.0, 0.0);
	const unsigned long playedBefore = r.pulse.playedCount();
	r.run(40, true, true, 0.0);
	check(r.nonzero == 0 && r.pulse.playedCount() == playedBefore, "the force channels off (4C off): no pulse");
	r.run(150);
	r.onset(0.25, 0.0, 1.0, 0.0);
	r.run(5);
	const int during = r.nonzero;
	r.run(40, true, false);
	check(during == 4 && r.nonzero == during && !r.pulse.playing(), "unlinked in the middle of a pulse: cut off that cycle");
	r.onset(0.25, 0.0, 1.0, 0.0);
	r.run(200, true, false);
	r.run(200, true, true);
	check(r.nonzero == during, "an onset that came while unlinked is not played after the link either");
	r.onset(0.25, 0.0, 1.0, 0.0);
	r.run(40);
	check(r.nonzero > during, "the next one is");
	r.pulse.set(1.2, 5.0);
	check(r.pulse.getCap() == contact_pulse::Pulse::most(), "the most is held to 0.5 Nm whatever is asked");
	r.pulse.set(99.0, 0.4);
	check(r.pulse.getGain() == contact_pulse::Pulse::gainMost(), "the gain to 3 Nm per m/s");
	bool round = contact_pulse::countFor(0) == 1 && contact_pulse::countFor(14) == 15 && contact_pulse::countFor(15) == 1;
	for (unsigned long n = 0; n < 100; ++n) round = round && contact_pulse::countFor(n) != 0 && contact_pulse::countFor(n) != contact_pulse::countFor(n + 1);
	check(round, "the count sent goes 1..15 and round: never 0, never the same twice running");
	r.run(150);
	r.onset(0.25, 0.0, 1.0, 0.0);
	r.run(3);
	r.pulse.set(0.0, 0.4);
	r.clear();
	r.run(40);
	check(r.nonzero == 0, "switched off in the middle of a pulse: nothing more");
	// the follower's sending switched on and off is not an onset
	PulseRig sw;
	sw.pulse.set(1.2, 0.4);
	sw.run(100);                       // count 0: no onsets sent
	sw.word.count = 9;                 // it starts sending, 8 onsets into its session
	sw.word.speed = 0.3;
	sw.run(100);
	check(sw.nonzero == 0, "the follower starting to send onsets: no pulse");
	sw.onset(0.3, 0.0, 1.0, 0.0);
	sw.run(40);
	check(sw.nonzero == 19, "its next onset: played");
	sw.clear();
	sw.word.count = 0;                 // it stops
	sw.run(200);
	sw.word.count = 11;
	sw.run(200);
	check(sw.nonzero == 0, "stopping, and starting again later with another count: no pulse");
	// a held wrist joint is skipped
	PulseRig held;
	held.pulse.set(1.2, 0.4);
	held.joint[1] = -1;
	held.word.count = 1;
	held.run(10);
	held.onset(0.2, 0.0, 1.0, 0.0);
	held.run(40);
	check(held.peak[0] == 0.0 && held.peak[2] == 0.0 && std::fabs(held.peak[1]) < 1e-12, "a wrist joint that is not coupled gets nothing of its share");
}

/* The pulse as the first build computed it (lib/contact_pulse.h before the
 * shape could be set), sample by sample: exp(-t / 12 ms) sin(2 pi 60 t) over
 * its largest sample. */
double firstBuildSample(int cycle, double period) {
	const double HZ = 60.0, DECAY = 0.012, LENGTH = 0.040;
	double p = 0.0;
	for (double t = 0.0; t < LENGTH; t += period) {
		const double v = std::fabs(std::exp(-t / DECAY) * std::sin(2.0 * M_PI * HZ * t));
		if (v > p) p = v;
	}
	const double t = cycle * period;
	if (cycle < 0 || cycle * period >= LENGTH) {
		return 0.0;
	}
	return std::exp(-t / DECAY) * std::sin(2.0 * M_PI * HZ * t) / (p > 0.0 ? p : 1.0);
}

/* One pulse played on J7 (an onset head on at `speed`), its samples. */
std::vector<double> playOne(contact_pulse::Pulse& pulse, contact_pulse::Word& word, double speed, int cycles, double period = T,
                            double channel = 1.0) {
	const double sign[3] = {1.0, 1.0, 1.0};
	const int joint[3] = {0, 1, 2};
	word.count = word.count % 15u + 1u;
	word.speed = speed;
	word.wrist[0] = 0.0;
	word.wrist[1] = 1.0;
	word.wrist[2] = 0.0;
	std::vector<double> out;
	for (int n = 0; n < cycles; ++n) {
		out.push_back(pulse.step(word, true, true, channel, sign, joint, period)[1]);
	}
	return out;
}

void testShape() {
	printf("the pulse's shape\n");
	using contact_pulse::Pulse;
	// as it starts out: the first build's samples, to the last bit
	bool same = true;
	int compared = 0;
	const double periods[3] = {0.002, 0.001, 0.0025};
	for (int pi = 0; pi < 3; ++pi) {
		for (int trial = 0; trial < 40; ++trial) {
			Pulse pulse;
			contact_pulse::Word word;
			const double gain = 0.3 + 0.07 * trial, cap = 0.05 + 0.0115 * trial, speed = 0.01 * (1 + (trial * 7) % 60);
			const double channel = trial % 5 == 4 ? 0.37 : 1.0;
			pulse.set(gain, cap);
			word.count = 3;
			const double sign[3] = {1.0, 1.0, 1.0};
			const int joint[3] = {0, 1, 2};
			for (int n = 0; n < 5; ++n) pulse.step(word, true, true, channel, sign, joint, periods[pi]);
			const std::vector<double> got = playOne(pulse, word, speed, 60, periods[pi], channel);
			const double capNow = cap > 0.5 ? 0.5 : cap;
			const double a = gain * speed < capNow ? gain * speed : capNow;
			for (int n = 0; n < 60; ++n) {
				// the first build's arithmetic, in its order: amp x (shape x channel), then the clamp
				double want = a * (firstBuildSample(n, periods[pi]) * channel);
				want = want > capNow ? capNow : (want < -capNow ? -capNow : want);
				same = same && std::memcmp(&want, &got[n], sizeof(double)) == 0;
				++compared;
			}
		}
	}
	check(same && compared == 7200, "as it starts out (60 Hz, 12 ms, no lead): the first build's samples, bit for bit (120 pulses, three periods)");
	Pulse d;
	check(d.getHz() == 60.0 && d.getDecay() == 0.012 && d.getLead() == 0.0 && d.firstShape() && d.getMost() == 0.5 && d.getCap() == 0.4,
	      "the default: 60 Hz, 12 ms, no lead; a joint may get 0.5 Nm; the most is 0.4 Nm");
	check(Pulse::mostFor(60.0, 0.012, 0.0, 0.002) == 0.5 && Pulse::mostFor(60.0, 0.012, 0.0, 0.001) == 0.5,
	      "... and that 0.5 Nm is exact, whatever the period");

	// the bounds on the shape itself
	Pulse b;
	b.setShape(500.0, 0.0001, 400.0);
	check(b.getHz() == Pulse::hzMost() && b.getDecay() == Pulse::decayLeast() && std::fabs(b.getLead() - Pulse::leadMost()) < 1e-9,
	      "beyond their range, frequency, decay and lead are held: 125 Hz, 3 ms, 90 degrees");
	b.setShape(10.0, 1.0, -30.0);
	check(b.getHz() == Pulse::hzLeast() && b.getDecay() == Pulse::decayMost() && b.getLead() == 0.0 && b.firstShape(),
	      "... and from below: 60 Hz, 12 ms, 0 degrees (the 30-56 Hz the arms and the wrist ring at cannot be asked for)");

	// peak and absolute impulse, whatever the shape
	const double impulseMost = Pulse::impulseMost(T), netMost = Pulse::netImpulseMost(T);
	printf("       the first shape at 0.5 Nm: absolute impulse %.3f mNm s, net %.3f mNm s\n", 1e3 * impulseMost, 1e3 * netMost);
	bool peakOk = true, impulseOk = true, netOk = true, capOk = true;
	double worstPeak = 0.0, worstImpulse = 0.0, worstNet = 0.0, leastLimit = 9.0, mostLimit = 0.0;
	int shapes = 0;
	for (double hz = 60.0; hz <= 125.0; hz += 5.0) {
		for (double decay = 0.003; decay <= 0.0121; decay += 0.0015) {
			for (double lead = 0.0; lead <= 90.0; lead += 15.0) {
				Pulse pulse;
				contact_pulse::Word word;
				pulse.setShape(hz, decay, lead);
				pulse.set(3.0, 5.0);  // everything asked for
				const double limit = pulse.getMost();
				capOk = capOk && pulse.getCap() == limit && limit <= Pulse::peakMost() && limit > 0.0;
				leastLimit = limit < leastLimit ? limit : leastLimit;
				mostLimit = limit > mostLimit ? limit : mostLimit;
				word.count = 2;
				const double sign[3] = {1.0, 1.0, 1.0};
				const int joint[3] = {0, 1, 2};
				for (int n = 0; n < 5; ++n) pulse.step(word, true, true, 1.0, sign, joint, T);
				const std::vector<double> got = playOne(pulse, word, 0.63, 60);
				double peak = 0.0, impulse = 0.0, net = 0.0;
				for (size_t n = 0; n < got.size(); ++n) {
					peak = std::fabs(got[n]) > peak ? std::fabs(got[n]) : peak;
					impulse += std::fabs(got[n]) * T;
					net += got[n] * T;
				}
				peakOk = peakOk && peak <= Pulse::peakMost() + 1e-12 && std::fabs(peak - limit) < 1e-9;
				impulseOk = impulseOk && impulse <= impulseMost * (1.0 + 1e-9);
				netOk = netOk && std::fabs(net) <= netMost * (1.0 + 1e-9);
				worstPeak = peak > worstPeak ? peak : worstPeak;
				worstImpulse = impulse > worstImpulse ? impulse : worstImpulse;
				worstNet = std::fabs(net) > worstNet ? std::fabs(net) : worstNet;
				++shapes;
			}
		}
	}
	printf("       %d shapes at everything asked for: largest peak %.3f Nm, largest absolute impulse %.3f mNm s, largest net impulse %.3f mNm s;\n"
	       "       the most a joint may get runs from %.3f to %.3f Nm\n",
	       shapes, worstPeak, 1e3 * worstImpulse, 1e3 * worstNet, leastLimit, mostLimit);
	check(capOk, "whatever the shape, the most is held to what it may have, never above 0.8 Nm");
	check(peakOk, "... and the pulse's largest sample is that, no more");
	check(impulseOk, "... and its absolute impulse never passes the first shape's at 0.5 Nm");
	check(netOk, "... nor its net impulse (the shove)");

	// a tick: 120 Hz, 5 ms, lead 90
	Pulse t;
	contact_pulse::Word tw;
	t.setShape(120.0, 0.005, 90.0);
	t.set(3.0, 0.5);
	tw.count = 7;
	{
		const double sign[3] = {1.0, 1.0, 1.0};
		const int joint[3] = {0, 1, 2};
		for (int n = 0; n < 5; ++n) t.step(tw, true, true, 1.0, sign, joint, T);
	}
	const std::vector<double> tick = playOne(t, tw, 0.5, 60);
	double tickAbs = 0.0, tickNet = 0.0;
	int tickLast = 0;
	for (int n = 0; n < 60; ++n) {
		tickAbs += std::fabs(tick[n]) * T;
		tickNet += tick[n] * T;
		if (tick[n] != 0.0) tickLast = n;
	}
	printf("       120 Hz, 5 ms, lead 90 at 0.5 Nm: samples %.3f %.3f %.3f %.3f %.3f ...; absolute impulse %.3f mNm s, net %.3f mNm s\n", tick[0], tick[1],
	       tick[2], tick[3], tick[4], 1e3 * tickAbs, 1e3 * tickNet);
	check(std::fabs(tick[0] - 0.5) < 1e-12, "with a lead of 90 degrees the first sample is the largest: the torque is there in the cycle the onset arrives");
	check(tickAbs < 0.5 * impulseMost && std::fabs(tickNet) < 0.5 * 0.5 * 0.0034 && tickLast <= 19,
	      "a tick (120 Hz, 5 ms): under half the first shape's absolute impulse at the same peak, and no longer than 40 ms");

	// a change of shape applies to the next pulse, not to the one playing
	Pulse c;
	contact_pulse::Word cw;
	c.set(3.0, 0.5);
	cw.count = 9;
	{
		const double sign[3] = {1.0, 1.0, 1.0};
		const int joint[3] = {0, 1, 2};
		for (int n = 0; n < 5; ++n) c.step(cw, true, true, 1.0, sign, joint, T);
	}
	std::vector<double> first = playOne(c, cw, 0.5, 4);
	c.setShape(125.0, 0.003, 90.0);
	{
		const double sign[3] = {1.0, 1.0, 1.0};
		const int joint[3] = {0, 1, 2};
		for (int n = 4; n < 30; ++n) first.push_back(c.step(cw, true, true, 1.0, sign, joint, T)[1]);
	}
	bool unchanged = true;
	for (int n = 0; n < 30; ++n) unchanged = unchanged && first[n] == 0.5 * firstBuildSample(n, T);
	check(unchanged, "a shape set while a pulse plays leaves that pulse as it began");
	for (int n = 0; n < 150; ++n) {
		const double sign[3] = {1.0, 1.0, 1.0};
		const int joint[3] = {0, 1, 2};
		c.step(cw, true, true, 1.0, sign, joint, T);
	}
	const std::vector<double> second = playOne(c, cw, 0.5, 30);
	check(std::fabs(second[0] - 0.5) < 1e-12 && second[0] != first[0], "the next pulse has the new shape");

	// the most follows the shape down, never up
	Pulse m;
	m.setShape(125.0, 0.003, 90.0);
	m.set(1.0, 0.8);
	const double high = m.getCap();
	m.setShape(60.0, 0.012, 0.0);
	check(high > 0.5 && high <= 0.8 && m.getCap() == 0.5, "back to the first shape, a most above 0.5 Nm comes down to 0.5");
	m.setShape(125.0, 0.003, 90.0);
	check(m.getCap() == 0.5, "... and a shape that may have more does not raise it by itself");

	// the rules of the pulse, with another shape
	PulseRig r;
	r.pulse.setShape(100.0, 0.006, 90.0);
	r.pulse.set(1.2, 0.4);
	r.word.count = 5;
	r.run(200);
	check(r.nonzero == 0, "another shape (100 Hz, 6 ms, lead 90): the first count after the link only sets the count");
	r.onset(0.2, 0.0, 1.0, 0.0);
	r.run(1);
	check(r.nonzero == 1 && std::fabs(r.peak[1] + 0.24) < 1e-9, "an onset: the first cycle carries the pulse's largest sample, speed x gain, on J7 reversed");
	r.run(60);
	check(!r.pulse.playing() && r.nonzero <= 20, "no longer than 40 ms");
	r.clear();
	r.onset(0.2, 0.0, 1.0, 0.0);
	r.run(40);
	check(r.nonzero == 0 && r.pulse.droppedCount() == 1, "a second onset within 0.25 s of the first is not played");
	r.run(100);
	r.onset(0.2, 0.0, 1.0, 0.0);
	r.run(3);
	const int during = r.nonzero;
	r.run(40, true, false);
	check(during == 3 && r.nonzero == during && !r.pulse.playing(), "unlinked in the middle of a pulse: cut off that cycle");
	r.onset(0.2, 0.0, 1.0, 0.0);
	r.run(200, true, false);
	r.run(200, true, true);
	check(r.nonzero == during, "an onset that came while unlinked is not played after the link either");
	r.clear();
	r.onset(0.2, 0.0, 1.0, 0.0);
	r.run(40, false, true);  // not fresh: older than 10 ms on arrival, or no new packet
	check(r.nonzero == 0, "an onset in a stale packet is not played");
	r.run(200);
	r.clear();
	r.onset(0.2, 0.0, 1.0, 0.0);
	r.run(40, true, true, 0.0);
	check(r.nonzero == 0, "nor with the force channels off (4C off)");
	r.run(200);
	r.onset(0.2, 0.0, 1.0, 0.0);
	r.run(2);
	r.pulse.set(0.0, 0.4);
	r.clear();
	r.run(40);
	check(r.nonzero == 0 && !r.pulse.playing(), "switched off in the middle of a pulse: it stops at once");
}

/* The sensor of Rig again, with the force as it is before its rate limit and
 * low-pass beside the one after them, for the fast trigger. */
struct FastRig {
	ft_core::AccelCal cal;
	ft_core::AccelInertia<4> accel;
	ft_core::ContactSignals signals;
	double raw[3], limited[3], force[3];  // unfiltered; after the rate limit; after the low-pass too
	double push[3];
	double omega[3], tipVelocity[3];
	double jolt[3];       // m/s^2 the accelerometer reads this cycle
	double fastOn;
	bool usable, extraArguments;
	long cycle;
	int marks;
	long lastMark;
	FastRig() : cal(calibration(true)), fastOn(0.0), usable(true), extraArguments(true), cycle(0), marks(0), lastMark(-1) {
		for (int i = 0; i < 3; ++i) raw[i] = limited[i] = force[i] = push[i] = omega[i] = tipVelocity[i] = jolt[i] = 0.0;
		signals.configure(2.0, 6.0, 0.2, 0.5, T);
	}
	bool step() {
		++cycle;
		const double k40 = 1.0 - std::exp(-2.0 * M_PI * 40.0 * T);
		for (int i = 0; i < 3; ++i) {
			raw[i] = push[i] - cal.leverMass * jolt[i];
			limited[i] += ft_core::clamp(raw[i] - limited[i], 2000.0 * T);  // ft_core::Limits: 2000 N/s
			force[i] += k40 * (limited[i] - force[i]);
		}
		const double g[3] = {0.0, 0.0, 0.0};
		const double eye[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
		const double jc[12] = {0};
		double unused[4];
		accel.step(jolt, cal, g, eye, jc, unused);
		const bool mark = extraArguments ? signals.step(force, accel, cal, usable, true, omega, tipVelocity, raw, fastOn)
		                                 : signals.step(force, accel, cal, usable, true, omega, tipVelocity);
		if (mark) {
			++marks;
			lastMark = cycle;
		}
		return mark;
	}
	void run(int cycles) {
		for (int n = 0; n < cycles; ++n) step();
	}
};

void testFast() {
	printf("the fast trigger beside the onset\n");
	// off: the same as a build without it, whatever is passed
	FastRig a, b;
	b.extraArguments = false;
	bool same = true;
	unsigned seed = 12345u;
	for (int n = 0; n < 6000; ++n) {
		seed = seed * 1664525u + 1013904223u;
		const double noise = ((seed >> 8) & 0xffff) / 65535.0 - 0.5;
		const bool tap = (n % 700) > 500 && (n % 700) < 560;
		for (FastRig* r : {&a, &b}) {
			r->push[2] = (tap ? -25.0 : 0.0) + 0.3 * noise;
			r->jolt[1] = 0.5 * noise;
			r->tipVelocity[2] = 0.15;
		}
		const bool ma = a.step(), mb = b.step();
		same = same && ma == mb && a.signals.onset.count == b.signals.onset.count &&
		       std::memcmp(a.signals.onset.jump, b.signals.onset.jump, sizeof(a.signals.onset.jump)) == 0 &&
		       std::memcmp(&a.signals.onset.speed, &b.signals.onset.speed, sizeof(double)) == 0 &&
		       std::memcmp(&a.signals.level.c, &b.signals.level.c, sizeof(double)) == 0;
	}
	check(same && a.marks >= 8 && a.signals.fastCount == 0, "off (threshold 0): marks, jumps, speeds and the level are those of the call without it, bit for bit");

	// a hard tap: 40 N within one cycle
	FastRig slow, fast;
	fast.fastOn = ft_core::FastOnset::onDefault();
	for (FastRig* r : {&slow, &fast}) {
		r->tipVelocity[2] = 0.2;
		r->run(300);
		r->push[2] = -40.0;
	}
	int slowAt = -1, fastAt = -1;
	for (int n = 0; n < 30; ++n) {
		if (slow.step() && slowAt < 0) slowAt = n;
		if (fast.step() && fastAt < 0) fastAt = n;
	}
	printf("       a 40 N tap: marked %d ms after its first cycle by the onset alone, %d ms with the fast trigger\n", 2 * slowAt, 2 * fastAt);
	check(fastAt == 0 && slowAt >= 1, "a hard tap is marked in the cycle its first reading arrives; the onset alone needs at least a cycle more");
	check(fast.marks == 1 && fast.signals.fastCount == 1 && fast.signals.onset.count == 1 && slow.marks == 1,
	      "... once: the onset does not mark the same tap again, and it is counted where the onsets are counted");
	check(fast.signals.onset.jump[2] < -30.0 && std::fabs(fast.signals.onset.speed - 0.2) < 0.01,
	      "... with its direction (the push) and its approach speed (0.2 m/s head on)");
	fast.run(60);
	fast.push[2] = -80.0;  // 0.12 s later: harder
	fast.run(30);
	check(fast.marks == 1, "a second step within 0.2 s is not marked by either");
	fast.push[2] = 0.0;
	fast.run(400);
	check(fast.marks == 1, "letting go is not marked");

	// a soft contact: 4 N. The onset marks it as before; the fast trigger adds nothing
	FastRig soft, softOff;
	soft.fastOn = ft_core::FastOnset::onDefault();
	for (FastRig* r : {&soft, &softOff}) {
		r->tipVelocity[2] = 0.1;
		r->run(300);
		r->push[2] = -4.0;
		r->run(40);
	}
	check(soft.marks == 1 && soft.signals.fastCount == 0 && soft.lastMark == softOff.lastMark,
	      "a 4 N contact is under its threshold: the onset marks it, in the same cycle as without the fast trigger");

	// a knock of one cycle during a brisk swing (the drive's slack): 10 N, the tool turning at 3 rad/s
	FastRig knock;
	knock.fastOn = ft_core::FastOnset::onDefault();
	knock.omega[1] = 3.0;
	knock.run(300);
	knock.push[2] = -10.0;
	knock.jolt[2] = 0.0;
	knock.run(1);
	knock.push[2] = 0.0;
	knock.run(100);
	check(knock.marks == 0, "a one-cycle knock of 10 N while the tool turns at 3 rad/s is not marked (it needs 6 N + 2 N per rad/s)");
	FastRig still;
	still.fastOn = ft_core::FastOnset::onDefault();
	still.run(300);
	still.push[2] = -10.0;
	still.run(1);
	still.push[2] = 0.0;
	still.run(100);
	check(still.marks == 1 && still.signals.fastCount == 1, "the same 10 N with the tool not turning is");

	// a buzz that builds up over 20 ms (the gripper's own motor): 8 N at 125 Hz in the end
	FastRig buzz;
	buzz.fastOn = ft_core::FastOnset::onDefault();
	buzz.run(300);
	for (int n = 0; n < 100; ++n) {
		const double grow = n < 10 ? n / 10.0 : 1.0;
		buzz.push[0] = 8.0 * grow * ((n / 2) % 2 == 0 ? 1.0 : -1.0);
		buzz.step();
	}
	check(buzz.signals.fastCount == 0, "a buzz that grows to 8 N over 20 ms is not a hard contact: the fast trigger leaves it");

	// switched on while running: nothing before its 0.2 s of history
	FastRig late;
	late.run(300);
	late.fastOn = 8.0;
	late.push[2] = -40.0;
	late.run(3);
	check(late.signals.fastCount == 0, "switched on, it marks nothing before it has its 0.2 s of history (the onset still marks)");
	// an unusable sensor
	FastRig dead;
	dead.fastOn = ft_core::FastOnset::onDefault();
	dead.run(300);
	dead.usable = false;
	dead.push[2] = -40.0;
	dead.run(50);
	check(dead.marks == 0, "an unusable sensor: no mark");
}

/* Replays a recording through the structs: rows of 18 doubles in
 * (force 3, accelerometer's last reading 3, a reading arrived, gravity
 * direction 3, the sensor's use, the tool's angular velocity 3, the
 * fingertip's velocity 3, linked), out rows of 8 (level N, c, turn N, onset
 * count, onset speed, jump 3). The calibration: argv[4]. With a sixth
 * argument, the fast trigger's threshold in N (0: off), the rows are 21 wide
 * (the unfiltered force, tool axes, the zero left in, in the last three) and
 * the out rows 9 (how many of the count were the fast trigger's). */
int replay(const char* in, const char* out, bool lever, const char* calFile, bool wide = false, double fastOn = 0.0, int growth = 0) {
	ft_core::AccelCal cal;
	std::string error;
	if (!cal.load(calFile, &error)) {
		printf("%s\n", error.c_str());
		return 2;
	}
	FILE* fi = fopen(in, "rb");
	FILE* fo = fopen(out, "wb");
	if (fi == NULL || fo == NULL) {
		printf("cannot open %s or %s\n", in, out);
		return 2;
	}
	ft_core::AccelInertia<7> accel;
	accel.configure(0.05, 20.0, T);
	ft_core::ContactSignals signals;
	signals.configure(2.0, 6.0, 0.2, 0.5, T);
	signals.setGrowth((growth & 1) != 0, (growth & 2) != 0);  // a seventh argument: 1 the escalation, 2 the steps, 3 both
	bool haveAccel = false;
	int age = 1000000;
	const int width = wide ? 21 : 18, outWidth = wide ? 9 : 8;
	double last[3] = {0.0, 0.0, 0.0}, row[21], o[9];
	const double eye[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
	const double jc[21] = {0};
	double unused[7];
	long n = 0;
	while (fread(row, sizeof(double), width, fi) == static_cast<size_t>(width)) {
		if (row[6] > 0.0) {  // as FtTorques::operate() does
			for (int i = 0; i < 3; ++i) last[i] = row[3 + i];
			haveAccel = true;
			age = 0;
		} else if (age < 1000000) {
			++age;
		}
		if (haveAccel) {
			accel.step(last, cal, row + 7, eye, jc, unused);
		} else {
			accel.reset();
		}
		const bool usable = haveAccel && age <= 10 && row[10] >= 0.99;
		if (wide) {  // the unfiltered force is in columns 18-20, and the fast trigger may run
			signals.step(row, accel, cal, usable, lever, row + 11, row + 14, row + 18, fastOn);
		} else {
			signals.step(row, accel, cal, usable, lever, row + 11, row + 14);
		}
		o[0] = signals.level.level;
		o[1] = signals.level.c;
		o[2] = lever ? signals.turning.turn : 0.0;
		o[3] = signals.onset.count;
		o[4] = signals.onset.speed;
		for (int i = 0; i < 3; ++i) o[5 + i] = signals.onset.jump[i];
		o[8] = signals.fastCount;
		fwrite(o, sizeof(double), outWidth, fo);
		++n;
	}
	fclose(fi);
	fclose(fo);
	printf("%ld rows; %u onsets\n", n, signals.onset.count);
	return 0;
}

}  // namespace

/* Marks again for a contact that grows (ContactSignals::setGrowth). */
void testGrowth() {
	printf("a contact that grows: marked again\n");
	// a light touch (6 N) and, a tenth of a second later, a hit of 50 N on top of it
	int marksOff = 0, marksOn = 0, fastOnly = 0;
	long second = -1, hitAt = -1;
	for (int pass = 0; pass < 2; ++pass) {
		FastRig r;
		r.fastOn = 8.0;
		r.tipVelocity[2] = 0.2;
		r.signals.setGrowth(pass == 1, false);
		r.run(300);
		const int base = r.marks;
		r.push[2] = -6.0;
		r.run(50);  // 0.1 s
		const int afterTouch = r.marks - base;
		hitAt = r.cycle + 1;
		r.push[2] = -56.0;
		for (int n = 0; n < 60; ++n) {
			if (r.step() && pass == 1 && second < 0) second = r.cycle;
		}
		r.push[2] = 0.0;
		r.run(400);
		if (pass == 0) {
			marksOff = r.marks - base;
			check(afterTouch == 1, "(the light touch is marked)");
		} else {
			marksOn = r.marks - base;
			fastOnly = static_cast<int>(r.signals.againCount);
		}
	}
	check(marksOff == 1, "as it was: a 6 N touch and a 50 N hit 0.1 s later get the touch's mark only");
	check(marksOn == 2 && fastOnly == 1 && second >= hitAt && second <= hitAt + 2, "with the escalation: the hit is marked too, within two cycles of its first, and counted as one of its own");
	printf("       the hit marked %ld cycle(s) after its first\n", second - hitAt);
	{
		// one hard hit alone is still one mark: its own rise is its event's top
		FastRig r;
		r.fastOn = 8.0;
		r.signals.setGrowth(true, true);
		r.run(300);
		const int base = r.marks;
		for (int n = 0; n < 200; ++n) {
			r.push[2] = n < 3 ? -20.0 * (n + 1) : (n < 6 ? -60.0 : (n < 40 ? -25.0 : 0.0));  // 60 N within 3 cycles, then a press of 25 N, then off
			r.step();
		}
		r.run(300);
		check(r.marks - base == 1 && r.signals.againCount == 0, "the escalation and the steps on: one hard hit, with a press after it, is one mark");
		// a slow rise to 40 N over 60 ms: the same event going on, at most one mark more
		const int base2 = r.marks;
		for (int n = 0; n < 300; ++n) {
			r.push[2] = n < 30 ? -40.0 * (n + 1) / 30.0 : (n < 150 ? -40.0 : 0.0);
			r.step();
		}
		r.run(300);
		check(r.marks - base2 >= 1 && r.marks - base2 <= 2, "a rise to 40 N over 60 ms: one mark, or two (it is the same event going on)");
		// free motion with a brisk wrist: nothing
		const int base3 = r.marks;
		for (int n = 0; n < 1500; ++n) {
			r.omega[0] = 6.0 * std::sin(2.0 * M_PI * 2.0 * n * T);
			r.step();
		}
		check(r.marks == base3, "the escalation and the steps on: no mark in free motion with the wrist swinging");
	}
	// the steps: a contact held unsteadily (a wobble of 2.8 N, 0.12 s before: under the first rule's 3 N, over
	// the 2.5 N it calls calm), then 9 N more
	int stepOff = 0, stepOn = 0, again = 0;
	for (int pass = 0; pass < 2; ++pass) {
		Rig r(true);
		r.signals.setGrowth(false, pass == 1);
		r.run(1.0);
		r.push[2] = -8.0;
		r.run(0.6);
		const int base = r.marks;
		r.push[2] = -10.8;
		r.run(0.03);
		r.push[2] = -8.0;
		r.run(0.12);
		r.push[2] = -17.0;
		r.run(0.2);
		r.push[2] = 0.0;
		r.run(0.6);
		if (pass == 0) {
			stepOff = r.marks - base;
		} else {
			stepOn = r.marks - base;
			again = static_cast<int>(r.signals.againCount);
		}
	}
	check(stepOff == 0, "as it was: 9 N more on a contact that wobbled 0.12 s before is not marked");
	check(stepOn == 1 && again == 1, "with the steps: it is, once, and counted");
	{
		// the steps on: on a hard press held unsteadily a small rise is not a step, nor is letting go of part of it
		Rig r(true);
		r.signals.setGrowth(false, true);
		r.run(1.0);
		r.push[2] = -30.0;
		r.run(0.6);
		const int base = r.marks;
		r.push[2] = -32.8;  // the wobble
		r.run(0.03);
		r.push[2] = -30.0;
		r.run(0.12);
		r.push[2] = -36.0;  // 6 N more on 30 N: under half of what is there
		r.run(0.4);
		r.push[2] = -33.2;
		r.run(0.03);
		r.push[2] = -36.0;
		r.run(0.12);
		r.push[2] = -14.0;  // let go of part of it
		r.run(0.4);
		check(r.marks == base, "the steps on: 6 N more on an unsteady 30 N press, and a part release, are not marked");
	}
}

void testHit() {
	printf("a hit let through\n");
	// the processor's two chains on one reading: zeroed at rest, tool axes the world's
	const double eye[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
	const double none[3] = {0.0, 0.0, 0.0};
	ft_core::Processor p;
	p.startZero(50);
	for (int n = 0; n < 400; ++n) p.step(true, none, none, eye, T);
	check(p.use() == 1.0 && ft_core::norm(p.fastForce) == 0.0 && ft_core::norm(p.fastTorque) == 0.0, "at rest: the fast chain reads nothing, as the limited one");
	// a tap: 100 N for three cycles (6 ms), then 20 N held
	double peak = 0.0, peakFast = 0.0, sum = 0.0, sumFast = 0.0, at[2] = {0.0, 0.0};
	int peakAt = 0, peakFastAt = 0;
	for (int n = 0; n < 500; ++n) {
		const double f[3] = {0.0, 0.0, n < 3 ? 100.0 : 20.0};
		const double m[3] = {n < 3 ? 12.0 : 2.4, 0.0, 0.0};
		p.step(true, f, m, eye, T);
		if (n < 20) {
			if (p.force[2] > peak) { peak = p.force[2]; peakAt = n; }
			if (p.fastForce[2] > peakFast) { peakFast = p.fastForce[2]; peakFastAt = n; }
		}
		if (n < 5) {
			sum += p.force[2];
			sumFast += p.fastForce[2];
		}
		if (n == 2) {
			at[0] = p.torque[0];
			at[1] = p.fastTorque[0];
		}
	}
	printf("       100 N for 6 ms, then 20 N: the limited chain peaks at %.1f N after %d ms, the fast one at %.1f N after %d ms;\n"
	       "       in the first 10 ms the fast chain passes %.1f times the impulse; the moment after 6 ms: %.2f and %.2f Nm of 12\n",
	       peak, 2 * (peakAt + 1), peakFast, 2 * (peakFastAt + 1), sumFast / sum, at[0], at[1]);
	check(peak < 25.0 && peakFast > 60.0 && peakFastAt <= 3 && peakAt >= 5, "a 100 N tap of 6 ms: the limited chain shows under 25 N and late, the fast one over 60 N within 8 ms");
	check(sumFast > 4.0 * sum, "... and four times its impulse in the first 10 ms");
	check(at[1] > 5.0 * at[0], "the moment likewise (0.4 Nm a cycle against 4)");
	check(std::fabs(p.force[2] - 20.0) < 1e-6 && std::fabs(p.fastForce[2] - 20.0) < 1e-6 && std::fabs(p.fastTorque[0] - 2.4) < 1e-6,
	      "held: the two chains settle on the same wrench");
	// its own limits: 150 N and 20 Nm, 40 N and 4 Nm a cycle
	const double wildF[3] = {0.0, 0.0, 420.0}, wildN[3] = {90.0, 0.0, 0.0};
	const double before = p.fastForce[2];
	p.step(true, wildF, wildN, eye, T);
	check(p.fastForce[2] - before < 40.0 * 0.4 + 1e-9, "the fast chain has limits too: one wild reading moves it by 40 N at most before the low-pass (16 N after)");
	for (int n = 0; n < 500; ++n) p.step(true, wildF, wildN, eye, T);
	check(std::fabs(ft_core::norm(p.fastForce) - 150.0) < 1e-6 && std::fabs(ft_core::norm(p.fastTorque) - 20.0) < 1e-6 &&
	      std::fabs(ft_core::norm(p.force) - 60.0) < 1e-6,
	      "... and it is cut at 150 N and 20 Nm (the limited chain at 60 N, as before)");
	// a new zero: both from nothing again
	p.startZero(50);
	for (int n = 0; n < 50; ++n) p.step(true, wildF, wildN, eye, T);
	p.step(true, wildF, wildN, eye, T);
	check(ft_core::norm(p.fastForce) < 1e-9 && ft_core::norm(p.force) < 1e-9, "a new zero: both chains start from it");

	// the gate
	ft_core::HitGate g;
	const int hold = 12, fade = 5;
	bool shut = true;
	for (int n = 0; n < 300; ++n) shut = shut && g.step(false, true, hold, fade) == 0.0;
	check(shut && g.opened == 0, "the gate: shut until a contact is marked");
	std::vector<double> v;
	for (int n = 0; n < 40; ++n) v.push_back(g.step(n == 0, true, hold, fade));
	bool open = true, falling = true;
	for (int n = 0; n < hold; ++n) open = open && v[n] == 1.0;
	for (int n = hold; n < hold + fade; ++n) falling = falling && v[n] < v[n - 1] && v[n] > 0.0;
	check(open && g.opened == 1, "a mark: open in the mark's own cycle and for the window (12 cycles)");
	check(falling && v[hold + fade] == 0.0 && v[39] == 0.0, "then down over 10 ms, and shut");
	check(std::fabs(v[hold] - 5.0 / 6.0) < 1e-12 && std::fabs(v[hold + fade - 1] - 1.0 / 6.0) < 1e-12, "(in equal steps, none of them the whole way)");
	g.step(true, true, hold, fade);
	g.step(false, true, hold, fade);
	check(g.step(false, false, hold, fade) == 0.0 && g.step(false, true, hold, fade) == 0.0, "the signals not usable: shut at once, and it stays shut");
	g.step(true, true, hold, fade);
	for (int n = 0; n < 5; ++n) g.step(false, true, hold, fade);
	check(g.step(true, true, hold, fade) == 1.0 && g.opened == 4, "a second mark while open: the window starts again");
	g.step(false, true, hold, fade);
	check(g.step(false, true, 2, fade) < 1.0, "a shorter window set meanwhile: taken at once");

	// what it may add
	double e[4] = {3.0, -8.0, 2.0, 1.0};
	double largest = ft_core::limitHit(e, 20.0);
	check(e[0] == 3.0 && e[1] == -8.0 && e[3] == 1.0 && largest == 8.0, "within its bounds (20 Nm on J2; 12, 10, 5 on J1, J3, J4): as it is");
	double big[4] = {6.0, -50.0, 4.0, 2.0};
	largest = ft_core::limitHit(big, 20.0);
	check(std::fabs(big[1] + 20.0) < 1e-12 && std::fabs(big[0] - 2.4) < 1e-12 && std::fabs(big[3] - 0.8) < 1e-12 && std::fabs(largest - 20.0) < 1e-12,
	      "50 Nm on J2: all four scaled by the same 0.4, so the direction stays");
	double j4[4] = {1.0, 2.0, 1.0, 10.0};
	ft_core::limitHit(j4, 20.0);
	check(std::fabs(j4[3] - 5.0) < 1e-12 && std::fabs(j4[1] - 1.0) < 1e-12, "the joint that is furthest over its own share sets the scale (J4: a quarter of J2's)");
	double zero[4] = {0.0, 0.0, 0.0, 0.0};
	check(ft_core::limitHit(zero, 20.0) == 0.0, "nothing: nothing");
}

void testRail() {
	printf("the accelerometer at its rail\n");
	// at rest the reading is gravity's (tool z down here); axes and scale as the tool's
	ft_core::AccelCal cal;
	cal.scale = 1.0;
	cal.mass = 1.389;
	cal.loaded = true;
	cal.leverMass = 1.18;
	cal.lever[1] = 0.027;
	cal.lever[2] = 0.099;
	cal.haveLever = true;
	const double g[3] = {0.0, 0.0, -1.0};
	const double eye[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
	const double jc[12] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};
	ft_core::AccelInertia<4> plain, held;
	held.setHold(5);
	double a0[4], a1[4];
	bool same = true;
	// free motion: 3 m/s^2 at 4 Hz on x, nowhere near the rail
	for (int n = 0; n < 1000; ++n) {
		const double r[3] = {3.0 * std::sin(2.0 * M_PI * 4.0 * n * T), 0.0, ft_core::GRAVITY};
		plain.step(r, cal, g, eye, jc, a0);
		held.step(r, cal, g, eye, jc, a1);
		same = same && std::memcmp(a0, a1, sizeof(a0)) == 0 && std::memcmp(plain.acceleration, held.acceleration, sizeof(double) * 3) == 0;
	}
	check(same && !held.holding && held.holds == 0, "nothing at the rail: the term is the same, byte for byte, with the hold set or not");
	// a hit: seven cycles from rail to rail, the sign changing every cycle, more of them on gravity's side
	const double before = std::fabs(held.acceleration[0]);
	double junk = 0.0, kept = 0.0;
	bool fastSame = true, holdingAll = true;
	for (int n = 0; n < 7; ++n) {
		const double sgn = n % 2 == 0 ? 1.0 : -1.0;
		const double r[3] = {19.6 * sgn, -19.6 * sgn, n == 3 ? -19.6 : 19.6};
		plain.step(r, cal, g, eye, jc, a0);
		held.step(r, cal, g, eye, jc, a1);
		junk = std::max(junk, ft_core::norm(plain.acceleration));
		kept = std::max(kept, ft_core::norm(held.acceleration));
		fastSame = fastSame && std::memcmp(plain.fast, held.fast, sizeof(double) * 3) == 0;
		holdingAll = holdingAll && held.holding;
	}
	printf("       seven cycles rail to rail: the term's acceleration reaches %.1f m/s^2 as read, %.2f held (it was %.2f)\n", junk, kept, before);
	check(junk > 5.0 && kept <= before + 1e-12, "seven cycles rail to rail: as read the term takes several m/s^2 of it; held, it only dies away");
	check(fastSame && holdingAll && held.holds == 1 && !plain.holding, "... held from the first of them; what the triggers see (fast) is as read");
	int after = 0;
	for (int n = 0; n < 20; ++n) {
		const double r[3] = {0.0, 0.0, ft_core::GRAVITY};
		held.step(r, cal, g, eye, jc, a1);
		after += held.holding ? 1 : 0;
	}
	check(after == 5 && !held.holding, "and for its five cycles after the last reading at the rail, then used again");
	held.setHold(0);
	const double rail[3] = {19.6, 0.0, ft_core::GRAVITY};
	held.step(rail, cal, g, eye, jc, a1);
	check(!held.holding && held.holds == 1, "set to 0: not held");

	// a mark's speed and jump: the accelerometer at its rail on the wrong side when the gauges have 10 N
	struct Run {
		ft_core::AccelInertia<4> accel;
		ft_core::ContactSignals signals;
		int marks;
		Run() : marks(0) { signals.configure(2.0, 6.0, 0.2, 0.5, T); }
	};
	Run asRead, gauges;
	gauges.signals.setPlain(true);
	check(!asRead.signals.getPlain() && gauges.signals.getPlain(), "the mark's speed from the gauges alone: off unless set");
	const double none[3] = {0.0, 0.0, 0.0};
	const double tip[3] = {0.0, 0.0, -0.2};  // the fingertip moving along -z at 0.2 m/s
	Run* runs[2] = {&asRead, &gauges};
	double f40[3] = {0.0, 0.0, 0.0};
	for (int n = 0; n < 400; ++n) {
		const bool hit = n >= 300;
		const double unf[3] = {0.0, 0.0, hit ? (n == 300 ? 10.0 : 60.0) : 0.0};             // the gauges: +z, against the motion
		const double r[3] = {0.0, 0.0, hit && n < 306 ? (n % 2 == 0 ? -19.6 : 19.6) : 0.0};  // the accelerometer: the wrong side first
		const double k40 = 1.0 - std::exp(-2.0 * M_PI * 40.0 * T);
		for (int i = 0; i < 3; ++i) f40[i] += k40 * (unf[i] - f40[i]);
		for (int k = 0; k < 2; ++k) {
			double unused[4];
			runs[k]->accel.step(r, cal, none, eye, jc, unused);
			if (runs[k]->signals.step(f40, runs[k]->accel, cal, true, true, none, tip, unf, 8.0)) ++runs[k]->marks;
		}
	}
	printf("       a hit at 0.2 m/s, the accelerometer at its rail on the wrong side in the mark's cycle: speed %.3f m/s and jump z %+.1f N\n"
	       "       as it was, %.3f m/s and %+.1f N from the gauges\n",
	       asRead.signals.onset.speed, asRead.signals.onset.jump[2], gauges.signals.onset.speed, gauges.signals.onset.jump[2]);
	check(asRead.marks == 1 && gauges.marks == 1, "the hit is marked once either way (the triggers are not changed)");
	check(asRead.signals.onset.speed < 0.02 && asRead.signals.onset.jump[2] < 0.0, "as it was: the jump points with the motion and the speed comes out as nothing (no pulse)");
	check(std::fabs(gauges.signals.onset.speed - 0.2) < 1e-9 && std::fabs(gauges.signals.onset.jump[2] - 10.0) < 1e-9 &&
	      gauges.signals.onset.jump[0] == 0.0,
	      "from the gauges: the jump is the force's own, against the motion, and the speed the fingertip's whole 0.2 m/s");
	// a release: the force falls while the fingertip pulls away: no speed
	ft_core::ContactSignals rel;
	rel.configure(2.0, 6.0, 0.2, 0.5, T);
	rel.setPlain(true);
	ft_core::AccelInertia<4> quiet;
	int relMarks = 0;
	double speedAtMark = -1.0;
	for (int n = 0; n < 700; ++n) {
		const double unf[3] = {0.0, 0.0, n < 150 ? 0.0 : (n < 500 ? 3.5 : 0.0)};  // a light press, then let go
		const double away[3] = {0.0, 0.0, n >= 498 ? 0.2 : 0.0};
		double unused[4];
		quiet.step(none, cal, none, eye, jc, unused);
		if (rel.step(unf, quiet, cal, true, true, none, away, unf, 0.0) && n >= 498) {
			++relMarks;
			speedAtMark = rel.onset.speed;
		}
	}
	check(relMarks == 0 || speedAtMark < 1e-9, "letting go of a light press with the fingertip pulling away: if it is marked at all, its speed is nothing");
	// across the motion: the whole speed
	ft_core::ContactSignals across;
	across.configure(2.0, 6.0, 0.2, 0.5, T);
	across.setPlain(true);
	ft_core::AccelInertia<4> quiet2;
	int acrossMarks = 0;
	for (int n = 0; n < 400; ++n) {
		const double unf[3] = {n >= 300 ? 30.0 : 0.0, 0.0, 0.0};
		double unused[4];
		quiet2.step(none, cal, none, eye, jc, unused);
		if (across.step(unf, quiet2, cal, true, true, none, tip, unf, 8.0)) ++acrossMarks;
	}
	check(acrossMarks == 1 && std::fabs(across.onset.speed - 0.2) < 1e-9, "a force square across the motion (the gripper stopped by friction): the whole speed, not half");

	// the gripper's own stop
	ft_core::GripperStop stop;
	const double gLow = 1.0 - std::exp(-2.0 * M_PI * 20.0 * T);
	stop.configure(gLow, T);
	const double v[3] = {0.0, 0.03, -0.21};
	for (int n = 0; n < 50; ++n) stop.step(v, false, false, true);
	check(ft_core::norm(stop.pulse) == 0.0 && stop.stops == 0, "the gripper's stop: nothing in free motion");
	for (int n = 0; n < 10; ++n) stop.step(v, false, true, true);
	check(ft_core::norm(stop.pulse) == 0.0 && stop.stops == 0, "the accelerometer held with no contact marked (a knock): nothing");
	for (int n = 0; n < 10; ++n) stop.step(v, false, false, true);
	stop.step(v, true, true, true);  // marked and held in the same cycle
	const double first = stop.pulse[2];
	check(stop.stops == 1 && std::fabs(first - gLow * 0.21 / T) < 1e-9 && std::fabs(stop.pulse[1] + gLow * 0.03 / T) < 1e-9,
	      "a mark with the accelerometer held: one sample of -v / T into the low-pass (0.21 m/s: 23 m/s^2 at once)");
	double sum[3] = {stop.pulse[0], stop.pulse[1], stop.pulse[2]};
	const double zero[3] = {0.0, 0.0, 0.0};
	bool falling = true;
	double last = first;
	for (int n = 0; n < 200; ++n) {
		stop.step(zero, false, n < 15, true);
		falling = falling && stop.pulse[2] < last;
		last = stop.pulse[2];
		for (int i = 0; i < 3; ++i) sum[i] += stop.pulse[i];
	}
	check(falling && stop.stops == 1, "... then it dies away, and nothing more is put in while that hold lasts");
	check(std::fabs(sum[2] * T - 0.21) < 1e-6 && std::fabs(sum[1] * T + 0.03) < 1e-6, "its sum is the velocity the gripper lost: mass times it is the momentum");
	// the mark first, the hold three cycles later; and five cycles later
	for (int late = 3; late <= 5; late += 2) {
		ft_core::GripperStop s2;
		s2.configure(gLow, T);
		for (int n = 0; n < 30; ++n) s2.step(v, false, false, true);
		s2.step(v, true, false, true);
		for (int n = 1; n < late; ++n) s2.step(v, false, false, true);
		s2.step(v, false, true, true);
		check(late == 3 ? s2.stops == 1 : s2.stops == 0, late == 3 ? "the mark three cycles before the hold begins: put in when it does"
		                                                           : "five cycles before: not (the accelerometer saw that stop itself)");
	}
	ft_core::GripperStop s3;
	s3.configure(gLow, T);
	const double fastV[3] = {0.0, 0.0, -1.5};
	for (int n = 0; n < 30; ++n) s3.step(fastV, false, false, true);
	s3.step(fastV, true, true, false);
	check(s3.stops == 0, "not usable: none");
	s3.step(fastV, true, true, true);
	check(s3.stops == 1 && std::fabs(s3.pulse[2] - gLow * 0.6 / T) < 1e-9, "a velocity beyond 0.6 m/s counts as 0.6");

	// the pulse's fallback takes the side the contact's own share has
	{
		contact_pulse::Pulse pulse;
		contact_pulse::Word word;
		pulse.set(1.2, 0.4);
		const double sign[3] = {1.0, 1.0, 1.0};
		const int joint[3] = {0, 1, 2};
		word.count = 2;
		for (int n = 0; n < 5; ++n) pulse.step(word, true, true, 1.0, sign, joint, T);
		word.count = 3;
		word.speed = 0.2;
		word.wrist[1] = -3.0 / 7.0;  // three sevenths on J7, the other way from the fallback's
		double peak = 0.0;
		for (int n = 0; n < 30; ++n) {
			const double x = pulse.step(word, true, true, 1.0, sign, joint, T)[1];
			if (std::fabs(x) > std::fabs(peak)) peak = x;
		}
		check(std::fabs(peak + 0.24) < 1e-9, "a share of three sevenths on J7 against the fallback's sign: the pulse keeps the contact's side (it came out reversed)");
	}
}

/* 8. The contact's vibration. */
void testVibration() {
	printf("the contact's vibration\n");
	const double hz = ft_core::Vibration::hzDefault();
	// a carried load, constant from the first cycle, and then swung at 3 Hz
	{
		ft_core::Vibration v;
		double held = 0.0, swung = 0.0, out[6];
		for (int i = 0; i < 1500; ++i) {
			const double a = i < 500 ? 0.0 : 2.0 * M_PI * 3.0 * (i - 500) * T;
			const double w[6] = {12.0 * std::cos(a), 12.0 * std::sin(a), 5.0, 0.6, -0.4, 0.1};
			v.step(w, true, hz, 0.0, T, out);
			for (int k = 0; k < 6; ++k) {
				if (i < 500) held = std::max(held, std::fabs(out[k]));
				if (i >= 600) swung = std::max(swung, std::fabs(out[k]));  // the swing's sudden start is itself a knock
			}
		}
		check(held < 1e-9, "a load carried from the first cycle: nothing out");
		check(swung < 0.001, "the same load swung at 3 Hz: nothing out (under a mN of 12 N)");
	}
	// tones: what passes
	auto tone = [&](double f, double amp, double gate, double* open) {
		ft_core::Vibration v;
		double peak = 0.0, out[6];
		for (int i = 0; i < 1500; ++i) {
			const double w[6] = {amp * std::sin(2.0 * M_PI * f * i * T), 0.0, 0.0, 0.0, 0.0, 0.0};
			v.step(w, true, hz, gate, T, out);
			if (i > 750) peak = std::max(peak, std::fabs(out[0]));
		}
		if (open != NULL) *open = v.open;
		return peak / amp;
	};
	const double at53 = tone(53.0, 10.0, 0.0, NULL), at160 = tone(160.0, 10.0, 0.0, NULL), at100 = tone(100.0, 10.0, 0.0, NULL);
	printf("    passes %.3f at 53 Hz, %.3f at 100 Hz, %.3f at 160 Hz\n", at53, at100, at160);
	check(at53 < 0.2, "a tone at 53 Hz (the arms' and the wrist loop's modes): under a fifth passes");
	check(at100 > 0.55 && at100 < 0.85, "a tone at 100 Hz: most of it passes");
	check(at160 > 0.9 && at160 < 1.05, "a tone at 160 Hz passes whole");
	// the gate
	{
		double open = -1.0;
		const double quiet = tone(160.0, 0.3, 0.5, &open);
		check(quiet == 0.0 && open == 0.0, "the gate (0.5 N): a tone of 0.3 N gives exactly nothing");
		const double half = tone(160.0, 0.8, 0.5, &open);
		check(open > 0.0 && open < 1.0 && half > 0.0 && half < 0.9, "... one of 0.8 N comes through in part");
		const double whole = tone(160.0, 3.0, 0.5, &open), free = tone(160.0, 3.0, 0.0, NULL);
		check(open == 1.0 && std::fabs(whole - free) < 1e-12, "... one of 3 N comes through whole, its shape untouched");
	}
	// a tap from free air: 40 N for three cycles
	{
		ft_core::Vibration v;
		double out[6], first = 0.0, openFirst = 0.0, late = 1.0;
		int shutAt = -1;
		for (int i = 0; i < 400; ++i) {
			const double f = (i >= 100 && i < 103) ? 40.0 : 0.0;
			const double w[6] = {0.0, 0.0, f, 0.0, 0.0, 0.0};
			v.step(w, true, hz, 0.5, T, out);
			if (i == 100) {
				first = out[2];
				openFirst = v.open;
			}
			if (i > 103 && shutAt < 0 && v.open == 0.0) shutAt = i - 103;
			if (i == 399) late = std::fabs(out[2]);
		}
		printf("    a 40 N tap: %.1f N out in its first cycle, the gate shut again %d ms after it\n", first, shutAt * 2);
		check(openFirst == 1.0 && first > 8.0, "a 40 N tap: the gate is open and a fifth of it is out in the tap's own first cycle");
		check(shutAt > 0 && shutAt * T < 0.25 && late == 0.0, "... and the gate lets go within a quarter of a second");
	}
	// an unusable sensor, and a restart on a load
	{
		ft_core::Vibration v;
		double out[6], worst = 0.0;
		for (int i = 0; i < 600; ++i) {
			const bool usable = i < 200 || i >= 400;
			const double w[6] = {i < 200 ? 20.0 * std::sin(2.0 * M_PI * 160.0 * i * T) : 30.0, 0.0, 0.0, 0.0, 2.0, 0.0};
			v.step(w, usable, hz, 0.5, T, out);
			if (i >= 200) {
				for (int k = 0; k < 6; ++k) worst = std::max(worst, std::fabs(out[k]));
			}
		}
		check(worst == 0.0, "an unusable sensor gives nothing, and the filter starts again at rest on a 30 N load");
	}
	// a change of the frequency while a load is carried
	{
		ft_core::Vibration v;
		double out[6], worst = 0.0;
		for (int i = 0; i < 400; ++i) {
			const double w[6] = {0.0, 25.0, 0.0, 0.0, 0.0, 1.0};
			v.step(w, true, i < 200 ? 80.0 : 120.0, 0.0, T, out);
			for (int k = 0; k < 6; ++k) worst = std::max(worst, std::fabs(out[k]));
		}
		check(worst < 1e-9, "the frequency changed while a load is carried: no click");
	}
	// the processor's wide wrench: what the vibration is taken from
	{
		ft_core::Processor p;
		const double world[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
		const double zf[3] = {0.0, 0.0, 0.0}, zn[3] = {0.0, 0.0, 0.0};
		p.startZero(5);
		for (int i = 0; i < 5; ++i) p.step(true, zf, zn, world, T);
		for (int i = 0; i < 500; ++i) p.step(true, zf, zn, world, T);
		const double hit[3] = {0.0, 0.0, 100.0}, big[3] = {0.0, 0.0, 400.0};
		p.step(true, hit, zn, world, T);
		check(std::fabs(ft_core::norm(p.wide) - 100.0) < 1e-9 && ft_core::norm(p.force) < 10.0,
		      "the wide wrench: a 100 N reading is there whole in its own cycle (the limited one has 4 N of it)");
		p.step(true, big, zn, world, T);
		check(std::fabs(ft_core::norm(p.wide) - p.fastLimits.force) < 1e-9, "... and one of 400 N is held to the fast chain's 150");
	}
}

int replayVibration(const char* in, const char* out, double hz, double gate) {
	FILE* fi = fopen(in, "rb");
	FILE* fo = fopen(out, "wb");
	if (fi == NULL || fo == NULL) {
		printf("cannot open %s or %s\n", in, out);
		return 2;
	}
	ft_core::Vibration v;
	double w[6], o[8];
	unsigned long rows = 0;
	while (fread(w, sizeof(double), 6, fi) == 6) {
		v.step(w, true, hz, gate, T, o);
		o[6] = v.size;
		o[7] = v.open;
		fwrite(o, sizeof(double), 8, fo);
		++rows;
	}
	fclose(fi);
	fclose(fo);
	printf("%lu rows\n", rows);
	return 0;
}

/* lib/feed_guard.h: a force channel that feeds a swing is held back. The joint here swings as told; the torque is
 * what a channel would put on it. */
void testFeedGuard() {
	using namespace feed_guard;
	printf("the feed guard\n");
	const double dt = 0.002;
	auto near = [](double a, double b, double tolerance) { return std::fabs(a - b) < tolerance; };
	check(arm().on == 0.15 && wrist().on == 0.05 && arm().floor == 0.3 && wrist().floor == 0.2, "the hold's thresholds: 0.15 J for the arm, 0.05 J for the wrist");
	check(arm().dampOn == 0.03 && wrist().dampOn == 0.01 && arm().dampMost == 2.4 && wrist().dampMost == 1.0 && arm().slowHz == 0.3 && wrist().slowHz == 0.3,
	      "the damping's: 0.03 and 0.01 J, at most 2.4 and 1 Nm s/rad; what is slower than 0.3 Hz is never held back");
	// n cycles of a swing of `amp` rad at `hz`; the torque is K times the angle `late` degrees ago, turned to restore
	// (late 0: a spring), plus `steady`. Returns the least share seen.
	auto swing = [dt](Guard* g, int n, double hz, double amp, double stiffness, double late, double steady, double* t) {
		double least = 1.0;
		for (int i = 0; i < n; ++i) {
			const double w = 2.0 * M_PI * hz;
			const double angle = amp * std::sin(w * *t);
			const double torque = -stiffness * amp * std::sin(w * *t - late * M_PI / 180.0) + steady;
			least = std::min(least, g->step(torque, angle, dt));
			*t += dt;
		}
		return least;
	};
	double t = 0.0;
	{
		Guard g(wrist());
		check(g.share() == 1.0 && g.measure() == 0.0 && g.bouts() == 0, "at the start: all of the channel");
		// the pipe: 26 Nm/rad, 60 degrees late, at 11.7 Hz. At 10 mrad it puts in 80 mW: under the threshold.
		check(swing(&g, 1000, 11.7, 0.010, 26.0, 60.0, 0.0, &t) == 1.0 && g.bouts() == 0, "a stiff spring 60 degrees late, a swing of 10 mrad: left alone");
		// at 50 mrad (the swing that ran away was 68) it is 2 W
		double least = swing(&g, 100, 11.7, 0.050, 26.0, 60.0, 0.0, &t);
		printf("       a spring of 26 Nm/rad 60 degrees late, 50 mrad at 11.7 Hz: share %.2f after 0.2 s\n", g.share());
		check(least < 0.6 && g.bouts() == 1, "the same at 50 mrad: held back within 0.2 s");
		least = swing(&g, 400, 11.7, 0.050, 26.0, 60.0, 0.0, &t);
		check(near(least, wrist().floor, 1e-9) && g.bouts() == 1, "the swing goes on: down to the floor, one bout");
		// the swing stops: held for `hold`, then back over `back`
		for (int i = 0; i < 400; ++i) g.step(0.0, 0.0, dt);
		check(near(g.share(), wrist().floor, 1e-9), "the swing over: still held back 0.8 s later");
		for (int i = 0; i < 700; ++i) g.step(0.0, 0.0, dt);
		check(g.share() > wrist().floor + 0.1 && g.share() < 1.0, "... on its way back 2.2 s after it (a hold of 1 s once the energy has died away)");
		// it starts again while the share is coming back: the next hold is twice as long
		swing(&g, 250, 11.7, 0.050, 26.0, 60.0, 0.0, &t);
		check(g.bouts() == 2 && near(g.holdTime(), 2.0 * wrist().hold, 1e-9), "the swing again while it comes back: a second bout, and twice the hold");
		for (int i = 0; i < 3500; ++i) g.step(0.0, 0.0, dt);
		check(g.share() == 1.0, "... and all of it again in the end");
		for (int i = 0; i < 5500; ++i) g.step(0.0, 0.0, dt);
		check(near(g.holdTime(), wrist().hold, 1e-9), "ten seconds at all of it: the hold is the first one's again");
	}
	{
		Guard g(wrist());
		check(swing(&g, 1000, 11.7, 0.050, 26.0, 0.0, 0.0, &t) == 1.0 && g.bouts() == 0, "the same spring answering at once: left alone");
		check(swing(&g, 1000, 11.7, 0.050, 26.0, -60.0, 0.0, &t) == 1.0, "... or early (a damper's side of it): left alone");
		check(swing(&g, 1500, 0.5, 0.300, 26.0, 60.0 * 0.5 / 11.7, 0.0, &t) == 1.0, "a slow push and release against it, as late in time: left alone");
		check(swing(&g, 1000, 11.7, 0.050, 0.0, 0.0, 2.0, &t) == 1.0, "a steady 2 Nm on a joint that swings: left alone");
	}
	{
		// a contact's kick: 1 Nm for 60 ms while the joint is thrown 60 mrad one way (0.06 J), then comes back slowly
		Guard g(wrist());
		double angle = 0.0, least = 1.0;
		for (int rep = 0; rep < 5; ++rep) {
			for (int i = 0; i < 30; ++i) { angle += 0.002; least = std::min(least, g.step(1.0, angle, dt)); }
			for (int i = 0; i < 300; ++i) { angle -= 0.0002; least = std::min(least, g.step(0.0, angle, dt)); }
		}
		check(least == 1.0 && g.bouts() == 0, "a kick that throws the joint one way, five times over: left alone");
	}
	{
		// the arm: 8 Nm at 13.7 Hz with the joint's speed, 15 mrad
		Guard g(arm());
		double least = 1.0;
		for (int i = 0; i < 300; ++i) {
			const double w = 2.0 * M_PI * 13.7;
			least = std::min(least, g.step(8.0 * std::cos(w * dt * i), 0.015 * std::sin(w * dt * i), dt));
		}
		check(near(least, arm().floor, 1e-9) && g.bouts() == 1, "the arm's channel pushing a joint along at 13.7 Hz: held back to its floor");
		// the press's slow swing: 4 Nm with the speed at 3.9 Hz, 3 mrad (0.07 W)
		Guard h(arm());
		least = 1.0;
		for (int i = 0; i < 2500; ++i) {
			const double w = 2.0 * M_PI * 3.9;
			least = std::min(least, h.step(4.0 * std::cos(w * dt * i), 0.003 * std::sin(w * dt * i), dt));
		}
		check(least == 1.0, "the press's slow swing (70 mW): left alone");
	}
	{
		// The damping: what a late spring puts into the swing is found and taken out, within the joint's most.
		Guard g(wrist());
		g.setOn(0.0);  // the hold off: the damping alone
		check(g.damping() == 0.0 && g.dampTorque() == 0.0 && g.dampings() == 0, "damping: none at the start");
		swing(&g, 500, 11.7, 0.020, 26.0, 60.0, 0.0, &t);
		// 26 Nm/rad 60 degrees late at 11.7 Hz is 26 sin(60) / (2 pi 11.7) = 0.31 Nm s/rad of negative damping
		printf("       a spring of 26 Nm/rad 60 degrees late, 20 mrad: damping found %.2f Nm s/rad (its negative damping 0.31, times the margin 0.46)\n", g.damping());
		check(g.damping() > 0.40 && g.damping() < 0.52 && g.dampings() == 1 && g.share() == 1.0, "damping: 1.5 times the channel's negative damping, and the share untouched");
		double work = 0.0, mostTorque = 0.0;
		for (int i = 0; i < 500; ++i) {
			const double w = 2.0 * M_PI * 11.7;
			g.step(-26.0 * 0.020 * std::sin(w * t - M_PI / 3.0), 0.020 * std::sin(w * t), dt, true, true);
			work += g.dampTorque() * 0.020 * w * std::cos(w * t) * dt;
			mostTorque = std::max(mostTorque, std::fabs(g.dampTorque()));
			t += dt;
		}
		// the channel puts in 0.31 x (speed rms 1.04)^2 = 0.33 W; the damper takes out 1.5 times that
		printf("       ... its torque: %.2f Nm at most, %.2f J in a second (the channel puts in 0.33)\n", mostTorque, work);
		check(work < -0.40 && work > -0.60 && mostTorque < 0.8, "damping: its torque takes out one and a half times what the channel puts in");
		const double found = g.damping();
		for (int i = 0; i < 2500; ++i) g.step(0.0, 0.0, dt, true, true);
		check(g.damping() > 0.9 * found, "damping: in contact it stays (5 s later)");
		for (int i = 0; i < 2500; ++i) g.step(0.0, 0.0, dt, true, false);
		check(g.damping() < 0.02 * found, "damping: out of contact it is gone within 5 s");
		swing(&g, 500, 11.7, 0.020, 150.0, 60.0, 0.0, &t);
		check(near(g.damping(), wrist().dampMost, 1e-9) && g.dampings() == 2, "damping: a stiffer one: held to the joint's most, 1 Nm s/rad");
		g.setDampMost(0.3);
		check(near(g.damping(), 0.3, 1e-9), "damping: a lower most takes it down at once");
		{
			// a most of 0 (the leader's J8): never damped, never counted as damped, and the hold does not wait for it
			Guard z(wrist());
			z.setDampMost(0.0);
			z.setDampFloor(0.5);
			double tz = 0.0;
			const double share = swing(&z, 1500, 11.7, 0.020, 150.0, 60.0, 0.0, &tz);
			for (int i = 0; i < 200; ++i) z.step(0.0, 0.0, dt, true, true);  // in contact: the floor would come in here
			check(z.damping() == 0.0 && z.dampTorque() == 0.0 && z.dampings() == 0, "damping: a most of 0: none, floor or not, and none counted");
			check(share < 1.0 && z.bouts() >= 1, "damping: a most of 0: the hold acts on the swing it would have damped first");
		}
		g.setDampOn(0.0);
		check(g.damping() == 0.0 && g.dampTorque() == 0.0, "damping: threshold 0: none");
		Guard h(wrist());
		h.setOn(0.0);
		check(swing(&h, 1000, 11.7, 0.050, 26.0, 0.0, 0.0, &t) == 1.0 && h.damping() == 0.0, "damping: a spring on time: none");
		double angle = 0.0;
		for (int rep = 0; rep < 5; ++rep) {
			for (int i = 0; i < 30; ++i) { angle += 0.002; h.step(1.0, angle, dt, true, true); }
			for (int i = 0; i < 300; ++i) { angle -= 0.0002; h.step(0.0, angle, dt, true, true); }
		}
		check(h.damping() == 0.0, "damping: a kick one way, five times over: none");
		Guard a4(arm());
		a4.setOn(0.0);
		for (int i = 0; i < 500; ++i) {
			const double w = 2.0 * M_PI * 13.7;
			a4.step(8.0 * std::cos(w * dt * i), 0.015 * std::sin(w * dt * i), dt, true, true);
		}
		check(near(a4.damping(), arm().dampMost, 1e-9) && std::fabs(a4.dampTorque()) <= arm().dampBound, "damping: the arm's channel pushing J4 along: at the arm's most, the torque within its bound");
	}
	{
		// From the first touch (dampFloor): in contact the damping is at least the floor before any swing has shown.
		check(arm().dampFloor == 0.0 && wrist().dampFloor == 0.0, "the floor: none unless it is set on a joint");
		Guard g(wrist());
		g.setOn(0.0);  // the hold off: the damping alone
		g.setDampFloor(0.5);
		for (int i = 0; i < 500; ++i) g.step(0.0, 0.0, dt, true, false);
		check(g.damping() == 0.0 && g.dampTorque() == 0.0, "the floor: out of contact, none");
		for (int i = 0; i < 4; ++i) g.step(0.0, 0.0, dt, true, true);
		check(g.damping() > 0.0 && g.damping() < 0.5, "the floor: it rises from the first cycles of a contact");
		for (int i = 0; i < 10; ++i) g.step(0.0, 0.0, dt, true, true);
		check(near(g.damping(), 0.5, 1e-9) && g.dampings() == 0 && g.share() == 1.0, "the floor: 0.5 Nm s/rad within 30 ms of the touch; no swing counted, the share untouched");
		// a ring passed through: the joint swings 5 mrad at 12.5 Hz and the channel asks nothing
		double work = 0.0, mostTorque = 0.0;
		for (int i = 0; i < 500; ++i) {
			const double w = 2.0 * M_PI * 12.5;
			g.step(0.0, 0.005 * std::sin(w * dt * i), dt, true, true);
			work += g.dampTorque() * 0.005 * w * std::cos(w * dt * i) * dt;
			mostTorque = std::max(mostTorque, std::fabs(g.dampTorque()));
		}
		// 0.5 x (speed rms 0.278)^2 = 0.039 W, less what the 3 Hz high-pass leaves out
		printf("       the floor, a 5 mrad swing at 12.5 Hz with nothing from the channel: %.3f J taken out in a second, %.2f Nm at most\n", -work, mostTorque);
		check(work < -0.033 && work > -0.040 && mostTorque < 0.22 && near(g.damping(), 0.5, 1e-6), "the floor: a ring passed through is damped at 0.5 Nm s/rad, no more");
		// a slow turn in contact: 0.3 rad at 0.5 Hz (0.94 rad/s at most)
		mostTorque = 0.0;
		for (int i = 0; i < 2000; ++i) {
			g.step(1.5, 0.3 * std::sin(2.0 * M_PI * 0.5 * dt * i), dt, true, true);
			if (i >= 1000) mostTorque = std::max(mostTorque, std::fabs(g.dampTorque()));
			if (i >= 1000 && g.applied() != 1.5) mostTorque = 1e9;
		}
		printf("       ... a slow turn in contact, 0.94 rad/s at 0.5 Hz: %.3f Nm at most from it\n", mostTorque);
		check(mostTorque < 0.09, "the floor: a slow turn in contact gets under 0.09 Nm of it, and a steady 1.5 Nm of the channel passes whole");
		// a swing the floor does not cover: 60 Nm/rad 60 degrees late is 0.71 Nm s/rad of negative damping
		for (int i = 0; i < 500; ++i) {
			const double w = 2.0 * M_PI * 11.7;
			g.step(-60.0 * 0.020 * std::sin(w * dt * i - M_PI / 3.0), 0.020 * std::sin(w * dt * i), dt, true, true);
		}
		check(near(g.damping(), wrist().dampMost, 1e-9) && g.dampings() == 1, "the floor: a swing fed by more than it covers: what is found is added, up to the joint's most");
		for (int i = 0; i < 4000; ++i) g.step(0.0, 0.0, dt, true, false);
		check(g.damping() < 0.02, "the floor: out of contact it is gone within 8 s");
		for (int i = 0; i < 50; ++i) g.step(0.0, 0.0, dt, false, true);
		check(g.damping() < 0.02, "the floor: not linked: none, whatever the contact level");
		for (int i = 0; i < 50; ++i) g.step(0.0, 0.0, dt, true, true);
		check(near(g.damping(), 0.5, 1e-9), "the floor: the next touch: there again");
		g.setDampFloor(0.2);
		check(near(g.damping(), 0.2, 1e-9), "the floor: taken down, the damping goes down with it at once");
		g.setDampFloor(0.0);
		for (int i = 0; i < 50; ++i) g.step(0.0, 0.0, dt, true, true);
		check(g.damping() == 0.0, "the floor: 0: only what a swing shows");
		g.setDampFloor(5.0);
		for (int i = 0; i < 50; ++i) g.step(0.0, 0.0, dt, true, true);
		check(near(g.damping(), wrist().dampMost, 1e-9), "the floor: never over the joint's most");
		g.setDampFloor(0.5);
		g.setDampOn(0.0);
		for (int i = 0; i < 50; ++i) g.step(0.0, 0.0, dt, true, true);
		check(g.damping() == 0.0 && g.dampTorque() == 0.0, "the floor: with the damping switched off (threshold 0), none");
		// out of contact a guard with a floor is the guard without one, cycle for cycle
		Guard with(wrist()), without(wrist());
		with.setDampFloor(0.5);
		bool same = true;
		for (int i = 0; i < 1500; ++i) {
			const double w = 2.0 * M_PI * 11.7;
			const double torque = -26.0 * 0.030 * std::sin(w * dt * i - M_PI / 3.0), angle = 0.030 * std::sin(w * dt * i);
			const double a = with.step(torque, angle, dt, true, false), b = without.step(torque, angle, dt, true, false);
			same = same && a == b && with.damping() == without.damping() && with.dampTorque() == without.dampTorque() && with.applied() == without.applied();
		}
		check(same && with.dampings() == 1, "the floor: out of contact nothing differs from a guard without it (a fed swing, 3 s)");
	}
	{
		// applied(): what is slower than 0.3 Hz is never held back
		Guard g(wrist());
		g.setDampOn(0.0);
		double asked = 0.0, got = 0.0, askedAc = 0.0, gotAc = 0.0;
		int n = 0;
		for (int i = 0; i < 4000; ++i) {
			const double w = 2.0 * M_PI * 11.7;
			const double torque = 2.0 - 26.0 * 0.050 * std::sin(w * t - M_PI / 3.0);
			g.step(torque, 0.050 * std::sin(w * t), dt);
			if (i >= 3000) {
				asked += torque; got += g.applied(); ++n;
				askedAc = std::max(askedAc, std::fabs(torque - 2.0)); gotAc = std::max(gotAc, std::fabs(g.applied() - 2.0));
			}
			t += dt;
		}
		printf("       2 Nm steady with a 1.3 Nm swing fed: share %.2f; applied %.2f Nm steady with %.2f Nm of swing\n", g.share(), got / n, gotAc);
		check(near(g.share(), wrist().floor, 1e-9) && near(got / n, 2.0, 0.03) && near(asked / n, 2.0, 0.03), "the hold: the steady 2 Nm passes whole");
		check(gotAc < 0.25 * askedAc + 0.03, "the hold: ... and the swing's part is down to the floor's share");
		g.setSlowHz(0.0);
		for (int i = 0; i < 500; ++i) {
			const double w = 2.0 * M_PI * 11.7;
			g.step(2.0 - 26.0 * 0.050 * std::sin(w * t - M_PI / 3.0), 0.050 * std::sin(w * t), dt);
			t += dt;
		}
		check(std::fabs(g.applied()) < 0.2 * 3.3 + 0.01, "the hold with no slow part kept: all of the channel at the share");
	}
	{
		Guard g(wrist());
		g.setOn(0.0);
		check(swing(&g, 500, 11.7, 0.050, 26.0, 60.0, 0.0, &t) == 1.0 && g.bouts() == 0, "threshold 0: the guard is off");
		g.setOn(0.05);
		swing(&g, 500, 11.7, 0.050, 26.0, 60.0, 0.0, &t);
		check(g.share() < 0.5, "... and on again");
		g.setOn(0.0);
		check(g.share() == 1.0, "switched off while it holds back: all of the channel at once");
		Guard h(wrist());
		double least = 1.0;
		for (int i = 0; i < 500; ++i) {
			const double w = 2.0 * M_PI * 11.7;
			least = std::min(least, h.step(1.0 * std::cos(w * dt * i), 0.020 * std::sin(w * dt * i), dt, false));
		}
		check(least == 1.0 && h.measure() == 0.0, "not linked: nothing is counted");
		check(h.step(std::nan(""), 0.0, dt) == 1.0 && h.step(1.0, std::nan(""), dt) == 1.0, "not a number: the share as it was");
	}
}

int main(int argc, char** argv) {
	if (argc == 6 && std::strcmp(argv[1], "vib") == 0) {
		return replayVibration(argv[2], argv[3], std::atof(argv[4]), std::atof(argv[5]));
	}
	if (argc == 5) {
		return replay(argv[1], argv[2], std::strcmp(argv[3], "1") == 0, argv[4]);
	}
	if (argc == 7) {
		return replay(argv[1], argv[2], std::strcmp(argv[3], "1") == 0, argv[4], true, std::atof(argv[5]), std::atoi(argv[6]));
	}
	if (argc == 6) {
		return replay(argv[1], argv[2], std::strcmp(argv[3], "1") == 0, argv[4], true, std::atof(argv[5]));
	}
	testTurning();
	testOnset();
	testCalibrationFile();
	testWord();
	testPulse();
	testShape();
	testFast();
	testGrowth();
	testHit();
	testRail();
	testVibration();
	testFeedGuard();
	printf("%d checks, %d failed\n", checks, failures);
	return failures == 0 ? 0 : 1;
}
