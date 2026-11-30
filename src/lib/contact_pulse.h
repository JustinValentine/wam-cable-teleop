#pragma once

/* A transient on the leader's wrist at the moment the follower's gripper
 * touches something (follower --contact-onset, key o; leader --contact-pulse,
 * key o). No libbarrett in here: test/test_contact_pulse.cpp.
 *
 * Why. What the hand takes for a hard surface is decided in the first tens
 * of milliseconds of a contact, and no closed loop with this pair's delays
 * settles one in under 25-30 ms; as run the leader's motors give a tenth to
 * two fifths of the contact's torque in the first 30 ms. The haptics
 * literature fills that window open loop: at the contact event a short,
 * pre-shaped force scaled with the speed of approach (Okamura et al. 2001;
 * Kuchenbecker, Fiene and Niemeyer 2006: decaying sinusoids of tens of
 * milliseconds moved soft virtual walls from "foam" to "wood").
 *
 * Here. The follower marks the contact (ft_core::ContactOnset: a median 10 ms
 * after it) and sends, in the packet header's spare word beside the contact
 * level, a counter, the approach speed and the contact force's direction as
 * torques on its wrist joints. The leader plays
 *
 *     tau_k(t) = A e_k  exp(-t / DECAY) sin(2 pi HZ t) / peak,   0 <= t < LENGTH
 *     A = min(most, max(least, gain x speed))
 *
 * (least, setLeast(), 0 unless set: a contact made slowly, or through
 * something held, has little speed and little that is sharp left in the
 * force. With a pipe held, the touches on a hole's rim were 4
 * to 9 N, rose over 30 ms and more, and 22 of their 23 pulses were under 0.4
 * Nm, most under 0.25: not felt. With a least every contact that is marked
 * gives a tick of at least that size; its bounds are the most's.)
 *
 * on J6-J8, the wrist motors: they sit in the hand, 7 cm from the handle,
 * behind no cable, and the wrist is not in J1-J4's force loop, so the pulse
 * meets neither the arm's 30-60 Hz cable modes nor the hand-torque estimate.
 * e is the contact's direction mapped as the wrist's force channel maps it
 * (equal work on both wrists); the part of a contact that puts no torque on
 * the wrist (a push along the tool's axis) is played on J7, with a fixed
 * sign: the burst is then a tick in the handle, not a direction.
 *
 * The shape can be changed while running (setShape(); the leader's key o):
 * HZ from 60 to 125, DECAY from 3 to 12 ms, and a lead of 0 to 90 degrees on
 * the sine, sin(2 pi HZ t + lead). As it started out (60 Hz, 12 ms, no lead)
 * the first sample is 0 and the largest one comes 4 ms in; on the arms
 * (96 pulses at 0.5 Nm) the wrist then answered with one shove of
 * 8 mrad per Nm, not with a vibration. A higher HZ and a shorter DECAY put
 * the same peak into less impulse (a tick, not a shove); a lead of 90 degrees
 * makes the first sample the largest. 125 Hz is four samples a cycle at
 * 500 Hz: nothing faster keeps its shape. 60 Hz is the floor because the arms
 * and the wrist loop ring below it. What is set applies from the next pulse.
 *
 * Bounds. A never above the most for the shape, mostFor(): 0.8 Nm (what the
 * wrist's force channel may apply), and no more impulse than the first shape
 * has at 0.5 Nm, neither absolute, sum |tau| T (5.0 mNm s at 500 Hz), nor net,
 * |sum tau T| (1.7 mNm s: what shoves the wrist). For the first shape that is
 * 0.5 Nm, as before. One pulse of LENGTH; none within REFRACT of
 * the last one's start; none unless both arms are linked, the link is alive
 * and the packet that carries the new count is fresh, as was the one before
 * it; the first count after a link, after a gap in the packets, or after the
 * follower starts sending onsets only sets the count. It follows the 4C mode like the
 * wrist's force channel. The pulse is cut off the cycle any of that fails.
 *
 * The spare word, low bit first (a leader or follower without this reads or
 * writes only the level; both programs must be this build before the follower
 * sends more):
 *     0-9    the contact level x 1000 (0..1000)
 *     10-13  the onset count: 0 while no onsets are sent, else 1..15, going
 *            round (so switching the sending on or off is not itself a new count)
 *     14-19  the approach speed, cm/s (0..63)
 *     20-31  the direction on the follower's J5, J6, J7: three numbers -7..7
 *            (sevenths; two's complement in 4 bits) */

#include <atomic>
#include <cmath>
#include <cstdint>

namespace contact_pulse {

struct Word {
	double level;       // 0..1
	unsigned count;     // 0: no onsets sent; 1..15: the onset count, going round
	double speed;       // m/s, 0..0.63
	double wrist[3];    // each -1..1: the follower's J5, J6, J7
	Word() : level(0.0), count(0), speed(0.0) { wrist[0] = wrist[1] = wrist[2] = 0.0; }
};

/* The count to send for the n-th onset: 1..15, going round. */
inline unsigned countFor(unsigned long onsets) { return 1u + static_cast<unsigned>(onsets % 15ul); }

/* The level alone, as it was before the onsets (an older leader reads any
 * word of 1000 or more as a full level). */
inline uint32_t packLevel(double level) {
	const double l = level < 0.0 ? 0.0 : (level > 1.0 ? 1.0 : level);
	return static_cast<uint32_t>(1000.0 * l + 0.5);
}

inline uint32_t pack(const Word& w) {
	uint32_t out = packLevel(w.level);
	out |= (w.count & 15u) << 10;
	const double cm = 100.0 * (w.speed < 0.0 ? 0.0 : w.speed) + 0.5;
	out |= (cm > 63.0 ? 63u : static_cast<uint32_t>(cm)) << 14;
	for (int k = 0; k < 3; ++k) {
		const double v = w.wrist[k] < -1.0 ? -1.0 : (w.wrist[k] > 1.0 ? 1.0 : w.wrist[k]);
		const int q = static_cast<int>(std::floor(7.0 * v + 0.5));
		out |= (static_cast<uint32_t>(q) & 15u) << (20 + 4 * k);
	}
	return out;
}

inline Word unpack(uint32_t word) {
	Word w;
	const uint32_t level = word & 1023u;
	w.level = level >= 1000u ? 1.0 : level / 1000.0;
	w.count = (word >> 10) & 15u;
	w.speed = 0.01 * ((word >> 14) & 63u);
	for (int k = 0; k < 3; ++k) {
		const int q = static_cast<int>((word >> (20 + 4 * k)) & 15u);
		w.wrist[k] = (q >= 8 ? q - 16 : q) / 7.0;
	}
	return w;
}

/* The pulse itself, on three wrist joints. Control thread only, except the
 * setters. */
class Pulse {
public:
	static double most() { return 0.5; }          // Nm on a wrist joint with the shape as it starts out, whatever is asked
	static double gainMost() { return 3.0; }      // Nm per m/s
	static constexpr double HZ = 60.0;            // above the arms' 30-43 Hz modes and the wrist loop's 52-53 Hz ring
	static constexpr double DECAY = 0.012;        // s
	static constexpr double LENGTH = 0.040;       // s
	static constexpr double REFRACT = 0.25;       // s between two pulses' starts
	static constexpr double FRESH = 0.010;        // s: an onset older than this on arrival is not played
	/* What setShape() takes: HZ and DECAY above are where it starts. */
	static double hzLeast() { return 60.0; }
	static double hzMost() { return 125.0; }      // four samples a cycle at 500 Hz
	static double decayLeast() { return 0.003; }  // s
	static double decayMost() { return 0.012; }   // s
	static double leadMost() { return 90.0; }     // degrees: the first sample is then the largest
	static double peakMost() { return 0.8; }      // Nm on a wrist joint, whatever the shape (the wrist force channel's own limit)

	Pulse() : gain(0.0), cap(0.4), least(0.0), hz(HZ), decay(DECAY), lead(0.0), haveCount(false), lastCount(0), cycle(-1), sinceStart(1e9), sinceFresh(1e9),
	          peakPeriod(0.0), peakValue(1.0), peakHz(HZ), peakDecay(DECAY), peakLead(0.0), playHz(HZ), playDecay(DECAY), playLead(0.0),
	          played(0), dropped(0) {
		amp[0] = amp[1] = amp[2] = 0.0;
		out[0] = out[1] = out[2] = 0.0;
		fallback[0] = 0.0;
		fallback[1] = 1.0;  // J7
		fallback[2] = 0.0;
	}

	/* Nm per m/s of approach speed, 0: off; and the most a joint gets, Nm.
	 * From any thread. */
	void set(double nmPerMetrePerSecond, double mostNm) {
		gain = nmPerMetrePerSecond < 0.0 ? 0.0 : (nmPerMetrePerSecond > gainMost() ? gainMost() : nmPerMetrePerSecond);
		const double limit = mostFor(hz, decay, lead, BOUND_PERIOD);
		cap = mostNm < 0.0 ? 0.0 : (mostNm > limit ? limit : mostNm);
	}
	double getGain() const { return gain; }
	double getCap() const { return cap; }
	/* The least size of a pulse, Nm (all its joints together), whatever the
	 * approach speed; never above the most, which holds it. 0: by the speed
	 * alone, as before. From any thread. */
	void setLeast(double nm) { least = nm < 0.0 ? 0.0 : (nm > peakMost() ? peakMost() : nm); }
	double getLeast() const { return least; }

	/* The shape of the pulses that start from now on: Hz, the decay in
	 * seconds and the sine's lead in degrees, each held to its bounds. The
	 * most a joint gets is lowered to what the new shape may have (mostFor()),
	 * never raised. From any thread. */
	void setShape(double hertz, double decaySeconds, double leadDegrees) {
		const double h = hertz < hzLeast() ? hzLeast() : (hertz > hzMost() ? hzMost() : hertz);
		const double d = decaySeconds < decayLeast() ? decayLeast() : (decaySeconds > decayMost() ? decayMost() : decaySeconds);
		const double l = leadDegrees < 0.0 ? 0.0 : (leadDegrees > leadMost() ? leadMost() : leadDegrees);
		const double limit = mostFor(h, d, l * M_PI / 180.0, BOUND_PERIOD);
		if (cap > limit) {
			cap = limit;
		}
		hz = h;
		decay = d;
		lead = l * M_PI / 180.0;
	}
	double getHz() const { return hz; }
	double getDecay() const { return decay; }                     // s
	double getLead() const { return lead * 180.0 / M_PI; }        // degrees
	/* The most the present shape may have on a joint, Nm. */
	double getMost() const { return mostFor(hz, decay, lead, BOUND_PERIOD); }
	bool firstShape() const { return isFirst(hz, decay, lead); }

	/* The shape with these settings at t seconds into the pulse, before it is
	 * scaled to its largest sample. lead in radians. */
	static double wave(double t, double hertz, double decaySeconds, double leadRadians) {
		// without a lead exactly the expression the first build had
		return std::exp(-t / decaySeconds) *
		       (leadRadians != 0.0 ? std::sin(2.0 * M_PI * hertz * t + leadRadians) : std::sin(2.0 * M_PI * hertz * t));
	}
	/* Its largest sample at this period, and the sums of its samples' sizes
	 * and of its samples times the period (s): a pulse of 1 Nm at its largest
	 * sample has the absolute impulse absolute / largest and the net impulse
	 * net / largest. */
	static void measure(double hertz, double decaySeconds, double leadRadians, double period, double* largest, double* absolute,
	                    double* net = NULL) {
		double p = 0.0, a = 0.0, s = 0.0;
		for (double t = 0.0; t < LENGTH; t += period) {
			const double w = wave(t, hertz, decaySeconds, leadRadians);
			const double v = std::fabs(w);
			if (v > p) p = v;
			a += v * period;
			s += w * period;
		}
		*largest = p > 0.0 ? p : 1.0;
		*absolute = a;
		if (net != NULL) {
			*net = s;
		}
	}
	/* The most a joint may get with a shape, Nm: peakMost(), and no more
	 * impulse, absolute or net, than the first shape has at most(). */
	static double mostFor(double hertz, double decaySeconds, double leadRadians, double period) {
		if (isFirst(hertz, decaySeconds, leadRadians)) {
			return most();
		}
		double p0, a0, n0, p, a, n;
		measure(HZ, DECAY, 0.0, period, &p0, &a0, &n0);
		measure(hertz, decaySeconds, leadRadians, period, &p, &a, &n);
		double limit = peakMost();
		const double byAbsolute = a > 0.0 ? most() * (a0 / p0) / (a / p) : limit;
		const double byNet = std::fabs(n) > 0.0 ? most() * std::fabs(n0 / p0) / std::fabs(n / p) : limit;
		limit = byAbsolute < limit ? byAbsolute : limit;
		limit = byNet < limit ? byNet : limit;
		return limit;
	}
	/* The absolute and the net impulse of the largest pulse the first shape may have, Nm s. */
	static double impulseMost(double period) {
		double p0, a0;
		measure(HZ, DECAY, 0.0, period, &p0, &a0);
		return most() * a0 / p0;
	}
	static double netImpulseMost(double period) {
		double p0, a0, n0;
		measure(HZ, DECAY, 0.0, period, &p0, &a0, &n0);
		return most() * std::fabs(n0) / p0;
	}

	/* The shape at t seconds into the pulse, 1 at its largest sample. */
	static double shape(double t, double period) {
		if (t < 0.0 || t >= LENGTH) {
			return 0.0;
		}
		return std::exp(-t / DECAY) * std::sin(2.0 * M_PI * HZ * t) / peak(period);
	}
	/* The largest sample of exp(-t/DECAY) sin(2 pi HZ t) at this period. */
	static double peak(double period) {
		double p = 0.0;
		for (double t = 0.0; t < LENGTH; t += period) {
			const double v = std::fabs(std::exp(-t / DECAY) * std::sin(2.0 * M_PI * HZ * t));
			if (v > p) p = v;
		}
		return p > 0.0 ? p : 1.0;
	}

	/* Once per control cycle.
	 *   word        the follower's spare word, unpacked
	 *   fresh       it came in a new packet this cycle, no older than FRESH
	 *   live        both arms linked, the link alive, this arm not halted
	 *   channel     0..1: the force channels' fade (the 4C mode, the link's fade-in)
	 *   sign[k]     +1 or -1: the follower's wrist joint k on its leader joint
	 *   joint[k]    which of out[0..2] (J6, J7, J8) that leader joint is, or -1
	 * out: Nm on J6, J7, J8 this cycle. */
	const double* step(const Word& word, bool fresh, bool live, double channel, const double* sign, const int* joint,
	                   double period) {
		const double g = gain, limit = cap;
		if (sinceStart < 1e9) {
			sinceStart += period;
		}
		if (sinceFresh < 1e9) {
			sinceFresh += period;
		}
		if (!live) {
			haveCount = false;  // the next count only sets it
			cycle = -1;
			sinceFresh = 1e9;
		} else if (fresh) {
			if (word.count == 0) {
				haveCount = false;  // the follower sends no onsets: the next count only sets it
			} else {
				// a new count is played only if the packet before this one was
				// recent too: after a gap nobody knows how old the onset is
				if (haveCount && word.count != lastCount && sinceFresh <= FRESH && g > 0.0 && channel > 0.0) {
					if (cycle < 0 && sinceStart >= REFRACT) {
						start(word, sign, joint, g, limit);
					} else {
						++dropped;
					}
				}
				lastCount = word.count;
				haveCount = true;
			}
			sinceFresh = 0.0;
		}
		if (g <= 0.0) {
			cycle = -1;  // switched off: at once
		}
		out[0] = out[1] = out[2] = 0.0;
		if (cycle >= 0) {
			if (peakPeriod != period || peakHz != playHz || peakDecay != playDecay || peakLead != playLead) {
				double absolute;
				measure(playHz, playDecay, playLead, period, &peakValue, &absolute);
				peakPeriod = period;
				peakHz = playHz;
				peakDecay = playDecay;
				peakLead = playLead;
			}
			const double t = cycle * period;
			const double s = wave(t, playHz, playDecay, playLead) / peakValue *
			                 (channel < 0.0 ? 0.0 : (channel > 1.0 ? 1.0 : channel));
			for (int k = 0; k < 3; ++k) {
				out[k] = clamp(amp[k] * s, limit);
			}
			++cycle;
			if (cycle * period >= LENGTH) {
				cycle = -1;
			}
		}
		return out;
	}

	bool playing() const { return cycle >= 0; }
	unsigned long playedCount() const { return played; }
	unsigned long droppedCount() const { return dropped; }
	double out[3];

private:
	static double clamp(double x, double limit) { return x > limit ? limit : (x < -limit ? -limit : x); }

	void start(const Word& word, const double* sign, const int* joint, double g, double limit) {
		double e[3] = {0.0, 0.0, 0.0};
		double size = 0.0;
		for (int k = 0; k < 3; ++k) {
			if (joint[k] >= 0 && joint[k] < 3) {
				e[joint[k]] += sign[k] * word.wrist[k];
			}
			size += word.wrist[k] * word.wrist[k];
		}
		size = std::sqrt(size);
		// what of the contact puts no torque on the wrist: on the fallback joint,
		// on the side the contact's own share there already has (added with its
		// fixed sign it cancelled a share of up to a half the other way, and the
		// pulse came out reversed)
		const double rest = size < 1.0 ? 1.0 - size : 0.0;
		double n = 0.0;
		for (int k = 0; k < 3; ++k) {
			e[k] += rest * (e[k] < 0.0 ? -fallback[k] : fallback[k]);
			n += e[k] * e[k];
		}
		n = std::sqrt(n);
		const double bySpeed = g * word.speed, floor = least;
		const double wanted = bySpeed < floor ? floor : bySpeed;  // setLeast()
		const double a = wanted < limit ? wanted : limit;
		for (int k = 0; k < 3; ++k) {
			amp[k] = n > 0.0 ? a * e[k] / n : 0.0;
		}
		// the shape as set now, for the whole of this pulse
		playHz = hz;
		playDecay = decay;
		playLead = lead;
		cycle = 0;
		sinceStart = 0.0;
		++played;
	}

	static bool isFirst(double hertz, double decaySeconds, double leadRadians) {
		return hertz == HZ && decaySeconds == DECAY && leadRadians == 0.0;
	}
	static constexpr double BOUND_PERIOD = 0.002;  // s: the loop's period, for the bound on the most (the setters do not know it)

	std::atomic<double> gain, cap, least;
	std::atomic<double> hz, decay, lead;  // setShape(): Hz, s, radians
	bool haveCount;
	unsigned lastCount;
	int cycle;          // cycles into the pulse, -1: none
	double sinceStart;  // s since the last pulse began
	double sinceFresh;  // s since the last fresh packet
	double peakPeriod, peakValue;           // the largest sample of the shape below at that period
	double peakHz, peakDecay, peakLead;
	double playHz, playDecay, playLead;     // the shape of the pulse that is playing
	double amp[3], fallback[3];
	unsigned long played, dropped;
};

}  // namespace contact_pulse
