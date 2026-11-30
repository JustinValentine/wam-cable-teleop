#pragma once

/* What leader_wam8g.cpp and follower.cpp share outside the control loop: the
 * shared command-line options, the recording's
 * file, and the thread that prints what the loop no longer prints itself. */

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iostream>
#include <functional>
#include <new>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "estimator_core.h"

namespace teleop_app {

/* The options both programs take. */
struct Options {
	std::string record;     // --record <file or directory>: the loop's own recording ("" none)
	bool ros;               // --no-ros clears it: no ROS at all (no roscore needed)
	bool rosState;          // --no-ros-state clears it: no joint_states/gravity publisher thread
	int rtPriority;         // --rt-priority n: SCHED_FIFO priority if the loop is not real-time (0: leave)
	int rtCpu;              // --rt-cpu n: pin the control thread (-1: no)
	bool ageReference;      // --reference age|hold
	bool matched;           // --estimator matched|legacy
	double estimatorHp, estimatorLp;  // --estimator-filter hp,lp (rad/s)
	double kiScale;         // --ki-scale s: J1-J4 integral gain times s
	bool quietStart;        // --quiet-start: the start-up description to a file (QuietStart)
	std::string liveView;   // --live-view host:port: a thinned copy of the recording to a viewer ("" none)
	int liveViewEvery;      // --live-view-every n: one row in n (default 3: 167 Hz)
	int liveViewCpuFirst, liveViewCpuLast;  // --live-view-cpus a-b: the sender's CPUs (default 16-31)
	Options()
		: ros(true), rosState(true), rtPriority(50), rtCpu(-1), ageReference(false), matched(false),
		  estimatorHp(25.0), estimatorLp(50.0), kiScale(1.0), quietStart(false), liveViewEvery(3),
		  liveViewCpuFirst(16), liveViewCpuLast(31) {}
};

inline const char* usage() {
	return "  --record path  write one row per control cycle to path (a directory: a new\n"
	       "           teleop_<time>_<arm>.tlog in it), from the control loop, without ROS;\n"
	       "           scripts/teleop_log.py reads it\n"
	       "  --no-ros-state  do not publish joint_states and gravity (the ROS recording's source:\n"
	       "           a 500 Hz thread that takes the control loop's lock); use with --record\n"
	       "  --no-ros  no ROS at all, no roscore needed ('c' and 'p' still reach the other arm,\n"
	       "           through the link); not with --hand\n"
	       "  --rt-priority n  SCHED_FIFO priority for the control thread when the library left it\n"
	       "           non-real-time (the legacy library does), default 50; 0 leaves it alone\n"
	       "  --rt-cpu n  pin the control thread to CPU n (default: not pinned)\n"
	       "  --reference age|hold  age: advance the other arm's position by each packet's age\n"
	       "           (both programs on one computer); hold (default): as before\n"
	       "  --estimator matched|legacy  matched: the external-torque estimate with the commanded\n"
	       "           torque filtered like the model's acceleration; legacy (default): as before\n"
	       "  --estimator-filter hp,lp  the matched estimate's two corner frequencies in rad/s\n"
	       "           (default 25,50: the acceleration filter the legacy estimate uses)\n"
	       "  --quiet-start  the description of the settings printed at the start goes to a file beside\n"
	       "           the recording (<recording>_start.txt; without --record /tmp/<program>_start.txt);\n"
	       "           the terminal gets a line saying where, and any line of it that warns\n"
	       "  --ki-scale s  the position controller's integral gain on J1-J4 times s (0 to 1),\n"
	       "           default 1\n"
	       "  --live-view host:port  send a thinned copy of the recording over UDP to a viewer\n"
	       "           (teleop-view) on another computer; needs --record. Sent by a normal-priority\n"
	       "           thread from the recorder's writer thread, never from the loop (lib/live_view.h)\n"
	       "  --live-view-every n  one row in n (default 3: 167 Hz)\n"
	       "  --live-view-cpus a-b  the CPUs its sender may run on (default 16-31)\n";
}

inline bool parseNumber(const char* s, double* v) {
	char* end = NULL;
	const double x = std::strtod(s, &end);
	if (end == s || *end != '\0' || x != x) {
		return false;
	}
	*v = x;
	return true;
}

/* One number, used for all n values, or n comma-separated ones, each from lo
 * to hi. */
inline bool parseList(const char* s, int n, double lo, double hi, double* out) {
	if (s == NULL) {
		return false;
	}
	double v[8];
	int count = 0;
	const char* p = s;
	for (;;) {
		char* end = NULL;
		const double x = std::strtod(p, &end);
		if (end == p || !(x >= lo && x <= hi) || count == n || count == 8) {
			return false;
		}
		v[count++] = x;
		if (*end == '\0') {
			break;
		}
		if (*end != ',') {
			return false;
		}
		p = end + 1;
	}
	if (count != 1 && count != n) {
		return false;
	}
	for (int i = 0; i < n; ++i) {
		out[i] = v[count == 1 ? 0 : i];
	}
	return true;
}

/* 1: argv[*i] was one of these options and is consumed (with its value);
 * 0: it is not one of them; -1: it is, with a bad or missing value (a message
 * is printed). */
inline int parse(int argc, char** argv, int* i, Options* o, const char* program) {
	const std::string a(argv[*i]);
	const char* value = (*i + 1 < argc) ? argv[*i + 1] : NULL;
	double x = 0.0;
	if (a == "--no-ros") {
		o->ros = false;
		o->rosState = false;
		return 1;
	}
	if (a == "--no-ros-state") {
		o->rosState = false;
		return 1;
	}
	if (a == "--quiet-start") {
		o->quietStart = true;
		return 1;
	}
	if (a == "--record") {
		if (value == NULL || value[0] == '\0' || value[0] == '-') {
			printf("%s: --record takes a file or a directory.\n", program);
			return -1;
		}
		o->record = value;
	} else if (a == "--rt-priority") {
		if (value == NULL || !parseNumber(value, &x) || x < 0 || x > 90 || x != static_cast<int>(x)) {
			printf("%s: --rt-priority takes 0 (leave the thread alone) to 90.\n", program);
			return -1;
		}
		o->rtPriority = static_cast<int>(x);
	} else if (a == "--rt-cpu") {
		const long cpus = sysconf(_SC_NPROCESSORS_CONF);
		if (value == NULL || !parseNumber(value, &x) || x < -1 || x >= cpus || x != static_cast<int>(x)) {
			printf("%s: --rt-cpu takes a CPU number from 0 to %ld (-1: not pinned).\n", program, cpus - 1);
			return -1;
		}
		o->rtCpu = static_cast<int>(x);
	} else if (a == "--reference") {
		const std::string v(value ? value : "");
		if (v != "age" && v != "hold") {
			printf("%s: --reference takes age or hold.\n", program);
			return -1;
		}
		o->ageReference = (v == "age");
	} else if (a == "--estimator") {
		const std::string v(value ? value : "");
		if (v != "matched" && v != "legacy") {
			printf("%s: --estimator takes matched or legacy.\n", program);
			return -1;
		}
		o->matched = (v == "matched");
	} else if (a == "--estimator-filter") {
		const std::string v(value ? value : "");
		const size_t comma = v.find(',');
		double hp = 0.0, lp = 0.0;
		if (comma == std::string::npos || !parseNumber(v.substr(0, comma).c_str(), &hp) ||
		    !parseNumber(v.substr(comma + 1).c_str(), &lp) || !estimator::validCorners(hp, lp)) {
			printf("%s: --estimator-filter takes two corner frequencies in rad/s, 5 to 400, e.g. 25,50.\n", program);
			return -1;
		}
		o->estimatorHp = hp;
		o->estimatorLp = lp;
	} else if (a == "--live-view") {
		const std::string v(value ? value : "");
		const size_t colon = v.rfind(':');
		if (colon == std::string::npos || colon == 0 || !parseNumber(v.substr(colon + 1).c_str(), &x) || x < 1 ||
		    x > 65535 || x != static_cast<int>(x)) {
			printf("%s: --live-view takes host:port, e.g. 192.168.1.20:9870.\n", program);
			return -1;
		}
		o->liveView = v;
	} else if (a == "--live-view-every") {
		if (value == NULL || !parseNumber(value, &x) || x < 1 || x > 500 || x != static_cast<int>(x)) {
			printf("%s: --live-view-every takes 1 to 500.\n", program);
			return -1;
		}
		o->liveViewEvery = static_cast<int>(x);
	} else if (a == "--live-view-cpus") {
		const std::string v(value ? value : "");
		const size_t dash = v.find('-');
		double lo = 0.0, hi = 0.0;
		if (dash == std::string::npos || !parseNumber(v.substr(0, dash).c_str(), &lo) ||
		    !parseNumber(v.substr(dash + 1).c_str(), &hi) || lo < 0 || hi < lo || hi > 1023 ||
		    lo != static_cast<int>(lo) || hi != static_cast<int>(hi)) {
			printf("%s: --live-view-cpus takes a range of CPU numbers, e.g. 16-31.\n", program);
			return -1;
		}
		o->liveViewCpuFirst = static_cast<int>(lo);
		o->liveViewCpuLast = static_cast<int>(hi);
	} else if (a == "--ki-scale") {
		if (value == NULL || !parseNumber(value, &x) || x < 0.0 || x > 1.0) {
			printf("%s: --ki-scale takes 0 to 1.\n", program);
			return -1;
		}
		o->kiScale = x;
	} else {
		return 0;
	}
	++*i;
	return 1;
}

inline void print(const Options& o) {
	printf("Control thread: SCHED_FIFO %d if the library left it non-real-time%s",
	       o.rtPriority, o.rtPriority == 0 ? " (0: left alone)" : "");
	if (o.rtCpu >= 0) {
		printf(", pinned to CPU %d\n", o.rtCpu);
	} else {
		printf(", not pinned\n");
	}
	printf("Reference: %s\n", o.ageReference ? "age (the other arm's position advanced by each packet's age)"
	                                         : "hold (advanced only in cycles without a new packet)");
	if (o.matched) {
		printf("Estimator: matched (commanded torque and model through the acceleration's filter, %.0f and %.0f rad/s)\n",
		       o.estimatorHp, o.estimatorLp);
	} else {
		printf("Estimator: legacy (commanded torque minus model, unfiltered)\n");
	}
	if (o.kiScale != 1.0) {
		printf("Integral gain on J1-J4: times %.2f\n", o.kiScale);
	}
	printf("ROS: %s\n", !o.ros ? "off" : (o.rosState ? "on (joint_states and gravity published at 500 Hz)"
	                                                : "on for the mode and the hand only (no state publisher)"));
}

/* The recording's file: path itself, or, when path is a directory (or ends
 * with '/'), a new file named after the time and the arm in it. */
inline std::string recordFile(const std::string& path, const char* arm) {
	struct stat st;
	const bool directory = (!path.empty() && path[path.size() - 1] == '/') ||
	                       (stat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode));
	if (!directory) {
		return path;
	}
	char stamp[32];
	const std::time_t now = std::time(NULL);
	struct tm local;
	localtime_r(&now, &local);
	std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &local);
	std::string out(path);
	if (out[out.size() - 1] != '/') {
		out += '/';
	}
	return out + "teleop_" + stamp + "_" + arm + ".tlog";
}

/* printf into a string. */
inline std::string text(const char* format, ...) __attribute__((format(printf, 1, 2)));
inline std::string text(const char* format, ...) {
	char buffer[1536];
	va_list arguments;
	va_start(arguments, format);
	std::vsnprintf(buffer, sizeof(buffer), format, arguments);
	va_end(arguments);
	return buffer;
}

/* --quiet-start: what a program prints from begin() to end() (its settings,
 * gains, files) goes to a file instead of the terminal, whose pane is half a
 * screen wide and wraps every long line: the two arm programs
 * printed 70 and 90 such lines before the first prompt. end() puts the
 * terminal back and prints where the file is, and every line of it that
 * warns (WARN_WORDS), so nothing that asks for attention is hidden. Nothing
 * between begin() and end() may wait for input. Off: begin() and end() do
 * nothing.
 *
 * The same file then takes the long form of what the program says while it
 * runs and when it ends (say()): the terminal gets one short line, or none,
 * and the whole of it is in the file. Without --quiet-start the long form
 * goes to the terminal, as it always did. */
class QuietStart {
public:
	QuietStart() : saved(-1), on(false), wrote(false) {}
	~QuietStart() { end(); }

	static std::string fileFor(const std::string& record, const char* program) {
		if (record.empty()) {
			return std::string("/tmp/") + program + "_start.txt";
		}
		const std::string tail(".tlog");
		if (record.size() > tail.size() && record.compare(record.size() - tail.size(), tail.size(), tail) == 0) {
			return record.substr(0, record.size() - tail.size()) + "_start.txt";
		}
		return record + "_start.txt";
	}

	/* The terminal's output to `file` from now on; false (and nothing done) if it cannot be opened. */
	bool begin(bool enabled, const std::string& file) {
		if (!enabled || on) {
			return false;
		}
		const int fd = ::open(file.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
		if (fd < 0) {
			printf("--quiet-start: %s cannot be written; the settings are printed here.\n", file.c_str());
			return false;
		}
		std::cout.flush();
		fflush(stdout);
		saved = ::dup(STDOUT_FILENO);
		if (saved < 0 || ::dup2(fd, STDOUT_FILENO) < 0) {
			::close(fd);
			if (saved >= 0) {
				::close(saved);
			}
			saved = -1;
			return false;
		}
		::close(fd);
		path = file;
		on = true;
		wrote = true;
		return true;
	}

	/* The file is in use (--quiet-start): the terminal is kept brief. */
	bool brief() const { return wrote; }

	/* One thing to tell, each form a line or lines ending with a newline:
	 * with the file, `shortText` on the terminal (nothing if it is empty)
	 * and `fullText` in the file; without it, fullText on the terminal.
	 * atPrompt: it comes while the prompt waits (a new line first, the prompt
	 * again after). From any thread, before begin() or after end(). */
	void say(const std::string& shortText, const std::string& fullText, bool atPrompt = false) const {
		const std::string& shown = wrote ? shortText : fullText;
		if (wrote) {
			if (FILE* f = std::fopen(path.c_str(), "a")) {
				std::fputs(fullText.c_str(), f);
				std::fclose(f);
			}
		}
		if (!shown.empty()) {
			if (atPrompt) {
				std::fputs("\n", stdout);
			}
			std::fputs(shown.c_str(), stdout);
			if (atPrompt) {
				std::fputs(">>> ", stdout);
			}
			fflush(stdout);
		}
	}

	/* The terminal back; the file's place and its warning lines on it. */
	void end() {
		if (!on) {
			return;
		}
		std::cout.flush();
		fflush(stdout);
		::dup2(saved, STDOUT_FILENO);
		::close(saved);
		saved = -1;
		on = false;
		std::ifstream in(path.c_str());
		std::string line;
		std::vector<std::string> warn;
		static const char* const WARN_WORDS[] = {"NOT ", "WARN", "Warn", "Note", "not found", "cannot", "FAIL", "fail",
		                                         "ignored", "rror", "used instead"};
		int lines = 0;
		while (std::getline(in, line)) {
			++lines;
			for (const char* w : WARN_WORDS) {
				if (line.find(w) != std::string::npos) {
					warn.push_back(line);
					break;
				}
			}
		}
		printf("Settings: %d lines saved ('wam settings' shows them).\n", lines);
		for (const std::string& l : warn) {
			printf("%s\n", l.c_str());
		}
		fflush(stdout);
	}

private:
	int saved;
	bool on, wrote;
	std::string path;
};

/* An object built later, or never, in place (no heap: the systems hold
 * fixed-size Eigen vectors, which a plain new may misalign). */
template <typename T>
class Lazy {
public:
	Lazy() : p(NULL) {}
	~Lazy() { reset(); }
	template <typename... A>
	T* emplace(A&&... a) {
		reset();
		p = new (static_cast<void*>(&storage)) T(std::forward<A>(a)...);
		return p;
	}
	void reset() {
		if (p != NULL) {
			p->~T();
			p = NULL;
		}
	}
	T* operator->() { return p; }
	T* get() { return p; }
	explicit operator bool() const { return p != NULL; }

private:
	typename std::aligned_storage<sizeof(T), 64>::type storage;
	T* p;
	Lazy(const Lazy&);
	Lazy& operator=(const Lazy&);
};

/* Calls poll() ten times a second on a normal thread: what the control loop
 * used to print itself (a lost link), and what it now reports through
 * counters (a mode taken from the other arm, the recording's state). */
class Watch {
public:
	explicit Watch(const std::function<void()>& poll) : poll(poll), stopping(false), thread(&Watch::run, this) {}
	~Watch() { stop(); }
	void stop() {
		stopping = true;
		if (thread.joinable()) {
			thread.join();
		}
	}

private:
	void run() {
		while (!stopping) {
			poll();
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
		}
	}
	const std::function<void()> poll;
	std::atomic<bool> stopping;
	std::thread thread;
};

}  // namespace teleop_app
