/* Offline checks of --live-view (lib/live_view.h), without libbarrett or a
 * robot: rows go through a real TeleopRecorder, its writer thread hands them
 * to the live view, and a socket on 127.0.0.1 receives the packets.
 * Checked: the packet format, one row in `every`, the values, the names and
 * note, that the file is unchanged by the tap, that a full queue drops rows
 * without waiting, and that the loop's side (claim/commit) is the same with
 * and without a tap.
 * Run: devel/lib/wam_teleop/live_view_tests */

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "live_view.h"
#include "teleop_recorder.h"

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

uint16_t get16(const unsigned char* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
uint32_t get32(const unsigned char* p) {
	return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
	       (static_cast<uint32_t>(p[3]) << 24);
}
double getF64(const unsigned char* p) {
	uint64_t u = 0;
	for (int i = 0; i < 8; ++i) u |= static_cast<uint64_t>(p[i]) << (8 * i);
	double v;
	std::memcpy(&v, &u, 8);
	return v;
}
float getF32(const unsigned char* p) {
	const uint32_t u = get32(p);
	float v;
	std::memcpy(&v, &u, 4);
	return v;
}

struct Packet {
	unsigned kind, arm, columns, rows;
	uint32_t sequence, layout, a, b, every;
	double t;
	std::vector<unsigned char> payload;
};

int listen(int port) {
	const int fd = socket(AF_INET, SOCK_DGRAM, 0);
	int size = 4 << 20;
	setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &size, sizeof(size));
	sockaddr_in a;
	std::memset(&a, 0, sizeof(a));
	a.sin_family = AF_INET;
	a.sin_port = htons(static_cast<uint16_t>(port));
	a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	if (bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) != 0) {
		::close(fd);
		return -1;
	}
	return fd;
}

/* Appends what has arrived to out (the socket's buffer is small: drained as the rows come). */
void drain(int fd, std::vector<Packet>* got) {
	std::vector<Packet>& out = *got;
	unsigned char buf[65536];
	for (;;) {
		const ssize_t n = recv(fd, buf, sizeof(buf), MSG_DONTWAIT);
		if (n < 0) break;
		if (n < static_cast<ssize_t>(live_view::HEADER) || get32(buf) != live_view::MAGIC || get16(buf + 4) != 1) {
			check(false, "every packet has the magic number and version 1");
			continue;
		}
		Packet p;
		p.kind = buf[6];
		p.arm = buf[7];
		p.sequence = get32(buf + 8);
		p.layout = get32(buf + 12);
		p.columns = get16(buf + 16);
		p.rows = get16(buf + 18);
		p.a = get32(buf + 20);
		p.b = get32(buf + 24);
		p.every = get32(buf + 28);
		p.t = getF64(buf + 32);
		p.payload.assign(buf + live_view::HEADER, buf + n);
		out.push_back(p);
	}
}

/* The text of one kind, put together from its chunks ("" if incomplete). */
std::string text(const std::vector<Packet>& packets, unsigned kind) {
	std::map<uint32_t, std::string> parts;
	uint32_t total = 0;
	for (size_t i = 0; i < packets.size(); ++i) {
		if (packets[i].kind == kind) {
			parts[packets[i].a] = std::string(packets[i].payload.begin(), packets[i].payload.end());
			total = packets[i].b;
		}
	}
	std::string s;
	for (std::map<uint32_t, std::string>::const_iterator it = parts.begin(); it != parts.end(); ++it) {
		if (it->first != s.size()) return "";
		s += it->second;
	}
	return s.size() == total ? s : "";
}

std::vector<std::string> makeColumns(int n) {
	std::vector<std::string> c;
	c.push_back("t");
	c.push_back("cycle");
	for (int i = 2; i < n; ++i) {
		char name[64];
		snprintf(name, sizeof(name), "some_long_signal_name_%d", i);
		c.push_back(name);
	}
	return c;
}

double value(long row, int column) { return column == 0 ? 1.7e9 + 0.002 * row : (column == 1 ? row : std::sin(0.01 * row * column)); }

void testRows(int port) {
	printf("rows through the recorder to 127.0.0.1:%d\n", port);
	const int fd = listen(port);
	check(fd >= 0, "a socket to receive on");
	if (fd < 0) return;
	const std::vector<std::string> columns = makeColumns(166);  // the leader's width; names over one chunk
	const std::string note = "leader_wam8g --record x --live-view 127.0.0.1:" + std::to_string(port);
	const char* path = "/tmp/live_view_test.tlog";
	const long rows = 3000;
	std::vector<Packet> got;
	{
		live_view::LiveView live("127.0.0.1:" + std::to_string(port), live_view::LEADER, columns, note, 3, 0, 1023);
		TeleopRecorder rec(path, columns, note);
		rec.setTap(&live);
		bool room = true;
		for (long r = 0; r < rows; ++r) {
			double* row = rec.claim();
			room = room && row != NULL;
			if (row == NULL) continue;
			RecorderRow put(row, rec.columns());
			for (size_t c = 0; c < columns.size(); ++c) put.put(value(r, static_cast<int>(c)));
			rec.commit();
			if (r % 10 == 9) {
				usleep(20000);  // 10 rows every 20 ms: 500 Hz
				drain(fd, &got);
			}
		}
		check(room, "the recorder has room");
		rec.close();  // the writer has handed every row over
		usleep(100000);
		drain(fd, &got);
		check(live.dropped() == 0, "nothing dropped at 500 Hz");
		check(live.sent() == static_cast<unsigned long>(rows / 3), "one row in three sent");
		check(live.pinned() != -1, "the sender has started and pinned itself or said it could not");
#ifdef __linux__
		check(live.pinned() > 0, "on Linux the sender is pinned to the CPUs it was given that exist");
#endif
	}
	drain(fd, &got);
	::close(fd);
	long data = 0;
	bool header = true, values = true, order = true, times = true;
	uint32_t lastSeq = 0, layout = 0;
	long lastIndex = -3;
	for (size_t i = 0; i < got.size(); ++i) {
		const Packet& p = got[i];
		header = header && p.arm == live_view::LEADER && p.columns == columns.size() && p.every == 3;
		order = order && p.sequence == lastSeq + 1;
		lastSeq = p.sequence;
		layout = p.layout;
		if (p.kind != live_view::ROWS) continue;
		++data;
		header = header && p.rows == 1 && p.payload.size() == 4 * columns.size() && p.b == 0;
		order = order && static_cast<long>(p.a) == lastIndex + 3;
		lastIndex = p.a;
		times = times && p.t == value(p.a, 0);
		for (size_t c = 1; c < columns.size(); ++c) {
			values = values && getF32(&p.payload[4 * c]) == static_cast<float>(value(p.a, static_cast<int>(c)));
		}
	}
	check(data == rows / 3, "every third row arrives");
	check(header, "header: arm, columns, every, one row a packet, no drops");
	check(order, "sequence numbers without gaps; rows 0, 3, 6, ...");
	check(times, "the header carries t at full precision");
	check(values, "the values arrive as float32");
	std::string names;
	for (size_t c = 0; c < columns.size(); ++c) names += (c ? "," : "") + columns[c];
	check(names.size() > live_view::TEXT_CHUNK, "the names need more than one chunk");
	check(text(got, live_view::NAMES) == names, "the names arrive whole");
	check(text(got, live_view::NOTE) == note, "the note arrives whole");
	check(layout == live_view::fnv1a(names), "layout is the names' FNV-1a");

	// the file is what it would have been without the tap
	std::ifstream f(path, std::ios::binary);
	std::string line;
	std::getline(f, line);
	std::getline(f, line);
	std::getline(f, line);
	std::vector<double> body(columns.size() * rows);
	f.read(reinterpret_cast<char*>(&body[0]), static_cast<std::streamsize>(body.size() * 8));
	check(f.gcount() == static_cast<std::streamsize>(body.size() * 8) && f.peek() == EOF, "the file holds every row");
	bool same = true;
	for (long r = 0; r < rows; ++r) {
		for (size_t c = 0; c < columns.size(); ++c) same = same && body[r * columns.size() + c] == value(r, static_cast<int>(c));
	}
	check(same, "the file's rows are unchanged");
	unlink(path);
}

void testOverflow(int port) {
	printf("a full queue drops rows and does not wait\n");
	const std::vector<std::string> columns = makeColumns(166);
	// nobody listens on this port: the sends go nowhere, nothing waits
	live_view::LiveView live("127.0.0.1:" + std::to_string(port), live_view::FOLLOWER, columns, "follower", 1, 0, 1023, 64);
	std::vector<double> rows(columns.size() * 20000, 0.5);
	const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
	live.take(&rows[0], 20000, columns.size());
	const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
	printf("  20000 rows offered in %.2f ms\n", ms);
	check(ms < 50.0, "take() of 20000 rows returns at once");
	usleep(100000);
	check(live.dropped() > 0, "rows past the queue are dropped and counted");
	check(live.sent() + live.dropped() == 20000, "every row is sent or counted as dropped");
	live.take(&rows[0], 10, columns.size() + 1);  // another width: ignored
	usleep(20000);
	check(live.sent() + live.dropped() == 20000, "rows of another width are ignored");
}

void testAddress() {
	printf("addresses\n");
	std::string host;
	int port = 0;
	check(live_view::splitAddress("10.0.0.5:9870", &host, &port) && host == "10.0.0.5" && port == 9870, "host:port");
	check(!live_view::splitAddress("10.0.0.5", &host, &port), "no port: refused");
	check(!live_view::splitAddress(":9870", &host, &port), "no host: refused");
	check(!live_view::splitAddress("h:70000", &host, &port), "port out of range: refused");
	bool threw = false;
	try {
		live_view::LiveView bad("no-such-host.invalid:9870", live_view::LEADER, makeColumns(3), "");
	} catch (const std::exception&) {
		threw = true;
	}
	check(threw, "an unknown host throws at the start, before any thread");
}

/* The loop's side: claim, fill, commit. The tap is not on this path; the time
 * per row is the same with and without one (a coarse check, reported). */
void testLoopSide(int port) {
	printf("the loop's side with and without the tap\n");
	const std::vector<std::string> columns = makeColumns(166);
	double perRow[2] = {0.0, 0.0};
	for (int withTap = 0; withTap < 2; ++withTap) {
		live_view::LiveView live("127.0.0.1:" + std::to_string(port), live_view::LEADER, columns, "", 3, 0, 1023);
		TeleopRecorder rec("/tmp/live_view_test2.tlog", columns, "");
		if (withTap) rec.setTap(&live);
		double worst = 0.0;
		for (int r = 0; r < 2000; ++r) {
			const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
			double* row = rec.claim();
			if (row != NULL) {
				RecorderRow put(row, rec.columns());
				for (size_t c = 0; c < columns.size(); ++c) put.put(value(r, static_cast<int>(c)));
				rec.commit();
			}
			const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
			perRow[withTap] += us / 2000.0;
			if (us > worst) worst = us;
			usleep(2000);
		}
		rec.close();
		printf("  %s tap: %.3f us a row on average, worst %.1f us\n", withTap ? "with" : "without", perRow[withTap], worst);
	}
	unlink("/tmp/live_view_test2.tlog");
	check(perRow[1] < perRow[0] * 3.0 + 1.0, "the loop's time per row does not grow with the tap");
}

}  // namespace

int main() {
	const int port = 39870 + (getpid() % 1000);
	testAddress();
	testRows(port);
	testOverflow(port + 1);
	testLoopSide(port + 2);
	printf("%d checks, %d failed\n", checks, failures);
	return failures == 0 ? 0 : 1;
}
