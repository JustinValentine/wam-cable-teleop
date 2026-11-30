#pragma once

/* --live-view host:port: a thinned copy of the recording, sent over UDP to a
 * viewer on another computer (teleop-view).
 *
 * Nothing here runs in the control loop. The loop fills the recorder's ring as
 * it always has (teleop_recorder.h); the recorder's writer thread, after
 * writing a batch of rows to the file, hands the same rows to take() before
 * it releases them (TeleopRecorder::setTap). take() keeps one row in `every`,
 * as float32, in a queue of its own; a sender thread at normal priority,
 * pinned away from the control thread's CPU, sends each as one packet with a
 * non-blocking sendto(). A full queue or a refused send drops the row and
 * counts it: neither thread ever waits for the network. Without the option
 * none of this exists. The live view needs --record: it is fed by the
 * recording.
 *
 * Packet, little-endian: a 40-byte header, then the payload.
 *    0  u32  magic 0x57564c54 ("TLVW" as bytes)
 *    4  u16  version, 1
 *    6  u8   kind: 1 rows, 2 column names, 3 note (the program's command line)
 *    7  u8   arm: 0 leader, 1 follower
 *    8  u32  sequence: every packet this sender sent or tried to, from 1
 *   12  u32  layout: FNV-1a of the column names text, to match rows to names
 *   16  u16  columns
 *   18  u16  kind 1: rows in the packet (1); else 0
 *   20  u32  kind 1: the row's index in the recording; else this chunk's offset in the text
 *   24  u32  kind 1: rows this sender has dropped so far; else the text's whole length
 *   28  u32  every: one row in this many is sent
 *   32  f64  kind 1: the row's first column (t, s), at full precision; else 0
 * Payload: kind 1, rows x columns float32; kinds 2 and 3, UTF-8 text (the
 * column names joined by commas, or the note), in chunks of at most 1200
 * bytes. Names and note are sent at the start and once a second after. */

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <pthread.h>
#include <sched.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "teleop_recorder.h"

namespace live_view {

const uint32_t MAGIC = 0x57564c54u;
const uint16_t VERSION = 1;
const size_t HEADER = 40;
const size_t TEXT_CHUNK = 1200;
enum Kind { ROWS = 1, NAMES = 2, NOTE = 3 };
enum Arm { LEADER = 0, FOLLOWER = 1 };

inline uint32_t fnv1a(const std::string& s) {
	uint32_t h = 2166136261u;
	for (size_t i = 0; i < s.size(); ++i) {
		h ^= static_cast<unsigned char>(s[i]);
		h *= 16777619u;
	}
	return h;
}

inline void put16(unsigned char* p, uint16_t v) {
	p[0] = static_cast<unsigned char>(v);
	p[1] = static_cast<unsigned char>(v >> 8);
}
inline void put32(unsigned char* p, uint32_t v) {
	for (int i = 0; i < 4; ++i) p[i] = static_cast<unsigned char>(v >> (8 * i));
}
inline void putF64(unsigned char* p, double v) {
	uint64_t u;
	std::memcpy(&u, &v, 8);
	for (int i = 0; i < 8; ++i) p[i] = static_cast<unsigned char>(u >> (8 * i));
}
inline void putF32(unsigned char* p, float v) {
	uint32_t u;
	std::memcpy(&u, &v, 4);
	put32(p, u);
}

/* "host:port" -> host, port; false if it is not of that form. */
inline bool splitAddress(const std::string& s, std::string* host, int* port) {
	const size_t colon = s.rfind(':');
	if (colon == std::string::npos || colon == 0 || colon + 1 >= s.size()) {
		return false;
	}
	char* end = NULL;
	const long p = std::strtol(s.c_str() + colon + 1, &end, 10);
	if (*end != '\0' || p < 1 || p > 65535) {
		return false;
	}
	*host = s.substr(0, colon);
	*port = static_cast<int>(p);
	return true;
}

class LiveView : public RecorderTap {
public:
	/* address: "host:port" (IPv4 name or number). every: one row in this many
	 * (3: 167 Hz from 500 Hz). cpuFirst..cpuLast: the CPUs the sender may run
	 * on, those of them that exist (none: left unpinned). Throws if the
	 * address cannot be resolved or no socket can be opened. */
	LiveView(const std::string& address, Arm arm, const std::vector<std::string>& columns, const std::string& note,
	         int every = 3, int cpuFirst = 16, int cpuLast = 31, size_t queueRows = 256)
		: arm(arm), width(columns.size()), every(every < 1 ? 1 : every), capacity(queueRows),
		  queue(queueRows * columns.size(), 0.0f), queueT(queueRows, 0.0), queueIndex(queueRows, 0),
		  head(0), tail(0), taken(0), sentRows(0), droppedRows(0), sequence(0), pinnedCpus(-1), stopping(false),
		  fd(-1) {
		if (width == 0 || width > 65535 || capacity == 0) {
			throw std::invalid_argument("live view: needs 1 to 65535 columns and a queue");
		}
		std::string host;
		int port = 0;
		if (!splitAddress(address, &host, &port)) {
			throw std::invalid_argument("live view: '" + address + "' is not host:port");
		}
		addrinfo hints;
		std::memset(&hints, 0, sizeof(hints));
		hints.ai_family = AF_INET;
		hints.ai_socktype = SOCK_DGRAM;
		addrinfo* found = NULL;
		if (getaddrinfo(host.c_str(), NULL, &hints, &found) != 0 || found == NULL) {
			throw std::runtime_error("live view: cannot resolve " + host);
		}
		std::memset(&to, 0, sizeof(to));
		std::memcpy(&to, found->ai_addr, sizeof(sockaddr_in));
		freeaddrinfo(found);
		to.sin_port = htons(static_cast<uint16_t>(port));
		fd = socket(AF_INET, SOCK_DGRAM, 0);
		if (fd < 0) {
			throw std::runtime_error(std::string("live view: no socket: ") + std::strerror(errno));
		}
		for (size_t i = 0; i < columns.size(); ++i) {
			names += (i ? "," : "") + columns[i];
		}
		this->note = note;
		layout = fnv1a(names);
		packet.resize(HEADER + (width * 4 > TEXT_CHUNK ? width * 4 : TEXT_CHUNK));
		this->cpuFirst = cpuFirst;
		this->cpuLast = cpuLast;
		sender = std::thread(&LiveView::run, this);
	}

	~LiveView() {
		stopping = true;
		if (sender.joinable()) {
			sender.join();
		}
		if (fd >= 0) {
			::close(fd);
		}
	}

	/* The recorder's writer thread, never the control loop: rows it has just
	 * taken from its ring. Copies one in `every` into the queue; never waits. */
	virtual void take(const double* rows, size_t count, size_t rowWidth) {
		if (rowWidth != width) {
			return;
		}
		for (size_t r = 0; r < count; ++r) {
			const uint64_t index = taken++;
			if (index % static_cast<uint64_t>(every) != 0) {
				continue;
			}
			const size_t h = head.load(std::memory_order_relaxed);
			if (h - tail.load(std::memory_order_acquire) >= capacity) {
				droppedRows.fetch_add(1, std::memory_order_relaxed);
				continue;
			}
			const double* row = rows + r * width;
			const size_t slot = h % capacity;
			float* out = &queue[slot * width];
			for (size_t c = 0; c < width; ++c) {
				out[c] = static_cast<float>(row[c]);
			}
			queueT[slot] = row[0];
			queueIndex[slot] = index;
			head.store(h + 1, std::memory_order_release);
		}
	}

	unsigned long sent() const { return sentRows.load(std::memory_order_relaxed); }
	unsigned long dropped() const { return droppedRows.load(std::memory_order_relaxed); }
	/* The CPUs the sender was pinned to (0: not pinned; -1: not yet known). */
	int pinned() const { return pinnedCpus.load(std::memory_order_relaxed); }
	uint32_t layoutId() const { return layout; }

private:
	void header(Kind kind, uint16_t rowsInPacket, uint32_t a, uint32_t b, double t) {
		unsigned char* p = &packet[0];
		put32(p, MAGIC);
		put16(p + 4, VERSION);
		p[6] = static_cast<unsigned char>(kind);
		p[7] = static_cast<unsigned char>(arm);
		put32(p + 8, ++sequence);
		put32(p + 12, layout);
		put16(p + 16, static_cast<uint16_t>(width));
		put16(p + 18, rowsInPacket);
		put32(p + 20, a);
		put32(p + 24, b);
		put32(p + 28, static_cast<uint32_t>(every));
		putF64(p + 32, t);
	}

	bool send(size_t length) {
		const ssize_t n = sendto(fd, &packet[0], length, MSG_DONTWAIT, reinterpret_cast<const sockaddr*>(&to),
		                         sizeof(to));
		return n == static_cast<ssize_t>(length);
	}

	void sendText(Kind kind, const std::string& text) {
		size_t offset = 0;
		do {
			const size_t n = text.size() - offset < TEXT_CHUNK ? text.size() - offset : TEXT_CHUNK;
			header(kind, 0, static_cast<uint32_t>(offset), static_cast<uint32_t>(text.size()), 0.0);
			if (n > 0) {
				std::memcpy(&packet[HEADER], text.data() + offset, n);
			}
			send(HEADER + n);
			offset += n;
		} while (offset < text.size());
	}

	void pin() {
		int count = 0;
#ifdef __linux__
		cpu_set_t set;
		CPU_ZERO(&set);
		const long online = sysconf(_SC_NPROCESSORS_ONLN);
		for (int c = cpuFirst; c <= cpuLast && c < online && c < CPU_SETSIZE; ++c) {
			if (c >= 0) {
				CPU_SET(c, &set);
				++count;
			}
		}
		if (count > 0 && pthread_setaffinity_np(pthread_self(), sizeof(set), &set) != 0) {
			count = 0;
		}
#endif
		pinnedCpus.store(count, std::memory_order_relaxed);
		// Whatever the thread that made it was, the sender is not real-time.
		sched_param normal;
		std::memset(&normal, 0, sizeof(normal));
		pthread_setschedparam(pthread_self(), SCHED_OTHER, &normal);
	}

	void run() {
		pin();
		std::chrono::steady_clock::time_point lastText;
		bool textSent = false;
		while (!stopping.load()) {
			const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
			if (!textSent || now - lastText >= std::chrono::seconds(1)) {
				sendText(NAMES, names);
				sendText(NOTE, note);
				lastText = now;
				textSent = true;
			}
			bool any = false;
			for (;;) {
				const size_t t = tail.load(std::memory_order_relaxed);
				if (t == head.load(std::memory_order_acquire)) {
					break;
				}
				const size_t slot = t % capacity;
				header(ROWS, 1, static_cast<uint32_t>(queueIndex[slot]),
				       static_cast<uint32_t>(droppedRows.load(std::memory_order_relaxed)), queueT[slot]);
				const float* row = &queue[slot * width];
				for (size_t c = 0; c < width; ++c) {
					putF32(&packet[HEADER + 4 * c], row[c]);
				}
				tail.store(t + 1, std::memory_order_release);
				if (send(HEADER + 4 * width)) {
					sentRows.fetch_add(1, std::memory_order_relaxed);
				} else {
					droppedRows.fetch_add(1, std::memory_order_relaxed);
				}
				any = true;
			}
			if (!any) {
				usleep(2000);
			}
		}
	}

	const Arm arm;
	const size_t width;
	const int every;
	const size_t capacity;
	std::vector<float> queue;
	std::vector<double> queueT;
	std::vector<uint64_t> queueIndex;
	std::atomic<size_t> head, tail;
	uint64_t taken;  // the writer thread's alone
	std::atomic<unsigned long> sentRows, droppedRows;
	uint32_t sequence;  // the sender's alone
	std::atomic<int> pinnedCpus;
	std::atomic<bool> stopping;
	int fd;
	sockaddr_in to;
	std::string names, note;
	uint32_t layout;
	int cpuFirst, cpuLast;
	std::vector<unsigned char> packet;
	std::thread sender;

	LiveView(const LiveView&);
	LiveView& operator=(const LiveView&);
};

}  // namespace live_view
