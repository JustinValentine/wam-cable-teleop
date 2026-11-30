#pragma once

/* The Barrett force/torque sensor on the follower's CAN bus (puck 8, the
 * legacy library), read from the control loop without ever waiting.
 *
 * ForceTorqueSensor::update() is not used: it sends the request and then
 * spins on the bus until both replies are in, holding the bus lock, for up to
 * a second, and throws if they do not come. In the control loop that is a
 * late cycle every cycle, and a loop that dies (the arm drops out of ACTIVE)
 * the day the sensor's connector does.
 *
 * Here each cycle takes whatever replies have arrived (the library's
 * non-blocking receive) and, once the last request is answered, sends the
 * next one. The replies come back while the loop sleeps, so a reading is one
 * cycle old when it is used and the loop never waits for the sensor. A
 * request left unanswered for TIMEOUT_CYCLES is counted and sent again; the
 * teleop meanwhile does without the sensor (ft_core::Health).
 *
 * The library keeps at most ten unread messages per CAN id and throws, from
 * whoever reads the bus next (the arm's own position read), when an eleventh
 * arrives. So a request is only sent after the replies to the last one were
 * taken, and late replies are always drained.
 *
 * The accelerometer (setAccel, follower --ft-accel). The sensor carries a
 * three-axis accelerometer, read with a request of its own (property A; one
 * reply, three numbers, m/s^2 in the library's scale). It is asked right after
 * the force and torque, so the two readings belong to the same moment, and
 * taken the same way, without waiting. The teleop does not use it: it is
 * recorded, to see whether the gripper's inertia can be taken out of the
 * sensor's torques with it. Because the force and torque are in the control
 * loop and the accelerometer is not, the accelerometer gives way: it is no
 * longer asked for (accelState()) if it stays silent for half a second, or if
 * the force and torque readings stop coming every cycle while it is asked. Off
 * (the default), nothing of it is on the bus. */

#include <atomic>
#include <exception>

#include <barrett/bus/abstract/communications_bus.h>
#include <barrett/products/force_torque_sensor.h>
#include <barrett/products/puck.h>
#include <barrett/thread/abstract/mutex.h>

#include "ft_systems.h"

class BarrettFtSource : public FtSource {
public:
	static const int TIMEOUT_CYCLES = 10;  // 20 ms

	explicit BarrettFtSource(barrett::ForceTorqueSensor* fts)
		: bus(fts->getPuck()->getBus()), id(fts->getPuck()->getId()),
		  propId(barrett::Puck::getPropertyId(barrett::Puck::FT, barrett::Puck::PT_ForceTorque, 0)),
		  accelPropId(barrett::Puck::getPropertyId(barrett::Puck::A, barrett::Puck::PT_ForceTorque, 0)),
		  pending(false), haveForce(false), haveTorque(false), waited(0), timeouts(0), sendErrors(0),
		  busErrors(0) {
		initAccel();
	}
	/* The sensor at puck `id` on `bus`, already awake (test/test_ft_bus.cpp). */
	BarrettFtSource(const barrett::bus::CommunicationsBus& bus, int id)
		: bus(bus), id(id),
		  propId(barrett::Puck::getPropertyId(barrett::Puck::FT, barrett::Puck::PT_ForceTorque, 0)),
		  accelPropId(barrett::Puck::getPropertyId(barrett::Puck::A, barrett::Puck::PT_ForceTorque, 0)),
		  pending(false), haveForce(false), haveTorque(false), waited(0), timeouts(0), sendErrors(0),
		  busErrors(0) {
		initAccel();
	}

	/* The accelerometer. ACCEL_ON: asked every cycle. ACCEL_SILENT: it did not
	 * answer for half a second and is no longer asked. ACCEL_COSTS_FT: the
	 * force and torque readings stopped coming every cycle while it was asked,
	 * and it is no longer asked. */
	enum AccelState { ACCEL_OFF = 0, ACCEL_ON = 1, ACCEL_SILENT = 2, ACCEL_COSTS_FT = 3 };
	static const int ACCEL_SILENT_LIMIT = 25;   // unanswered requests in a row: 0.55 s
	static const int ACCEL_WINDOW = 250;        // cycles (0.5 s) ...
	static const int ACCEL_WINDOW_LEAST = 240;  // ... with at least this many force/torque readings

	/* From any thread. Turning it on again after it gave way tries again. */
	void setAccel(bool on) { accelMode = on ? ACCEL_ON : ACCEL_OFF; }
	AccelState accelState() const { return static_cast<AccelState>(accelMode.load()); }
	unsigned long getAccelReadings() const { return accelReadings; }
	unsigned long getAccelTimeouts() const { return accelTimeouts; }

	virtual bool poll(double* force, double* torque) {
		bool fresh = false;
		try {
			BARRETT_SCOPED_LOCK(bus.getMutex());
			barrett::ForceTorqueSensor::ForceParser::result_type f;
			barrett::ForceTorqueSensor::TorqueParser::result_type t;
			// Every reply that has arrived; the newest of each is kept.
			for (int i = 0; i < DRAIN_LIMIT; ++i) {
				const int ret = barrett::Puck::receiveGetPropertyReply<barrett::ForceTorqueSensor::ForceParser>(
						bus, id, propId, &f, false, true);
				if (ret == 0) {
					for (int k = 0; k < 3; ++k) lastForce[k] = f[k];
					haveForce = true;
				} else if (ret > 0) {  // 1: none waiting; else a bus error
					if (ret != 1) busErrors = busErrors + 1;
					break;
				}  // < 0: a malformed reply, dropped
			}
			for (int i = 0; i < DRAIN_LIMIT; ++i) {
				const int ret = barrett::Puck::receiveGetPropertyReply<barrett::ForceTorqueSensor::TorqueParser>(
						bus, id, propId, &t, false, true);
				if (ret == 0) {
					for (int k = 0; k < 3; ++k) lastTorque[k] = t[k];
					haveTorque = true;
				} else if (ret > 0) {
					if (ret != 1) busErrors = busErrors + 1;
					break;
				}
			}
			if (pending && haveForce && haveTorque) {
				for (int k = 0; k < 3; ++k) {
					force[k] = lastForce[k];
					torque[k] = lastTorque[k];
				}
				fresh = true;
				pending = false;
			} else if (pending && ++waited > TIMEOUT_CYCLES) {
				timeouts = timeouts + 1;
				pending = false;
				if (accelAsking) {  // the force and torque come first
					giveWay(ACCEL_COSTS_FT);
				}
			}
			if (!pending) {
				haveForce = haveTorque = false;
				waited = 0;
				if (barrett::Puck::sendGetPropertyRequest(bus, id, propId) == 0) {
					pending = true;
				} else {
					sendErrors = sendErrors + 1;
				}
			}
		} catch (const std::exception&) {
			busErrors = busErrors + 1;  // the loop goes on without the sensor
		}
		if (accelAsking) {  // do the readings still come every cycle?
			windowFresh += fresh ? 1 : 0;
			if (++windowCycles >= ACCEL_WINDOW) {
				if (windowFresh < ACCEL_WINDOW_LEAST) {
					giveWay(ACCEL_COSTS_FT);
				}
				windowCycles = windowFresh = 0;
			}
		}
		return fresh;
	}

	/* After poll(), once per cycle. Nothing is sent or read unless setAccel()
	 * was ever on; once it was, replies are drained every cycle for good. */
	virtual bool pollAccel(double* accel) {
		const bool asking = accelMode.load() == ACCEL_ON;
		if (asking && !accelAsking) {  // turned on: a fresh start for the checks
			windowCycles = windowFresh = 0;
			accelSilent = 0;
		}
		accelAsking = asking;
		if (!asking && !accelEver) {
			return false;
		}
		bool fresh = false;
		try {
			BARRETT_SCOPED_LOCK(bus.getMutex());
			barrett::ForceTorqueSensor::AccelParser::result_type a;
			bool got = false;
			for (int i = 0; i < DRAIN_LIMIT; ++i) {
				const int ret = barrett::Puck::receiveGetPropertyReply<barrett::ForceTorqueSensor::AccelParser>(
						bus, id, accelPropId, &a, false, true);
				if (ret == 0) {
					for (int k = 0; k < 3; ++k) lastAccel[k] = a[k];
					got = true;
				} else if (ret > 0) {
					if (ret != 1) busErrors = busErrors + 1;
					break;
				}
			}
			if (accelPending && got) {
				for (int k = 0; k < 3; ++k) accel[k] = lastAccel[k];
				fresh = true;
				accelPending = false;
				accelSilent = 0;
				accelReadings = accelReadings + 1;
			} else if (accelPending && ++accelWaited > TIMEOUT_CYCLES) {
				accelTimeouts = accelTimeouts + 1;
				accelPending = false;
				if (++accelSilent >= ACCEL_SILENT_LIMIT) {
					giveWay(ACCEL_SILENT);
				}
			}
			if (accelAsking && !accelPending) {
				accelWaited = 0;
				if (barrett::Puck::sendGetPropertyRequest(bus, id, accelPropId) == 0) {
					accelPending = true;
					accelEver = true;
				} else {
					sendErrors = sendErrors + 1;
				}
			}
		} catch (const std::exception&) {
			busErrors = busErrors + 1;
		}
		return fresh;
	}

	unsigned long getTimeouts() const { return timeouts; }
	unsigned long getSendErrors() const { return sendErrors; }
	unsigned long getBusErrors() const { return busErrors; }

private:
	static const int DRAIN_LIMIT = 12;

	void initAccel() {
		accelMode = ACCEL_OFF;
		accelReadings = 0;
		accelTimeouts = 0;
		accelAsking = accelPending = accelEver = false;
		accelWaited = accelSilent = windowCycles = windowFresh = 0;
		for (int k = 0; k < 3; ++k) lastAccel[k] = 0.0;
	}
	/* The loop stops asking, unless setAccel() changed its mind meanwhile. */
	void giveWay(AccelState why) {
		int on = ACCEL_ON;
		accelMode.compare_exchange_strong(on, why);
		accelAsking = false;
	}

	const barrett::bus::CommunicationsBus& bus;
	const int id, propId, accelPropId;
	bool pending, haveForce, haveTorque;
	int waited;
	double lastForce[3], lastTorque[3];
	std::atomic<unsigned long> timeouts, sendErrors, busErrors;
	// the accelerometer; all but the atomics belong to the control thread
	std::atomic<int> accelMode;
	std::atomic<unsigned long> accelReadings, accelTimeouts;
	bool accelAsking, accelPending, accelEver;
	int accelWaited, accelSilent, windowCycles, windowFresh;
	double lastAccel[3];
};
