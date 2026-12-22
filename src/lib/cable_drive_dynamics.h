#pragma once

/* The cable-drive model (cable_drive_model.h) as a libbarrett system, in
 * place of LeaderDynamics / FollowerDynamics (--model cable). Two outputs:
 *
 *   modelOutput        the full model, J1-J4: what DynamicExternalTorque
 *                      subtracts from the commanded torque, so the external
 *                      torque estimate is the commanded torque minus every
 *                      modelled term (inertia at full scale, the friction
 *                      elements, the wrist's gravity relative to the
 *                      identification pose);
 *   feedforwardOutput  the law's "dyn" (teleop_law.h: u2/u4/u6 add dyn - grav):
 *                      gravity, Coriolis, viscous friction and the offsets of
 *                      the same model, plus the shares --ff-inertia of the
 *                      inertial torque and --ff-friction of the friction
 *                      elements; with --ff-friction-rest that share is smaller
 *                      on a joint that is nearly still (cable_model::speedShare),
 *                      and with --ff-friction-contact smaller while the
 *                      gripper is in contact (cable_model::contactShare).
 *                      The defaults keep the old feedforward's terms (no
 *                      Coulomb friction; inertia as before on each arm).
 *
 * The estimate and the feedforward are separate on purpose: compensating
 * inertia from a filtered acceleration, or all of the friction, feeds the
 * arm's own motion back; the estimate needs every term. */

#include <atomic>
#include <cmath>

#include <barrett/detail/ca_macro.h>
#include <barrett/systems/abstract/system.h>
#include <barrett/thread/abstract/mutex.h>
#include <barrett/units.h>

#include "arm_gravity.h"
#include "cable_drive_model.h"

template <size_t DOF>
class CableDriveDynamics : public barrett::systems::System {
	BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

public:
	Input<jp_type> jpInput;
	Input<jv_type> jvInput;
	Input<ja_type> jaInput;
	Input<ja_type> jaEstimatorInput;  // the matched estimate's acceleration (may be unconnected)
	Output<jt_type> modelOutput;
	Output<jt_type> feedforwardOutput;
	// For the matched estimate (estimator_systems.h): the model without its
	// inertial torque, and the inertial torque of jaEstimatorInput.
	Output<jt_type> staticOutput;
	Output<jt_type> estimatorInertiaOutput;

	/* gravity: the arm's calibrated gravity model for the wrist correction
	 * (NULL: none); wristFirst: the first joint after J4 that the model
	 * holds at 0 (4: P2 J5-J7; 4 for the wam8g too: passive J5 and J6-J8). */
	CableDriveDynamics(barrett::systems::ExecutionManager* em, const cable_model::Params& params,
	                   const arm_gravity::Model* gravity, int wristFirst, double ffInertia, double ffFriction,
	                   const std::string& sysName = "CableDriveDynamics")
		: System(sysName), jpInput(this), jvInput(this), jaInput(this), jaEstimatorInput(this),
		  modelOutput(this, &modelValue), feedforwardOutput(this, &ffValue),
		  staticOutput(this, &staticValue), estimatorInertiaOutput(this, &inertiaValue), model(params),
		  gravity(gravity), wristFirst(wristFirst), ffInertia(ffInertia), ffFriction(ffFriction), ffFrictionRest(-1.0),
		  ffFrictionContact(1.0), contactLevel(0.0), tiltGravity(NULL) {
		tilt[0] = params.tilt[0];
		tilt[1] = params.tilt[1];
		for (int i = 0; i < arm_gravity::MAX_DOF; ++i) {
			wristRef[i] = 0.0;
		}
		period = em != NULL ? em->getPeriod() : 0.002;
		speedGain = 1.0 - std::exp(-2.0 * M_PI * cable_model::SPEED_FILTER_HZ * period);
		relaxKeep = std::exp(-period / cable_model::RELAX_TIME);
		haveAnchor = false;
		for (int i = 0; i < 4; ++i) {
			speed[i] = 0.0;
			frictionShare[i] = ffFriction;
			anchor[i] = stillTime[i] = 0.0;
		}
		full.setZero();
		ff.setZero();
		staticTorque.setZero();
		estimatorInertia.setZero();
		terms.gravityCoriolis.setZero();
		terms.inertia.setZero();
		terms.hysteresis.setZero();
		terms.hysteresisFeedforward.setZero();
		terms.viscous.setZero();
		terms.offset.setZero();
		terms.wrist.setZero();
		terms.tilt.setZero();
		if (em != NULL) {
			em->startManaging(*this);
		}
	}

	virtual ~CableDriveDynamics() { this->mandatoryCleanUp(); }

	virtual bool inputsValid() { return jpInput.valueDefined() && jvInput.valueDefined() && jaInput.valueDefined(); }

	// The feedforward's shares (0 to 1) of the inertial torque and of the
	// friction elements.
	void setFeedforward(double inertiaShare, double frictionShare) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		ffInertia = inertiaShare;
		ffFriction = frictionShare;
	}
	double getFeedforwardInertia() const { return ffInertia; }
	double getFeedforwardFriction() const { return ffFriction; }
	// The friction share of a joint that is nearly still
	// (cable_model::speedShare). Negative: the same as in motion.
	void setFeedforwardRest(double share) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		ffFrictionRest = share;
	}
	double getFeedforwardRest() const { return ffFrictionRest; }
	// The friction share while the gripper is in contact, as a part (0 to 1)
	// of the share above (cable_model::contactShare). 1: the same as in free
	// motion. It follows the contact level written to contactLevelInput().
	void setFeedforwardContact(double keep) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		ffFrictionContact = (keep >= 0.0 && keep < 1.0) ? keep : 1.0;
	}
	double getFeedforwardContact() const { return ffFrictionContact; }
	// Where the teleop's loop puts the contact level each cycle (Follower /
	// LeaderWam8g::setContactOutput()); the same thread reads it here, one
	// cycle later. Never written: 0, free motion.
	std::atomic<double>* contactLevelInput() { return &contactLevel; }

	/* The base's tilt (the parameters' tilt, cable_model::Params) is a gravity
	 * term: it needs the arm's calibrated gravity model, whether or not the
	 * wrist correction is used. Not called, NULL, or a model of another arm
	 * size: no tilt term. It goes into the estimate and the feedforward alike. */
	void setTiltGravity(const arm_gravity::Model* model) {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		tiltGravity = model;
	}
	bool hasTilt() const {
		return tiltGravity != NULL && tiltGravity->getDof() == (int) DOF && (tilt[0] != 0.0 || tilt[1] != 0.0);
	}
	double getTiltX() const { return tilt[0]; }
	double getTiltY() const { return tilt[1]; }

	// The last cycle's terms (J1-J4, Nm), for logging.
	struct Terms {
		cable_model::Vec4 gravityCoriolis, inertia, hysteresis, hysteresisFeedforward, viscous, offset, wrist, tilt;
	};
	Terms getTerms() const {
		BARRETT_SCOPED_LOCK(this->getEmMutex());
		return terms;
	}

protected:
	typename Output<jt_type>::Value* modelValue;
	typename Output<jt_type>::Value* ffValue;
	typename Output<jt_type>::Value* staticValue;
	typename Output<jt_type>::Value* inertiaValue;

	virtual void operate() {
		const jp_type& jp = jpInput.getValue();
		const jv_type& jv = jvInput.getValue();
		const ja_type& ja = jaInput.getValue();
		cable_model::Vec4 q, dq, ddq;
		for (int i = 0; i < 4; ++i) {
			q[i] = jp[i];
			dq[i] = jv[i];
			ddq[i] = ja[i];
		}
		model.update(q, dq, ddq);
		cable_model::Vec4 dg = cable_model::Vec4::Zero();
		if (gravity != NULL && gravity->getDof() == (int) DOF) {
			dg = gravity->wristCorrection(jp, wristFirst, wristRef);
		}
		cable_model::Vec4 tg = cable_model::Vec4::Zero();
		if (hasTilt()) {
			tg = tiltGravity->tiltTorque(jp, tilt[0], tilt[1]);
		}
		const cable_model::Vec4 m = model.full() + dg + tg;
		cable_model::Vec4 friction;
		const double level = contactFade.step(contactLevel.load(std::memory_order_relaxed), period);
		// A joint that stands still: its feedforward's friction elements relax (cable_model::Model::relaxFeedforward).
		bool still[4];
		for (int i = 0; i < 4; ++i) {
			if (!haveAnchor || std::fabs(q[i] - anchor[i]) > cable_model::STILL_BAND) {
				anchor[i] = q[i];
				stillTime[i] = 0.0;
			} else {
				stillTime[i] += period;
			}
			still[i] = stillTime[i] >= cable_model::STILL_TIME;
		}
		haveAnchor = true;
		model.relaxFeedforward(still, relaxKeep);
		for (int i = 0; i < 4; ++i) {
			speed[i] += speedGain * (std::fabs(dq[i]) - speed[i]);
			frictionShare[i] = cable_model::contactShare(cable_model::speedShare(speed[i], ffFrictionRest, ffFriction), level,
			                                            ffFrictionContact);
			friction[i] = frictionShare[i] * model.hysteresisFeedforward()[i];
		}
		const cable_model::Vec4 f = model.gravityCoriolis() + ffInertia * model.inertia() + friction +
		                            model.viscousFriction() + model.offset() + dg + tg;
		const cable_model::Vec4 n = model.withoutInertia() + dg + tg;
		cable_model::Vec4 mEst = cable_model::Vec4::Zero();
		if (jaEstimatorInput.valueDefined()) {
			const ja_type& jaEst = jaEstimatorInput.getValue();
			cable_model::Vec4 a;
			for (int i = 0; i < 4; ++i) {
				a[i] = jaEst[i];
			}
			mEst = model.inertiaFor(a);
		}
		full.setZero();
		ff.setZero();
		for (int i = 0; i < 4; ++i) {
			full[i] = m[i];
			ff[i] = f[i];
			staticTorque[i] = n[i];
			estimatorInertia[i] = mEst[i];
		}
		terms.gravityCoriolis = model.gravityCoriolis();
		terms.inertia = model.inertia();
		terms.hysteresis = model.hysteresis();
		terms.hysteresisFeedforward = model.hysteresisFeedforward();
		terms.viscous = model.viscousFriction();
		terms.offset = model.offset();
		terms.wrist = dg;
		terms.tilt = tg;
		modelValue->setData(&full);
		ffValue->setData(&ff);
		staticValue->setData(&staticTorque);
		inertiaValue->setData(&estimatorInertia);
	}

private:
	cable_model::Model model;
	const arm_gravity::Model* gravity;
	const int wristFirst;
	double wristRef[arm_gravity::MAX_DOF];
	double ffInertia, ffFriction;
	double ffFrictionRest;    // setFeedforwardRest()
	double ffFrictionContact; // setFeedforwardContact()
	std::atomic<double> contactLevel;     // contactLevelInput()
	cable_model::ContactFade contactFade; // ... as applied
	const arm_gravity::Model* tiltGravity; // setTiltGravity()
	double tilt[2];           // rad, from the parameters
	double period;
	double speed[4];          // rad/s, each joint's, low-passed
	double speedGain;
	double frictionShare[4];  // as applied in the last cycle
	double anchor[4], stillTime[4];  // each joint's angle when it last moved STILL_BAND, and s since
	bool haveAnchor;
	double relaxKeep;         // what the feedforward's elements keep each cycle on a still joint
	jt_type full, ff, staticTorque, estimatorInertia;
	Terms terms;

	DISALLOW_COPY_AND_ASSIGN(CableDriveDynamics);

public:
	EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
