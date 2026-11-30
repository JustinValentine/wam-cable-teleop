#pragma once

/* Follower side of the teleop (a 7-DOF WAM). The control loop itself talks to
 * the leader (teleop_link.h: no helper thread, no lock), sets up its own
 * thread (rt_thread.h: the legacy library leaves it non-real-time), and can
 * write one row per cycle to a recorder (teleop_recorder.h). Nothing in
 * operate() or receive() prints, allocates or waits. */

#include <atomic>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <barrett/systems/pid_controller.h>

#include "contact_gains.h"
#include "contact_pulse.h"
#include "ft_core.h"
#include "joint_jog.h"
#include "rt_thread.h"
#include "teleop_law.h"
#include "teleop_link.h"
#include "teleop_recorder.h"
#include "teleop_reference.h"
#include "wrist_friction_model.h"
#include <barrett/detail/ca_macro.h>
#include <barrett/systems/abstract/single_io.h>
#include <barrett/systems/helpers.h>
#include <barrett/thread/abstract/mutex.h>
#include <barrett/units.h>

template <size_t DOF>
class Follower : public barrett::systems::System {
    BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

  public:
    Input<jp_type> wamJPIn;
    Input<jv_type> wamJVIn;
    Input<jt_type> extTorqueIn;
    Input<jt_type> wamGravIn;
    Input<jt_type> wamDynIn;
    Input<jt_type> pidIn;  // the position controller's torque, for the recording only (may be unconnected)
    // The force/torque sensor's joint torques (FtTorques, lib/ft_systems.h; may be unconnected): setFt().
    Input<jt_type> ftTorqueIn;
    // The same by the sensor's slow path (FtTorques::slowOutput; may be unconnected): setForceLocal().
    Input<jt_type> ftSlowIn;
    Output<jt_type> wamJPOutput;

  private:
    // Before theirJPOutput, its output.
    TeleopReference<Follower, jp_type> referenceSource;
    Input<jp_type> referenceIn;

  public:
    Output<jp_type>& theirJPOutput;  // position reference: the leader (teleop_reference.h)

    enum class State { INIT, LINKED, UNLINKED };

    explicit Follower(barrett::systems::ExecutionManager* em, const std::string& remoteHost, int rec_port = 5554,
                      int send_port = 5555, const std::string& sysName = "Follower")
        : System(sysName)
        , theirJp(0.0)
        , theirJv(0.0)
        , theirExtTorque(0.0)
        , control(0.0)
        , wamJPIn(this)
        , wamJVIn(this)
        , extTorqueIn(this)
        , wamGravIn(this)
        , wamDynIn(this)
        , pidIn(this)
        , ftTorqueIn(this)
        , ftSlowIn(this)
        , wamJPOutput(this, &jtOutputValue)
        , referenceSource(this, sysName + "::Reference")
        , referenceIn(this)
        , theirJPOutput(referenceSource.output)
        , link(remoteHost, send_port, rec_port)
        , state(State::INIT) {

        law = 4;
        kp << 750, 1000, 400, 200, 10, 10, 2.5;
        kd << 8.3, 8, 3.3, 0.8, 0.5, 0.5, 0.05;
        cf << 0.375, 0.4, 0.2, 0.1, 0.01, 0.01, 0.01;

        period = (em != NULL) ? em->getPeriod() : 0.002;
        fadeTime = 0.0;
        for (int i = 0; i < 4; ++i) {
            forceScale[i] = 1.0;
        }
        forceCutoff = 0.0;
        forceFiltered.setZero();
        localFiltered.setZero();
        localShare = 0.0;
        localNow = 0.0;
        localApplied = 0.0;
        notchHz = 0.0;
        mode = teleop_law::FULL;
        modeEpoch = 0;
        modeAdoptions = 0;
        linkLostEvents = 0;
        linkAlive = false;
        halted = false;
        haveOwnJp = false;
        ageReference = false;
        rtPriority = 0;
        rtCpu = -1;
        rtConfigured = false;
        recorder = NULL;
        cycleStart = 0.0;
        cycleDt = 0.0;
        cycleCount = 0;
        rxNew = false;
        rxAge = std::numeric_limits<double>::quiet_NaN();
        sendOk = true;
        extTorque.setZero();
        ftReport = NULL;
        ftArm = ftWrist = false;
        contactOut = NULL;
        for (int i = 0; i < 3; ++i) {
            wristFriction[i] = 0.0;
        }
        theirFlags = 0;
        sendFlags = 0;
        wristMarks = 0.0;
        wristHold = 0.0;
        if (DOF >= 6) {
            contactGains.setWristJoints(4, 2);  // J5, J6
        }
        sendOnsets = false;
        sendAux = 0;
        sendExtTorqueMsg.setZero();
        wristModelShare = 0.0;
        wristModelNow = 0.0;
        wristModelRunning = false;
        jogOn = false;
        jogRebase = false;
        jogRange = jogLo = jogHi = jogReported = jogLead = 0.0;
        jogWanted = 0.0;
        jogState = 0;
        jogAngle = 0.0;

        barrett::systems::connect(referenceSource.output, referenceIn);
        if (em != NULL) {
            em->startManaging(*this);
        }
    }

    virtual ~Follower() {
        referenceSource.detach();
        this->mandatoryCleanUp();
    }

    virtual bool inputsValid() {return true;}

    bool isLinked() const {
        return state == State::LINKED;
    }
    void tryLink() {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        if (!halted) {
            state = State::LINKED;
            jogRebase = true;  // setJ7Stick(): J7 goes on from where it is now
        }
    }
    // Stops the teleop for good (SafetyWatch, when this arm leaves ACTIVE; or
    // exiting): unlinked, and nothing more is sent, so the leader's link times
    // out and it holds where it is. This arm's reference becomes its own
    // position, so it does not jump when it is active again.
    void halt() { halted = true; }
    bool isHalted() const { return halted; }
    void unlink() {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        state = State::UNLINKED;
    }
    // Feedforward law on J1-J4, numbered as below (u1, u2, u4, u6); default u4.
    // The force channel's gain in u4 (teleop_law::parseForceGain).
    void setForceGain(const teleop_law::ForceGains& gains) {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        for (int i = 0; i < 4; ++i) {
            forceScale[i] = gains.g[i] / teleop_law::FORCE_GAIN;
        }
    }
    // The force channel's low-pass in Hz, 0: off (teleop_law::parseForceFilter).
    void setForceFilter(double hz) {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        forceCutoff = hz;
    }
    // The force channel's notch in Hz, 0: off (teleop_law::Notch).
    void setForceNotch(double hz) {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        notchHz = hz;
    }
    void setLaw(int u) {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        law = u;
    }
    // The mode (teleop_law::Mode): the law's terms fade to it. The change
    // also travels to the leader in this arm's packets (teleop_link.h).
    void setMode(teleop_law::Mode m) {
        mode = m;
        modeEpoch = modeEpoch.load() + 1;
    }
    teleop_law::Mode getMode() const { return static_cast<teleop_law::Mode>(mode.load()); }
    // Mode changes taken from the leader's packets so far.
    unsigned int getModeAdoptions() const { return modeAdoptions; }

    // Times the link dropped while linked (the loop no longer prints it).
    unsigned int getLinkLostEvents() const { return linkLostEvents; }
    // How old the leader's sample was when the last cycle read it (rx_age in
    // the recording). False without a packet that carries its sample time.
    bool getPacketAge(double* age) const {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        *age = rxAge;
        return linkAlive && rxAge == rxAge;
    }
    // The leader's position extrapolated to this cycle with its sent velocity
    // and the packet's age (teleop_law::agedReference). Needs both programs
    // on one computer; otherwise, and when off, the reference advances only
    // in cycles without a new packet, as before.
    void setAgeReference(bool on) {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        ageReference = on;
    }
    // The force/torque sensor (lib/ft_core.h). report: FtTorques' (its output
    // connected to ftTorqueIn), read and recorded every cycle; NULL: none.
    // arm: J1-J4's external torque sent to the leader is the sensor's instead
    // of the model's estimate (which still takes over, gradually, whenever
    // the sensor is not usable). wrist: the three wrist slots carry the
    // sensor's torques, flagged, for the leader's --wrist-force.
    void setFt(const ft_core::Report* report, bool arm, bool wrist) {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        ftReport = report;
        ftArm = report != NULL && arm;
        ftWrist = report != NULL && wrist;
    }
    // The follower's local force term: a share (0 to FORCE_LOCAL_MOST) of the
    // torque the surroundings put on J1-J4 through the gripper, as the sensor
    // measures it, pushed back against them by this arm's own motors. With the
    // leader's force gain raised by the same amount above this arm's (leader
    // gL, follower gF, share gL - gF) the hand still holds the contact force
    // itself, and the pair is stiffer: kp / (1 - gL) in place of kp / (1 - gF)
    // (the four-channel conditions for transparency; statics checked in the
    // pair model). It is taken from the sensor's
    // slow path (ftSlowIn: the two low-passes, the gripper's inertia out), not
    // from what the leader is sent: fed the fast signal it fails on a stiff
    // wall in that model. Through the force channel's own low-pass and notch;
    // in and out with the force channel (4C off and P-P take it out); a change
    // comes in at 0.3 a second. Needs setFt() with arm, and ftSlowIn connected.
    void setForceLocal(double share) { localShare = std::max(0.0, std::min(FORCE_LOCAL_MOST, share)); }
    double getForceLocal() const { return localShare; }
    static double forceLocalMost() { const double v = FORCE_LOCAL_MOST; return v; }
    // Position gains raised in contact (lib/contact_gains.h): this arm's
    // position controller, before the loop runs; then the factor, 1 (off) to
    // 2, from any thread. kp and kd of J1-J4 are scaled by 1 + level (factor -
    // 1) with the sensor's contact level (setFt()'s report), which is also
    // sent to the leader for its own factor. The wrist is left as it is: with
    // J5 and J6 scaled too (kp 60 and 50, kd 1) and the leader at 1.25, this
    // arm's wrist rang at 53 Hz in a contact, J5's controller at
    // its limit, while J1-J4 on both arms stayed quiet. Only while linked.
    void setContactController(barrett::systems::PIDController<jp_type, jt_type>* pid) {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        contactGains.attach(pid);
    }
    void setContactGain(double factor) { contactGains.setFactor(factor); }
    double getContactGain() const { return contactGains.getFactor(); }
    // The wrist beside it (lib/contact_gains.h, setWristFactor): kp alone of J5
    // and J6, with the contact level, and at once for WRIST_HOLD after a
    // contact is marked. 1 (the default): off. From any thread.
    void setContactGainWrist(double factor) { contactGains.setWristFactor(factor); }
    double getContactGainWrist() const { return contactGains.getWristFactor(); }
    // kd's own factor on J1-J4 in contact (lib/contact_gains.h, setKdFactor): 1
    // to 2; 0 (the default): kd goes with kp's factor. From any thread.
    void setContactGainKd(double factor) { contactGains.setKdFactor(factor); }
    double getContactGainKd() const { return contactGains.getKdFactor(); }
    // Where to put the contact level each cycle (0 unless linked with the
    // sensor in use), for whatever else follows it: the cable model's friction
    // share in contact (CableDriveDynamics::contactLevelInput()). NULL: nowhere.
    void setContactOutput(std::atomic<double>* out) {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        contactOut = out;
    }
    // Contact onsets sent to the leader for its transient (lib/contact_pulse.h):
    // the sensor's onset count, the approach speed and the direction on this
    // arm's wrist, in the packet's spare word beside the contact level. Off
    // (the default), that word is the level alone, as before. From any thread.
    // The leader must be the same build: an older one reads a word with more
    // in it as a full contact level.
    void setContactOnset(bool on) { sendOnsets = on; }
    bool getContactOnset() const { return sendOnsets; }
    // A friction feedforward on this arm's wrist (J5-J7), Nm, in the direction
    // the leader's wrist turns (teleop_law::frictionFeedforward on the
    // reference's velocity): the wrist then lags the leader's less, and its
    // lag is what the leader's position coupling makes the operator feel.
    void setWristFriction(const double* nm) {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        for (int i = 0; i < 3; ++i) {
            wristFriction[i] = nm[i];
        }
    }
    // A share (0 to 1) of the wrist's modelled friction fed forward on J5-J7
    // (lib/wrist_friction_model.h), along the way the reference leads the
    // wrist: the wrist then lags the leader's less, and that lag is what the
    // leader's position coupling makes the operator feel. Only while linked;
    // the model starts from rest at each link, and a change of the share
    // comes in over half a second. Seven joints only.
    void setWristFrictionModel(double share) {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        wristModelShare = (DOF >= 7) ? std::max(0.0, std::min(1.0, share)) : 0.0;
    }
    double getWristFrictionModel() const { return wristModelShare; }
    // J7 from a joystick instead of from the leader (lib/joint_jog.h). While
    // the arms are linked, setJ7Rate()'s rate moves J7's reference, from where
    // J7 was at the link, by `range` rad either way at most and never beyond
    // [lo, hi]; unlinked it holds. The leader's value for J7 is not used, and
    // the leader is sent `reported` as this arm's J7 with zero velocity, so
    // the joint it couples to J7 (the wam8g's J8) holds that angle's partner:
    // give the angle J7 has at the link, the sync pose's. `lead` in rad, if
    // not zero: the stick takes the reference no further ahead of the joint
    // than that (a joint that is held back), and it comes back to the joint
    // when the stick is let go. Seven joints only.
    void setJ7Stick(bool on, double range, double lo, double hi, double reported, double lead = 0.0) {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        jogOn = on && DOF > JOG_JOINT;
        jogRange = range;
        jogLo = lo;
        jogHi = hi;
        jogReported = reported;
        jogLead = lead;
    }
    bool getJ7Stick() const { return jogOn; }
    // The leader's J8 on top of the stick (lib/joint_jog.h, Trim): J7's
    // reference is the stick's plus `share` (0 to 1) of the angle the leader's
    // partner joint is from its rest, low-passed at `hz` (0: as it is) and
    // held inside the stick's ends; the leader is then sent that share of how
    // far J7 is from the stick's reference, so its J8 follows J7 there instead
    // of holding. 0, the default: the stick alone, as before. Needs
    // setJ7Stick(); it comes in over a second and starts from nothing at a link.
    void setJ7Wrist(double share, double hz = 0.0) {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        trim.set(share, hz);
    }
    double getJ7Wrist() const { return trim.wantedShare(); }
    double getJ7WristHz() const { return trim.corner(); }
    static double j7WristHzLeast() { const double v = joint_jog::Trim::HZ_LEAST; return v; }
    static double j7WristHzMost() { const double v = joint_jog::Trim::HZ_MOST; return v; }
    // rad/s, from any thread (lib/j7_stick_ros.h); the loop takes it in its next cycle.
    void setJ7Rate(double radPerSecond) { jogWanted = radPerSecond; }
    // For the operator's pane, from any thread: what keeps J7's reference from
    // going the stick's way (0: nothing; +1, -1: J7 is held back that way and
    // does not follow; +2, -2: the reference is at that end of its range), and
    // J7's angle in rad.
    int getJ7Hold(double* angle = NULL) const {
        if (angle != NULL) {
            *angle = jogAngle.load();
        }
        return jogState.load();
    }
    static double j7Acceleration() { const double v = JOG_ACCELERATION; return v; }
    // The control thread's setup, done in its next cycle (rt_thread.h).
    void setRealtime(int fifoPriority, int cpu) {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        rtPriority = fifoPriority;
        rtCpu = cpu;
        rtConfigured = false;
    }
    const rt_thread::Report& getRealtimeReport() const { return rtReport; }
    // One row per control cycle (recordColumns()); NULL: none.
    void setRecorder(TeleopRecorder* r) {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        recorder = (r != NULL && r->columns() == recordColumns().size()) ? r : NULL;
    }
    typename teleop_link::Link<DOF>::Stats getLinkStats() const {
        BARRETT_SCOPED_LOCK(this->getEmMutex());
        return link.getStats();
    }

    static std::vector<std::string> recordColumns() {
        std::vector<std::string> c;
        c.push_back("t");
        c.push_back("cycle");
        c.push_back("dt");
        addColumns(&c, "q", DOF);
        addColumns(&c, "dq", DOF);
        addColumns(&c, "tau_grav", DOF);
        addColumns(&c, "tau_pid", DOF);
        addColumns(&c, "tau_ff", DOF);
        addColumns(&c, "ref", DOF);
        addColumns(&c, "ext", 4);
        addColumns(&c, "ext_sent", 4);
        addColumns(&c, "ext_rx", 4);
        addColumns(&c, "ext_used", 4);
        addColumns(&c, "dyn", 4);
        addColumns(&c, "ext_sent_wrist", 3);  // the wrist slots as sent (the sensor's when tx_flags has 4)
        addColumns(&c, "ft_raw_f", 3);        // the sensor's last reading, its own axes (N, Nm)
        addColumns(&c, "ft_raw_n", 3);
        addColumns(&c, "ft_g", 3);            // gravity's direction in the tool frame
        addColumns(&c, "ft_f", 3);            // from the surroundings: zero and gripper weight removed, tool frame
        addColumns(&c, "ft_n", 3);
        addColumns(&c, "ft_tau", DOF);        // the same as joint torques
        addColumns(&c, "ft_acc", 3);          // the sensor's accelerometer, its last reading, sensor axes (m/s^2)
        const char* rest[] = {"ft_acc_new", "ft_use", "ft_new", "ft_zeros", "ft_poll", "tx_flags", "rx_flags",
                              "rx_new", "rx_age", "rx_seq", "rx_lost", "link_alive", "state", "mode",
                              "mix_force", "mix_own", "mix_dyn", "halted", "send_ok", "rec_dropped"};
        for (size_t i = 0; i < sizeof(rest) / sizeof(rest[0]); ++i) {
            c.push_back(rest[i]);
        }
        c.push_back("j7_stick");  // setJ7Stick(): the rate the stick asks for (rad/s), and what keeps J7's
        c.push_back("j7_hold");   //   reference from it (getJ7Hold()); not a number without the option
        c.push_back("j7_wrist");        // setJ7Wrist(): rad the leader's J8 adds to the stick's reference
        c.push_back("j7_wrist_share");  //   and its share as it is now
        c.push_back("ft_acc_mix");   // 0..1: how far the accelerometer's inertia term is in (FtTorques::setAccelInertia)
        c.push_back("force_local");  // setForceLocal(): the share as applied this cycle
        c.push_back("contact");      // the contact level, 0..1 (ft_core::ContactLevel), and the force it is taken from (N)
        c.push_back("contact_force");
        c.push_back("gain_scale");   // setContactGain(): the scale on J1-J4's kp and kd this cycle
        c.push_back("turn_force");   // N: the gripper's turning as taken out of the contact signals, largest of the last 0.1 s
        c.push_back("onsets");       // contact onsets the sensor has marked so far (ft_core::ContactOnset), sent or not
        c.push_back("onset_speed");  // m/s: the last one's approach speed
        c.push_back("tx_aux");       // the packet's spare word as sent (lib/contact_pulse.h)
        c.push_back("onsets_fast");  // how many of `onsets` the fast trigger marked (ft_core::FastOnset); 0 while it is off
        c.push_back("hit");          // 0..1: how far the fast chain is in this cycle (ft_core::HitGate; FtTorques::setHitThrough)
        c.push_back("hit_tau");      // Nm: the most it adds to a joint's sensed torque this cycle (J1-J4)
        c.push_back("hits");         // times the gate has opened so far
        c.push_back("hit_wrist");    // 0..1: the fast chain in the wrist's slots this cycle (FtTorques::setHitWrist)
        c.push_back("acc_hold");     // 1: the accelerometer's reading held out of its term this cycle (FtTorques::setAccelHold)
        c.push_back("stops");        // pulses for the gripper's own stop so far (FtTorques::setHitInertia)
        c.push_back("gain_scale_wrist");  // setContactGainWrist(): the scale on J5's and J6's kp this cycle
        c.push_back("gain_scale_kd");     // setContactGainKd(): the scale on J1-J4's kd this cycle (gain_scale: on their kp)
        c.push_back("turn_mix");     // 0..1: how far the gripper's turning is in the torques sent (FtTorques::setTurning)
        c.push_back("onsets_again"); // how many of `onsets` were for a contact that grows (FtTorques::setContactGrowth)
        addColumns(&c, "vib", 3);    // Nm: the contact's vibration on J5-J7 (ft_core::Vibration; FtTorques::setVibration), as sent with a minus sign
        c.push_back("vib_axial");    // Nm: ... and its part along the tool's axis
        c.push_back("vib_size");     // N: the force's high-frequency part, before the gate
        c.push_back("vib_open");     // 0..1: the gate
        c.push_back("vib_on");       // 1: the packet carries the tail
        return c;
    }

  protected:
    typename Output<jt_type>::Value* jtOutputValue;
    jp_type wamJP;
    jv_type wamJV;
    jt_type extTorque;
    jt_type wamGrav;
    jt_type wamDyn;
    Eigen::Matrix<double, DOF, 1> sendJpMsg;
    Eigen::Matrix<double, DOF, 1> sendJvMsg;
    Eigen::Matrix<double, DOF, 1> sendExtTorqueMsg;

    typedef teleop_link::Link<DOF> Link;

    virtual void operate() {
        // Receive first (referenceSource): the external torque estimate read
        // below runs the position controller, which must track this packet.
        referenceIn.valueDefined();

        // The inputs are connected after the constructor starts this system
        // being managed; until they are, output nothing (reading an
        // unconnected input dereferences a null output: a startup crash).
        if (!wamJPIn.valueDefined() || !wamJVIn.valueDefined() || !wamGravIn.valueDefined() ||
            !wamDynIn.valueDefined()) {
            control.setZero();
            jtOutputValue->setData(&control);
            return;
        }

        wamJP = wamJPIn.getValue();
        wamJV = wamJVIn.getValue();
        wamGrav = wamGravIn.getValue();
        wamDyn = wamDynIn.getValue();
        ownJp = wamJP;  // for receive() next cycle
        haveOwnJp = true;

        if (extTorqueIn.valueDefined()) {
            extTorque = extTorqueIn.getValue();
        } else {
            extTorque.setZero();
        }

        // The force/torque sensor, when there is one: the joint torques the
        // surroundings cause through the gripper, already times its use.
        jt_type ftTau;
        ftTau.setZero();
        double ftUse = 0.0;
        const bool ftOn = ftReport != NULL && ftTorqueIn.valueDefined();
        if (ftOn) {
            ftTau = ftTorqueIn.getValue();
            ftUse = ftReport->use;
        }

        sendJpMsg << wamJP;
        sendJvMsg << wamJV;
        if (jogOn) {  // setJ7Stick(): the leader's partner joint holds
            sendJpMsg[JOG_JOINT] = jogReported;
            sendJvMsg[JOG_JOINT] = 0.0;
            // setJ7Wrist(): ... or follows how far J7 is from the stick's reference
            const double in = trim.shareNow();
            if (in > 0.0 && jog.isBased()) {
                const double most = TRIM_REPORT_MOST;
                const double off = wamJP[JOG_JOINT] - jog.position();
                sendJpMsg[JOG_JOINT] = jogReported + in * (off < -most ? -most : (off > most ? most : off));
                sendJvMsg[JOG_JOINT] = std::fabs(off) < most ? in * (wamJV[JOG_JOINT] - jog.velocity()) : 0.0;
            }
        }
        // The external torque only while linked (teleop_law::forceChannel).
        // It is minus the torque from outside (commanded minus model), so the
        // sensor's joint torques go in with a minus sign.
        sendFlags = 0;
        if (state == State::LINKED) {
            sendExtTorqueMsg << extTorque;
            sendFlags |= teleop_link::FLAG_LINKED;
            if (ftOn && ftArm) {
                for (int i = 0; i < 4; ++i) {
                    sendExtTorqueMsg[i] = (1.0 - ftUse) * extTorque[i] - ftTau[i];
                }
                if (ftUse > 0.0) {
                    sendFlags |= teleop_link::FLAG_MEASURED_ARM;
                    // FtTorques::setHitThrough(): how far the fast chain is in, for the leader's notch
                    sendFlags |= teleop_link::packHit(ftReport->hit);
                }
            }
            if (ftOn && ftWrist && ftUse > 0.0) {
                for (size_t i = 4; i < DOF; ++i) {
                    sendExtTorqueMsg[i] = -ftTau[i];
                }
                sendFlags |= teleop_link::FLAG_MEASURED_WRIST;
                // FtTorques::setHitWrist(): how far the fast chain is in the wrist's slots, for the leader's wrist
                sendFlags |= teleop_link::packHitWrist(ftReport->hitWrist);
            }
        } else {
            sendExtTorqueMsg.setZero();
        }

        if (halted) {
            state = State::UNLINKED;
        } else {
            // Stamped with the start of this cycle, when the joints were sampled.
            // the contact level for the leader's own gains (lib/contact_gains.h), in the header's spare word
            const double contactNow = (ftOn && state == State::LINKED) ? ftReport->contact : 0.0;
            // setContactOnset(): the onset's count, speed and direction beside it
            sendAux = contact_pulse::packLevel(contactNow);
            if (ftOn && sendOnsets && state == State::LINKED) {
                contact_pulse::Word word;
                word.level = contactNow;
                word.count = contact_pulse::countFor(static_cast<unsigned long>(ftReport->onsets));
                word.speed = ftReport->onsetSpeed;
                for (int i = 0; i < 3; ++i) {
                    word.wrist[i] = ftReport->onsetWrist[i];
                }
                sendAux = contact_pulse::pack(word);
            }
            // FtTorques::setVibration(): the contact's vibration for the leader's wrist, a tail on the
            // packet for as long as it is switched on (nothing in it unless linked), with the wrist
            // slots' sign
            double tail[4] = {0.0, 0.0, 0.0, 0.0};
            const bool tailOn = ftOn && ftReport->vibOn > 0.0;
            if (tailOn && state == State::LINKED) {
                for (int i = 0; i < 3; ++i) {
                    tail[i] = -ftReport->vib[i];
                }
                tail[3] = -ftReport->vibAxial;
            }
            if (tailOn) {
                sendFlags |= teleop_link::FLAG_VIBRATION;
            }
            sendOk = link.send(sendJpMsg, sendJvMsg, sendExtTorqueMsg, cycleStart, static_cast<uint32_t>(mode.load()),
                               modeEpoch.load(), sendFlags, sendAux, tailOn ? tail : NULL);
            if (!linkAlive && state == State::LINKED) {
                ++linkLostEvents;  // TeleopWatch prints it
                state = State::UNLINKED;
            }
        }

        const bool otherLinked = link.legacyPeer() ? teleop_law::sendsExternalTorque(theirExtTorque)
                                                   : (theirFlags & teleop_link::FLAG_LINKED) != 0;
        jt_type theirExtUsed = forceNotch(
            teleop_law::lowPass(teleop_law::forceChannel(theirExtTorque, state == State::LINKED, otherLinked, period,
                                                         &fadeTime),
                                forceCutoff, period, &forceFiltered),
            notchHz, period);
        mix.fade(getMode(), period);
        // setContactGain(): J1-J4's gains with the contact level, while linked.
        const double contactLevel = (ftOn && state == State::LINKED) ? ftReport->contact : 0.0;
        // ... and the wrist's kp, which also comes in at a mark (setContactGainWrist())
        const double marksNow = (ftOn && state == State::LINKED) ? ftReport->onsets : wristMarks;
        if (marksNow != wristMarks) {
            wristMarks = marksNow;
            wristHold = WRIST_HOLD;
        } else if (wristHold > 0.0) {
            wristHold -= period;
        }
        contactGains.step(contactLevel, DOF < 4 ? DOF : 4, period,
                          state == State::LINKED ? std::max(contactLevel, wristHold > 0.0 ? 1.0 : 0.0) : 0.0);
        if (contactOut != NULL) {  // setContactOutput()
            contactOut->store(contactLevel, std::memory_order_relaxed);
        }
        // setForceLocal(): minus the torque from outside, as the force channel
        // has it, from the sensor's slow path; filtered every cycle so that
        // the filters never start in the middle of a contact.
        jt_type localExt;
        localExt.setZero();
        const bool localOn = ftOn && ftArm && ftSlowIn.valueDefined();
        if (localOn) {
            const jt_type& slow = ftSlowIn.getValue();
            for (int i = 0; i < 4; ++i) {
                localExt[i] = -slow[i];
            }
        }
        const jt_type localUsed = localNotch(teleop_law::lowPass(localExt, forceCutoff, period, &localFiltered), notchHz, period);
        localNow = ft_core::toward(localNow, localOn ? localShare.load() : 0.0, period * FORCE_LOCAL_MOST / FORCE_LOCAL_FADE);
        localApplied = 0.0;
        jt_type extUsed(extTorque), dynUsed(wamDyn);
        for (int i = 0; i < 4; ++i) {
            theirExtUsed[i] *= forceScale[i] * mix.force;
            extUsed[i] *= mix.own;
            dynUsed[i] = wamGrav[i] + mix.dyn * (wamDyn[i] - wamGrav[i]);
        }

        switch (state) {
            case State::INIT:
                control.setZero();
                jtOutputValue->setData(&control);
                break;
            case State::LINKED:
                // Active teleop. Only the callee can transition to LINKED
                control = compute_control(theirJp, theirJv, theirExtUsed, wamJP, wamJV, extUsed, wamGrav, dynUsed);
                if (localNow > 0.0) {  // setForceLocal(); fades in after a link as the force channel does
                    localApplied = localNow * mix.force * (fadeTime / teleop_law::FORCE_FADE_TIME);
                    for (int i = 0; i < 4; ++i) {
                        control[i] += localApplied * localUsed[i];
                    }
                }
                for (size_t i = 4; i < DOF; ++i) {  // setWristFriction()
                    control[i] += teleop_law::frictionFeedforward(wristFriction[i - 4], theirJv[i]);
                }
                if (DOF >= 7) {  // setWristFrictionModel()
                    if (!wristModelRunning) {
                        wristModel.reset();
                        wristModelNow = 0.0;
                        wristModelRunning = true;
                    }
                    const double reference[3] = {theirJp[4], theirJp[5], theirJp[6]};
                    double friction[3];
                    wristModel.step(reference, friction);
                    wristModelNow = ft_core::toward(wristModelNow, wristModelShare, period / WRIST_MODEL_FADE);
                    for (int i = 0; i < 3; ++i) {
                        control[4 + i] += wristModelNow * friction[i];
                    }
                }
                jtOutputValue->setData(&control);
                break;
            case State::UNLINKED:
                // Changed to unlinked with either timeout or callee.
                wristModelRunning = false;
                control.setZero();
                jtOutputValue->setData(&control);
                break;
        }

        if (recorder != NULL) {
            double* row = recorder->claim();
            if (row != NULL) {
                const double nan = std::numeric_limits<double>::quiet_NaN();
                const int n = static_cast<int>(DOF);
                RecorderRow r(row, recorder->columns());
                r.put(cycleStart);
                r.put(static_cast<double>(cycleCount));
                r.put(cycleDt);
                r.put(wamJP, n);
                r.put(wamJV, n);
                r.put(wamGrav, n);
                if (pidIn.valueDefined()) {
                    r.put(pidIn.getValue(), n);
                } else {
                    for (int i = 0; i < n; ++i) r.put(nan);
                }
                r.put(control, n);
                r.put(theirJp, n);
                r.put(extTorque, 4);
                r.put(sendExtTorqueMsg, 4);
                r.put(theirExtTorque, 4);
                r.put(theirExtUsed, 4);
                r.put(wamDyn, 4);
                for (size_t i = 4; i < DOF; ++i) r.put(sendExtTorqueMsg[i]);
                if (ftReport != NULL) {
                    for (int i = 0; i < 3; ++i) r.put(ftReport->rawForce[i]);
                    for (int i = 0; i < 3; ++i) r.put(ftReport->rawTorque[i]);
                    for (int i = 0; i < 3; ++i) r.put(ftReport->gravity[i]);
                    for (int i = 0; i < 3; ++i) r.put(ftReport->force[i]);
                    for (int i = 0; i < 3; ++i) r.put(ftReport->torque[i]);
                    for (int i = 0; i < n; ++i) r.put(i < 7 ? ftReport->jointTorque[i] : nan);
                    for (int i = 0; i < 3; ++i) r.put(ftReport->accel[i]);
                    r.put(ftReport->accelFresh);
                    r.put(ftReport->use);
                    r.put(ftReport->fresh);
                    r.put(ftReport->zeros);
                    r.put(ftReport->pollSeconds);
                } else {
                    for (int i = 0; i < 15 + n + 4 + 4; ++i) r.put(nan);
                }
                r.put(static_cast<double>(sendFlags));
                r.put(static_cast<double>(theirFlags));
                const typename Link::Received& rx = link.latest();
                r.put(rxNew ? 1.0 : 0.0);
                r.put(rxAge);
                r.put(static_cast<double>(rx.sequence));
                r.put(static_cast<double>(link.getStats().lost));
                r.put(linkAlive ? 1.0 : 0.0);
                r.put(static_cast<double>(static_cast<int>(state)));
                r.put(static_cast<double>(mode.load()));
                r.put(mix.force);
                r.put(mix.own);
                r.put(mix.dyn);
                r.put(halted ? 1.0 : 0.0);
                r.put(sendOk ? 1.0 : 0.0);
                r.put(static_cast<double>(recorder->dropped()));
                r.put(jogOn ? jogWanted.load() : nan);
                r.put(jogOn ? static_cast<double>(jogState.load()) : nan);
                r.put(jogOn ? trim.offset() : nan);
                r.put(jogOn ? trim.shareNow() : nan);
                r.put(ftReport != NULL ? ftReport->accelMix : nan);
                r.put(localApplied);
                r.put(ftReport != NULL ? ftReport->contact : nan);
                r.put(ftReport != NULL ? ftReport->contactForce : nan);
                r.put(contactGains.scale());
                r.put(ftReport != NULL ? ftReport->turnForce : nan);
                r.put(ftReport != NULL ? ftReport->onsets : nan);
                r.put(ftReport != NULL ? ftReport->onsetSpeed : nan);
                r.put(static_cast<double>(sendAux));
                r.put(ftReport != NULL ? ftReport->onsetsFast : nan);
                r.put(ftReport != NULL ? ftReport->hit : nan);
                r.put(ftReport != NULL ? ftReport->hitTorque : nan);
                r.put(ftReport != NULL ? ftReport->hits : nan);
                r.put(ftReport != NULL ? ftReport->hitWrist : nan);
                r.put(ftReport != NULL ? ftReport->accelHold : nan);
                r.put(ftReport != NULL ? ftReport->stops : nan);
                r.put(contactGains.wristScale());
                r.put(contactGains.kdScale());
                r.put(ftReport != NULL ? ftReport->turnMix : nan);
                r.put(ftReport != NULL ? ftReport->onsetsAgain : nan);
                for (int i = 0; i < 3; ++i) r.put(ftReport != NULL ? ftReport->vib[i] : nan);
                r.put(ftReport != NULL ? ftReport->vibAxial : nan);
                r.put(ftReport != NULL ? ftReport->vibSize : nan);
                r.put(ftReport != NULL ? ftReport->vibOpen : nan);
                r.put(ftReport != NULL ? ftReport->vibOn : nan);
                recorder->commit();
            }
        }
    }

    jp_type theirJp;
    jv_type theirJv;
    jt_type theirExtTorque;
    jt_type control;

  private:
    DISALLOW_COPY_AND_ASSIGN(Follower);
    friend class TeleopReference<Follower, jp_type>;

    static void addColumns(std::vector<std::string>* c, const char* name, size_t n) {
        for (size_t i = 1; i <= n; ++i) {
            c->push_back(std::string(name) + "_" + std::to_string(i));
        }
    }

    // referenceSource's: the newest packet, first thing each cycle.
    const jp_type* receive() {
        if (!rtConfigured) {
            rt_thread::configureThisThread(rtPriority, rtCpu, &rtReport);
            rtConfigured = true;
        }
        const double now = teleop_link::now();
        cycleDt = cycleCount > 0 ? now - cycleStart : 0.0;
        cycleStart = now;
        ++cycleCount;
        rxNew = false;
        if (halted) {
            linkAlive = false;
            jog.stop();
            if (!haveOwnJp) {
                return NULL;
            }
            theirJp = ownJp;
            return &theirJp;
        }
        rxNew = link.poll(now);
        linkAlive = link.valid() && (now - link.latest().arrival <= TIMEOUT);
        if (!linkAlive) {
            jog.stop();  // the reference stays as it is
            return NULL;
        }
        const typename Link::Received& rx = link.latest();
        teleop_law::adoptMode(rx.mode, rx.modeEpoch, &mode, &modeEpoch, &modeAdoptions);
        rxAge = rx.timed ? now - rx.sampleTime : std::numeric_limits<double>::quiet_NaN();
        if (ageReference && rx.timed) {
            theirJp = teleop_law::agedReference(rx.jp, rx.jv, rxAge);
        } else {
            reference.update(rx.jp, rx.jv, rx.arrival, period);
            theirJp = reference.position;
        }
        theirJv = rx.jv;
        theirExtTorque = rx.extTorque;
        theirFlags = rx.flags;
        // setJ7Stick(): J7's reference is the stick's, from the link on.
        if (jogOn) {
            if (jogRebase && haveOwnJp) {
                jog.rebase(ownJp[JOG_JOINT], jogRange, jogLo, jogHi);
                jogRebase = false;
                trim.reset();
            }
            // setJ7Wrist(): the leader's partner joint, as an angle from its rest
            const double theirs = theirJp[JOG_JOINT] - jogReported;
            // The stick's lead looks at J7 without the leader's part: at how far J7 is behind the whole reference.
            jog.step(jogWanted.load(), period, state == State::LINKED, JOG_ACCELERATION,
                     haveOwnJp ? ownJp[JOG_JOINT] - trim.offset() : std::numeric_limits<double>::quiet_NaN(), jogLead);
            if (jog.isBased()) {
                trim.step(theirs, period, state == State::LINKED, jog.lowest() - jog.position(), jog.highest() - jog.position());
                theirJp[JOG_JOINT] = jog.position() + trim.offset();
                theirJv[JOG_JOINT] = jog.velocity() + trim.rate();
                jogState.store(jog.heldBack() != 0 ? jog.heldBack() : 2 * jog.atEnd(), std::memory_order_relaxed);
                jogAngle.store(haveOwnJp ? ownJp[JOG_JOINT] : jog.position(), std::memory_order_relaxed);
            }
        }
        return &theirJp;
    }

    Link link;
    const double TIMEOUT = 0.020;  // s without a packet: the link is lost
    State state;
    bool linkAlive;  // a packet within TIMEOUT (receive())
    std::atomic<bool> halted;  // halt()
    jp_type ownJp;  // this arm's position last cycle, its reference once halted
    bool haveOwnJp;
    Eigen::Matrix<double, DOF, 1> kp;
    Eigen::Matrix<double, DOF, 1> kd;
    Eigen::Matrix<double, DOF, 1> cf;
    int law;
    double period;    // s, the execution manager's
    double fadeTime;  // s both arms have been linked (teleop_law::forceChannel)
    double forceScale[4];  // J1-J4: --force-gain / teleop_law::FORCE_GAIN
    double forceCutoff;  // Hz, 0: off (--force-filter)
    jt_type forceFiltered;
    static constexpr double FORCE_LOCAL_MOST = 0.3;  // setForceLocal()
    static constexpr double FORCE_LOCAL_FADE = 1.0;  // s from none to the most
    std::atomic<double> localShare;                  // as asked for
    double localNow;                                 // as it is now, on its way there
    double localApplied;                             // ... times the force channel's own fades: this cycle's
    jt_type localFiltered;
    teleop_law::Notch<jt_type> localNotch;
    ContactGains<barrett::systems::PIDController<jp_type, jt_type>, typename barrett::systems::PIDController<jp_type, jt_type>::unitless_type> contactGains;
    static constexpr double WRIST_HOLD = 0.3;  // s the wrist's kp stays up after a mark, whatever the level (setContactGainWrist())
    double wristMarks, wristHold;              // the sensor's onset count last cycle; s left of that
    double notchHz;  // Hz, 0: off (--force-notch)
    std::atomic<int> mode;  // teleop_law::Mode (setMode(), or the leader's packets)
    std::atomic<unsigned int> modeEpoch;  // its change counter (teleop_link.h)
    std::atomic<unsigned int> modeAdoptions;
    std::atomic<unsigned int> linkLostEvents;
    teleop_law::ModeMix mix;  // the law's terms, fading to the mode
    teleop_law::Notch<jt_type> forceNotch;
    teleop_law::ReferenceTracker<Eigen::Matrix<double, DOF, 1>, double> reference;
    bool ageReference;  // setAgeReference()
    int rtPriority, rtCpu;  // setRealtime()
    bool rtConfigured;
    rt_thread::Report rtReport;
    TeleopRecorder* recorder;
    double cycleStart;  // s, CLOCK_MONOTONIC at receive(): this cycle's sample time
    double cycleDt;     // s since the previous cycle's
    unsigned long cycleCount;
    bool rxNew;         // a packet arrived this cycle
    double rxAge;       // s, this cycle's start minus the packet's sample time (NaN: not timed)
    bool sendOk;
    const ft_core::Report* ftReport;  // setFt()
    bool ftArm, ftWrist;
    std::atomic<double>* contactOut;  // setContactOutput()
    double wristFriction[3];  // Nm on J5-J7 (setWristFriction())
    uint32_t theirFlags;      // teleop_link::FLAG_*, from the leader's last packet
    uint32_t sendFlags;       // ... in this arm's
    std::atomic<bool> sendOnsets;  // setContactOnset()
    uint32_t sendAux;         // the spare word of this cycle's packet
    static constexpr double WRIST_MODEL_FADE = 0.5;      // s for a change of the share
    double wristModelShare;                              // setWristFrictionModel()
    double wristModelNow;                                // ... as applied
    bool wristModelRunning;                              // stepped since the link
    wrist_friction::Model wristModel;
    static const size_t JOG_JOINT = 6;                   // J7
    static constexpr double JOG_ACCELERATION = 10.0;     // rad/s^2
    bool jogOn, jogRebase;                               // setJ7Stick(); tryLink() asks for the rebase
    double jogRange, jogLo, jogHi, jogReported, jogLead;
    std::atomic<double> jogWanted;                       // rad/s (setJ7Rate())
    std::atomic<int> jogState;                           // getJ7Hold()
    std::atomic<double> jogAngle;
    joint_jog::Jog jog;
    joint_jog::Trim trim;                                // setJ7Wrist()
    static constexpr double TRIM_REPORT_MOST = 0.33;     // rad: the leader's J8 stops at +0.39 and -0.36


    jt_type compute_control(const jp_type& ref_pos, const jv_type& ref_vel, const jt_type& ref_extTorque,
                            const jp_type& cur_pos, const jv_type& cur_vel, const jt_type& cur_extTorque,
                            const jt_type& cur_grav, const jt_type& cur_dyn) {

        // cases where the follower and leader have the same control law

        jt_type u1 = 0.0 * cur_extTorque; // zero feedforward (equal to default P-P with gravity compensation)

        jt_type u2 = cur_dyn - cur_grav; // P-P with dynamic compensation

        jt_type u4 = -0.5 * ref_extTorque + cur_dyn - cur_grav; // PF-PF with ref external torque feedback and dynamic compensation (Lawrence's perfect transparency architecture);

        jt_type u6 = -0.5 * ref_extTorque -0.15 * (ref_extTorque + cur_extTorque) + cur_dyn - cur_grav; // it has the best performance

        jt_type u = (law == 1) ? u1 : (law == 2) ? u2 : (law == 6) ? u6 : u4;

        for (size_t i = 4; i < 7; ++i) {
            u[i] = 0.0;
        }
        return u;
    };
};
