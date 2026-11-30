#pragma once

/* follower --j7-stick: the navigation controller's stick as a rate for the
 * follower's J7 (lib/joint_jog.h). Reads the joystick's messages
 * (sensor_msgs/Joy on /nav_controller_teleop/joy: the joy_node of
 * launch/robotiq_nav_controller.launch, which repeats them 50 times a second)
 * in a thread of its own, outside the realtime loop, and hands the rate to
 * setRate() a hundred times a second. Without a message for TIMEOUT the rate
 * is zero, and J7 holds where it is.
 *
 * Two buttons (the arrows right and left) change the speed at full stick, one
 * step of lib/speed_buttons.h per press, more while held; each change is one
 * line in the pane.
 *
 * One more button can be given an action of the caller's (follower
 * --zero-button: the cross takes the force/torque sensor's zero): onPress()
 * is called, in this thread, once per press held for speed_buttons::Press's
 * 0.3 s, unless one of two other buttons is down during it (the gripper's
 * triggers, with which the cross is the gripper's).
 *
 * When J7 does not go the stick's way the pane says why, once each time: J7 is
 * held back by something (a stop, a cable, what the gripper holds), or the
 * stick's range ends there (`hold`: the follower's getJ7Hold()). */

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <thread>

#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <sensor_msgs/Joy.h>

#include "joint_jog.h"
#include "speed_buttons.h"

class J7StickThread {
  public:
    /* speed: rad/s at full stick, its sign the direction. fasterButton and
     * slowerButton (-1: none) step it between slowest and fastest rad/s. */
    J7StickThread(int axis, double speed, const std::function<void(double)>& setRate, int fasterButton = -1,
                  int slowerButton = -1, double slowest = 0.0, double fastest = 0.0,
                  const std::function<int(double*)>& hold = std::function<int(double*)>(), double push = 0.0,
                  const std::string& topic = joyTopic(), int pressButton = -1, int pressNot1 = -1, int pressNot2 = -1,
                  const std::function<void()>& onPress = std::function<void()>())
        : axis(axis), sign(speed < 0.0 ? -1.0 : 1.0), fasterButton(fasterButton), slowerButton(slowerButton),
          pressButton(pressButton), pressNot1(pressNot1), pressNot2(pressNot2), onPress(onPress), pressDown(false), pressOther(false),
          stepper(std::fabs(speed), slowest > 0.0 ? slowest : std::fabs(speed), fastest > 0.0 ? fastest : std::fabs(speed)),
          setRate(setRate), hold(hold), push(push), value(0.0), faster(false), slower(false), have(false), fresh(false),
          axisMissing(false), holdNow(0), holdSaid(0), holdSaidAt(-1e9), stopping(false) {
        nh.setCallbackQueue(&queue);
        sub = nh.subscribe(topic, 1, &J7StickThread::onJoy, this);
        thread = std::thread(&J7StickThread::run, this);
    }
    ~J7StickThread() {
        stopping = true;
        thread.join();
        setRate(0.0);
    }

    static std::string joyTopic() { return "/nav_controller_teleop/joy"; }
    static constexpr double DEADBAND = 0.15;  // of the stick's travel: a resting thumb does not turn the joint
    static constexpr double TIMEOUT = 0.3;    // s
    static constexpr double SAY_AGAIN = 3.0;  // s before the same reason for J7 not moving is said again

  private:
    typedef std::chrono::steady_clock Clock;

    // Called from run(), in its thread.
    void onJoy(const sensor_msgs::Joy::ConstPtr& m) {
        last = Clock::now();
        have = true;
        faster = fasterButton >= 0 && fasterButton < static_cast<int>(m->buttons.size()) && m->buttons[fasterButton] != 0;
        slower = slowerButton >= 0 && slowerButton < static_cast<int>(m->buttons.size()) && m->buttons[slowerButton] != 0;
        const auto down = [&m](int b) { return b >= 0 && b < static_cast<int>(m->buttons.size()) && m->buttons[b] != 0; };
        pressDown = down(pressButton);
        pressOther = down(pressNot1) || down(pressNot2);
        if (axis >= 0 && axis < static_cast<int>(m->axes.size())) {
            value = m->axes[axis];
        } else {
            value = 0.0;
            if (!axisMissing) {
                axisMissing = true;
                printf("\nJ7 stick: the joystick messages have %zu axes, and axis %d is set for J7 (--j7-axis): J7 holds.\n>>> ",
                       m->axes.size(), axis);
                fflush(stdout);
            }
        }
    }

    void run() {
        const auto period = std::chrono::milliseconds(10);
        auto next = Clock::now();
        while (!stopping) {
            next += period;
            queue.callAvailable();
            const bool now = have && std::chrono::duration<double>(Clock::now() - last).count() <= TIMEOUT;
            if (now != fresh) {
                fresh = now;
                if (fresh) {
                    printf("\nJ7 stick: connected.\n>>> ");
                } else {
                    printf("\nJ7 stick: no joystick message for %.1f s: J7 holds.\n>>> ", static_cast<double>(TIMEOUT));
                }
                fflush(stdout);
            }
            if (!fresh) {
                stepper.release();
                press.release();
            } else {
                const double now_s = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
                if (press.update(now_s, pressDown, pressOther) && onPress) {
                    onPress();
                }
                const speed_buttons::Event e = stepper.update(now_s, faster, slower);
                if (e != speed_buttons::NONE) {
                    printf("\nJ7 stick: %.2f rad/s at full stick%s (right arrow: faster, left arrow: slower).\n>>> ",
                           stepper.value(), stepper.atHighest() ? ", the fastest" : (stepper.atLowest() ? ", the slowest" : ""));
                    fflush(stdout);
                }
            }
            setRate(fresh ? joint_jog::stickRate(value, DEADBAND, sign * stepper.value()) : 0.0);
            sayHold();
            const auto t = Clock::now();
            if (t < next) {
                std::this_thread::sleep_until(next);
            } else {
                next = t;
            }
        }
    }

    // Why J7 does not go the stick's way, when that begins.
    void sayHold() {
        if (!hold) {
            return;
        }
        double angle = 0.0;
        const int h = fresh ? hold(&angle) : 0;
        if (h == holdNow) {
            return;
        }
        holdNow = h;
        const double now = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
        if (h == 0 || (h == holdSaid && now - holdSaidAt < SAY_AGAIN)) {
            return;
        }
        holdSaid = h;
        holdSaidAt = now;
        if (h == 1 || h == -1) {
            printf("\nJ7 stick: J7 does not follow at %.2f rad: something holds it there (a stop, a cable, what the gripper\n"
                   "holds). The stick pushes with %.1f Nm at most, and not at all once it is let go.\n>>> ", angle, push);
        } else {
            printf("\nJ7 stick: end of its range (%.2f rad).\n>>> ", angle);
        }
        fflush(stdout);
    }

    const int axis;
    const double sign;  // of the speed given: which way the stick turns J7
    const int fasterButton, slowerButton;
    speed_buttons::Stepper stepper;  // rad/s at full stick
    const std::function<void(double)> setRate;
    const std::function<int(double*)> hold;  // the follower's getJ7Hold(); empty: nothing is said
    const double push;                       // Nm, for the note
    double value;         // the axis in the last message
    bool faster, slower;  // the two buttons in it
    const int pressButton, pressNot1, pressNot2;  // the button with the caller's action, and the two that take it away
    const std::function<void()> onPress;
    bool pressDown, pressOther;                   // ... in the last message
    speed_buttons::Press press;
    bool have, fresh, axisMissing;
    int holdNow, holdSaid;  // hold()'s last value, and the last one said
    double holdSaidAt;      // s
    Clock::time_point last;
    ros::NodeHandle nh;
    ros::CallbackQueue queue;
    ros::Subscriber sub;
    std::atomic<bool> stopping;
    std::thread thread;
};
