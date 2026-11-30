#pragma once

/* One button of the navigation controller with two actions, a tap and a hold
 * (lib/tap_hold.h), for a program that has no other use of the
 * controller: leader --arm-support-button, the circle. Reads the joystick's
 * messages (sensor_msgs/Joy on /nav_controller_teleop/joy, as
 * lib/j7_stick_ros.h does for the follower) in a thread of its own, outside
 * the realtime loop, and calls onTap() and onHold() from that thread.
 *
 * Neither for a press during which one of two other buttons is down (the
 * gripper's triggers, with which the circle is the gripper's restart), and
 * none while the messages have stopped. */

#include <atomic>
#include <chrono>
#include <functional>
#include <string>
#include <thread>

#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <sensor_msgs/Joy.h>

#include "tap_hold.h"

class JoyButtonThread {
  public:
    JoyButtonThread(int button, int not1, int not2, const std::function<void()>& onTap, const std::function<void()>& onHold,
                    double hold = holdDefault(), const std::string& topic = joyTopic())
        : button(button), not1(not1), not2(not2), onTap(onTap), onHold(onHold), press(hold), down(false), other(false),
          have(false), seen(false), stopping(false) {
        nh.setCallbackQueue(&queue);
        sub = nh.subscribe(topic, 1, &JoyButtonThread::onJoy, this);
        thread = std::thread(&JoyButtonThread::run, this);
    }
    ~JoyButtonThread() {
        stopping = true;
        thread.join();
    }

    static std::string joyTopic() { return "/nav_controller_teleop/joy"; }
    static double holdDefault() { return 0.6; }  // s
    static constexpr double TIMEOUT = 0.3;       // s
    /* A joystick message has come at some time: the controller is there. */
    bool connected() const { return seen; }

  private:
    typedef std::chrono::steady_clock Clock;

    // Called from run(), in its thread.
    void onJoy(const sensor_msgs::Joy::ConstPtr& m) {
        last = Clock::now();
        have = true;
        seen = true;
        const auto is = [&m](int b) { return b >= 0 && b < static_cast<int>(m->buttons.size()) && m->buttons[b] != 0; };
        down = is(button);
        other = is(not1) || is(not2);
    }

    void run() {
        const auto period = std::chrono::milliseconds(10);
        auto next = Clock::now();
        while (!stopping) {
            next += period;
            queue.callAvailable();
            if (!(have && std::chrono::duration<double>(Clock::now() - last).count() <= TIMEOUT)) {
                press.release();
            } else {
                const double now_s = std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
                const tap_hold::Tap t = press.update(now_s, down, other);
                if (t == tap_hold::TAP && onTap) {
                    onTap();
                } else if (t == tap_hold::HELD && onHold) {
                    onHold();
                }
            }
            const auto t = Clock::now();
            if (t < next) {
                std::this_thread::sleep_until(next);
            } else {
                next = t;
            }
        }
    }

    const int button, not1, not2;
    const std::function<void()> onTap, onHold;
    tap_hold::TapHold press;
    bool down, other, have;
    std::atomic<bool> seen;
    Clock::time_point last;
    ros::NodeHandle nh;
    ros::CallbackQueue queue;
    ros::Subscriber sub;
    std::thread thread;
    std::atomic<bool> stopping;
};
