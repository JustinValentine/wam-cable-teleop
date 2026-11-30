# Settings for ./wam. The next `wam teleop` reads them; a running session is
# not affected.

# The Docker container the arm programs run in.
CONTAINER=wam_ros_4c

# J6 friction feedforward on the wam8g, N m: about half the breakaway torque
# that wam8g_j6_friction measures.
J6_FRICTION=0.20

# Options of the two arm programs (docs/controllers.md). The force gains are
# what has run stably with the matched estimator and the options below; 0.8 on
# the follower bounced in hard presses. Without the extra options below, 0.3 to
# 0.4 is the conservative value.
FORCE_GAIN=0.7
LEADER_FORCE_GAIN=0.8
LEADER_ARGS="--law u4 --force-gain $LEADER_FORCE_GAIN --force-notch 35 --wrist --j6-friction $J6_FRICTION"
FOLLOWER_ARGS="--sync wam8g --law u4 --force-gain $FORCE_GAIN --force-notch 35"
FOLLOWER_CONF=/home/user/wam_ros/wam_ws/src/wam_teleop/config/follower-slax-skid-ft/follower.conf

# BarrettHand on the follower, from the navigation controller.
HAND_CONTROLLER=no
SPREAD_POSES=yes      # L2 + X steps the spread 0/50/100%; no: grasp only

# Robotiq 2F gripper from the navigation controller (docs/gripper.md):
# no | robotiq. Not together with HAND_CONTROLLER=yes: there is one controller.
GRIPPER=robotiq
# Its serial adapter as the container sees it. A name under /dev/serial/by-id/
# survives re-plugging; /dev/ttyUSB0 can come back as /dev/ttyUSB1.
GRIPPER_PORT=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
# More arguments for launch/robotiq_nav_controller.launch, for example
# auto_activate:=true or auto_restart:=true. joy_dev is the joystick device:
# js0 is the controller whether it is on USB or on Bluetooth.
GRIPPER_ARGS="joy_dev:=/dev/input/js0"

# Recording, in teleop_logs/:
#   native  each arm program writes teleop_<time>_<arm>.tlog from its control
#           loop, one row per cycle, without ROS (`wam log`, scripts/teleop_log.py)
#   bag     a rosbag of the joint states
#   both, no
RECORD=native

# CPU each arm's control thread is pinned to (empty: not pinned). Use two
# different physical cores.
LEADER_CPU=2
FOLLOWER_CPU=4

# CAN interface of each arm, matching bus.port in its configuration.
FOLLOWER_CAN=can0
LEADER_CAN=can1
# Transmit queue length `wam teleop` sets on each interface. Linux's default
# of 10 frames is too short for a PCI/PCIe card.
CAN_TXQUEUELEN=100

# The gripper's weight for the follower's force/torque sensor; `wam ft-cal`
# writes it.
FT_TOOL=wam_ws/src/wam_teleop/config/follower-slax-skid-ft/ft_tool.conf
FT_TOOL_IN=/home/user/wam_ros/$FT_TOOL   # the same file inside the container
FT_ORIGIN_Z=""   # m from the tool plate to the sensor's measuring origin, if known

# Extra options per arm (docs/controllers.md has each):
#   --model cable        the cable-drive model; --ff-friction and --ff-inertia
#                        set how much of its friction and inertia is fed
#                        forward (key m changes them live)
#   --reference age      advance the other arm's position by each packet's age
#   --ki-scale 0         no integral action in the position coupling (J1-J4)
#   --estimator matched  both arms estimate the external torque the same way
#   --ft log|arm|wrist|all   follower: use the force/torque sensor
#                        (docs/force-torque-sensor.md)
#   --wrist-force G      leader: gain on the sensor's wrist torques (key w)
LEADER_EXTRA="--model cable --ff-friction 0.8 --ff-friction-rest 0.7 --ff-friction-contact 0 --ki-scale 0 --reference age"
FOLLOWER_EXTRA="--ft all --ft-tool $FT_TOOL_IN --ki-scale 0 --reference age --model cable --ff-friction 0.7 --ff-friction-rest 0.3 --ff-friction-contact 0 --ff-inertia 0"
LEADER_EXTRA="$LEADER_EXTRA --estimator matched"
FOLLOWER_EXTRA="$FOLLOWER_EXTRA --estimator matched --align-loop"

# The follower's J7 on the navigation controller's stick (rad/s at full
# stick); the gripper then opens and closes on the triggers. Empty: J7
# follows the leader's J8.
J7_STICK="1.0"
J7_GAIN="24,0.2"
J7_LIMITS="-1.2,4.2"
if [ -n "$J7_STICK" ]; then
	FOLLOWER_EXTRA="$FOLLOWER_EXTRA --j7-stick $J7_STICK --j7-gain $J7_GAIN --j7-limits $J7_LIMITS --j7-wrist 1 --zero-button 0"
	GRIPPER_ARGS="$GRIPPER_ARGS triggers:=true"
fi

# The sensor's signals on the follower: the gripper's inertia taken out
# (accelerometer, turning), the wrist's friction model, contact detection.
FT_ACCEL=/home/user/wam_ros/wam_ws/src/wam_teleop/config/follower-slax-skid-ft/ft_accel.conf
FOLLOWER_EXTRA="$FOLLOWER_EXTRA --wrist-friction-model 0.5 --ft-inertia 1.3 --ft-accel-cal $FT_ACCEL"
FOLLOWER_EXTRA="$FOLLOWER_EXTRA --ft-accel-inertia 1 --ft-accel-hold 10 --ft-turning 1"
FOLLOWER_EXTRA="$FOLLOWER_EXTRA --contact-onset --contact-onset-fast 8 --contact-grow 1,1"
FOLLOWER_EXTRA="$FOLLOWER_EXTRA --hit-through 1 --hit-window 24 --hit-wrist 1 --hit-inertia 1"

# Stiffer in contact, on both arms alike so that the force scale stays.
FOLLOWER_EXTRA="$FOLLOWER_EXTRA --contact-gain 2 --contact-gain-wrist 1.3 --contact-gain-kd 1.2"
LEADER_EXTRA="$LEADER_EXTRA --contact-gain 2 --contact-gain-wrist 1.3 --contact-gain-kd 1.2"

# The leader's wrist: the sensor's wrist torques, the contact transient and
# the contact's vibration, with the damper and the feed guard's defaults.
LEADER_EXTRA="$LEADER_EXTRA --wrist-force 0.8 --wrist-limit 4.5 --wrist-damping 0.25"
LEADER_EXTRA="$LEADER_EXTRA --contact-pulse 3 --contact-pulse-hz 100 --contact-pulse-decay 6 --contact-pulse-lead 90"
LEADER_EXTRA="$LEADER_EXTRA --contact-pulse-most 0.8 --contact-pulse-least 0.4"
FOLLOWER_EXTRA="$FOLLOWER_EXTRA --vibration"
LEADER_EXTRA="$LEADER_EXTRA --wrist-vibration 3 --wrist-vibration-most 3 --wrist-vibration-axial 0,1,1"

# J4's force channel above 2 Hz at 0.2: against the elbow's rumble when
# something stiff is held.
LEADER_EXTRA="$LEADER_EXTRA --force-fast 1,1,1,0.2"

# The operator's arm carried (lib/arm_support.h): the controller's circle
# turns it on and adds to it, held it is off. --arm-support-elbow is where the
# operator's elbow sits, m out along the WAM's forearm from the WAM's elbow.
LEADER_EXTRA="$LEADER_EXTRA --arm-support-button 1 --arm-support-elbow 0.15"

# The settings each arm program prints at its start go to a file beside the
# recording (`wam settings` shows them); no: print them in the panes.
QUIET_START=yes

# Live view (lib/live_view.h): host:port of a computer running the viewer
# (github.com/JustinValentine/teleop-view). Needs RECORD=native. Empty: off.
LIVE_VIEW=""
if [ -n "$LIVE_VIEW" ]; then
	LEADER_EXTRA="$LEADER_EXTRA --live-view $LIVE_VIEW"
	FOLLOWER_EXTRA="$FOLLOWER_EXTRA --live-view $LIVE_VIEW"
fi
