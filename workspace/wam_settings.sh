# Settings of the teleop. Edit, save, then start it again with `wam teleop`.
# Nothing here needs a rebuild, and a running session is not affected.
#
# Each line in the two lists below is an option of that arm's program.
#   Try a value live:    most have a key in the arm's pane (docs/running.md)
#   Leave one out:       put a # in front of its line. The program then uses its own
#                        default, which for the lines marked * is not "off"
#   What they all do:    docs/controllers.md, or `wam options leader`
#   What ran last time:  wam settings

# ---- Leader (the arm you hold) ----------------------------------------------
LEADER_OPTIONS=(
	--law u4                       # * four-channel. u2: no force channels, u1: position only
	--force-gain 0.8               # how much of the follower's contact force you feel, J1-J4
	--force-notch 35               # Hz, notch in that force. Against a ring at 30-43 Hz
	--force-fast 1,1,1,0.2         # share of it above 2 Hz per joint. J4 at 1 rumbles when holding stiff things

	--model cable                  # dynamics model: src/lib/cable_params_leader.h (wam cal fit)
	--estimator matched            # estimate your push the same way on both arms
	--ff-friction 0.7              # share of the cable friction compensated while moving
	--ff-friction-rest 0.3         # * the same at rest. Too high and the arm drifts when let go
	--ff-friction-contact 0        # * the same in contact
	--ff-inertia 0                 # share of the inertia compensated
	--j6-friction 0.20             # N m, bearing friction of J6

	--reference age                # correct the follower's position for the link's delay
	--ki-scale 0                   # * no integral action in the position coupling

	--contact-gain 2               # J1-J4 this much stiffer in contact. Keep the same on the follower
	--contact-gain-kd 1.2          # * damping factor in contact. At 2 the arms hum at 50 Hz
	--contact-gain-wrist 1.3       # the same for the wrist

	--wrist                        # use the three wrist joints
	--wrist-force 0.8              # how much of the sensor's wrist torque you feel
	--wrist-limit 4.5              # N m, the most the wrist feedback may push
	--wrist-damping 0.25           # * against a 10 Hz wrist swing. More makes the wrist feel heavy

	--contact-pulse 3              # click at a touch: N m per m/s of approach
	--contact-pulse-most 0.8       # N m, largest click
	--contact-pulse-least 0.4      # N m, smallest click
	--contact-pulse-hz 100         # shape of the click
	--contact-pulse-decay 6        # ms
	--contact-pulse-lead 90        # degrees
	--wrist-vibration 3            # texture and scraping felt in the wrist
	--wrist-vibration-most 3       # N m
	--wrist-vibration-axial 0,1,1  # which of J6,J7,J8 play it. J6 rings

	--arm-support-button 1         # the controller's circle carries the weight of your arm
	--arm-support-elbow 0.15       # m, where your elbow sits past the arm's elbow
)

# ---- Follower (the arm with the gripper) -------------------------------------
FOLLOWER_CONF=$IN/wam_ws/src/wam_teleop/config/follower-slax-skid-ft/follower.conf   # which arm it is
FT_TOOL=$(dirname "$FOLLOWER_CONF")/ft_tool.conf     # the gripper's weight, written by `wam cal gripper`
FT_ACCEL=$(dirname "$FOLLOWER_CONF")/ft_accel.conf   # the sensor's accelerometer

FOLLOWER_OPTIONS=(
	--sync wam8g                   # the leader's start pose
	--law u4                       # * as on the leader
	--force-gain 0.7               # how much of your push it adds to its motion, J1-J4
	--force-notch 35               # Hz, as on the leader

	--ft all                       # use the force/torque sensor: all, wrist, arm, or log (record only)
	--ft-tool "$FT_TOOL"
	--ft-accel-cal "$FT_ACCEL"
	--ft-accel-inertia 1           # take the gripper's own inertia out of the force
	--ft-accel-hold 10             # ms the accelerometer is ignored after it hits its limit
	--ft-inertia 1.3               # the same from the joints, if the accelerometer stops
	--ft-turning 1                 # and the gripper's turning

	--model cable                  # dynamics model: src/lib/cable_params_follower.h (wam cal fit)
	--estimator matched
	--ff-friction 0.7              # these four as on the leader
	--ff-friction-rest 0.3         # *
	--ff-friction-contact 0        # *
	--ff-inertia 0
	--wrist-friction-model 0.5     # share of the wrist's friction compensated

	--reference age
	--ki-scale 0                   # *
	--align-loop                   # start 2 ms after the leader's loop. Start the leader first

	--contact-gain 2               # keep these three the same as on the leader
	--contact-gain-kd 1.2          # *
	--contact-gain-wrist 1.3

	--contact-onset                # tell the leader when something is touched
	--contact-onset-fast 8         # N, a jump that counts as a touch at once
	--contact-grow 1,1             # also when a contact suddenly grows
	--vibration                    # send texture and scraping
	--hit-through 1                # let the first moment of a hit through unfiltered
	--hit-window 24                # ms
	--hit-wrist 1
	--hit-inertia 1

	# J7 on the controller's stick. To turn it with the leader's J8 instead, put a #
	# in front of the four --j7 lines and delete triggers:=true below.
	--j7-stick 1.0                 # rad/s at full stick
	--j7-gain 24,0.2               # stiffness and damping of J7
	--j7-limits -1.2,4.2           # rad, J7's own stops on this arm
	--j7-wrist 1                   # the leader's J8 turns it as well
	--zero-button 0                # hold the cross to zero the force sensor
)

# ---- Gripper -----------------------------------------------------------------
GRIPPER=robotiq                    # robotiq or no
GRIPPER_PORT=/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0   # the full path: `ls /dev/serial/by-id/*`
GRIPPER_ARGS="joy_dev:=/dev/input/js0 triggers:=true"           # the controller; open and close on the triggers
HAND_CONTROLLER=no                 # yes for a BarrettHand instead (then GRIPPER=no)
SPREAD_POSES=yes                   # BarrettHand: L2 + X steps its spread

# ---- This computer -----------------------------------------------------------
LEADER_CAN=can1                    # the same number as bus.port in config/wam8g/default.conf
FOLLOWER_CAN=can0                  # the same number as bus.port in the follower's follower.conf
CAN_TXQUEUELEN=100                 # frames. Linux's 10 is too few
LEADER_CPU=2                       # CPU of each control loop: two different fast cores (`lscpu -e`)
FOLLOWER_CPU=4
CONTAINER=wam_teleop               # the Docker container
RECORD=native                      # native: one .tlog per arm in teleop_logs/. bag, both, no
QUIET_START=yes                    # start-up settings go to a file (wam settings), not the pane
LIVE_VIEW=""                       # host:port of a computer running teleop-view. Empty: off
