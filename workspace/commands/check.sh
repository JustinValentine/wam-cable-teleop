# shellcheck shell=bash
# wam check: is this computer ready for the teleop? wam files: where things are.
# Read by the launcher (wam).

good() { printf '  ok   %s\n' "$1"; }
bad() { printf '  --   %s\n         %s\n' "$1" "$2"; CHECK_BAD=$((CHECK_BAD + 1)); }

check_computer() {
	CHECK_BAD=0
	local i arm conf port info p lib f built
	echo "Computer"
	case "$(uname -r)" in
	*lowlatency*|*-rt*|*realtime*) good "kernel $(uname -r)" ;;
	*) bad "kernel $(uname -r) is not a low-latency one" "sudo apt install linux-lowlatency, then restart the computer (install.sh does the first)" ;;
	esac
	if ! docker info >/dev/null 2>&1; then
		bad "docker does not answer" "sudo usermod -aG docker \$USER, then log out and in (install.sh does this)"
		return 1
	fi
	docker inspect "$CONTAINER" >/dev/null 2>&1 && good "container $CONTAINER" ||
		{ bad "there is no container $CONTAINER" "./install.sh makes it"; return 1; }
	ensure_container

	echo "CAN"
	for arm in leader follower; do
		i=$(arm_can $arm)
		conf=$LEADER_CONF; [ $arm = follower ] && conf=$FOLLOWER_CONF
		port=$(sed -n 's/^[[:space:]]*port[[:space:]]*=[[:space:]]*\([0-9]*\).*/\1/p' "$(on_host "$conf")" | head -n 1)
		if [ "can$port" != "$i" ]; then
			bad "$arm: wam_settings.sh says $i, but its configuration says bus.port = $port" "make them agree: $(short "$(on_host "$conf")")"
		elif ! info=$(ip -details link show "$i" 2>/dev/null); then
			bad "$arm: there is no $i" "is the CAN adapter in? ip link lists what there is"
		elif ! grep -q "[<,]UP[,>]" <<<"$info" || ! grep -q "bitrate 1000000 " <<<"$info"; then
			bad "$arm: $i is not up at 1 Mbit/s" "wam teleop brings it up, or now: sudo $PKG/install/can_up.sh $i"
		else
			good "$arm: $i up at 1 Mbit/s, $(grep -o 'can state [A-Z-]*' <<<"$info")"
		fi
	done

	echo "Programs"
	for lib in "leader:/opt/barrett-canopen" "follower:/opt/barrett"; do
		if docker exec "$CONTAINER" test -e "${lib#*:}/lib/libbarrett.so"; then
			good "${lib%%:*}'s libbarrett in ${lib#*:}  $(docker exec "$CONTAINER" cat "${lib#*:}/version.txt" 2>/dev/null)"
		else
			bad "the ${lib%%:*}'s libbarrett is not built" "wam build ${lib%%:*}-library"
		fi
	done
	for arm in leader follower; do
		p=$(arm_program $arm)
		if [ ! -x "$p" ]; then
			bad "the $arm's program is not built" "wam build"
		else
			built=$REPO/wam_ws/.built; [ -e "$built" ] || built=$p
			f=$(find "$PKG/src" -name '*.h' -newer "$built" -o -name '*.cpp' -newer "$built" | head -n 1)
			[ -z "$f" ] && good "the $arm's program, built $(date -r "$p" '+%d %b %Y %H:%M')" ||
				bad "the $arm's program is older than the code (${f#"$PKG"/})" "wam build"
		fi
	done

	if [ "$GRIPPER" = robotiq ]; then
		[ -x "$REPO/wam_ws/devel/lib/wam_teleop/robotiq_teleop" ] && good "the gripper's program" ||
			bad "the gripper's program is not built" "wam build"
	fi

	echo "Calibration"
	for arm in leader follower; do
		if f=$(cal_log check $arm "$(arm_folder $arm)" "$(arm_header $arm)"); then
			good "$arm"
		else
			while read -r p; do bad "$p" "wam cal shows the dates, docs/calibration.md the steps"; done <<<"$f"
		fi
	done

	echo "Gripper and controller"
	[ -e /dev/nav_controller ] && good "navigation controller" || bad "the navigation controller is not connected" "press its PS button, or plug it in"
	if [ "$GRIPPER" = robotiq ]; then
		[ -e "$GRIPPER_PORT" ] && good "gripper on ${GRIPPER_PORT##*/}" ||
			bad "the gripper's serial adapter is not there" "is it plugged in? GRIPPER_PORT in wam_settings.sh is its full path: ls /dev/serial/by-id/*"
	fi
	echo
	[ $CHECK_BAD -eq 0 ] && echo "Ready." || echo "$CHECK_BAD to look at (marked --)."
	[ $CHECK_BAD -eq 0 ]
}

short() { local p; p=$(realpath -m "$1" 2>/dev/null || echo "$1"); echo "${p/#$HOME/\~}"; }

show_files() {
	local l f
	l=$(short "$(arm_folder leader)"); f=$(short "$(arm_folder follower)")
	cat <<TXT
Settings (no rebuild; they count from the next start)
  gains and options of both arms   $(short "$REPO/wam_settings.sh")
  leader's wrist gains, CAN        $l/wam8g.conf, default.conf
  follower's position gains, CAN   $f/wam7w.conf, follower.conf
  gripper's buttons and speeds     $(short "$PKG/config/robotiq_nav_controller.yaml")

Calibrations of the leader (written by wam cal)
  zero                             $l/calibration_data/wam8g/zerocal.conf
  gravity                          $l/calibration_data/wam8g/gravitycal.conf
  dynamics model                   $(short "$PKG/src/lib/cable_params_leader.h")
  when each was done               $l/calibrations.txt

Calibrations of the follower
  zero                             $f/calibration_data/wam7w/zerocal.conf
  gravity                          $f/calibration_data/wam7w/gravitycal.conf
  gripper's weight                 $f/ft_tool.conf
  dynamics model                   $(short "$PKG/src/lib/cable_params_follower.h")
  when each was done               $f/calibrations.txt

Code (then: wam build)
  the arm programs                 $(short "$PKG/src")/leader_wam8g.cpp, follower.cpp
  leader's position gains, J1-J4   $(short "$PKG/src/lib/wam8g_teleop.h")
  the algorithms                   $(short "$PKG/src/lib")/
                                   docs/changing-things.md says which file does what
  the leader's libbarrett          $(short "$REPO/libraries/leader")   (installed in the container's /opt/barrett-canopen)
  the follower's libbarrett        $(short "$REPO/libraries/follower")   (installed in the container's /opt/barrett)

What it writes
  recordings of the teleop         $(short "$REPO/teleop_logs")
  what each pane printed           $(short "$REPO/pane_logs")
  runs for the dynamics model      $(short "$REPO/excitation")
  fitted models                    $(short "$PKG/ident/models")
TXT
}
