# shellcheck shell=bash
# wam cal: every calibration of both arms. Read by the launcher (wam).
# What each one is and when to redo it: docs/calibration.md.

# The wrist's gains for the zero calibration only (stiffer_wrist.py): kp, ki in
# N m/rad(/s), integral limit in N m, for the last three joints.
ZERO_WRIST_follower=("50 50 8" "5 5 2" "1.5 1.5 0.5")
ZERO_WRIST_leader=("30 15 15" "10 5 5" "0.5 0.2 0.2")

cal_help() {
	cat <<'TXT'
wam cal                          when each arm was calibrated, and what has to be redone

Do these in order, for the arm that changed. The arm MOVES BY ITSELF in all of them.
wam cal tension follower [J...]  take up slack in the cables (J1-J4 unless joints are named)
wam cal zero ARM                 where each joint's zero is
wam cal gravity ARM              the torques that hold the arm up
wam cal gripper                  the gripper's weight, for the force sensor (follower)

The dynamics model (friction and inertia), after the ones above:
wam cal excite ARM NAME          one fast 60 s run. Do four; the first only warms the arm up
wam cal slow ARM                 the slow friction runs, A and B, about half an hour each
wam cal runs ARM                 the recordings there are, and which can be used
wam cal fit ARM                  fit a model to them. Changes nothing in the teleop
wam cal model ARM [RECORD]       put a fitted model in the code. Then: wam build

wam cal j6                       measure the friction of the leader's J6, for --j6-friction

wam cal save ARM NAME            keep the gravity and gripper calibrations in use under a name
wam cal use ARM NAME             put them back, for example after working without the gripper

ARM is leader or follower. Where every file is: wam files. More: docs/calibration.md
TXT
}

# ---- on the host -------------------------------------------------------------

arm_folder() { [ "$1" = leader ] && echo "$REPO/config/wam8g" || echo "$(on_host "$(dirname "$FOLLOWER_CONF")")"; }
arm_data() { [ "$1" = leader ] && echo "$(arm_folder leader)/calibration_data/wam8g" || echo "$(arm_folder follower)/calibration_data/wam7w"; }
arm_header() { echo "$PKG/src/lib/cable_params_$1.h"; }
arm_program() { [ "$1" = leader ] && echo "$REPO/wam_ws/devel/lib/wam_teleop/leader_wam8g" || echo "$REPO/wam_ws/devel/lib/wam_teleop/follower"; }
arm_can() { [ "$1" = leader ] && echo "$LEADER_CAN" || echo "$FOLLOWER_CAN"; }
cal_log() { python3 "$REPO/commands/calibrations.py" "$@"; }

cal_status() {
	local arm
	for arm in leader follower; do
		cal_log status $arm "$(arm_folder $arm)" "$(arm_header $arm)" "$(arm_program $arm)"
		echo
	done
	echo "wam cal help: what you can do.  wam files: where everything is."
}

# before_moving ARM: the arm is free and its CAN interface is up.
before_moving() {
	arms_free || return 1
	ensure_container
	check_can "$(arm_can "$1")" "$1"
}

place_and_activate() {
	echo "  1. Clear everything out of the arm's reach and hold the E-stop."
	echo "  2. Put the $1 at its home position and press Shift-Idle."
	echo "  3. Press Shift-Activate when the program asks."
}

go_on() { local r; read -r -p "Enter to start, Ctrl-C to leave: " r; }

# after_calibration ARM KIND FILE BEFORE NEXT: notes a new file in calibrations.txt.
after_calibration() {
	local arm=$1 kind=$2 file=$3 before=$4 next=$5
	give_back
	if [ ! -e "$file" ] || [ "$(sha1sum "$file" | cut -d' ' -f1)" = "$before" ]; then
		echo; echo "Nothing new was written, so nothing changed."
		return 1
	fi
	cal_log add "$arm" "$(arm_folder "$arm")" "$kind" "$file"
	echo; echo "Written: ${file#"$REPO"/}   (the one before: $(basename "$file").1)"
	[ -z "$next" ] || echo "Next: $next"
}
# older FILE COPY: COPY becomes FILE.1, and what was FILE.1 becomes FILE.2, as Barrett's programs do it.
older() {
	local n=1
	while [ -e "$1.$n" ]; do n=$((n + 1)); done
	for (( ; n > 1; n--)); do mv "$1.$((n - 1))" "$1.$n"; done
	mv "$2" "$1.1"
}
hash_of() { [ -e "$1" ] && sha1sum "$1" | cut -d' ' -f1; }

cal() {
	local what=${1:-status} arm=${2:-} file before
	case "$what" in
	status) cal_status; return ;;
	help|-h|--help) cal_help; return ;;
	gripper) arm=follower ;;
	j6) arm=leader ;;
	zero|gravity|tension|excite|slow|runs|fit|model|save|use) ;;
	*) cal_help; return 1 ;;
	esac
	case "$arm" in
	leader|follower) ;;
	*) echo "Which arm? wam cal $what leader, or wam cal $what follower."; return 1 ;;
	esac
	case "$what" in
	zero)
		before_moving "$arm" || return 1
		file=$(arm_data "$arm")/zerocal.conf; before=$(hash_of "$file")
		echo "Zero calibration of the $arm. It moves by itself to a few poses."
		place_and_activate "$arm"
		echo "  4. In each step Enter moves the arm. Turn the joint with the arrow keys (left and right"
		echo "     choose the digit, up and down change it) until its marks line up. Enter records it."
		go_on
		docker exec -it "$CONTAINER" "$IN/wam" _run cal-zero "$arm"
		after_calibration "$arm" zero "$file" "$before" "wam cal gravity $arm" ;;
	gravity)
		before_moving "$arm" || return 1
		file=$(arm_data "$arm")/gravitycal.conf; before=$(hash_of "$file")
		echo "Gravity calibration of the $arm. It moves by itself all around its base and stops in each"
		echo "pose for a few seconds. Do not touch it. Ctrl-C stops it."
		place_and_activate "$arm"
		echo "  Is the $([ "$arm" = leader ] && echo handle || echo gripper) on, as it will be in use? The calibration holds for what is on the arm now."
		go_on
		docker exec -it "$CONTAINER" "$IN/wam" _run cal-gravity "$arm"
		after_calibration "$arm" gravity "$file" "$before" \
			"$([ "$arm" = follower ] && echo "wam cal gripper, then ")the dynamics model (wam cal help)" ;;
	tension)
		[ "$arm" = follower ] || { echo "Only the follower is tensioned this way."; return 1; }
		shift 2
		cal_tension "$@" ;;
	gripper)
		shift
		cal_gripper "$@" ;;
	excite|slow)
		shift 2
		cal_run "$what" "$arm" "$@" ;;
	j6)
		before_moving leader || return 1
		echo "Friction of the leader's J6. The arm goes straight up by itself; then J6 is pushed harder and"
		echo "harder, both ways, until it moves. Put about half of what it prints in --j6-friction (wam_settings.sh)."
		place_and_activate leader
		go_on
		docker exec -it "$CONTAINER" "$IN/wam" _run j6 ;;
	runs|fit|model)
		shift 2
		cal_model "$what" "$arm" "$@" ;;
	save|use)
		[ -n "${3:-}" ] || { echo "Which set? There are: $(cal_log saved "$arm" "$(arm_folder "$arm")" | tr '\n' ' ')"; return 1; }
		[ "$what" = save ] || arms_free || return 1
		cal_log "$what" "$arm" "$(arm_folder "$arm")" "$3" ;;
	esac
}

cal_tension() {
	local joints="${*:-1 2 3 4}" j ok log last note
	last=$(ls -t "$REPO"/calibration_logs/tension_*.log 2>/dev/null | head -n 1)
	for j in $joints; do
		[[ "$j" =~ ^[1-6]$ ]] || { echo "wam cal tension follower takes joints 1 to 6 (1 2 3 4 if none are named)."; return 1; }
	done
	before_moving follower || return 1
	echo "Tensioning the follower's cables, joints $joints. Each joint goes to near its stops, the motor pulls the"
	echo "slack in, and then the joint sweeps its whole range five times (J1 140, J2 108, J3 150 degrees each way)."
	echo "The gripper's cable needs slack all along the arm."
	place_and_activate follower
	case " $joints " in
	*" 5 "*|*" 6 "*)
		echo "  J5 and J6 turn the wrist through about 300 degrees: take the gripper off, or unplug and free its cable."
		read -r -p "Type wrist to go on: " ok
		[ "$ok" = wrist ] || { echo "Stopped."; return 1; } ;;
	*) go_on ;;
	esac
	docker exec -it "$CONTAINER" "$IN/wam" _run cal-tension "$joints"
	give_back
	log=$(ls -t "$REPO"/calibration_logs/tension_*.log 2>/dev/null | head -n 1)
	if grep -q "Successfully Tensioned" "$log" 2>/dev/null && [ "$log" != "$last" ]; then
		grep -q "Routine Complete" "$log" || note="; stopped before its end"
		cal_log add follower "$(arm_folder follower)" tension "$log" "joints $joints${note:-}"
		echo "Next: wam cal zero follower. The zero, gravity, gripper and model calibrations no longer hold."
	elif grep -q "Slack taken up" "$log" 2>/dev/null && [ "$log" != "$last" ]; then
		cal_log add follower "$(arm_folder follower)" tension "$log" "joints $joints; stopped before its end"
		echo "It stopped before its end, with a cable half done: run it again."
	else
		echo "No cable was tensioned."
		return 1
	fi
}

# The gripper's weight. Without a file the follower records one itself.
cal_gripper() {
	local file=${1:-} stamp window tool before
	tool=$(on_host "$FT_TOOL"); before=$(hash_of "$tool")
	if [ -z "$file" ]; then
		before_moving follower || return 1
		stamp=$(date +%Y%m%d_%H%M%S)
		echo "The gripper's weight. The follower goes to its start pose and turns its wrist through 15 poses,"
		echo "about a minute and a half. The gripper must be empty and touch nothing."
		place_and_activate follower
		go_on
		docker exec -it "$CONTAINER" "$IN/wam" _run ftcal "$stamp"
		give_back
		file=$REPO/teleop_logs/ftcal_${stamp}_follower.tlog
		[ -s "$file" ] || { echo "The run did not finish: nothing was fitted."; return 1; }
	fi
	# Only where J7 is at its start angle: turning J7 loads the sensor by itself (lib/ft_cal_poses.h).
	case "$(basename "$file")" in ftcal_*) window="--j7-window 0.1" ;; *) window="" ;; esac
	[ ! -e "$tool" ] || cp -p "$tool" "$tool.old"
	# shellcheck disable=SC2086
	if python3 "$PKG/scripts/ft_tool_cal.py" "$file" -o "$tool" $window ${FT_ORIGIN_Z:+--origin-z "$FT_ORIGIN_Z"} &&
		[ "$(hash_of "$tool")" != "$before" ]; then
		[ ! -e "$tool.old" ] || older "$tool" "$tool.old"
	else
		rm -f "$tool.old"
	fi
	after_calibration follower gripper "$tool" "$before" "the dynamics model, if the arm was calibrated as well (wam cal help)"
}

# One recording for the dynamics model: excite NAME (fast), or slow [A|B].
cal_run() {
	local what=$1 arm=$2 name=${3:-} out files f
	before_moving "$arm" || return 1
	mkdir -p "$REPO/excitation"
	if [ "$what" = excite ]; then
		[[ "$name" =~ ^[A-Za-z0-9_-]+$ ]] || { echo "Give the run a name: wam cal excite $arm warmup, then 1, 2 and 3."; return 1; }
		out=${arm}_$(date +%Y%m%d_%H%M)_$name.dat
		echo "Fast run of the $arm: J1-J4 swing through large, fast motions for 60 s, then the arm goes"
		echo "straight up and home."
		place_and_activate "$arm"
		go_on
		docker exec -it "$CONTAINER" "$IN/wam" _run excite "$arm" "$out"
		give_back
		run_saved "$arm" "$out"
		return
	fi
	case "${name^^}" in
	"") files="A B" ;;
	A|B) files=${name^^} ;;
	*) echo "wam cal slow $arm does A and then B; wam cal slow $arm A does one of them."; return 1 ;;
	esac
	docker exec "$CONTAINER" "$IN/wam" _run ident slow "$arm" || return 1
	give_back
	echo "Slow friction runs of the $arm: each of J1-J4 turns slowly back and forth, then the two motors of"
	echo "J2 and J3 one at a time. That is where the friction shows."
	slow_length $files
	place_and_activate "$arm"
	go_on
	for f in $files; do
		[ "$f" = "${files%% *}" ] || { echo; echo "Now $f. Put the arm at home."; go_on; }
		out=${arm}_$(date +%Y%m%d_%H%M)_slow_$f.dat
		docker exec -it "$CONTAINER" "$IN/wam" _run excite "$arm" "$out" "$(slow_file "$f")"
		give_back
		run_saved "$arm" "$out" || return 1
	done
}
slow_file() { echo "excitation/slow_standard_$1.txt"; }
slow_length() {   # A B: from the last time in each trajectory
	local f
	for f in "$@"; do echo "$f takes $(tail -n 1 "$REPO/$(slow_file "$f")" | awk '{ printf "%.0f", $1 / 60 }') minutes."; done
}
run_saved() {
	if [ -s "$REPO/excitation/$2" ]; then
		echo "Recorded: excitation/$2"
		echo "When you have them all: wam cal fit $1"
	else
		echo "No recording was made."
		return 1
	fi
}

cal_model() {
	local what=$1 arm=$2
	shift 2
	[ "$what" != model ] || arms_free || return 1
	ensure_container
	[ "$what" != model ] || what=install
	# with the paths as they are on this computer, not in the container
	docker exec "$CONTAINER" "$IN/wam" _run ident "$what" "$arm" "$@" |
		sed -u "s#$IN/wam_ws/src/wam_teleop#$PKG#g; s#$IN/#$REPO/#g"
	local rc=${PIPESTATUS[0]}
	give_back
	return $rc
}

# ---- inside the container ------------------------------------------------------

# barrett_utility ARM PROGRAM [zero] [ARGUMENTS]: Barrett's calibration programs. They read and write
# under ~/.barrett, whatever BARRETT_CONFIG_FILE says, so each arm gets a HOME of its own whose
# .barrett is that arm's configuration folder, and that arm's library.
barrett_utility() {
	local arm=$1 program=$2 how=${3:-} conf folder prefix home=/tmp/wam-cal-$1
	[ "$arm" = leader ] && conf=$LEADER_CONF prefix=/opt/barrett-canopen || { conf=$FOLLOWER_CONF; prefix=/opt/barrett; }
	folder=$(dirname "$conf")
	rm -rf "$home" && mkdir -p "$home"
	if [ "$how" = zero ]; then
		# a copy of the configuration with a stiffer wrist; the results still go to the real folder
		mkdir "$home/.barrett"
		cp "$folder"/*.conf "$home/.barrett/"
		ln -s "$folder/calibration_data" "$home/.barrett/calibration_data"
		local gains="ZERO_WRIST_${arm}[@]"
		python3 "$IN/commands/stiffer_wrist.py" "$home/.barrett/$([ "$arm" = leader ] && echo wam8g || echo wam7w).conf" "${!gains}" || return 1
		conf=$home/.barrett/$(basename "$conf")
		shift 3
	else
		ln -s "$folder" "$home/.barrett"
		shift 2
	fi
	export HOME=$home BARRETT_CONFIG_FILE=$conf
	export LD_LIBRARY_PATH=$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}   # both libraries are called libbarrett.so
	stdbuf -oL -eL "$prefix/bin/$program" "$@"   # line by line, also into a log
}

cal_in_container() {
	local what=$1 arm=${2:-}
	shift
	case "$what" in
	cal-zero) barrett_utility "$arm" bt-wam-zerocal zero ;;
	cal-gravity) barrett_utility "$arm" bt-wam-gravitycal ;;
	cal-tension)
		mkdir -p "$IN/calibration_logs"
		set -o pipefail
		# shellcheck disable=SC2086
		barrett_utility follower bt-wam-autotension $1 2>&1 | tee "$IN/calibration_logs/tension_$(date +%Y%m%d_%H%M%S).log" ;;
	excite)
		# excite ARM OUT [TRAJECTORY]
		local program=dynamics_excitation_legacy cpu=$FOLLOWER_CPU
		export BARRETT_CONFIG_FILE=$FOLLOWER_CONF
		if [ "$arm" = leader ]; then
			program=dynamics_excitation_canopen cpu=$LEADER_CPU
			export BARRETT_CONFIG_FILE=$LEADER_CONF
		fi
		[ -n "$cpu" ] && [ -d "/sys/devices/system/cpu/cpu$cpu" ] && export EXCITATION_RT_CPU=$cpu
		cd "$IN" || return 1
		"$BIN/$program" ${3:+--trajectory "$3"} "excitation/$2" ;;
	j6)
		export BARRETT_CONFIG_FILE=$LEADER_CONF
		"$BIN/wam8g_j6_friction" ;;
	ident)
		cd "$IN/wam_ws/src/wam_teleop/ident" && python3 -m cable_ident "$@" ;;
	esac
}
