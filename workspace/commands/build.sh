# shellcheck shell=bash
# wam build and wam test: rebuild after a change to the code. Read by the
# launcher (wam). What needs a rebuild and what does not: docs/changing-things.md.

build_help() {
	cat <<'TXT'
wam build                    the arm programs, after a change in src/ (about a minute)
wam build leader-library     the leader's libbarrett (libraries/leader), then the programs
wam build follower-library   the follower's libbarrett (libraries/follower), then the programs
wam build all                both libraries and the programs
wam build undo               put back the programs from before the last build
wam test                     the tests that need no robot

The settings in wam_settings.sh and the arms' .conf files need no rebuild.
TXT
}

# ---- on the host -------------------------------------------------------------

build() {
	local what=${1:-programs}
	case "$what" in
	programs|leader-library|follower-library|all|undo) ;;
	*) build_help; [ "$what" = help ]; return ;;
	esac
	arms_free "Compiling takes time away from the control loops." || return 1
	ensure_container
	docker exec "$CONTAINER" "$IN/wam" _run build "$what"
}

run_tests() {
	arms_free "The tests use the same network ports." || return 1
	ensure_container
	docker exec "$CONTAINER" "$IN/wam" _run test
}

# ---- inside the container ------------------------------------------------------

PROGRAMS="leader_wam8g follower dynamics_excitation_canopen dynamics_excitation_legacy wam8g_j6_friction"
TESTS="low_latency_tests live_view_tests link_phase_tests wam8g_teleop_tests hand_reflect_tests cable_model_tests
	contact_pulse_tests clean_exit_tests robotiq_teleop_tests arm_gravity_tests wam8g_loopback_tests
	wam8g_loopback_tests_legacy j7_stick_tests wrist_friction_tests tool_inertia_tests hand_teleop_tests ft_bus_tests"
KEEP=$IN/wam_ws/previous        # the programs from before each build, the last five
BUILT=$IN/wam_ws/.built         # its date: when the last build that worked began (wam check)

jobs() { local n=$(($(nproc) / 2)); echo $((n > 0 ? n : 1)); }

# Runs a build step quietly; shows the errors, not the whole output, if it fails.
step() {
	local name=$1 log=$IN/wam_ws/build.log errors
	shift
	echo "$name ..."
	if nice -n 10 "$@" >"$log" 2>&1; then
		return 0
	fi
	echo
	echo "This did not build:"
	errors=$(grep -aE "(error|Error)[: ]|undefined reference" "$log" | grep -av "^make")
	head -n 15 <<<"${errors:-$(tail -n 15 "$log")}" | sed "s#$IN/wam_ws/src/wam_teleop/##; s/^/  /"
	echo "The first error is the one to fix. All of the output: wam_ws/build.log"
	return 1
}

library_prefix() { [ "$1" = leader ] && echo /opt/barrett-canopen || echo /opt/barrett; }

build_library() {   # leader|follower
	local source=$IN/libraries/$1 prefix
	prefix=$(library_prefix "$1")
	if [ ! -f "$source/CMakeLists.txt" ]; then
		echo "The $1's library is not in libraries/$1 (install.sh gets it)."
		return 1
	fi
	step "The $1's libbarrett: configuring" cmake -S "$source" -B "$IN/wam_ws/build-library-$1" \
		-DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_INSTALL_PREFIX="$prefix" -DCMAKE_INSTALL_RPATH="$prefix/lib" \
		-DCMAKE_BUILD_WITH_INSTALL_RPATH=ON -DWITH_PYTHON=OFF -DINSTALL_EXAMPLES=OFF -DINSTALL_SANDBOX=OFF &&
		step "The $1's libbarrett: compiling (a few minutes)" cmake --build "$IN/wam_ws/build-library-$1" -j "$(jobs)" &&
		step "The $1's libbarrett: installing in $prefix" cmake --install "$IN/wam_ws/build-library-$1" || return 1
	git -C "$source" describe --always --dirty >"$prefix/version.txt" 2>/dev/null
	return 0
}

# keep_programs [LIBRARY...]: a copy of the programs in use, and of the libraries about to change.
keep_programs() {
	local d=$KEEP/$(date +%Y%m%d_%H%M%S) p lib
	[ -x "$BIN/follower" ] || [ -x "$BIN/leader_wam8g" ] || return 0
	mkdir -p "$d"
	for p in $PROGRAMS robotiq_teleop; do [ -e "$BIN/$p" ] && cp -p "$BIN/$p" "$d/"; done
	for lib in "$@"; do
		p=$(library_prefix "$lib")
		[ ! -e "$p/lib/libbarrett.so" ] || cp -a "$p/." "$d/library-$lib"
	done
	[ ! -e "$BUILT" ] || cp -p "$BUILT" "$d/.built"
	ls -dt "$KEEP"/*/ | tail -n +6 | xargs -r rm -r
	echo "$d"
}

# restore_kept FOLDER: puts that copy back. The programs keep their old dates, so the next build
# sees that they are out of date. A library goes back with the programs that were built against it.
restore_kept() {
	local lib prefix
	for lib in leader follower; do
		[ -d "$1/library-$lib" ] || continue
		prefix=$(library_prefix $lib)
		find "$prefix" -mindepth 1 -delete && cp -a "$1/library-$lib/." "$prefix/" || return 1
		rm -rf "$IN/wam_ws/build/wam_teleop"   # compiled against the newer library
		echo "The $lib's libbarrett from before is back. Its source in libraries/$lib is as you left it."
	done
	find "$1" -maxdepth 1 -type f ! -name .built -exec cp -p {} "$BIN/" \;
	rm -f "$BUILT"
	[ ! -e "$1/.built" ] || cp -p "$1/.built" "$BUILT"
	rm -r "$1"
}

build_in_container() {
	local what=$1 kept libraries=""
	mkdir -p "$IN/wam_ws/src"
	if [ "$what" = undo ]; then
		kept=$(ls -dt "$KEEP"/*/ 2>/dev/null | head -n 1)
		[ -n "$kept" ] || { echo "There is no earlier build to go back to."; return 1; }
		restore_kept "$kept" || return 1
		echo "The programs from before the last build are back (built $(date -r "$BIN/follower" '+%d %b %H:%M'))."
		echo "The code in src/ is as you left it: the next wam build uses it."
		return
	fi
	case "$what" in
	all) libraries="leader follower" ;;
	*-library) libraries=${what%-library} ;;
	esac
	# shellcheck disable=SC2086
	kept=$(keep_programs $libraries)
	touch "$BUILT.new"
	# shellcheck disable=SC2086
	if ! compile $libraries; then
		[ -z "$kept" ] || { restore_kept "$kept"; echo "The programs from before are still in place."; }
		return 1
	fi
	mv "$BUILT.new" "$BUILT"
	echo "Built. The next wam teleop uses it.   (wam test checks it without a robot, wam build undo goes back)"
}

compile() {   # [LIBRARY...], then the programs
	local lib targets=$PROGRAMS
	for lib in "$@"; do
		build_library "$lib" || return 1
		# A program built against another version of its library is not safe to run: build them all again.
		rm -rf "$IN/wam_ws/build/wam_teleop"
	done
	cd "$IN/wam_ws" || return 1
	step "Configuring" catkin_make --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo --make-args wam_teleop_generate_messages -j"$(jobs)" || return 1
	# CMake leaves the gripper's program out when libgripper is not there
	case "$(make -C build help 2>/dev/null)" in
	*" robotiq_teleop"$'\n'*) targets="$targets robotiq_teleop" ;;
	*) echo "Note: without the Robotiq gripper's program: libgripper was not found (wam_ws/build.log)." ;;
	esac
	# shellcheck disable=SC2086
	step "The arm programs" make -C build -j"$(jobs)" $targets
}

# How an arm program ends: its input closed, Ctrl-C at the prompt, and the wait for Shift-Idle.
test_clean_exit() {
	local t=$BIN/clean_exit_tests
	timeout 20 "$t" eof </dev/null && timeout 20 "$t" wait idle && timeout 20 "$t" wait estop || return 1
	sleep 20 | timeout -s KILL 15 "$t" prompt &
	sleep 1
	pkill -INT -x clean_exit_test
	wait $!
}

# One test with a network and a /tmp of its own: the tests can then run side by side (several use the
# same ports and files), and none of them can see a CAN interface.
run_test() {
	if [ "$1" = clean_exit_tests ]; then
		test_clean_exit
	elif [ "$1" = cable_ident ]; then   # the model fit's (Python)
		python3 "$IN/wam_ws/src/wam_teleop/ident/tests/test_runs.py"
	elif [[ "$1" = wam8g_loopback_tests* ]] && [ $# -eq 1 ]; then
		# minutes of links in real time: in eight parts, side by side
		local part pids=() rc=0
		for part in 1 2 3 4 5 6 7 8; do
			run_test "$1" $part 8 >"$logs/$1.part$part" 2>&1 &
			pids+=($!)
		done
		for part in "${pids[@]}"; do wait "$part" || rc=1; done
		cat "$logs/$1".part? && rm "$logs/$1".part?
		return $rc
	else
		unshare --net --mount sh -c 'mount -t tmpfs tmpfs /tmp && ip link set lo up && exec timeout 900 "$@"' sh "$BIN/$1" "${@:2}"
	fi
}

test_in_container() {
	local t logs=$IN/wam_ws/test-logs failed=0 rc
	cd "$IN/wam_ws" || return 1
	# shellcheck disable=SC2086
	step "Building the tests" make -C build -j"$(jobs)" $TESTS || return 1
	echo "Running them ..."
	rm -rf "$logs" && mkdir -p "$logs"
	for t in $TESTS cable_ident; do
		(run_test "$t" >"$logs/$t.log" 2>&1; echo $? >"$logs/$t.exit") &
	done
	for t in $TESTS cable_ident; do
		while [ ! -s "$logs/$t.exit" ]; do sleep 0.5; done
		rc=$(cat "$logs/$t.exit"); rm "$logs/$t.exit"
		if [ "$rc" -eq 0 ]; then
			printf '  %-30s passed\n' "$t"
		else
			printf '  %-30s FAILED (exit %s): wam_ws/test-logs/%s.log\n' "$t" "$rc" "$t"
			failed=$((failed + 1))
		fi
	done
	wait
	[ $failed -eq 0 ] && echo "All passed." || echo "$failed failed."
	return $failed
}
