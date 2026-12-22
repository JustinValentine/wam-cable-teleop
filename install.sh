#!/usr/bin/env bash
# Sets up a computer for the teleop. Run it in a clone of this repository:
#
#     ./install.sh              everything (asks for your password)
#     ./install.sh --no-sudo    only the container, the libraries and the programs
#
# It can be run again at any time: it does what is still missing. Nothing in it moves an arm.
# What each step does, and what to do after it: docs/install.md.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"
HERE=$PWD
WS=$HERE/workspace
SYSTEM=yes
[ "${1:-}" != --no-sudo ] || SYSTEM=no
trap 'echo; echo "install.sh stopped here. When the message above is dealt with, run it again: it goes on from there."' ERR
say() { printf '\n== %s\n' "$*"; }

# ---- 1. the computer ---------------------------------------------------------
if [ $SYSTEM = yes ]; then
	[ "$(id -u)" -ne 0 ] || { echo "Run it as yourself, not with sudo: it asks when it needs to."; exit 1; }
	. /etc/os-release
	case "$ID $VERSION_ID" in
	"ubuntu 20.04"|"ubuntu 22.04"|"ubuntu 24.04") ;;
	*) echo "This was written for Ubuntu 20.04, 22.04 and 24.04; this is $PRETTY_NAME."; exit 1 ;;
	esac

	say "1. Packages, Docker and the low-latency kernel"
	sudo apt-get update
	sudo apt-get install -y tmux git can-utils curl python3-numpy python3-yaml linux-lowlatency
	if ! command -v docker >/dev/null; then
		sudo apt-get install -y docker.io
	fi
	docker compose version >/dev/null 2>&1 || sudo apt-get install -y docker-compose-v2
	id -nG "$USER" | grep -qw docker || sudo usermod -aG docker "$USER"
	case "$(uname -r)" in
	*lowlatency*) ;;
	*)
		if grep -q GRUB_FLAVOUR_ORDER /etc/grub.d/10_linux; then   # Ubuntu 22.04 and later
			echo 'GRUB_FLAVOUR_ORDER="lowlatency"' | sudo tee /etc/default/grub.d/50-wam-lowlatency.cfg >/dev/null
			sudo update-grub
		fi ;;
	esac

	say "2. CAN interfaces and the controller"
	sudo install -m 755 install/can_up.sh /usr/local/sbin/wam_can_up
	sudo install -m 644 install/80-wam-can.rules install/99-nav_controller.rules /etc/udev/rules.d/
	sudo udevadm control --reload-rules
	sudo udevadm trigger --subsystem-match=input
	for i in /sys/class/net/can*; do
		[ -e "$i" ] || { echo "No CAN interface yet. They come up by themselves once the adapters are in."; break; }
		grep -q 1 "$i/carrier" 2>/dev/null || sudo /usr/local/sbin/wam_can_up "$(basename "$i")" || true
	done

	say "3. The wam command"
	sudo ln -sfn "$WS/wam" /usr/local/bin/wam
	ls -l /usr/local/bin/wam

	if ! docker info >/dev/null 2>&1; then
		# The docker group counts from the next login; go on as a member of it now.
		exec sg docker -c "'$HERE/install.sh' --no-sudo"
	fi
fi

# ---- 2. the two libbarretts ----------------------------------------------------
say "4. The two libbarretts (docs/two-libbarretts.md)"
get() {   # get FOLDER URL COMMIT [PATCH]
	if [ -d "$WS/libraries/$1/.git" ]; then
		echo "libraries/$1 is there already; left as it is."
		return
	fi
	local new=$WS/libraries/$1.part   # gets its name when it is complete
	rm -rf "$new" && mkdir -p "$WS/libraries"
	git clone -q "$2" "$new"
	git -C "$new" checkout -q "$3"
	[ -z "${4:-}" ] || git -C "$new" apply "$HERE/$4"
	mv "$new" "$WS/libraries/$1"
	echo "libraries/$1: $2 at $3${4:+, with $4}"
}
get leader https://github.com/JustinValentine/libbarrett-canopen.git ad46f47 install/leader-library.patch
get follower https://github.com/sergey-khl/libbarrett.git 73dcc94

# ---- 3. the container and the programs -------------------------------------------
say "5. The container (the first time this downloads about 2 GB)"
mkdir -p "$WS"/{opt/leader,opt/follower,wam_ws/src/wam_teleop,excitation,teleop_logs,pane_logs,calibration_logs}
WAM_CONTAINER=$(bash -c "IN=; source '$WS/wam_settings.sh'; echo \$CONTAINER")
export WAM_CONTAINER
docker compose -f install/compose.yml up -d --build

say "6. The libraries and the programs"
if [ -e "$WS/opt/leader/lib/libbarrett.so" ] && [ -e "$WS/opt/follower/lib/libbarrett.so" ]; then
	"$WS/wam" build
else
	"$WS/wam" build all
fi

say "7. Tests that need no robot"
"$WS/wam" test || echo "Some tests failed: see above."

say "Done. What is still missing on this computer:"
"$WS/wam" check || true
case "$(uname -r)" in
*lowlatency*) ;;
*) echo; echo "Restart the computer to get the low-latency kernel. If wam check still shows another one afterwards,"
   echo "choose it in the start-up menu: Advanced options, the entry with lowlatency." ;;
esac
echo
echo "Next: docs/install.md, \"After install.sh\"."
