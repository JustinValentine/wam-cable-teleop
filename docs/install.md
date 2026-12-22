# Setting up a new computer

You need a PC with Ubuntu 20.04, 22.04 or 24.04, two PEAK CAN interfaces (one
per arm), a few free CPU cores and about 10 GB of disk.

## 1. Install

```bash
sudo apt install git
git clone https://github.com/JustinValentine/wam-cable-teleop.git
cd wam-cable-teleop
./install.sh
```

It asks for your password once or twice. It can be run again at any time and
only does what is missing. What it does:

1. installs Docker, tmux and the low-latency kernel;
2. makes the CAN interfaces come up at 1 Mbit/s by themselves, and gives the
   navigation controller a fixed name;
3. makes `wam` a command;
4. downloads the two libbarretts into `workspace/libraries/`;
5. builds the container;
6. builds the libraries and the arm programs;
7. runs the tests that need no robot;
8. prints what is still missing.

Then restart the computer, for the new kernel.

Steps 4 to 8 have been tried from scratch. Steps 1 to 3 have not been run on a
new computer yet (December 2026): if one of them fails, fix it here too.

## 2. After install.sh

Do these once, in this order. `wam check` tells you what is left.

1. **CAN.** Connect the arms. The leader is expected on `can1` and the
   follower on `can0`. If yours are the other way round, swap the plugs. Or
   change the number in two places for each arm: `LEADER_CAN` or
   `FOLLOWER_CAN` in `workspace/wam_settings.sh`, and `port` in
   `workspace/config/wam8g/default.conf` or
   `config/follower-slax-skid-ft/follower.conf`.
2. **Gripper.** Plug in its serial adapter and put the full path that
   `ls /dev/serial/by-id/*` shows in `GRIPPER_PORT` in
   `workspace/wam_settings.sh`.
3. **Controller.** Pair the navigation controller over Bluetooth, or plug it
   in. `wam joytest` shows its buttons.
4. **CPUs.** `LEADER_CPU` and `FOLLOWER_CPU` in `wam_settings.sh` are the
   cores the two control loops run on. Take two different fast cores
   (`lscpu -e`: a different CORE, the highest MAXMHZ).
5. **Calibration.** The repository has the calibrations of our two arms. With
   the same arms you can go on. With any other arm, calibrate it first:
   [calibration.md](calibration.md).

Then [running.md](running.md).

## If something does not work

| What you see | What to do |
| --- | --- |
| `docker does not answer` | log out and in, so that you are in the docker group |
| `there is no can0` | `lspci \| grep -i can` or `lsusb` must show the adapter; `lsmod \| grep peak` its driver |
| the kernel is still not low-latency after a restart | in the start-up menu: Advanced options, then the entry with `lowlatency` |
| a library or the programs did not build | the message shows the first error; everything is in `workspace/wam_ws/build.log` |
| `could not find ... pucks` or a wrong arm when a program starts | the CAN plugs are swapped, see step 1 |

## Without the robot, or without sudo

`./install.sh --no-sudo` does steps 4 to 8 only. That is enough to build the
code and run its tests on a computer that already has Docker.

## Removing it

```bash
docker rm -f wam_teleop && docker rmi wam-teleop:noetic
sudo rm -f /usr/local/bin/wam /usr/local/sbin/wam_can_up /etc/udev/rules.d/80-wam-can.rules /etc/udev/rules.d/99-nav_controller.rules /etc/default/grub.d/50-wam-lowlatency.cfg
```
