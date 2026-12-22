# The two libbarretts

libbarrett is Barrett's C++ library for the WAM. It talks to the arm over CAN,
runs the 500 Hz loop, and has the joint position controller, gravity
compensation and kinematics. Our programs are built on top of it.

There are two versions because the arms have different motor electronics
("pucks") that speak different languages on the CAN bus.

| | Leader | Follower |
| --- | --- | --- |
| Arm's pucks | P4, CANopen | P2, Barrett's own CAN protocol |
| Library | libbarrett-canopen | libbarrett |
| From | [JustinValentine/libbarrett-canopen](https://github.com/JustinValentine/libbarrett-canopen) `ad46f47` and `install/leader-library.patch` | [sergey-khl/libbarrett](https://github.com/sergey-khl/libbarrett) `73dcc94` |
| Source on the computer | `workspace/libraries/leader` | `workspace/libraries/follower` |
| Installed in the container | `/opt/barrett-canopen` | `/opt/barrett` |
| The same files on the computer | `workspace/opt/leader` | `workspace/opt/follower` |
| Programs that use it | `leader_wam8g`, `dynamics_excitation_canopen` | `follower`, `dynamics_excitation_legacy` |
| Arm's configuration and calibration | `workspace/config/wam8g/` | `config/follower-slax-skid-ft/` |

A program can only use one of them. `CMakeLists.txt` says which one each
program gets (`link_arm_library`).

## Things that go wrong if you forget there are two

- **Barrett's own programs** (`bt-wam-zerocal` and so on) exist in both, with
  the same names. Started by hand they look for the arm in `~/.barrett`, which
  may be the wrong one. `wam cal` starts the right one with the right files.
- **Changing a library** means rebuilding it *and* every program that uses it.
  `wam build leader-library` and `wam build follower-library` do both. A
  program built against an older version may start and then behave wrongly.
- **Never install a libbarrett system-wide** (`/usr/local`) in the container:
  the programs would find that one first.

## Changing a library

The folders in `workspace/libraries/` are ordinary git clones. Edit, then:

```bash
wam build leader-library      # or follower-library
```

If the programs do not compile with it, or after `wam build undo`, the library
from before is back in place too, together with the programs built on it.

`install.sh` never overwrites these folders. `wam check` shows which version
is installed; `-dirty` after it means that it has changes of its own (the
leader's always has: the patch).

`install/leader-library.patch` is one fix that is not in the library's
repository yet. The leader's locked J5 has a puck that only reads an encoder,
and that encoder has had no magnet since December 2026. Without the fix the
leader never leaves Idle.
