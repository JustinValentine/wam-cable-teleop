# workspace

What runs on the robot computer. In the container this folder is
`/home/user/wam_ros`, and the repository is `wam_ws/src/wam_teleop` in it.

| Here | What it is |
| --- | --- |
| `wam` | the launcher |
| `wam_settings.sh` | the settings of the teleop |
| `commands/` | the launcher's calibration, build and check commands |
| `config/wam8g/` | the leader's configuration and calibration |
| `tools/` | two small programs for checking gravity calibrations |
| `libraries/`, `opt/` | the two libbarretts: source, and installed. Made by `install.sh` |
| `wam_ws/` | the build. Made by `wam build` |
| `teleop_logs/`, `pane_logs/`, `excitation/`, `calibration_logs/` | recordings |
