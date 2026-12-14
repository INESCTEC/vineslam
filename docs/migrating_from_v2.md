# Migrating from v2

Full detail in [`CHANGELOG.md`](./CHANGELOG.md) (3.0.0); interfaces in [`interfaces.md`](./interfaces.md).

- **Maps must be rebuilt with v3 SLAM.** The localization optimises against the keyframe maps the v3 SLAM exports (`nodes/keyframe_map_<n>.bin`, `keyframes.txt`); a v2 map still loads, but with a warning and without the scan-to-map optimisation.
- **Launch and parameter files**: `launch/slam.launch.py` + `config/slam.yaml` (build a map) and `launch/localization.launch.py` + `config/localization.yaml` (localize in it). Many v2 parameters are gone or are now constants: the node logs a warning for each one still given, and ignores it.
- **`current_state`** keeps its values, but `VINESLAM_ERROR` now follows the localization status (the scan no longer fits the map, no map correction while moving, no LiDAR or odometry) instead of the particle spread, which stayed at millimetres even when lost. Details in [Is localization healthy?](./monitoring.md#is-localization-healthy).
- **Topics**: new `/vineslam/localization/status` (`diagnostic_msgs/DiagnosticStatus`); `/vineslam/localization/pose` now carries a covariance from the registration; `/vineslam/path` and `/vineslam/scan_to_map/map_released` removed; `/vineslam/features/less_flat_lego` renamed `/vineslam/features/less_flat_ground`. The RViz and debugging outputs are only built when subscribed.
- **Map folder in localization** is only read, except `vineslam_last_pose.txt` (saved every `localization.last_pose_period` while the status is OK).

