# Monitoring the localization

How to tell, from its topics, whether VineSLAM is localized and working well. Every topic and field is listed in [`interfaces.md`](./interfaces.md).


## Is localization healthy?
`vineslam_localization_node` publishes `/vineslam/localization/current_state` (`std_msgs/String`) on every update, one of:

| Value | Meaning |
|-------|---------|
| `VINESLAM_INITIALIZING` | Particle filter not yet initialized (waiting for the configured `localization.initialization_type`) |
| `VINESLAM_OK` | Status OK or WARN (see below) |
| `VINESLAM_ERROR` | Status ERROR, or no odometry for `status.stale_timeout`: treat the current pose estimate as unreliable |

The level comes from `/vineslam/localization/status` (`diagnostic_msgs/DiagnosticStatus`, published at every update, with the reason in `message` and the values behind it in `values`):

| Level | When (defaults in `config/localization.yaml`, `status.*`) |
|-------|------|
| ERROR | the scan no longer fits the map (registration residual above 0.15 m, median over 2 s), no applied map correction during 5 s of motion, no LiDAR update for 1 s, no odometry for 1 s |
| WARN | residual above 0.12 m, little map around the robot (less than 20 % of the scan's surfaces matched, median over 5 s), no correction during 2 s of motion, not yet registered against the map |
| OK | none of these |

A level stays until its conditions have been clear for 5 s. The particle spread is not used: the
scan-to-map corrections move the particles rigidly, so it stays at millimetres even when the robot is
lost. The thresholds were set on vineyard data: check them on your site and season. The pose covariance
(`/vineslam/localization/pose`) follows the same logic: the covariance of the last applied registration
with floors (`status.min_sigma_*`), growing with the distance since that correction (`status.drift_*`),
at least `status.error_sigma_*` while ERROR.

## Statistics topics (JSON)
All `*/stats` topics are `std_msgs/String` carrying a flat JSON object, published on every processing cycle unless noted:

**`/vineslam/features/stats`** (feature extractor):
```json
{"corners": 120, "planars": 340, "planars_less_flat": 210, "ground_points": 5200}
```
Counts of features extracted from the current LiDAR scan. A sustained drop toward 0 usually means the LiDAR input stopped or the environment is too feature-poor for the current thresholds.

**`/vineslam/localization/stats`** (localization node):
```json
{"processed_updates": 42, "last_processing_time_ms": 18.3, "rss_mb": 183.0,
 "scan_to_map": {"applied": 40, "rejected": 0, "surfaces": 650, "surface_fraction": 0.64, "surface_residual": 0.052, ...},
 "since_applied": {"lidar_updates": 0, "distance": 0.0, "time": 0.0},
 "status": {"level": "OK", "residual": 0.052, "overlap": 0.64, "sigma_xy": 0.05, "sigma_yaw": 0.0087}, ...}
```
`status` is what drives `current_state` above; the full field list is in [`interfaces.md`](./interfaces.md).

**`/vineslam/mapping/stats`** (localization node, only when `mapping.enable_mapping: true`, published every 5 s):
```json
{"corners": {"processed": 500, "inserted": 80, "updated": 400, "rejected": 20},
 "planars": {"processed": 1200, "inserted": 150, "updated": 1040, "rejected": 10},
 "map_queries": {"total": 3000, "failed": 12}}
```
A high `rejected` or `failed` ratio suggests the topological/grid map parameters (`topological_map.*`, `grid_map.*`) don't match the actual environment scale.

**`/vineslam/lidar_odom/stats`** (standalone LiDAR odometry node):
```json
{"total_frames": 1000, "successful_frames": 987, "failed_frames": 13,
 "success_rate": 0.987, "avg_rms_error": 0.021, "avg_processing_time_ms": 12.4,
 "current_corners": 118, "current_planars": 305}
```
`avg_rms_error` is the ICP registration residual: a sudden jump usually means a bad frame-to-frame match (fast motion, feature-poor scan, or a wrong initial guess).

## RViz2
A spread-out or bimodal `/vineslam/localization/particles` cloud is an unresolved initialization ambiguity (the optimiser then waits for a unimodal filter: no corrections, WARN then ERROR).

