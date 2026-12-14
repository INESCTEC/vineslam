# VineSLAM on public datasets

Scripts to run VineSLAM on public agricultural datasets and measure its accuracy against their
ground truth, in a way anyone can reproduce.

Every dataset has a folder under `datasets/` with two files:

| File | What it holds |
|---|---|
| `dataset.yaml` | where to download it, its sequences, the topics VineSLAM reads, the static transforms of the robot, and the ground truth format |
| `vineslam.yaml` | the VineSLAM parameters for that robot (frames, LiDAR type, deskew), applied on top of the installed `slam.yaml` |

Supported datasets:

| Dataset | Environment | Robot / sensors | Ground truth | License |
|---|---|---|---|---|
| [CitrusFarm](https://ucr-robotics.github.io/Citrus-Farm-Dataset/) | citrus orchard, 7 sequences, 7.4 km | Clearpath Jackal: VLP-16, MicroStrain IMU, wheel odometry | post-processed RTK (antenna position) | CC BY-SA 4.0 |

## Requirements

- VineSLAM built in a colcon workspace (`colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release`).
- Python: `pip install rosbags numpy scipy matplotlib pyyaml`.
- Disk: the raw (ROS 1) bags of a sequence take 2–10 GB; the converted bag is about half of that.
  With `--delete-raw` only the converted bag is kept.

Data goes to `$VINESLAM_BENCH_DATA` (default `~/datasets`):

```
$VINESLAM_BENCH_DATA/<dataset>/
  raw/<sequence>/        downloaded ROS 1 bags and ground truth
  ros2/<sequence>/       converted ROS 2 bag (MCAP), only the topics VineSLAM uses
  runs/<sequence>/<date>_<name>/   one folder per run
```

## Running a sequence

```bash
cd <ws>/src/vineslam
source <ws>/install/setup.bash

# 1. download (resumable, md5-checked) and convert to ROS 2
benchmarks/download.py citrusfarm 06_14B_Jackal
benchmarks/convert.py citrusfarm 06_14B_Jackal --delete-raw

# 2. run VineSLAM on it (plays the bag in real time) and evaluate
benchmarks/run.py citrusfarm 06_14B_Jackal --name baseline

# 3. table of the latest run of every sequence
benchmarks/report.py citrusfarm
```

Useful options of `run.py`:

| Option | Effect |
|---|---|
| `--name <label>` | label of the run folder; `report.py --name <label>` filters by it |
| `--experiment a.yaml b.yaml` | extra parameter files, applied after `vineslam.yaml` (to test a parameter change) |
| `--rate 2.0` | play the bag faster (check that the processing time keeps up) |
| `--duration 60` | play only the first 60 s (quick checks) |
| `--rviz` | open RViz on the run |
| `--no-eval` | skip the evaluation (run `evaluate.py <run_dir>` later) |

Runs use their own ROS domain (`VINESLAM_BENCH_DOMAIN`, default 77) on localhost only, so they do
not see or disturb other ROS nodes on the machine.

Each run folder records what was run, so a result can always be traced back:

| Path | Contents |
|---|---|
| `run.yaml` | dataset, sequence, git commit (and whether the tree had uncommitted changes), experiments, rate |
| `params/` | copies of every parameter file the nodes loaded |
| `record/` | bag with `/vineslam/localization/pose` and the localization and feature stats |
| `map/` | the map VineSLAM saved at the end |
| `logs/` | VineSLAM, record and play logs |
| `eval/` | `summary.json`, `report.png`, aligned `estimate.tum` and `ground_truth.tum` |

## How the accuracy is measured

`evaluate.py` compares the estimated trajectory with the ground truth. GNSS is **not** given to
VineSLAM in these runs (`gnss.use_gnss: false`): the estimate comes from LiDAR, IMU and wheel
odometry only, so the comparison with the RTK ground truth is independent.

1. The estimated `base_link` pose is moved to the point the ground truth measures (for CitrusFarm, the GNSS antenna).
2. It is interpolated at the ground-truth stamps.
3. It is aligned to the ground truth with one rigid transform without scale: yaw + translation by
   default (`--align 4dof`), or a full rotation (`--align se3`).
4. **ATE**: RMSE, mean, median and max of the position error, in 3D, horizontal and vertical.
5. **Drift**: for every pair of ground-truth points 10 m (and 50 m) apart along the path, the error
   of the estimated displacement as a percentage of that distance (position-only RPE).
6. **Runtime**: processing time per scan, from `/vineslam/localization/stats`.

The ground truth of CitrusFarm has no orientation, so only positions are compared.

## Adding a dataset

1. Create `datasets/<name>/dataset.yaml` (copy the CitrusFarm one): download URLs, sequences,
   `topics` (VineSLAM input → dataset topic), `static_tfs` (the robot's extrinsics, if the bags have
   no `/tf_static`) and the ground truth format.
2. Create `datasets/<name>/vineslam.yaml` with the frames and LiDAR settings of that robot.
3. If the ground truth has a new format, add a reader to `evaluate.py`.
4. Run one short sequence with `--rviz` and check the map and the trajectory before running all of them.
