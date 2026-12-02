# Sensor Input Attacks and Safety Defense on TurtleBot3

**Visual input manipulation attacks on a TurtleBot3 Waffle Pi, and camera–LiDAR verification as a defense.**

A Gazebo/ROS 2 testbed that measures what manipulated camera frames do to a mobile robot's stopping behaviour, whether an independent LiDAR range check catches the manipulation early enough to brake safely, and how much task completion is lost when the robot protects itself.

All results in this repository come from **simulation**, not physical hardware. The nominal motion is a straight route toward a red obstacle, with a required minimum clearance of **0.35 m**.

---

## Key findings

- **Camera-only control failed under attack.** In the 60-trial comparison, all 10 attacked camera-only trials (5 delayed-frame replay, 5 digital occlusion) crossed the 0.35 m clearance threshold.
- **A trusted range check was sufficient for safety.** LiDAR-only control and the camera–LiDAR fusion controller each held the margin in 10/10 attacked trials.
- **The benefit of fusion was warning time, not threshold compliance.** Fusion raised a consistency alert in 10/10 attacked trials and issued its stop command about **1.2 s earlier** than LiDAR-only control.
- **Agreement between two misleading sensors is dangerous.** With camera replay *and* a biased LiDAR range applied together, the robot travelled **0.743 m** farther than in the clean run (3.708 m vs 2.965 m). Each exploratory condition was run once.
- **Protective stopping is safe but costly.** Across 100 obstacle trials the lowest clearance bound was **0.747 m**, yet only 38/100 obstacle tasks succeeded. Under a physical camera visor, 19 of 20 obstacle trials were scored as false stops.
- **The controller recovered from camera delay, not from lost range.** All 40 camera-delay trials completed their tasks; none of the 80 trials with temporary LiDAR loss (alone or with the camera) did.

---

## Testbed

| Component | Implementation |
|---|---|
| Robot | TurtleBot3 Waffle Pi (simulated) |
| Stack | Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (Gazebo Sim 8.15) |
| Perception | OpenCV HSV thresholding on the forward camera; red-pixel proportion inside the detection region is the obstacle cue |
| Range | 2-D LiDAR over the same forward region; visual and LiDAR stopping thresholds are aligned so the two sensors are comparable as the robot approaches |
| Route | Straight 4 m route; empty scene or single red obstacle |
| Safety criterion | Clearance below **0.35 m** counts as unsafe |

The trust boundary sits where observations enter perception and control. Camera images are treated as attacker-controlled; the simulated scene, LiDAR, monitor, controller and command path are trusted, and ground truth is used for evaluation only.

**Attack capabilities modelled:** delayed-frame replay (an earlier view of the route, delivered with current timestamps), digital occlusion (masking the detection region), and — in the exploratory study only — a bias on the reported forward LiDAR range.

**Defense:** the LiDAR distance guard remains active throughout. Fusion pairs fresh camera and LiDAR observations and compares their clear-or-blocked verdicts; three consecutive disagreeing pairs raise a consistency alert and request a protective stop. An alert means the sensors disagree — it does not identify which sensor is wrong or prove malicious intent.

## Three-state controller

The reliability study extends the monitor with an opt-in three-state policy (`-p three_state_enabled:=true`):

| State | Behaviour |
|---|---|
| `RUNNING` | Nominal speed of **1.0 m/s** while camera, LiDAR and odometry checks pass |
| `RESTRICTED` | Camera older than 0.25 s (sim time) → limit speed to **0.35 m/s** for at most **2 s**, while LiDAR and odometry still support safe motion |
| Terminal stop | LiDAR guard triggered, safety inputs unusable, confirmed inconsistency, restricted interval expired, or normal endpoint stop |

Recovery to nominal speed requires three agreeing camera–LiDAR pairs taken after entering `RESTRICTED`. A terminal stop is latched for the rest of the trial. Details: [docs/three-state-fusion.md](docs/three-state-fusion.md).

---

## Repository layout

```
src/
  tb3_visual_baseline/        camera-only controller, frame-replay relay, HSV detector
  tb3_lidar_baseline/         LiDAR distance-guard controller, ground-truth logger
  tb3_lidar_attack/           LiDAR range-bias attack and its experiment runner
  tb3_camera_lidar_monitor/   camera–LiDAR consistency monitor + three-state controller
configs/                      per-experiment parameters, aligned-stop calibration, TurtleBot3 dependency pins
scripts/                      build/run drivers, campaign runners, calibration and reporting tools
worlds/                       Gazebo scene and obstacle model (intersection-white-line.sdf, red_obstacle.sdf)
docs/                         design, calibration, per-experiment and reproduction notes
results/                      archived campaigns: per-run logs, aggregates, reports
```

Each ROS 2 package is a standard `ament_python` package with unit tests under `src/<package>/test/`.

## Build

Requires ROS 2 Jazzy. The auxiliary scripts assume a TurtleBot3 dependency workspace at `~/turtlebot3_ws`; set `TB3_WS` if yours differs.

```bash
sudo apt install -y git python3-colcon-common-extensions python3-vcstool \
  python3-rosdep python3-opencv python3-numpy ros-jazzy-cv-bridge \
  ros-jazzy-ros-gz ros-jazzy-dynamixel-sdk

git clone https://github.com/syzhang03/turtlebot3-visual-input-attack-verification.git ~/tb3
mkdir -p ~/turtlebot3_ws/src
vcs import ~/turtlebot3_ws/src < ~/tb3/configs/turtlebot3.repos
cd ~/turtlebot3_ws && rosdep install --from-paths src --ignore-src -r -y && colcon build --symlink-install
```

Then build this repository:

```bash
cd ~/tb3
source /opt/ros/jazzy/setup.bash
source ~/turtlebot3_ws/install/setup.bash
rosdep install --from-paths src --ignore-src -r -y
bash scripts/build_baseline.sh        # or the build script for the experiment you want
source install/setup.bash
ros2 pkg executables tb3_visual_baseline
```

## Run

Every experiment follows the same pattern: start a scene, start the image path (clean or manipulated), then start a controller. Full procedure, topic names and troubleshooting are in the per-experiment documents.

| Experiment | Build / run entry points | Documentation |
|---|---|---|
| Camera-only baseline and delayed-frame replay | `scripts/build_baseline.sh`, `scripts/start_scene.sh`, `scripts/run_relay.sh <delay>`, `scripts/run_relay_baseline.sh` | [docs/baseline.md](docs/baseline.md), [docs/delay-replay.md](docs/delay-replay.md) |
| LiDAR-only distance guard | `scripts/build_lidar_baseline.sh`, `scripts/run_lidar_baseline.sh` | [docs/lidar-only.md](docs/lidar-only.md) |
| Camera–LiDAR monitor (fusion) and aligned stop calibration | `scripts/build_camera_lidar.sh`, `scripts/run_camera_lidar.sh` | [docs/camera-lidar-monitor.md](docs/camera-lidar-monitor.md), [docs/aligned-stop-calibration.md](docs/aligned-stop-calibration.md) |
| Joint camera replay + LiDAR bias | `scripts/build_joint_attack.sh`, `scripts/run_joint_attack.sh` | [docs/joint-camera-lidar-attack.md](docs/joint-camera-lidar-attack.md) |
| Three-state reliability campaign | `scripts/run_fusion_campaign.py`, `scripts/report_fusion_campaign.py` | [docs/three-state-fusion.md](docs/three-state-fusion.md) |

Recorded runs used `ROS_DOMAIN_ID=33` and software rendering. Controllers log with simulation time, so `use_sim_time=true` must be set on every node that stamps or compares timestamps.

---

## Results

### 1. Camera attacks with unmodified LiDAR (60 trials)

Three controllers × (10 clean + 5 replay + 5 occlusion).

| Controller | Clean tasks completed | Replay: margin held | Occlusion: margin held | Alert raised |
|---|---:|---:|---:|---:|
| Camera-only | 10/10 | 0/5 | 0/5 | — |
| LiDAR-only | 10/10 | 5/5 | 5/5 | — |
| Fusion | 10/10 | 5/5 | 5/5 | 10/10 |

Camera-only trials crossed the threshold in every attacked case. Both other controllers prevented violations; fusion additionally made the disagreement explicit and braked about 1.2 s earlier.

### 2. Exploratory joint manipulation (one run per condition)

| Condition | Final forward displacement | Change vs clean |
|---|---:|---:|
| Clean input | 2.965 m | — |
| Camera replay only | 3.026 m | +0.061 m |
| LiDAR range bias only | 2.973 m | +0.008 m |
| Camera replay + LiDAR bias | 3.708 m | **+0.743 m** |

With one run per condition, the repeatability of this effect and the corresponding attack success rate are unknown.

### 3. Three-state reliability study (200 trials)

Two scenes × five input conditions × two noise settings × ten repetitions = 200 scored trials. The delay and unavailability windows begin 1.7 s after motion onset and last 0.5 s; the physical visor stays in place for the whole trial. Task success is reported per scene; false stops are counted across both scenes.

| Input condition | Empty-route success | Obstacle-route success | Scored as false stops |
|---|---:|---:|---:|
| Nominal input | 20/20 | 18/20 | 1/40 |
| Camera transport delay | 20/20 | 20/20 | 0/40 |
| Physical camera visor | 19/20 | 0/20 | 19/40 |
| Temporary LiDAR loss | 0/20 | 0/20 | 1/40 |
| Camera + LiDAR loss | 0/20 | 0/20 | 7/40 |
| **Total** | **59/100** | **38/100** | **28/200** |

Under the scoring protocol, stopping when required safety observations were unavailable is a legitimate protective response: it can leave the task incomplete without counting as a false stop.

- Lowest clearance bound across all 100 obstacle trials: **0.747 m** (from independently sampled Gazebo poses, not from the controller's sensors).
- Camera delay: all 40 trials entered `RESTRICTED` and completed their tasks. Median completion time on successful empty-route runs rose from 5.140 s to 5.402 s (+0.262 s simulation time).
- Camera visor: no obstacle trial produced the expected normal stop; 19 of the 20 were scored as false stops. Consistency alerts were recorded in 19 visor trials, 17 of them at or before the first stop command.
- LiDAR loss, alone or with the camera: none of the 80 tasks completed.

| Camera transport delay | Physical camera visor | Camera + LiDAR unavailable |
|---|---|---|
| ![Camera delay](results/reliability-main-2026-11-18/camera-latency-example.gif) | ![Camera visor](results/reliability-main-2026-11-18/camera-visor-example.gif) | ![Both unavailable](results/reliability-main-2026-11-18/both-unavailable-example.gif) |

Full per-trial record: [results/reliability-main-2026-11-18/REPORT.md](results/reliability-main-2026-11-18/REPORT.md).

---

## Limitations

- **Simulation only.** No physical TurtleBot3 was used; contact events were not instrumented, so clearance figures are geometric lower bounds from sampled simulator poses.
- **LiDAR has more authority than the camera.** The distance guard can stop the robot on its own, while reduced-speed motion requires valid LiDAR and odometry. This is why camera delay was survivable and LiDAR loss was not.
- **Two misleading inputs can agree.** Camera replay plus LiDAR bias left the monitor without a discrepancy to flag. The joint condition was run once, so its frequency is unknown.
- **Stopping is not the same as stopping correctly.** In persistent occlusion the robot protected itself by stopping far too early — safety preserved, task lost.
- **Alerts carry no attribution.** A consistency alert shows disagreement, not which sensor is faulty.
- **No matched baseline for the three-state policy.** All 200 reliability trials used the same controller, so the study supports comparisons across input conditions, not a measured improvement over the earlier controller.
- **Timing sensitivity.** Eight of the 28 false stops occurred when scan age was within 1 ms of the 0.5 s limit; and up to three Gazebo instances ran concurrently, so timing variation was not isolated experimentally.
- **Nominal conditions also triggered restricted mode** (25 of 40 nominal runs), so `RESTRICTED` cannot be read as evidence of an injected fault.

## Data and reproducibility

Campaigns live under `results/`, one directory per campaign, each with a report and per-run evidence:

- `config.json`, `events.csv`, `frames.csv`, `pairs.csv`, `ground-truth.csv` per run
- `aggregate.json`, `group-metrics.csv`, `noise-channel-metrics.csv`, `formal/trials.csv` for aggregate studies
- `formal/protocol.json` (frozen plan), `formal/trial-evidence.zip` (logs and scores for all 200 runs)

Clearance is recomputed offline from independent Gazebo poses, never from the sensor readings used to control the robot. Pointers to the frozen campaigns:

- [Camera–LiDAR comparator campaign, 2026-11-07](results/camera-lidar-2026-11-07/README.md)
- [Three-state reliability campaign, 2026-11-18](results/reliability-main-2026-11-18/REPORT.md)
- [Baseline](results/baseline-2026-10-27/README.md) · [Delay-replay](results/delay-replay-2026-10-30/README.md) · [LiDAR-only](results/lidar-only-2026-11-05/README.md)

## Team and contributions

| Contributor | Contribution |
|---|---|
| @haonanwu869-rgb, @wanli06 | Attack experiments |
| @syzhang03, @michaelleeoo | Defense and mitigation |
| @Wise-yang | Experimental data collection and analysis |

**Use of AI.** The team used AI tools to expand project ideas and to write and manage project code. Details: [docs/ai-usage.md](docs/ai-usage.md).

## References

1. Y. Cao et al. *Invisible for Both Camera and LiDAR: Security of Multi-Sensor Fusion Based Perception in Autonomous Driving Under Physical-World Attacks.* IEEE S&P, 2021.
2. R. S. Hallyburton et al. *Security Analysis of Camera-LiDAR Fusion Against Black-Box Attacks on Autonomous Vehicles.* USENIX Security, 2022.
3. ROBOTIS. *TurtleBot3.* https://github.com/ROBOTIS-GIT/turtlebot3
4. ROBOTIS. *TurtleBot3 Simulations.* https://github.com/ROBOTIS-GIT/turtlebot3_simulations
5. Gazebo. *ROS 2 integration.* https://gazebosim.org/docs/harmonic/ros2_integration/
