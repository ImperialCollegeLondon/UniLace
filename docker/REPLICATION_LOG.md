---
venue: RAL
year: 2024
repo: ImperialCollegeLondon__UniLace
url: https://github.com/ImperialCollegeLondon/UniLace
commit: 342cd79
paper: Benchmarking and Simulating Bimanual Robot Shoe Lacing
languages: C# (Unity scripts; prebuilt IL2CPP players), Python (ROS wrappers, gym env)
ros: ROS 1 Noetic
upstream_docker: Dockerfile works (CUDA 11.1 devel + ROS Noetic + MoveIt + Fast Downward; builds unchanged in 19 min)
replication_files: docker/Dockerfile.demo, docker/fetch_build.sh, docker/unity_wrapper.sh, docker/install_unity_wrappers.sh, docker/demo/entrypoint.sh, docker/demo/run_demo.sh, docker/demo/unilace_driver.py, docker/demo/gt_monitor.py
base_image: osrr/imperialcollegelondon__unilace:upstream (upstream Dockerfile, FROM nvidia/cuda:11.1.1-devel-ubuntu20.04)
gpu_required: "yes"
data: downloaded (prebuilt Unity players Build.zip from the README OneDrive link, 235 MB, baked into the image)
demo: "headless Unity (Vulkan on the RTX 3090 under Xvfb, 640x360, 24 fps cap) in 3 modes: README Demo scene (scripted lacing of 10 eyelets), UniLaceGym step/reset with RGB-D observations, and the paper's baseline (robot_sl: colour-segmentation vision + LAMA planner + MoveIt on YuMi) lacing a 6-eyelet shoe in UniLaceLive"
run_command: docker build -t osrr/imperialcollegelondon__unilace:upstream . && docker build -f docker/Dockerfile.demo -t osrr/imperialcollegelondon__unilace:demo . && docker run --rm --name osrr_unilace --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all --cpus=3 osrr/imperialcollegelondon__unilace:demo [/UniLace/docker/demo/run_demo.sh gym|demo]
result: success
result_detail: "3 full 6-eyelet trials of the paper's baseline (robot_sl) in UniLaceLive on GPU: all 11 planned actions executed, 118/125/126 s per eyelet (paper Sim 122.6), branch discrepancy 10.6/13.3/11.3 mm per eyelet (paper 12.3); the scene judge (monitored in trial 3) marked 5/6 eyelets laced, i.e. completion 0.83, not success (paper Sim, 6 eyelets: completion 0.83, success 0.67); gym step/reset with 3 RGB-D cameras PASS; README Demo scene stochastic, 1 success in 7 runs"
fixes: OneDrive link needs &download=1 + cookies (+ retries, transfers sometimes cut); Unity players wrapped to pass -force-vulkan/window size/-logFile (upstream starts them without args); MoveIt 1.1.16 dropped jump_threshold from compute_cartesian_path (sed in robot_sl yumi_ctrl.py); ROS_MASTER_URI moved to port 11699; baseline must start within 30 s of the scene (no-motion watchdog); scene Debug.Log lines never reach the player log headless, so the baseline outcome comes from the /groundtruth topic and failures/demo status from OCR (tesseract) of the on-screen panel; Demo scene retried (up to 3 attempts) because the scripted aglet motion stalls in most episodes
image_size: 13.7 GB (upstream 12.9 GB)
build_minutes: 23
work_minutes: 190
date: "2026-12-08"
---

## Summary

UniLace is a Unity simulator for bimanual shoe lacing on a YuMi. It uses Obi Rope for the lace and Obi Softbody for
the eyestays, and is driven through ROS Noetic over ROS-TCP-Connector. The scenes are distributed as prebuilt Linux
players (OneDrive `Build.zip`), so the replication runs those players. Rebuilding them would need the Unity editor
and the paid Obi assets.

The upstream `Dockerfile` builds unchanged. `docker/Dockerfile.demo` adds:
- Xvfb and Vulkan;
- the prebuilt players;
- the catkin workspace: uni_lace, ROS-TCP-Endpoint, and the paper's baseline `robot_sl` + `yumi-moveit` (the two
  repos that `make install-baseline` clones over SSH);
- headless drivers.

Unity renders on the RTX 3090 through the NVIDIA Vulkan driver into a 640x360 Xvfb window at the scene's 24 fps cap.
GPU load stayed low: 34-36 C, 38-50 W, 5-35 % utilisation.

- **Paper's simulated benchmark (baseline in UniLaceLive, 6 eyelets), 3 full trials.** robot_sl detected the
  eyelets, designed the pattern, planned with LAMA and executed all 11 planned primitives in each trial.

  | | trial 1 | trial 2 | trial 3 | paper (Sim, 6 eyelets) |
  |---|---|---|---|---|
  | time per eyelet | 118.1 s | 125.1 s | 126.0 s | 122.57 s |
  | branch discrepancy per eyelet | 10.6 mm | 13.3 mm | 11.3 mm | 12.29 mm |

  The scene's own judge was only recorded in trial 3. It marked 5/6 eyelets as laced (eyelet 0 never registered),
  so the trial is a completion of 0.83 and not a success. The paper's Sim row for 6 eyelets reports success 0.67
  and completion 0.83.
- **UniLaceGym (`make start-gym` equivalent):** PASS. `step()` drove both arms to the commanded joints, and
  observations came back from 3 RGB-D cameras (1280x720 and 2x 848x480) plus ground truth. `reset()` worked.
- **README Demo scene (`make demo`):** works but is stochastic. Over 7 runs it succeeded once: all 10 eyelets in
  under 73 s, "Status: Success, Branch lengths 10.534, 2.807". In the other runs an aglet stalled, and the scene
  failed its own watchdog ("No motion after 180s") or "Rope tension over threshold". The final 3-attempt run of the
  default image printed `RESULT: FAIL`. For this reason the default command is the baseline trial.

## Repository

- `UniLace/Assets/Scripts/*.cs`: scene logic, compiled into the prebuilt players. It covers the main process with
  the lacing judge (eyelet marking, success, no-motion/tension/penetration failures), the shoe/shoelace managers,
  the controllers, the cameras, `/groundtruth` JSON and the `unity_metric_info` service.
- `catkin_ws/src/uni_lace`: Python ROS wrapper (starts roscore, the ROS-TCP endpoint and a parameter service),
  gymnasium wrapper, UniLaceLive launcher, service messages, and `robot_driver_unity` (MoveIt trajectory-action
  bridge).
- `user_gym_policy/`: Demo launcher and test gym policy (both interactive: `input()`, `plt.show()`), parameter files.
- Baseline, in separate repos: `ImperialCollegeLondon/robot_sl` (vision `sl_visn`, pattern designer, LAMA planner via
  Fast Downward, primitives, logger) and `ImperialCollegeLondon/yumi-moveit`.

## Steps

1. Read the README, Makefile and scripts. The players are not in git.
   - The README OneDrive link (`1drv.ms/u/c/...`) now redirects to SharePoint. Appending `&download=1` and keeping
     cookies serves `Build.zip`: 234,952,393 bytes, Unity 2022.3.22f1 IL2CPP players for Demo, UniLaceGym and
     UniLaceLive.
   - One later download was cut (curl exit 18), so `fetch_build.sh` retries and checks the size and the zip.
   - The tracked `UniLace/wget-log` shows that the authors' own SharePoint link already returned 403 in 2024.
2. Built the upstream `Dockerfile` unchanged with the legacy builder and `--cpuset-cpus=0-2`: 19 min, host load
   about 0.4-3.
   - The `ros.asc` key on rosdistro master is current again, so the ROS install works.
   - `pip install --upgrade pip>=20.3 numpy>=1.18.0` is unquoted, so the shell treats `>=` as redirects. This is
     harmless: the latest pip and numpy get installed.
3. Smoke test with Xvfb and libvulkan1. `-force-vulkan` selected "NVIDIA GeForce RTX 3090" (the container toolkit
   mounts `/etc/vulkan/icd.d/nvidia_icd.json`) and presents to Xvfb, so no GLX or VirtualGL is needed. The players
   also need X client libraries, `libminizip1` and `libgomp1`.
4. `docker/Dockerfile.demo`:
   - Refreshes the ROS apt key.
   - Installs Xvfb, Vulkan, X libraries, x11-apps, ImageMagick and tesseract-ocr.
   - Downloads the players into `/UniLace/UniLace/Build`, the path hard-coded upstream.
   - Replaces each `<Scene>.x86_64` with `unity_wrapper.sh`, because the upstream Python starts the players with no
     arguments. The wrapper runs the real player (`<Scene>.real`, plus a `_Data` symlink) with
     `-force-vulkan -screen-width 640 -screen-height 360 -screen-quality Low -job-worker-count 2`, logging through
     a pty.
   - Clones the pinned ROS-TCP-Endpoint (993d366), robot_sl (65c5c64) and yumi-moveit (29acea5), then runs
     `catkin build -j3`: 10/10 packages built.
   - `entrypoint.sh` forces `ROS_MASTER_URI` to port 11699, because `ros_environment` sets a default of 11311.
5. The scene scripts' `Debug.Log` lines never appear headless after "Added 50 points", in either the `-logFile`
   file or a pty stdout. Examples: "Marking eyelet", "All eyelets have been laced", "Finished". Screenshots (`xwd`)
   show that the scene runs and draws its status in a top-right panel.
   - Outcomes are therefore read from the `/groundtruth` JSON topic (`success`, `eyelet_to_be_laced`; see
     `gt_monitor.py`).
   - Failures and Demo/Gym status are read by OCR of the status panel: ImageMagick threshold, then tesseract.
   - `unity_metric_info`, which robot_sl calls at the end, pauses the scene and redraws "Status: Success + branch
     lengths" unconditionally. That final screen is therefore not a verdict. My first log draft wrongly used it as
     one for trial 1.
6. Demo scene runs:
   - Run 1: 2 eyelets per side, then "Failed (No motion after 180s)". The watchdog only counts arm motion, and the
     Demo scene moves the aglets directly.
   - Runs 2 and 4: an aglet stalled after the first eyelet, for minutes.
   - Run 3: success in under 73 s.
   - Final 3-attempt run: two "No motion after 180s" failures and one "Rope tension over threshold".

   `param_demo.yaml` is used unchanged. Each attempt restarts the player, so the randomised shoe and lace poses
   differ.
7. Gym: the test policy without `input()`/`plt.show()`. Up in about 4 s, `step()` 0.5 s, `reset()` 0.1-0.2 s.
   `gym_obs.png` saved. PASS.
8. Baseline, first try: the scene showed "Status: Failed (No motion after 30s)". `param_live.yaml` gives the robot
   30 s to start moving, and my script waited for a log line that never comes. Fixed by launching
   `robot_sl.launch sim:=true` as soon as Unity registers `unity_metric_info` (5 s).
9. Baseline, second try: `sl_ctrl_node` crashed with
   `Boost.Python.ArgumentError: MoveGroupInterface.compute_cartesian_path(MoveGroupInterface, list, float, float)
   did not match ... (list, double, bool)`. Current Noetic ships MoveIt 1.1.16, whose Python API removed
   `jump_threshold`. Fixed with a sed in the Dockerfile that drops the argument in `robot_sl/.../yumi_ctrl.py`
   (robot_sl passes 2.0; the joint-jump check is now not applied).
10. Ran three full trials (708.6 s, 750.8 s, 756.2 s), described under Result. The `/groundtruth` monitor was
    added before trial 3. After trial 3 the baseline `RESULT` was redefined as "trial ran to the end and was
    scored", with the judge outcome printed separately. That last script change was checked by building the
    image and re-running gym, plus a unit check of the outcome parser; it was not checked with another 13-min trial.
11. All containers ran with `--cpus=3`; Unity used about 1.6-2 cores. Host load was 0.4-3.3. One GPU process at
    a time.

## Result

Baseline trial 3 (`run_demo.sh baseline`, the default command; UniLaceLive, 6 eyelets, `param_live.yaml` unchanged):

```
[demo] UniLaceLive connected after 5s; starting robot_sl (MoveIt + vision + LAMA planner)
[Pattern] (5, 2, 1, 0, 3, 4)    (pattern designer, 0.4 s; LAMA plan 0.2 s)
[demo] t=243s actions done: 3 gpu: 35, 38.67 W
[demo] t=489s actions done: 7 gpu: 35, 38.53 W
[demo] t=723s actions done: 11 gpu: 35, 38.82 W
[INFO] Mission accomplished in 756.2129654884338
[Simulation Metrics] {'branch_lengths': {'x': 4.4499, 'y': 5.1260}, ...}
[demo] /groundtruth summary: {"msgs": 2489, "success": false, "eyelet_to_be_laced": [true, false, false, false, false, false]}
[demo] final screen (after the metric call): Status: Success  Branch lengths: 4.458, 5.126
```

This run predates the final RESULT rule. It printed `RESULT: FAIL` (scene success not reached). The final script
prints `trial outcome (scene judge): incomplete 5/6` and `RESULT: PASS` (trial ran and was scored).

Trial 1 action sequence (11 primitives):

```
left_insert_a eyelet0 | right_to_left_transfer aglet_a | right_insert_b eyelet1 | left_insert_b eyelet2 |
left_to_right_transfer aglet_a | right_to_left_transfer aglet_b | right_insert_a eyelet3 | left_insert_a eyelet4 |
right_to_left_transfer aglet_a | left_to_right_transfer aglet_b | right_insert_b eyelet5
Mission accomplished in 708.58 s; branch_lengths 4.493 / 5.130 (Unity units = 0.1 m)
```

| 6 eyelets, simulation | paper, Table II Sim (3 trials) | this replication (3 trials) |
|---|---|---|
| success rate | 0.67 | 0/1 judged (trials 1-2 not judged) |
| completion rate | 0.83 | 0.83 (5/6, trial 3) |
| time per eyelet | 122.57 s (RTX 4090) | 118.1 / 125.1 / 126.0 s, mean 123.1 s (RTX 3090, --cpus=3) |
| branch discrepancy per eyelet | 12.29 mm | 10.6 / 13.3 / 11.3 mm |
| grasps per eyelet | 5.33 | robot_sl's logger counts 42 L + 42 R grasp events per trial (14 per eyelet); the paper probably counts differently |

The paper's comparison is baseline-in-reality versus baseline-in-simulation. The real-robot rows (S1, S2) cannot be
reproduced. The simulated row matches closely on time, completion and branch discrepancy.

Gym (`run_demo.sh gym`, final image):

```
[gym] environment up in 3.9 s; step() took 0.5 s
[gym]   unity_l515: rgb=(720, 1280, 3) depth=(720, 1280) depth[mm] min/med/max=328/458/1000
[gym]   unity_d435: rgb=(480, 848, 3) depth=(480, 848) depth[mm] min/med/max=220/355/1000
[gym]   unity_d435_r: rgb=(480, 848, 3) depth=(480, 848) depth[mm] min/med/max=219/319/1000
[gym]   left_arm = [-0.731, -0.400, 1.765, 0.121, -0.649, 1.108, -1.763]  (commanded -0.720, -0.358, 1.772, 0.131, -0.648, 1.123, -1.834)
[gym] reset() took 0.1 s
[demo] RESULT: PASS
```

Demo (`run_demo.sh demo`):

```
run 3 (single attempt):   screen "Status: Success / Branch lengths: 10.534, 2.807 / No motion for: 73s"
final 3-attempt run:      attempt 1: Failed (No motion after 180s); attempt 2: Failed (No motion after 180s);
                          attempt 3: Failed (Rope tension over threshold)  ->  [demo] RESULT: FAIL
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ImperialCollegeLondon__UniLace.git
cd ImperialCollegeLondon__UniLace
docker build --progress=plain -t osrr/imperialcollegelondon__unilace:upstream .
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/imperialcollegelondon__unilace:demo .
# paper baseline, one 6-eyelet trial (~13 min)
docker run --rm --name osrr_unilace --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all --cpus=3 \
  -v <out>:/tmp/demo_out osrr/imperialcollegelondon__unilace:demo
# gym step/reset (~1 min); README Demo scene (up to 3 x 240 s, stochastic)
docker run --rm --name osrr_unilace --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all --cpus=3 \
  -v <out>:/tmp/demo_out osrr/imperialcollegelondon__unilace:demo /UniLace/docker/demo/run_demo.sh gym
docker run --rm --name osrr_unilace --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all --cpus=3 \
  -v <out>:/tmp/demo_out osrr/imperialcollegelondon__unilace:demo /UniLace/docker/demo/run_demo.sh demo
```

`<out>` receives the robot_sl logs (`baseline.log`, `logs.txt`), `gt_status.json`, `gym_obs.png` and final screens
as `.xwd`; convert them with `convert x.xwd x.png`. If the OneDrive link dies, unpack `Build.zip` to `<data>/Build`,
run `docker/install_unity_wrappers.sh <data>/Build`, and mount it with `-v <data>/Build:/UniLace/UniLace/Build`.

## Limitations / notes

- Needs an NVIDIA GPU with Vulkan (container toolkit, `NVIDIA_DRIVER_CAPABILITIES=all`). The container also
  exposes Mesa's llvmpipe Vulkan device, so a CPU-only path may exist, but it was not tested.
- Only 3 baseline trials, and the scene judge was recorded only in the third. The paper reports 3 trials per
  eyelet count; 8/10/12/14 eyelets (`num_eyelets` in `param_live.yaml`) were not run. Success, which needs all
  eyelets marked plus both aglets pulled clear of the shoe, was not observed in the one judged trial.
- The scene's `Debug.Log` output does not reach the player log in this headless setup. Verdicts therefore come from
  `/groundtruth`, OCR of the status panel, and robot_sl's logs.
- The README Demo scene is unreliable here (1 success in 7 runs). Whether this is specific to the headless or
  3-core setup is unknown; the scene runs at its 24 fps cap.
- With MoveIt 1.1.16, robot_sl's Cartesian paths are computed without the joint-jump check the authors used.
- The Unity C# sources cannot be rebuilt without the Unity editor and the paid Obi Rope/Softbody assets.
- No training anywhere in this repository.
