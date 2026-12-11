---
venue: IROS
year: 2024
repo: aau-cns__aaucns_rio
url: https://github.com/aau-cns/aaucns_rio
commit: 82cd6e4
paper: Tightly-Coupled Factor Graph Formulation For Radar-Inertial Odometry
languages: C++
ros: ROS 1 Noetic
upstream_docker: "Dockerfile works (docker/Dockerfile: Noetic + Eigen 3.4 + GTSAM 4.3.0 from source; build-only image, no demo)"
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.bash, docker/demo/eval_traj.py
base_image: osrr/aau-cns__aaucns_rio:upstream (built from upstream docker/Dockerfile, FROM ros:noetic-perception)
gpu_required: "no"
data: downloaded authors' example bags awr_6.bag + awr_7.bag (~92 MB each, baked into the image)
demo: deterministic bag replay of awr_6/awr_7 through the EKF and the paper's factor-graph RIO, scored by SE(3)-aligned ATE against the Vicon GT in the bags
run_command: docker build --progress=plain -f docker/Dockerfile -t osrr/aau-cns__aaucns_rio:upstream . && docker build --progress=plain -f docker/Dockerfile.demo -t osrr/aau-cns__aaucns_rio:demo docker && docker run --rm --name osrr_aaucns_rio osrr/aau-cns__aaucns_rio:demo
result: success
result_detail: "awr_6/awr_7 (~145 m, 430 s each): FG ATE RMSE 0.369/0.594 m, EKF 0.441/0.613 m, identical over 2 runs; Jacobian test PASSED"
fixes: none needed in upstream Dockerfile; demo layer built with docker/ as context because upstream .dockerignore excludes docker/; awr_7 initial quaternion switched in the copied config (given commented out in config.yaml); private roscore on port 11383 for the replay nodes
image_size: 4.4 GB (upstream image 4.2 GB)
build_minutes: 11
work_minutes: 40
date: "2026-12-05"
---

## Summary

`aaucns_rio` implements radar-inertial odometry (TI AWR1843 radar + IMU) with two back-ends: the
original multi-state EKF and the factor-graph (GTSAM) formulation of the IROS 2024 paper. The
upstream `docker/Dockerfile` (recently added to the repo, together with GTSAM-4.3 compatibility
fixes) built without changes. A thin demo layer (`docker/Dockerfile.demo`) bakes in the authors'
two example bags and runs both deterministic replay nodes on both bags, then evaluates each
trajectory against the Vicon ground truth contained in the bags. Both back-ends track ~145 m
indoor trajectories with 0.37-0.61 m ATE RMSE; the FG back-end is slightly better than the EKF on
both bags, consistent with the paper's claim. CPU only, ~5.5 min for the full demo.

## Repository

- catkin package, C++17; deps ROS Noetic, PCL 1.10, Eigen 3.4, GTSAM 4.3, sibling catkin packages
  `ti_mmwave_rospkg` and `serial`; vendored yaml-cpp and munkres.
- Executables: `aaucns_rio_node` / `aaucns_rio_fg_node` (live, need an init service call),
  `aaucns_rio_replay_node` / `aaucns_rio_fg_replay_node` (read a bag directly, self-initialize,
  write `replayed[_fg]_<bag>` with `/pose` and the copied-through GT `/twins_cns4/vrpn_client/raw_pose`),
  `aaucns_rio_test_radial_velocity_extrinsic_factor` (Jacobian check).
- Upstream `docker/Dockerfile` + `docker/README.md` (manual multi-terminal workflow, no automated demo).
- Example data: https://cns-data.aau.at/rio_dataset/awr_6.bag, awr_7.bag (README).

## Steps

1. Read README, `docker/README.md`, `CMakeLists.txt`, replay nodes and `config/config.yaml`.
   The replay nodes are the natural headless demo; the config contains the initial quaternion for
   awr_6 and (commented) for awr_7. RANSAC seed is fixed in the config (`ransac_seed: 42`), so
   replay is deterministic (the upstream docker README's nondeterminism caveat is outdated).
2. Built the upstream Dockerfile unchanged (`osrr/aau-cns__aaucns_rio:upstream`): ~10 min (GTSAM
   4.3.0 compile dominates), only warnings in aaucns_rio (yaml-cpp `-Weffc++`, `debug.h` ambiguity).
3. Wrote `docker/demo/run_demo.bash` (starts a private `roscore -p 11383`, runs EKF and FG replay
   on each bag with a per-run copy of config.yaml, awr_7 quaternion swapped in via sed) and
   `docker/demo/eval_traj.py` (timestamp association within 20 ms, rigid Umeyama alignment as
   `evo_ape -a`, ATE RMSE / mean / max, final error, TUM files). PASS threshold: ATE RMSE < 1 m.
4. Upstream `.dockerignore` excludes `docker/` (except patches) from the repo-root context, so
   `Dockerfile.demo` is built with `docker` as context.
5. First run: PASS. Fixed the GT path length to use the full GT stream (was computed from the
   associated pairs, so it differed between 100 Hz EKF and 10 Hz FG output); rebuilt, reran:
   identical metrics (deterministic).
6. Ran the bundled Jacobian test binary: PASSED.

## Result

```
[demo] ekf/awr_6 exit=0 wall=26.7 s (3 'No features found' lines)
[eval] ekf_awr_6: 85289 estimated poses, 51039 ground-truth poses
[eval] ekf_awr_6: GT path length 145.10 m
[eval] ekf_awr_6: ATE (SE3-aligned) RMSE 0.441 m, mean 0.412 m, max 1.072 m
[eval] ekf_awr_6: final position error 0.322 m (0.22 % of path)
[demo] fg/awr_6 exit=0 wall=124.8 s (3 'No features found' lines)
[eval] fg_awr_6: 6422 estimated poses, 51039 ground-truth poses
[eval] fg_awr_6: ATE (SE3-aligned) RMSE 0.369 m, mean 0.350 m, max 0.638 m
[eval] fg_awr_6: final position error 0.314 m (0.22 % of path)
[demo] ekf/awr_7 exit=0 wall=47.8 s
[eval] ekf_awr_7: GT path length 142.95 m
[eval] ekf_awr_7: ATE (SE3-aligned) RMSE 0.613 m, mean 0.539 m, max 1.574 m
[eval] ekf_awr_7: final position error 1.099 m (0.77 % of path)
[demo] fg/awr_7 exit=0 wall=128.3 s
[eval] fg_awr_7: ATE (SE3-aligned) RMSE 0.594 m, mean 0.537 m, max 1.143 m
[eval] fg_awr_7: final position error 0.941 m (0.66 % of path)
[demo] ---- summary ----
[demo] ekf/awr_6: ATE RMSE 0.4407 m
[demo] fg/awr_6: ATE RMSE 0.3686 m
[demo] ekf/awr_7: ATE RMSE 0.6129 m
[demo] fg/awr_7: ATE RMSE 0.5938 m
[demo] RESULT: PASS
```

Jacobian test: `RadialVelocityExtrinsicFactor: 200 cases, max error difference to RadialVelocityFactor 0, max |analytic - numerical| Jacobian 1.4e-10 / PASSED`.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/aau-cns__aaucns_rio.git
cd aau-cns__aaucns_rio
docker build --progress=plain -f docker/Dockerfile -t osrr/aau-cns__aaucns_rio:upstream .
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/aau-cns__aaucns_rio:demo docker
docker run --rm --name osrr_aaucns_rio osrr/aau-cns__aaucns_rio:demo          # ~5.5 min, CPU
# options: -e DEMO_BAGS=awr_6 -e DEMO_BACKENDS=fg -e DEMO_ATE_MAX=1.0 -v $PWD/out:/data/out
# Jacobian test:
docker run --rm --name osrr_aaucns_rio_t osrr/aau-cns__aaucns_rio:demo \
  /root/catkin_ws/devel/lib/aaucns_rio/aaucns_rio_test_radial_velocity_extrinsic_factor
```

## Limitations / notes

- The checkout's HEAD contains post-publication changes (GTSAM 4.3 port, FG fixes, retuned
  `noise_meas3`, configurable gyro-bias priors), so numbers are for this commit, not necessarily
  the exact paper version; the paper's own table values were not compared numerically.
- The GT pose is the Vicon body pose, compared directly to the IMU-frame estimate after rigid
  alignment (no body-IMU lever arm correction), which adds a few cm at most.
- The 1 m ATE threshold is a sanity bound chosen for the demo, not from the paper.
- The live nodes (`rosbag play` + init service) were not exercised; the replay nodes run the same
  estimator code.
- `ti_mmwave_rospkg` and `serial` are cloned at HEAD by the upstream Dockerfile (not pinned).
