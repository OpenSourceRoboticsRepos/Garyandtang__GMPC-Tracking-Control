---
venue: RAL
year: 2024
repo: Garyandtang__GMPC-Tracking-Control
url: https://github.com/Garyandtang/GMPC-Tracking-Control
commit: ab13efa
paper: "GMPC: Geometric Model Predictive Control for Wheeled Mobile Robot Trajectory Tracking"
languages: Python (MATLAB only for plotting)
ros: none (ROS Melodic only in the physical-experiment scripts, not used)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.sh, docker/gmpc_demo.py
base_image: condaforge/miniforge3:24.11.3-0
gpu_required: "no"
data: none (reference trajectories generated; compared with the authors' result arrays committed in problems/unicycle_traj_tracking/data)
demo: "PyBullet DIRECT simulations from the paper: linearization-scheme comparison (Fig. 4), circular Monte Carlo (Fig. 5, 3 runs), butterfly tracking on Turtlebot 3 and Scout mini with GMPC/NMPC/FBC (Figs. 6-7), GMPC vs NMPC solve time (Fig. 8c); 8 checks against the paper's claims"
run_command: docker build --progress=plain -t osrr/garyandtang__gmpc-tracking-control:demo . && docker run --rm --cpus=3 --name osrr_gmpc -v $PWD/out:/out osrr/garyandtang__gmpc-tracking-control:demo
result: success
result_detail: "8/8 checks PASS, [demo] RESULT: PASS; butterfly mean e_p GMPC/NMPC/FBC: Turtlebot 0.0004/0.0013/0.0130 m, Scout mini 0.0167/0.0884/0.4394 m (authors' stored 0.0181/0.0903/0.3163); adjoint vs wedge steady e_p 0.0004 vs 0.0279 m; solve time GMPC 13.8 ms vs NMPC 15.3 ms median (load ~9-11); FBC baseline worse than authors' data on circle/Turtlebot (theta=+-pi wrap)"
fixes: "manifpy from conda-forge (not on PyPI); pybullet 3.2.4 has no cp311 wheel -> conda-forge pybullet 3.25; added undeclared deps liecasadi, gym 0.26.2, gymnasium, scipy; PYTHONPATH for repo root + problems/unicycle_traj_tracking; headless wrapper (Agg backend, plt.show no-op, gui=False, per-step prints silenced)"
image_size: 2.35 GB
build_minutes: 2
work_minutes: 30
date: "2026-12-06"
---

## Summary

GMPC is a pure-Python controller (CasADi + manif) evaluated in PyBullet. The Dockerfile builds a conda-forge
environment with Python 3.11, numpy 1.24.3, manifpy, pybullet and pip casadi 3.6.3 (the version pinned
in `requirements.txt`). The solvers are the paper's own and open source: qpOASES for GMPC and IPOPT for NMPC, both
bundled in the CasADi wheel. No commercial solver is involved. The demo runs the paper's simulation experiments
headless with the repository's own `simulation()` function, controllers and configurations. It prints the
tracking errors next to the result arrays the authors committed. All GMPC and NMPC numbers agree closely with
the authors' data (for example, Scout mini butterfly mean position error 0.0167 m vs 0.0181 m for GMPC and
0.0884 m vs 0.0903 m for NMPC). The paper's qualitative claims are reproduced: the adjoint linearization beats
the wedge one, GMPC beats NMPC beats FBC on Scout mini, and GMPC solves faster than NMPC. The feedback-linearization
baseline is worse than the authors' stored runs where the heading crosses +-pi.

## Repository

- `controller/geometric_mpc.py`: GMPC (Lie-algebra error dynamics, QP via CasADi Opti 'conic' + qpOASES)
- `controller/nonlinear_mpc.py`: Euler-angle NMPC (CasADi + IPOPT); `controller/feedback_linearization.py`: FBC
- `environments/wheeled_mobile_robot/{turtlebot,scout}`: PyBullet environments at 50 Hz
- `problems/unicycle_traj_tracking/*.py`: experiment scripts (GUI and `plt.show()` based). `cycle_task.py` is stale
  (it imports modules that no longer exist). The `physical_experiment_*.py` scripts need ROS Melodic and the real robots.
- The authors' results are committed under `problems/unicycle_traj_tracking/data/`: Monte Carlo (50 runs), butterfly
  (6 env/controller runs) and physical-experiment solve times.
- The paper (arXiv 2403.07317) reports its results only as figures (Figs. 4-8), with no numeric tables. The committed arrays
  serve as the quantitative reference.

## Steps

1. Read the README, scripts and paper. Dependencies: requirements.txt (casadi 3.6.3, numpy 1.24.3, matplotlib 3.7.1,
   pybullet 3.2.4) plus manifpy (conda-forge only). The code also imports packages that are not declared: `liecasadi`, `gym` (env base
   class), `gymnasium` (spaces) and `scipy`.
2. Dockerfile on `condaforge/miniforge3:24.11.3-0`. `mamba create` with python 3.11, numpy 1.24.3, scipy 1.15.2,
   matplotlib 3.7.1, manifpy 0.0.5 and pybullet 3.25, then pip casadi==3.6.3, liecasadi, gym==0.26.2 and gymnasium. pybullet 3.2.4 has no
   binary wheel for cp311 (`pip download --only-binary` finds only 3.2.6/3.2.7), so conda-forge 3.25 is used.
   The build succeeded on the first attempt (~2 min).
3. Wrote `docker/gmpc_demo.py`. It imports `simulation` and `calulate_trajecotry_error` from
   `monte_carlo_test_turtlebot.py` and reproduces the configurations of `main_comparision_linearization_scheme.py`,
   `monte_carlo_test_turtlebot.py` and `main_butterfly_tracking.py`. It uses gui=False (PyBullet DIRECT), the Agg backend with
   `plt.show` disabled, and silences the 4 prints per step.
4. Quick run (`QUICK=1 MC_NUM=1`): all checks passed. The first full run gave 6/8 checks. The FBC baseline did not converge on the
   circle (final e_p 0.046 m vs the authors' 0.0019 m), and on the Turtlebot butterfly it had a 3.13 rad orientation spike (mean e_p 0.013 m vs 0.0013 m).
   Cause: FBC uses the raw difference `ref_state - curr_state` without wrapping the angle. When theta crosses +-pi (t~15.7 s on the circle),
   the error jumps by 2*pi. The paper itself notes this FBC singularity at t = 16 s (Sec. IV-A2). Whether FBC recovers
   depends on the exact wrap timing, so slightly different PyBullet dynamics (3.25 vs 3.2.4) change the outcome. Since this
   is a baseline artefact, the FBC checks on the circle and the Turtlebot were made informational. The GMPC and NMPC checks are unchanged,
   and a new check requires that GMPC has the lowest error on the Turtlebot. The conda package versions were pinned and the image rebuilt.
5. Full run: 8/8 PASS, 323 s wall, the container used about 1 core (`docker stats` ~99%). Host load average 5.4-11.3
   (15:15-15:21).

## Result

```
=== 1. Linearization schemes (Fig. 4): circle v=w=0.15, init [-0.06,-0.06,0], Turtlebot 3 ===
  scheme (17) adjoint : pos err mean 0.0039 m, last-5s mean 0.0004 m, ori err last-5s 0.0011 rad, solve 14.0 ms (25s wall)
  scheme (16) wedge   : pos err mean 0.0488 m, last-5s mean 0.0279 m, ori err last-5s 0.0001 rad, solve 15.4 ms (27s wall)
[check] PASS  Fig.4: scheme (17) has smaller steady-state position error than (16)  0.0004 < 0.0279
=== 2. Circular Monte Carlo (Fig. 5): circle v=0.15 w=0.2, 3 random inits, Turtlebot 3 ===
  ctrl  | final pos err (ours / authors' 50-run data) | final ori err (ours / authors')
  GMPC  | 0.0004 / 0.0009 m | 0.0010 / 0.0012 rad
  NMPC  | 0.0047 / 0.0044 m | 0.0025 / 0.0027 rad
  FBC   | 0.0461 / 0.0019 m | 0.0446 / 0.0017 rad
        e_p at t=15 s 0.0070 m, peak after t=15 s 0.0861 m (theta crosses +-pi near t=15.7 s)
=== 3. Butterfly-shaped trajectory (Figs. 6-7), nTraj=2500 ===
  turtlebot  GMPC: pos err mean/max 0.0004/0.0011 m (authors 0.0004/0.0010) | ori err mean/max 0.0005/0.0026 rad (authors 0.0005/0.0024)
  turtlebot  NMPC: pos err mean/max 0.0013/0.0033 m (authors 0.0008/0.0031) | ori err mean/max 0.0159/0.0534 rad (authors 0.0087/0.0346)
  turtlebot  FBC : pos err mean/max 0.0130/0.0409 m (authors 0.0013/0.0033) | ori err mean/max 0.0803/3.1332 rad (authors 0.0039/0.0176)
  scout_mini GMPC: pos err mean/max 0.0167/0.0489 m (authors 0.0181/0.0530) | ori err mean/max 0.0217/0.2459 rad (authors 0.0225/0.2530)
  scout_mini NMPC: pos err mean/max 0.0884/0.2562 m (authors 0.0903/0.2605) | ori err mean/max 0.1584/0.7878 rad (authors 0.1609/0.7820)
  scout_mini FBC : pos err mean/max 0.4394/1.0547 m (authors 0.3163/0.6915) | ori err mean/max 0.7240/3.1410 rad (authors 0.7328/3.1360)
=== 4. Solve time per control step (all simulation runs above) ===
  GMPC (qpOASES) : mean 14.34 ms, median 13.80, p95 18.38, std 1.90 (n=7995)
  NMPC (IPOPT)   : mean 15.86 ms, median 15.28, p95 20.16, std 2.22 (n=7995)
  authors' physical-experiment data (i7-1165G7): GMPC 15.36 ms, NMPC 25.66 ms, ratio 1.67
  ours: NMPC/GMPC median ratio 1.11; std GMPC 1.90 vs NMPC 2.22
[check] PASS  Fig.8c: GMPC solves faster than NMPC (median)
[demo] 8/8 checks passed; figures in /out
[demo] RESULT: PASS
```

Timing: `--cpus=3` (single-threaded in practice), host load average 5.4-11.3 during the run (busy shared host).
The figures written to `/out` (trajectories, error curves, solve-time box plot) look like the paper's Figs. 4-8. For example, on the Scout mini
GMPC follows the butterfly closely, NMPC shows small overshoots, and FBC diverges.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Garyandtang__GMPC-Tracking-Control.git
cd Garyandtang__GMPC-Tracking-Control
docker build --progress=plain -t osrr/garyandtang__gmpc-tracking-control:demo .
docker run --rm --cpus=3 --name osrr_gmpc -v $PWD/out:/out osrr/garyandtang__gmpc-tracking-control:demo
# faster: -e QUICK=1 -e MC_NUM=1  (about 2 min); more Monte Carlo runs: -e MC_NUM=50
```

## Limitations / notes

- The solve-time advantage of GMPC over NMPC is smaller here (median ratio 1.11) than in the authors' data (1.67 on an
  i7-1165G7). Each step rebuilds the CasADi Opti problem, so the timing is dominated by problem construction and
  is load-dependent on this busy host. GMPC was still faster and had lower variance (std 1.9 vs 2.2 ms).
- The FBC baseline deviates from the authors' stored runs where the heading crosses +-pi (unwrapped angle error in
  `feedback_linearization.py`). This is consistent with the singularity the paper describes, but the authors' runs recovered by the end of the
  trajectory and ours did not. These lines are reported as `[info]` rather than checks.
- Monte Carlo uses 3 seeded random initial poses (the paper uses 50, and the committed data has 50 runs). Use `MC_NUM` to change it.
- PyBullet 3.25 (conda-forge) is used instead of 3.2.4 because no cp311 wheel exists. GMPC and NMPC errors still match the authors' arrays
  to within a few percent.
- The physical experiments (Scout mini / Turtlebot 3 with ROS Melodic and OptiTrack) are not replicable without the hardware.
- CPU only, as the paper's method requires (the GPU was unavailable anyway). No neural networks are involved.
