# CLAUDE.md

## What this is

Official code of "GMPC: Geometric Model Predictive Control for Wheeled Mobile Robot Trajectory
Tracking" (Tang et al., IEEE RA-L 2024, doi 10.1109/LRA.2024.3381088). GMPC writes the SE(2) tracking
error dynamics on the Lie algebra, linearizes them with the adjoint (scheme (17) in the paper), and
solves a convex QP (CasADi Opti 'conic' + qpOASES) each control step. Baselines: an Euler-angle
nonlinear MPC (CasADi + IPOPT) and a feedback-linearization controller (FBC). The simulator is
PyBullet (Turtlebot 3 and Scout mini URDFs). Pure Python, no ROS (except the physical-experiment scripts).

## Build / dependencies

- Python 3.11, `requirements.txt` (casadi 3.6.3, numpy 1.24.3, matplotlib 3.7.1, pybullet 3.2.4)
- `manifpy` from conda-forge (not on PyPI)
- Undeclared but imported: `scipy`, `liecasadi`, `gym` (base env class), `gymnasium` (spaces)
- Scripts import top-level packages (`controller`, `utils`, ...) and sibling modules
  (`monte_carlo_test_turtlebot`), so `PYTHONPATH` must contain the repo root and
  `problems/unicycle_traj_tracking`.

## Run

- `problems/unicycle_traj_tracking/main_single_tracking_task.py` - GMPC on the eight trajectory (PyBullet GUI)
- `.../monte_carlo_test_turtlebot.py` - circle Monte Carlo, GMPC/NMPC/FBC (Fig. 5); defines `simulation()`
  and `calulate_trajecotry_error()` used by everything else
- `.../main_comparision_linearization_scheme.py` - adjoint vs wedge linearization (Fig. 4)
- `.../main_butterfly_tracking.py` - butterfly ("eight") trajectory on Turtlebot/Scout (Figs. 6-7)
- `.../physical_experiment_*.py` - ROS Melodic hardware scripts (not runnable without robots)
- `.../cycle_task.py` - stale (imports modules that no longer exist: `controller.naive_mpc`, ...)
- Authors' result arrays are committed under `problems/unicycle_traj_tracking/data/`
  (monte_carlo, butterfly_tracking, physical_experiment solve times).

## Architecture

- `controller/geometric_mpc.py` GMPC (qpOASES), `controller/nonlinear_mpc.py` NMPC (IPOPT),
  `controller/feedback_linearization.py` FBC
- `planner/ref_traj_generator.py` circle / eight reference trajectories (forward Euler from u_d)
- `environments/wheeled_mobile_robot/{turtlebot,scout}` PyBullet envs (50 Hz, velocity-controlled wheels)
- `utils/` enums and a CasADi symbolic unicycle model used by NMPC

## Docker (replication)

- `Dockerfile` (root): condaforge/miniforge3 + conda env (python 3.11, numpy 1.24.3, manifpy, pybullet)
  + pip casadi 3.6.3 / liecasadi / gym 0.26.2 / gymnasium. CPU only, PyBullet DIRECT mode.
- `docker/run_demo.sh` -> `docker/gmpc_demo.py`: runs Fig. 4 (linearization), Fig. 5 (Monte Carlo,
  `MC_NUM`, default 3), Figs. 6-7 (butterfly on both robots, all three controllers; `QUICK=1` shortens
  to 1000 steps) and the GMPC-vs-NMPC solve-time comparison; prints per-experiment errors next to the
  authors' stored arrays, 8 checks, and `[demo] RESULT: PASS|FAIL`. Figures and npz go to `/out`.
- Build: `docker build --progress=plain -t osrr/garyandtang__gmpc-tracking-control:demo .`
- Run:   `docker run --rm --cpus=3 --name osrr_gmpc -v $PWD/out:/out osrr/garyandtang__gmpc-tracking-control:demo`

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/garyandtang__gmpc-tracking-control:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/garyandtang__gmpc-tracking-control:demo osrr/garyandtang__gmpc-tracking-control:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
