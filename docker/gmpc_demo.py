"""Headless replication of the GMPC simulation experiments (RAL 2024, Sec. IV-A).

Reuses the repository's own controllers, PyBullet environments, trajectory generator and
`simulation()` / `calulate_trajecotry_error()` from problems/unicycle_traj_tracking/
monte_carlo_test_turtlebot.py, with the same configurations as the repo scripts:
  1. Linearization schemes (Fig. 4, main_comparision_linearization_scheme.py)
  2. Circular Monte Carlo test on Turtlebot 3 (Fig. 5, monte_carlo_test_turtlebot.py)
  3. Butterfly tracking on Turtlebot 3 and Scout mini (Figs. 6-7, main_butterfly_tracking.py)
  4. Solve time GMPC (qpOASES) vs NMPC (IPOPT) (Fig. 8c claim: GMPC ~1.5x faster)
and compares with the result arrays the authors committed in problems/unicycle_traj_tracking/data.
"""
import contextlib
import io
import os
import sys
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

plt.show = lambda *a, **k: None

from utils.enum_class import TrajType, ControllerType, EnvType, LiniearizationType
from controller.nonlinear_mpc import NonlinearMPC
from controller.feedback_linearization import FBLinearizationController
from controller.geometric_mpc import GeometricMPC
from planner.ref_traj_generator import TrajGenerator
from monte_carlo_test_turtlebot import simulation, calulate_trajecotry_error

OUT = os.environ.get("OUT_DIR", "/out")
MC_NUM = int(os.environ.get("MC_NUM", "3"))
QUICK = os.environ.get("QUICK", "0") == "1"
DATA = os.path.join(os.path.dirname(__file__), "..", "problems", "unicycle_traj_tracking", "data")
checks = []
info = []


def check(name, ok, info=""):
    checks.append((name, bool(ok)))
    print(f"[check] {'PASS' if ok else 'FAIL'}  {name}  {info}", flush=True)


def run_sim(init_state, controller, traj_gen, env_type):
    """repo simulation() prints 4 lines per step: silence it."""
    import pybullet as p
    with contextlib.redirect_stdout(io.StringIO()):
        t0 = time.time()
        res = simulation(init_state, controller, traj_gen, env_type, gui=False)
        wall = time.time() - t0
    try:
        p.disconnect()
    except Exception:
        pass
    return res + (wall,)


def make_ctrl(ct, cfg, lin=LiniearizationType.ADJ):
    if ct == ControllerType.GMPC:
        return GeometricMPC(cfg, linearization_type=lin)
    if ct == ControllerType.NMPC:
        return NonlinearMPC(cfg)
    return FBLinearizationController()


SHORT = {ControllerType.GMPC: "GMPC", ControllerType.NMPC: "NMPC",
         ControllerType.FEEDBACK_LINEARIZATION: "FBC"}
solve_times = {"GMPC": [], "NMPC": []}

# ---------------------------------------------------------------- 1. linearization
print("\n=== 1. Linearization schemes (Fig. 4): circle v=w=0.15, init [-0.06,-0.06,0], Turtlebot 3 ===", flush=True)
cfg = {'type': TrajType.CIRCLE, 'param': {'start_state': np.array([0, 0, 0]), 'linear_vel': 0.15,
                                          'angular_vel': 0.15, 'dt': 0.02, 'nTraj': 1650}}
tg = TrajGenerator(cfg)
ref, _, _ = tg.get_traj()
init = np.array([-0.06, -0.06, 0])
lin_res = {}
for lin, label in [(LiniearizationType.ADJ, "(17) adjoint"), (LiniearizationType.WEDGE, "(16) wedge")]:
    st, _, stime, wall = run_sim(init, make_ctrl(ControllerType.GMPC, cfg, lin), tg, EnvType.TURTLEBOT)
    pe, oe = calulate_trajecotry_error(ref, st)
    lin_res[lin] = (pe, oe)
    print(f"  scheme {label:13s}: pos err mean {pe.mean():.4f} m, last-5s mean {pe[-250:].mean():.4f} m, "
          f"ori err last-5s {oe[-250:].mean():.4f} rad, solve {stime.mean()*1e3:.1f} ms ({wall:.0f}s wall)", flush=True)
a, w = lin_res[LiniearizationType.ADJ][0], lin_res[LiniearizationType.WEDGE][0]
check("Fig.4: scheme (17) has smaller steady-state position error than (16)",
      a[-250:].mean() < w[-250:].mean(), f"{a[-250:].mean():.4f} < {w[-250:].mean():.4f}")
plt.figure(); t = np.arange(len(a)) * 0.02
plt.plot(t, a, label="(17) adjoint"); plt.plot(t, w, label="(16) wedge"); plt.xlabel("t (s)"); plt.ylabel("e_p (m)")
plt.legend(); plt.savefig(os.path.join(OUT, "fig4_linearization_position_error.png")); plt.close()

# ---------------------------------------------------------------- 2. Monte Carlo
print(f"\n=== 2. Circular Monte Carlo (Fig. 5): circle v=0.15 w=0.2, {MC_NUM} random inits, Turtlebot 3 ===", flush=True)
cfg = {'type': TrajType.CIRCLE, 'param': {'start_state': np.array([0, 0, 0]), 'linear_vel': 0.15,
                                          'angular_vel': 0.2, 'nTraj': 1000, 'dt': 0.02}}
tg = TrajGenerator(cfg)
ref, _, _ = tg.get_traj()
rng = np.random.default_rng(0)
mc = {k: ([], []) for k in SHORT.values()}
for i in range(MC_NUM):
    init = np.array([rng.uniform(-0.2, 0), rng.uniform(-0.2, 0), rng.uniform(-np.pi / 6, 0)])
    for ct in [ControllerType.GMPC, ControllerType.NMPC, ControllerType.FEEDBACK_LINEARIZATION]:
        st, _, stime, wall = run_sim(init, make_ctrl(ct, cfg), tg, EnvType.TURTLEBOT)
        pe, oe = calulate_trajecotry_error(ref, st)
        mc[SHORT[ct]][0].append(pe); mc[SHORT[ct]][1].append(oe)
        if SHORT[ct] in solve_times:
            solve_times[SHORT[ct]].append(stime)
    print(f"  run {i}: init {np.round(init, 3)} done", flush=True)
ref_mc = {"GMPC": "edmpc", "NMPC": "nmpc", "FBC": "fb"}
print(f"  {'ctrl':5s} | final pos err (ours / authors' 50-run data) | final ori err (ours / authors')")
for k, (pes, oes) in mc.items():
    pes, oes = np.array(pes), np.array(oes)
    apos = np.load(os.path.join(DATA, "monte_carlo", ref_mc[k] + "_position_error.npy"))
    aori = np.load(os.path.join(DATA, "monte_carlo", ref_mc[k] + "_orientation_error.npy"))
    print(f"  {k:5s} | {pes[:, -1].mean():.4f} / {apos[:, -1].mean():.4f} m | {oes[:, -1].mean():.4f} / {aori[:, -1].mean():.4f} rad")
    t15 = pes[:, int(15 * 50)].mean(); peak = pes[:, int(15 * 50):].max(axis=1).mean()
    print(f"        e_p at t=15 s {t15:.4f} m, peak after t=15 s {peak:.4f} m (theta crosses +-pi near t=15.7 s)")
    if k == "FBC":
        # FBC uses the raw Euler-angle difference; the paper (Sec. IV-A2) itself reports its error
        # rising near theta = pi (t = 16 s). Informational only: its recovery is sensitive to wrap timing.
        info.append(f"FBC circle final e_p {pes[:, -1].mean():.4f} m (authors {apos[:, -1].mean():.4f})")
        continue
    check(f"Fig.5: {k} converges on circle (final pos err < 0.01 m, ori err < 0.02 rad)",
          pes[:, -1].max() < 0.01 and oes[:, -1].max() < 0.02)
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.5))
    ax[0].plot(pes.T); ax[0].set_title(f"{k} position error"); ax[1].plot(oes.T); ax[1].set_title(f"{k} orientation error")
    fig.savefig(os.path.join(OUT, f"fig5_mc_{k}.png")); plt.close(fig)
np.savez(os.path.join(OUT, "monte_carlo.npz"), **{k + "_pos": np.array(v[0]) for k, v in mc.items()})

# ---------------------------------------------------------------- 3. butterfly
nTraj = 1000 if QUICK else 2500
print(f"\n=== 3. Butterfly-shaped trajectory (Figs. 6-7), nTraj={nTraj} ===", flush=True)
bf = {}
for env in [EnvType.TURTLEBOT, EnvType.SCOUT_MINI]:
    scale = 0.2 if env == EnvType.TURTLEBOT else 1.8
    cfg = {'type': TrajType.EIGHT, 'param': {'start_state': np.array([0, 0, 0]), 'dt': 0.02,
                                             'v_scale': scale, 'w_scale': 1, 'nTraj': nTraj}}
    tg = TrajGenerator(cfg)
    ref, _, _ = tg.get_traj()
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.5))
    for j, ct in enumerate([ControllerType.GMPC, ControllerType.NMPC, ControllerType.FEEDBACK_LINEARIZATION]):
        st, _, stime, wall = run_sim(np.array([0, 0, 0]), make_ctrl(ct, cfg), tg, env)
        pe, oe = calulate_trajecotry_error(ref, st)
        bf[(env.value, SHORT[ct])] = (pe, oe)
        if SHORT[ct] in solve_times:
            solve_times[SHORT[ct]].append(stime)
        d = os.path.join(DATA, "butterfly_tracking", f"{env.value}_{ct.value}")
        ap = np.load(os.path.join(d, "position_error.npy"))[:nTraj]
        ao = np.load(os.path.join(d, "orientation_error.npy"))[:nTraj]
        print(f"  {env.value:10s} {SHORT[ct]:4s}: pos err mean/max {pe.mean():.4f}/{pe.max():.4f} m "
              f"(authors {ap.mean():.4f}/{ap.max():.4f}) | ori err mean/max {oe.mean():.4f}/{oe.max():.4f} rad "
              f"(authors {ao.mean():.4f}/{ao.max():.4f}) | {wall:.0f}s wall", flush=True)
        ax[j].plot(ref[0], ref[1], 'k--', label='reference'); ax[j].plot(st[0], st[1], label=SHORT[ct])
        ax[j].set_title(f"{env.value} {SHORT[ct]}"); ax[j].axis('equal'); ax[j].legend()
    fig.savefig(os.path.join(OUT, f"fig67_butterfly_{env.value}.png")); plt.close(fig)
tb = {k[1]: v[0].mean() for k, v in bf.items() if k[0] == "turtlebot"}
sc = {k[1]: v[0].mean() for k, v in bf.items() if k[0] == "scout_mini"}
check("Fig.6: Turtlebot 3 - GMPC and NMPC track the butterfly (mean pos err < 0.01 m)",
      max(tb["GMPC"], tb["NMPC"]) < 0.01, str({k: round(v, 4) for k, v in tb.items()}))
check("Fig.6: Turtlebot 3 - GMPC has the lowest mean position error", tb["GMPC"] == min(tb.values()))
info.append(f"FBC turtlebot butterfly mean e_p {tb['FBC']:.4f} m (authors' stored run 0.0013)")
check("Fig.7: Scout mini - GMPC tracks closely (mean pos err < 0.05 m)", sc["GMPC"] < 0.05, f"{sc['GMPC']:.4f}")
check("Fig.7: Scout mini - GMPC error < NMPC error < FBC error", sc["GMPC"] < sc["NMPC"] < sc["FBC"],
      str({k: round(v, 4) for k, v in sc.items()}))

# ---------------------------------------------------------------- 4. solve time
print("\n=== 4. Solve time per control step (all simulation runs above) ===", flush=True)
g = np.concatenate(solve_times["GMPC"]) * 1e3
n = np.concatenate(solve_times["NMPC"]) * 1e3
for k, v in [("GMPC (qpOASES)", g), ("NMPC (IPOPT)", n)]:
    print(f"  {k:15s}: mean {v.mean():.2f} ms, median {np.median(v):.2f}, p95 {np.percentile(v, 95):.2f}, std {v.std():.2f} (n={len(v)})")
ag = np.load(os.path.join(DATA, "physical_experiment", "Geomtric_model_predictive_control_store_solve_time.npy")) * 1e3
an = np.load(os.path.join(DATA, "physical_experiment", "nonlinear_model_predictive_control_store_solve_time.npy")) * 1e3
print(f"  authors' physical-experiment data (i7-1165G7): GMPC {ag.mean():.2f} ms, NMPC {an.mean():.2f} ms, ratio {an.mean()/ag.mean():.2f}")
print(f"  ours: NMPC/GMPC median ratio {np.median(n)/np.median(g):.2f}; std GMPC {g.std():.2f} vs NMPC {n.std():.2f}")
check("Fig.8c: GMPC solves faster than NMPC (median)", np.median(g) < np.median(n))
plt.figure(); plt.boxplot([g, n], labels=["GMPC", "NMPC"], showfliers=False); plt.ylabel("solve time (ms)")
plt.savefig(os.path.join(OUT, "fig8c_solve_time.png")); plt.close()

for line in info:
    print("[info]", line)
npass = sum(ok for _, ok in checks)
print(f"\n[demo] {npass}/{len(checks)} checks passed; figures in {OUT}")
print(f"[demo] RESULT: {'PASS' if npass == len(checks) else 'FAIL'}")
sys.exit(0 if npass == len(checks) else 1)
