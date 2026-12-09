# GMPC: Geometric Model Predictive Control for WMR trajectory tracking (RAL 2024)
# Headless replication image (CPU only, PyBullet in DIRECT mode).
#
# Build:
#   docker build --progress=plain -t osrr/garyandtang__gmpc-tracking-control:demo .
# Run the demo (linearization-scheme test, circular Monte Carlo, butterfly tracking on
# Turtlebot 3 and Scout mini with GMPC / NMPC / FBC; compares with the authors' stored results):
#   docker run --rm --cpus=3 --name osrr_gmpc osrr/garyandtang__gmpc-tracking-control:demo
# Save figures/npz to the host:
#   docker run --rm --cpus=3 --name osrr_gmpc -v $PWD/out:/out osrr/garyandtang__gmpc-tracking-control:demo
# Options (env): MC_NUM=3 (Monte Carlo runs), QUICK=1 (shorter butterfly: 1000 steps)
#
# Solvers: GMPC uses qpOASES, NMPC uses IPOPT; both open-source and bundled in the CasADi wheel.
FROM condaforge/miniforge3:24.11.3-0

ENV DEBIAN_FRONTEND=noninteractive \
    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 \
    MPLBACKEND=Agg PYTHONUNBUFFERED=1

# manifpy is only distributed on conda-forge (README: conda install -c conda-forge manifpy);
# pybullet 3.2.4 (requirements.txt) has no cp311 wheel, conda-forge pybullet 3.25 is used instead
RUN mamba create -y -n gmpc -c conda-forge \
        python=3.11 numpy=1.24.3 scipy=1.15.2 matplotlib=3.7.1 manifpy=0.0.5 pybullet=3.25 \
    && mamba clean -afy
ENV PATH=/opt/conda/envs/gmpc/bin:$PATH
# requirements.txt pins casadi==3.6.3; liecasadi/gym/gymnasium are imported but not listed
RUN pip install --no-cache-dir casadi==3.6.3 liecasadi gym==0.26.2 gymnasium

WORKDIR /workspace/GMPC-Tracking-Control
COPY . .
RUN find . -name __pycache__ -prune -exec rm -rf {} + ; chmod +x docker/run_demo.sh
ENV PYTHONPATH=/workspace/GMPC-Tracking-Control:/workspace/GMPC-Tracking-Control/problems/unicycle_traj_tracking

CMD ["bash", "docker/run_demo.sh"]
