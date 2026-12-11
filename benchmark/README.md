# OpenSoT benchmark: pip wheels vs source build

Compares the TIAGo Pro whole-body QP when OpenSoT is installed from PyPI
(`pip install pyopensot`) and when it is built from source (the deploy image
before the migration to pip). The comparison is what moved this repo to the pip
install; see "Reference run" below for the result.

## Run it

**Timing of the current stack** (any robot profile, native):

```bash
pixi run build
pixi run bash -c "source install/setup.bash && python benchmark/bench_qp.py --robot pro --out /tmp/bench.npz"
ROBOT_MODEL=dual benchmark/ros_e2e.sh   # real node over ROS in the Docker image: loop period, tracking, base twist
```

**The pip-vs-source comparison** (the reference run below) needs the old
source-built image, which this repo no longer builds. Check out branch
`feature/pip-opensot` (commit 2e425bc): it has the source Dockerfiles and the
standalone versions of these scripts, which run on both OpenSoT layouts. Then:

```bash
make build-deploy                 # there: source image  -> tiago_wbc_ros2:latest
make build-pip                    # there: pip image     -> tiago_wbc_ros2:pip
make benchmark                    # run_benchmark.sh + analyze.sh -> results/
benchmark/profile.sh              # perf, time per shared object (needs host linux-tools)
python3 benchmark/build_report.py # results/report.html
```

Keep the machine idle while it runs: background load changed single runs by up
to 2x on a laptop. Useful knobs (env vars of `run_benchmark.sh`): `REPS_QP`
(qpOASES runs per image, default 25), `REPS` (other back-ends), `BACKENDS`,
`CPU` (pin to a P-core with an idle sibling), `SCALE_SLOW` (scenario length for
slow back-ends), `RUN_TIMEOUT`, `KEEP=1` (add to existing results).

## Files

| file | what |
|---|---|
| `bench_qp.py` | ROS-free copy of `setup_opensot_stack` + six scripted target-pose scenarios; times model / refs / stack.update / solve / sum per tick |
| `run_benchmark.sh` | runs both images interleaved, one fresh pinned container per run |
| `analyze.py` | stats (pooled medians, run-level bootstrap CI, permutation test, equivalence), figures, `summary.{json,md}` |
| `ros_e2e.py`, `ros_e2e.sh` | builds the current `./src` in each image, runs `tiago_pro_opensot_node`, drives it with target poses, measures loop period + convergence |
| `profile.sh` | `perf record` in both images, samples per DSO |
| `report_template.html`, `report_text.json`, `build_report.py` | interactive report |

## Reference run (2026-11-27)

Results in [results/summary.md](results/summary.md), figures `results/fig_*.png`,
perf in `results/perf_*.txt`, ROS test in `results/e2e_*.json`. Raw per-tick
`.npz` files (~40 MB) are not committed.

- Host: i9-13900H laptop on AC, Ubuntu 22.04, kernel 6.8.0-149, intel_pstate
  powersave with EPP=performance, turbo on; every run pinned to CPU 4.
- qpOASES: 15 + 15 runs (+ 2 + 2 paced at 100 Hz); eiQuadProg and OSQP: 3 + 3 runs
  at 1/4 scenario length. proxQP did not finish 150 ticks in 6+ min on the source
  build; qpSWIFT fails at stack construction in both builds.
- Source image: `tiago_wbc_ros2:latest` (id `4bb38bc46e83`, built 2026-10-08) on
  base `dtotsila/tiago_wbc_ros2@sha256:db2aeeaae9429278d5d367d2370b7f9551e262b94698d2a1d501727e885d6a13`.
  Runs with numpy 1.21.5 / scipy 1.8.0: `.ci/entrypoint.sh` puts
  `/usr/lib/python3/dist-packages` ahead of the venv's numpy 1.26.4.
- Pip image: `tiago_wbc_ros2:pip` (id `8979d730c037`), pyopensot 5.0.0,
  opensot_model_interface 5.0.0, numpy 1.26.4, scipy 1.11.4, Python 3.10.12.
  PAL / config repos at build time: omni_base_robot 70fa272, pal_gripper b6352e3,
  pal_pro_gripper 5c27e30, pal_sea_arm 47558dd, pal_urdf_utils f587100,
  tiago_dual_cartesio_config 448ef42, tiago_dual_robot 687f44e,
  tiago_pro_head_robot fe6c976, tiago_pro_robot b2fbaa3, tiago_robot 734095c.
- The capsule URDF and collision-pair JSON are byte-identical in both images
  (md5 `1b6779ce…` / `2697b568…`, stored in every result's metadata).

Result: no practical difference. qpOASES full tick 1150 vs 1137 µs
(pip/source 0.989, 95 % CI 0.975–1.001), solve 334 vs 338 µs (1.013,
0.999–1.026), identical joint trajectories (≤ 4e-13).
