# CLAUDE.md

## What this is

MATLAB simulation code for active SLAM in deformable environments (IROS 2022,
Mengya Xu et al.): an EKF jointly estimates the 6-DoF robot pose and 3D feature
points of a deforming surface (features move with smoothness/deformation noise,
relative-position "construction" constraints between features), and a planner
chooses the next robot motion to minimise the trace of the posterior covariance.
Two environments, each a self-contained folder of scripts and `.mat` data:

- `polygon environment/` – 14 features on a polygon mesh (two triangle sets `tri1`/`tri2`).
- `heart environment/` – 43 features on a heart mesh (`Heart.stl`), plus `feature_all`.

## Run (upstream, MATLAB)

Inside an environment folder: `getNoise.m` (writes `noise/noise2.mat`, needs a `noise/`
folder), optionally `getTrans.m` (feature motion) and `generate_grid.m`/`gridinfo.m`
(viewpoint candidates, `grid.mat` is bundled), then

- `EKF_main.m`: `op = 1` predetermined path, `op = 2` local active planner (`getV_trace.m`:
  grid of 6-DoF motions, collision filter `candidate.m` with `point2trimesh.m`,
  objective `objFun2.m` = trace of updated covariance).
- `global_main.m` (heart only; polygon has `EKF_global.m`): `op = 21` global planner
  (goals from `grid.mat`, `getV_global.m` + `candidate2.m`); the combined planner is
  `op = 31` in `getV_global.m` (README says 22, which has no branch in the code).
- `results.m` plots error curves from `result/*.mat`.

Scripts communicate through `save data ... -append` / `load data ...`, so they must run
with the environment folder as current directory. Recording (`record = 1`) needs
`VideoWriter` and `video/`, `result/`, `fig/` folders.

## Architecture

`EKF_main.m` loop: simulate feature motion/deformation → planner `getV_*` → `predict.m`
(motion model, Jacobians) → feature measurements with range/FOV and occlusion test
(`visibility.m`, Plücker line–triangle tests `plucker.m`/`side.m`) → `KF_gain.m` /
`KF_update.m` (feature + all-pairs construction constraints) → errors `er2` (pose),
`ef2` (features), `trace(P)`.

## Docker (replication)

- `Dockerfile`: `gnuoctave/octave:9.4.0` + Forge `statistics` 1.7.0 (pinned; latest needs
  Octave 11) for `normrnd`. Non-root user `demo`.
- `docker/octave_shims/`: `wrapToPi.m` (Mapping Toolbox) and a minimal `triangulation`
  classdef (MATLAB built-in used by `point2trimesh.m`), added at the end of the path.
- `docker/run_case.m`: copies a main script with only the option lines changed
  (`op`, `N`, `record = 0`, `op_newNoise = 1`, `record_noise = 0`, `op_newGoal = 0`),
  appends a save of the metrics to `result/<tag>.mat` and a PNG of figure 1, runs it.
- `docker/gen_noise.m`: seeded run of `getNoise.m`.
- `docker/summarize.m`: metrics table and pass check.
- `docker/run_demo.sh` (CMD): per environment copies the folder to `$OUT_DIR`
  (default a `mktemp -d` dir), runs predetermined vs. local (and global/combined on the
  heart), prints `[demo] RESULT: PASS|FAIL`. Env: `N_STEPS`, `ENVS`, `RUN_GLOBAL`, `SEED`, `OUT_DIR`.

```
docker build --progress=plain -t osrr/mengyaxu__activeslam-in-deformable-environments:demo .
docker run --rm --cpus=3 osrr/mengyaxu__activeslam-in-deformable-environments:demo
```

Octave notes: `save name` writes `name` without `.mat` (and `load name` finds it), so
the run scripts set `save_default_options('-mat7-binary')`; plots use the gnuplot toolkit
with invisible figures. The planners are slow in Octave's interpreter (~45 s per step
for the polygon local planner, dominated by `plucker`/`visibility` calls), hence the
short default `N_STEPS`.
