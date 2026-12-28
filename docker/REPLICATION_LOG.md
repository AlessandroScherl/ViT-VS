---
venue: IROS
year: 2025
repo: AlessandroScherl__ViT-VS
url: https://github.com/AlessandroScherl/ViT-VS
commit: 9ff58d8
paper: "ViT-VS: On the Applicability of Pretrained Vision Transformer Features for Generalizable Visual Servoing"
languages: Python, C++
ros: ROS 1 Noetic
upstream_docker: "Dockerfile builds, but the controller stops with KeyError 16 in cv_bridge (unpinned opencv-python is now OpenCV 5)"
replication_files: docker/ (Dockerfile.demo, run_demo.sh, run_trials.py, evaluate.py, fast_matching.py, make_perturbed.py, robot_description.py, poses.txt, vitvs_headless.launch, vitvs_lockstep/)
base_image: ubuntu:20.04 (upstream Dockerfile), docker/Dockerfile.demo on top
gpu_required: "yes"
data: "bundled poster and goal image; downloaded DINOv2 ViT-S/14 weights (84 MB, public)"
demo: "Table I of the paper in headless Gazebo: 48 of the authors' 500 starting poses, without and with image perturbation, pretrained DINOv2, no training"
run_command: "docker build -t viso_sim . && docker build -f docker/Dockerfile.demo -t osrr/alessandroscherl__vit-vs:demo . && docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all --cpus=3 --memory=24g -e N=48 osrr/alessandroscherl__vit-vs:demo"
result: partial
result_detail: "Convergence as in Table I: 48/48 = 100 % unperturbed (paper 100 %), 37/48 = 77.1 % perturbed (paper 76.6 %); end errors larger: 22.8 mm / 1.95 deg (paper 18.6 / 1.50) and 28.4 mm / 2.51 deg (paper 21.5 / 1.83), so the criterion fixed before the runs FAILS on end error; lock-step simulation at 10 Hz"
fixes: "opencv-python pinned to 4.11 (OpenCV 5 breaks Noetic's cv_bridge); headless launch without RViz, Xvfb + VirtualGL on EGL; lock-step Gazebo plugin with a 0.1 s control period; vectorised descriptor binning and matching with identical results; unused infrared renderings reduced"
image_size: 15 GB
build_minutes: 20
work_minutes: 360
date: "2026-12-28"
---

## Summary

ViT-VS moves a flying camera to a goal view with image-based visual servoing on patch correspondences of a pretrained DINOv2. The
paper's simulation experiment (Table I) was run headless with the authors' controller, scene, starting poses and perturbed posters, on
48 of the 500 poses per condition. The convergence rates match the paper (100 % and 77.1 % against 100 % and 76.6 %). The remaining errors of the
converged trials are 22 to 37 % larger than in the paper, beyond the 25 % allowed by the criterion written before the runs: `[demo] RESULT: FAIL`,
logged as partial.

Two observations on the published code matter for reading Table I: the 10 % convergence test uses the initial error of the *first* pose for all
poses, and the outcome depends on the control rate, which the repository does not state.

## Repository

- `Dockerfile`, `requirements.txt`, `buildandrun.sh`: Ubuntu 20.04, ROS Noetic, Gazebo 11, PyTorch 2.4.1 (unpinned).
- `catkin_ws/ibvs/src/vitvs_v2.py`: method and experiment; `ibvs_standard.py`: SIFT, ORB, AKAZE; `eval/`: APE and length ratio.
- `catkin_ws/gazebo_vel_broadcaster`, `realsense2_description`, `realsense_gazebo_plugin`: flying camera and simulated D435.
- One upstream issue (closed): DINOv2 needed Python 3.10; the authors fixed it by pinning a DINOv2 commit. Branches: `master` and an older `main` (three commits behind). No result files.

## Steps

1. Paper (arXiv 2503.04545) read as text and Table I also as page image. The authors' sampling code with its seeds gives 46.42 +- 16.99 cm and
   74.12 +- 27.71 deg of initial error, exactly the paper's numbers, so the 500 poses are the paper's.
2. Criterion written before the first run (`CRITERION.txt`): C1 unperturbed convergence >= 90 %; C2 its end error <= 23.3 mm and <= 1.88 deg
   (paper + 25 %); C3 76.6 % inside or below our 95 % interval for perturbed images; C4 end error <= 26.9 mm and <= 2.29 deg. Convergence flag of
   the published code. Pose order fixed by a seed, pose 0 first (`docker/poses.txt`).
3. The upstream Dockerfile builds as published (14.5 GB). The controller then stops at the first image:
   `cv_bridge/core.py, line 266 ... KeyError: 16`. `requirements.txt` does not pin `opencv-python`; pip installs 5.1.0, where `CV_8UC3` is 64
   instead of 16. Fixed with `opencv-python==4.11.0.86` in `docker/Dockerfile.demo`.
4. Headless: launch file without RViz; gzserver renders on the GPU through VirtualGL (EGL) with Xvfb.
5. Timing pilots on poses outside the scored list. The unmodified loop in real time needed 1.42 s per control step (2 CPUs, GPU shared with other
   jobs). The paper reports about 10 Hz for this configuration (Fig. 4, 308 px). The gain is 0.03 per second and a trial ends after 1500
   steps, so the time per step changes the result. Therefore:
   - a small Gazebo plugin (`docker/vitvs_lockstep`) advances the paused world by exactly 0.1 s per control step; while a step is computed the
     old command stays active, and the authors' velocity node class applies the new one;
   - `_log_bin` and `chunk_cosine_sim` are replaced by vectorised versions. At every start they are compared with the upstream functions on two
     images: descriptor difference 0, similarity difference below 1e-6, same nearest neighbours;
   - goal descriptors are computed once, the debug figure per step is not drawn, the unused infrared cameras are rendered at 1 Hz and the
     depth camera at 30 instead of 90 Hz; one thread per library.
   A control step then takes about 0.1 s.
6. N = 48 per condition fixed from the pilot timing (`PLAN.txt`), then the scored runs, 3.3 hours. No trial was repeated or left out.
7. Contrast, not in the criterion: SIFT on perturbed images. 12 poses planned, 7 done when its time limit was reached.
8. Exploratory, after the FAIL: 16 poses per condition with 0.2 s per step (see Result).
9. Check that every trial sees its own poster: three plain-coloured posters swapped in turn gave the right colour each time.

## Result

| Table I, ViT-VS (ours) | paper, no perturbation | here | paper, perturbed | here |
| --- | --- | --- | --- | --- |
| poses | 500 | 48 | 500 | 48 |
| converged | 100.0 % | 100.0 % (92.6 to 100) | 76.6 % | 77.1 % (63.5 to 86.7) |
| end error [mm] | 18.62 +- 10.69 | 22.76 +- 12.20 | 21.54 +- 12.11 | 28.43 +- 12.47 |
| end error [deg] | 1.50 +- 0.78 | 1.95 +- 0.93 | 1.83 +- 0.98 | 2.51 +- 1.12 |
| APE [cm] | 17.14 +- 6.65 | 10.31 +- 4.70 | 17.05 +- 6.18 | 11.41 +- 4.84 |
| APE [deg] | 16.34 +- 5.05 | 10.90 +- 3.52 | 16.29 +- 5.24 | 10.61 +- 3.52 |
| length ratio | 1.21 +- 0.39 | 1.24 +- 0.40 | 1.90 +- 1.44 | 1.49 +- 0.63 |

APE and length ratio come from the authors' evaluation classes; convergence, end error and APE [cm] were recomputed with a second script from the
trajectories. Simulated / wall time was 0.81 to 1.35 (unperturbed) and 1.12 to 1.80 (perturbed); the simulation was in lock-step in every trial, and
no camera image was late.

```
[check] ok   enough trials at >= 0.8 of real time or in lock-step
[check] ok   C1 unperturbed: converged >= 90 %
[check] FAIL C2 unperturbed: end error <= 23.3 mm, <= 1.88 deg
[check] ok   C3 perturbed: 76.6 % inside or below our 95 % interval
[check] FAIL C4 perturbed: end error <= 26.9 mm, <= 2.29 deg
[demo] RESULT: FAIL
```

C2 fails only on the angle (1.95 against 1.88 deg); C4 fails on both.

SIFT, perturbed: 2 of 7 converged (28.6 %; paper 24.0 % of 500). Too few for a statement about the rate; these trials ran at 0.23 to 0.37 of real
time, in lock-step.

**Convergence test.** `Controller.run()` in `vitvs_v2.py` sets `initial_error_translation` only when it is `None`, and one controller serves all poses.
The 10 % limits are therefore those of pose 0 (62.4 cm and 47.4 deg, so 6.2 cm and 4.7 deg) for every pose. `ibvs_standard.py` sets them for each pose. The
paper says "initial position and rotation error are reduced by more than 90%". Counted against each trial's own initial error, the same
trajectories give 40/48 = 83.3 % and 23/48 = 47.9 %. We found no reading under which a fixed reference is intended, but the authors were not asked (see also "Test of this branch").

**Why are the end errors larger?** Not settled. The paper's larger APE suggested that its simulation had more simulated time per step than
0.1 s. Test with 0.2 s on the first 16 poses, same poses at 0.1 s beside it:

| first 16 poses | 0.1 s | 0.2 s |
| --- | --- | --- |
| unperturbed: converged, end error | 16/16, 18.64 mm / 1.72 deg | 16/16, 16.94 mm / 1.37 deg |
| perturbed: converged, end error | 12/16, 23.86 mm / 2.16 deg | 11/16, 22.60 mm / 1.93 deg |
| unperturbed APE | 9.97 cm | 12.91 cm |

This supports the idea only weakly: the change is small, and these 16 poses are easier than the 48 (they meet the limits at 0.1 s as well). All checks
are "ok" for the 0.2 s run; that is not the result of this replication.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/AlessandroScherl__ViT-VS.git
cd AlessandroScherl__ViT-VS
docker build -t viso_sim .
docker build -f docker/Dockerfile.demo -t osrr/alessandroscherl__vit-vs:demo .
mkdir -p <out> && chmod 777 <out>
# 48 poses per condition, about 3.5 h; without N: 4 poses per condition
docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all --cpus=3 --memory=24g \
    -v <out>:/out -e VITVS_OUT=/out -e N=48 osrr/alessandroscherl__vit-vs:demo
```

`<out>/<condition>/trials.jsonl` has one line per trial, `trial_<pose>.npz` the trajectory and the simulated and wall time of every step. Other conditions:
`-e CONDITIONS="sift:perturbed dino_norot:standard"`. `-e STEP=0` runs the unmodified loop in real time.

## Limitations / notes

- 48 of 500 poses (7 for SIFT). ORB, AKAZE, the ablation without rotation compensation and the robot experiments were not run. The deep-learning rows of
  Table I are quoted by the paper from another work.
- The control period of the paper's simulation is not stated; 0.1 s is taken from its Fig. 4.
- Built with 2 jobs and run with `--cpus=2 --memory=24g` on an RTX 3090 shared with other jobs. The default of 4 poses was run later, see "Test of this branch". A CPU-only path (`RENDER=cpu`) exists in the script but was not tested.
- `vitvs_v2_rotation_off.py` does not start: unresolved merge markers at line 500 (`SyntaxError`). Its script also expects a missing
  `config_standard.yaml`. `CONDITIONS=dino_norot:standard` does the same ablation with `vitvs_v2.py`, not tested here.
- README: `run_sift.sh` does not exist, and `eval_conv_pose.py.py` has a doubled ending. `eval_conv_pose.py` prints the lowest error along each trajectory,
  not the final one; here the two means differ by 0.6 mm (unperturbed) and 2.2 mm (perturbed).
- `generate_perturbed_models.py` converts the noisy image to 8 bits without clipping, so values outside 0..255 wrap around. Left as published.

## Reviewer note (2026-12-28)

Recomputed with a separate script from the stored trajectories (final pose against the goal pose in `vitvs_v2.py`):

- 48/48 and 37/48 converged; end errors 22.76 +- 12.20 mm / 1.95 +- 0.93 deg and 28.43 +- 12.47 mm / 2.51 +- 1.12 deg, as in the table. SIFT 2/7.
- The poses are the ones listed in `PLAN.txt`, in that order; the simulated clock advances by 0.100 s in every step of every trial. The hashes of the
  criterion and the plan date from before the first scored trial.
- Convergence test: every ViT-VS trial used the reference 62.36 cm / 47.36 deg of pose 0 (lines 729-730 of `vitvs_v2.py`), and applying these fixed limits to
  the final poses gives the published code's flag in 96 of 96 trials. With each trial's own initial error it is 40/48 and 23/48.
- 22 of 48 unperturbed and 26 of 48 perturbed trials ended at the limit of 1500 steps, not by the velocity test. Their final error therefore depends on the
  simulated time per step, which the paper does not state. This is a possible reason for the larger end errors, not a proven one.

Partial is right: convergence agrees, the end errors miss the limits set beforehand, and 48 of 500 poses were run.

## Test of this branch

Changes against the replicated files: `evaluate.py` gives a PASS or FAIL about Table I only for 48 or more poses per condition. With fewer poses it prints
the same checks with the same limits, says that they can be chance, and its exit code only tells if the trials ran. Limits and formulas are unchanged; on the
stored 48 + 48 trials it still prints `FAIL` for C2 and C4 and `[demo] RESULT: FAIL`. Otherwise only comments and the image name changed.

**Demo from a fresh clone.** Both images built, the layers of `Dockerfile.demo` without cache (1 minute; the upstream layers were those of the same day). The
default demo (4 poses per condition: 0, 19, 239, 293) took 18 minutes with 2 CPU cores and an RTX 3090 shared with other programs. All 8 trials converged,
no camera image was late. End errors 17.3 mm / 1.26 deg (unperturbed) and 30.3 mm / 2.41 deg (perturbed). The script printed "ok" for C1, C2 and C3, `FAIL` for C4, then
`[demo] RESULT: the trials ran; too few poses to say if Table I is reproduced`, exit code 0. In the 48-pose runs, the same 8 trials had also converged; the
errors are not identical, because the servoing is not fully deterministic. The 48-pose experiment was not repeated.

**OpenCV.** Checked in the image of the unchanged upstream Dockerfile, with one call of `cv2_to_imgmsg`:

| in the upstream image | OpenCV | `cv2.CV_8UC3` | `cv_bridge` |
| --- | --- | --- | --- |
| as built | 5.1.0 | 64 | `KeyError: 16` |
| after `pip install "opencv-python<5"` | 4.14.0 | 16 | works |
| after `pip install opencv-python==4.11.0.86` | 4.11.0 | 16 | works |

The servoing runs of this log all used 4.11; 4.14 was only tested with this call.

**Convergence reference.** We looked for a reading in which the fixed reference is intended:

- Git history (all branches): every version of `vitvs_v2.py` and `vitvs_v2_rotation_off.py` since 4 December 2024 sets the reference only once, with one
  controller for all poses. The versions of November 2024 never set the variables they compare with. `ibvs_standard.py` sets it for each pose.
- The paper: "initial position and rotation error are reduced by more than 90%", without a fixed value. No other script computes the rate.
- If "initial" means the sampled orientation, before the rotation compensation, each trial's own reference gives 40/48 and 24/48. After the
  compensation it is 40/48 and 23/48.
- With the fixed reference we get 48/48 and 37/48, near the 100 % and 76.6 % of the paper. This suggests that the table was made in the same way, but we
  cannot know which version produced it.
- Computed afterwards: the trials that converge against their own initial error have mean end errors of 22.3 mm / 1.86 deg and 25.1 mm / 2.07 deg. This is not
  the criterion of this replication and does not change its result.

**Smaller points.** `error_below_absolute` (line 367 of `vitvs_v2.py`) compares a value in cm with 0.01 and says "1cm", but the variable made from it,
`error_converged`, is never used, so this has no effect. The repository has no licence file. The headers of `Dockerfile` and `buildandrun.sh` say GPL v3.0;
the `package.xml` files say TODO (`ibvs`, `gazebo_vel_broadcaster`), BSD (`flying_camera`) and Apache 2.0 (the two RealSense packages).
