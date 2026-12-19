---
venue: RAL
year: 2022
repo: UCR-Robotics__ACD-EDMD
url: https://github.com/UCR-Robotics/ACD-EDMD
commit: 07b483d
paper: "ACD-EDMD: Analytical Construction for Dictionaries of Lifting Functions in Koopman Operator-Based Nonlinear Robotic Systems"
languages: MATLAB (run in GNU Octave 9.4)
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/acd_edmd_demo.m
base_image: gnuoctave/octave:9.4.0
gpu_required: "no"
data: bundled (diffDrive/INPUTS.mat, robotArm/INPUTS.mat random inputs; training data simulated from the nominal models)
demo: Fits ACD-EDMD (upstream initialization/predictionEDMD/doubleV) and 2nd-order Hermite EDMD for the diff-drive robot and the 2R arm, then reports one-step and rollout MSE on 100 random validation inputs and on the paper's generalization inputs (circle; tau=[-1,0])
run_command: docker build --progress=plain -t osrr/ucr-robotics__acd-edmd:demo . && docker run --rm --name osrr_acdedmd --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/ucr-robotics__acd-edmd:demo
result: partial
result_detail: "One-step MSE, ACD-EDMD vs Hermite. Diff-drive circle: [3.8e-5 m^2; ~0; 0.0072 rad^2] vs [1142; 1174; 0.10]; paper ACD [0.035; 0; 0.006]. 2R arm tau=[-1,0]: [0.0030; 0.0061] vs [0.058; 0.21] rad^2; paper ACD [0.0015; 0.0036], Hermite [0.0016; 0.0594]. Fits take 4-22 s. Recursive rollouts diverge for both methods. EDMD-DL, SINDy, ROSbot and soft-leg experiments not run"
fixes: "No upstream fixes needed. The repo ships no evaluation script, so docker/acd_edmd_demo.m adds one (one-step koopEst-style prediction plus a recursive rollout, with the inputs from the paper's text). Hermite EDMD is fed the original states, as the README says, through a driver-side copy of initialization.m. CPU only: --cpus=3, single-threaded Octave, no parallel build steps"
image_size: 4.3 GB
build_minutes: 1
work_minutes: 40
date: "2026-12-19"
---

## Summary

ACD-EDMD builds the EDMD dictionary analytically. Each angle is first mapped to {sin, cos}. The dictionary is then the Kronecker product of first-order Hermite polynomials of every state and of the inputs. The Koopman operator is fitted by plain EDMD least squares, so nothing is trained. The repository holds MATLAB code for the two simulated systems in the paper, a differential drive robot and a 2R arm. It also has three baselines: Hermite-polynomial EDMD, EDMD-DL (neural network) and SINDy (MATLAB `lasso`). `main.m` stops once it has the operator and the prediction matrix F. The repo includes no evaluation script.

The container runs the upstream fitting code unchanged in GNU Octave 9.4. A small driver, `docker/acd_edmd_demo.m`, adds the evaluation the paper describes: 100 random validation inputs, the circular trajectory input u = [12.1369, 6.7310] rad/s for the robot, and the torque tau = [-1, 0] Nm for the arm. It reports MSE against the nominal model, both for one-step prediction (the way `koopEst.m` is written) and for a recursive rollout. Under one-step prediction, ACD-EDMD beats Hermite EDMD by orders of magnitude on both systems.

The ACD-EDMD numbers have the paper's pattern and magnitude. For the robot, y error is exactly 0 and phi MSE is 0.0072 against 0.006 in the paper. For the arm, MSE is [0.0030; 0.0061] against [0.0015; 0.0036]. EDMD-DL needs network training and was not run. SINDy needs MATLAB-only features. The ROSbot and soft-leg experiments rely on data that is not released. The evaluation protocol is not in the repo and was inferred. Hence partial.

## Repository

- `diffDrive/` and `robotArm/`: same file names, different signatures. Each has `main.m`, `initialization.m` (100 simulated trajectories, EDMD per trajectory, average of K), `predictionEDMD.m`, `dictionary.m` (index_d 1 = ACD-EDMD, 2 = Hermite up to 2nd order), `wMatrix.m`, `doubleV.m`, `koopEst.m`, plus the EDMD-DL and SINDy files and the bundled `INPUTS.mat`.
- `INPUTS.mat` checks against the paper. diffDrive is 2x1000x501 with std 9.03 (paper: N(0, 9^2), 50 s at 0.1 s). robotArm is 2x1000x201 with std 1.00 (paper: N(0, 1), 2 s at 0.01 s).
- The shipped diffDrive `main.m` has `index_d = 2` (Hermite), but its comment and the README say it runs ACD-EDMD.

## Steps

1. Read the README, all `.m` files and the arXiv paper (2111.12256). No GPU, no ROS, no toolboxes for the ACD-EDMD and Hermite paths.
2. Octave 9.4 (`gnuoctave/octave:9.4.0`) cannot parse `Dic_sindy.m`'s `arguments` block (`parse error ... x double`). `SINDy.m` also needs Statistics Toolbox `lasso`. SINDy was dropped. EDMD-DL (`init_EDMDDL.m`) trains a neural network, so it was not run, per the rules.
3. Wrote `docker/acd_edmd_demo.m`. ACD-EDMD comes from the upstream `initialization.m` + `doubleV.m`. Hermite EDMD uses the same simulated data with the original states ([x, y, phi] and [th1, th2, dth1, dth2]), as the README asks, through the upstream `predictionEDMD.m`/`dictionary.m`/`doubleV.m`.
4. First evaluation: a recursive open-loop rollout, z_{k+1} = dictionary(z_k, u_k)*F. ACD-EDMD on the circle blew up within about 20 steps (step 10: predicted sin phi = 1.7; step 30: NaN). The same happened with K*B in place of F, and projecting (sin, cos) back onto the unit circle only bounded it (MSE ~ 1-180).
5. One-step-ahead prediction from the true state gives circle MSE [3.8e-5; 5.9e-24; 0.0072]. That is the paper's Table II pattern for ACD-EDMD, [0.035; 0; 0.006]: y exactly 0, phi ~0.006. So the demo reports one-step MSE as the main metric, with the rollout MSE beside it.
6. A first version used `clear -f` between the two systems. It also cleared the script's own local functions (`'fit_hermite_arm' undefined`), so it was removed. `rmpath`/`addpath` alone switches the folders correctly.
7. `Dockerfile` (`gnuoctave/octave:9.4.0`, COPY, `USER 1000`, CMD `octave-cli docker/acd_edmd_demo.m`). The build takes about 1 s (layer copy). The image ran with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void` as non-root uid 1000. Octave runs single-threaded and nothing is compiled, so the 3-job build limit did not apply.

## Result

```
[demo] system    method       N   fit_s  test                                    one-step MSE                    rollout MSE
[demo] diffDrive ACD-EDMD    64    6.41  validation (100 x L=50)                 [1.375e-05; 1.143e-23; 0.002619]  [0.004645; 0.002759; 0.24]
[demo] diffDrive ACD-EDMD    64    6.41  circle u=[12.1369 6.7310] (500 steps)   [3.837e-05; 5.852e-24; 0.007155]  diverged (NaN/Inf)
[demo] diffDrive Hermite    108   15.71  validation (100 x L=50)                 [0.007847; 0.003879; 4.511e-06]  diverged (NaN/Inf)
[demo] diffDrive Hermite    108   15.71  circle u=[12.1369 6.7310] (500 steps)   [1142; 1174; 0.1034]            diverged (NaN/Inf)
[demo] robotArm  ACD-EDMD    64    3.81  validation (100 x L=100)                [0.0006108; 0.003025]           diverged (NaN/Inf)
[demo] robotArm  ACD-EDMD    64    3.81  tau=[-1 0] (100 steps)                  [0.003003; 0.006082]            diverged (NaN/Inf)
[demo] robotArm  Hermite    324   22.12  validation (100 x L=100)                [0.06705; 0.05655]              diverged (NaN/Inf)
[demo] robotArm  Hermite    324   22.12  tau=[-1 0] (100 steps)                  [0.05845; 0.2106]               diverged (NaN/Inf)
[demo] paper, ACD-EDMD generalization MSE: diffDrive circle [0.035; 0; 0.006] (Table II, [mm; mm; rad]),
[demo]   robotArm tau=[-1 0] [0.0015; 0.0036] (Table III); Hermite [291.063; 110.825; 0] and [0.0016; 0.0594]
[demo] RESULT: PASS (ACD-EDMD one-step prediction beats EDMD with Hermite polynomials on both generalization tests)
```

Units: diffDrive [m^2; m^2; rad^2], robotArm [rad^2; rad^2]. Total run time is about 1 min on 3 CPUs.

How this compares with the paper:
- **Diff-drive (Table II).** ACD-EDMD has an exactly zero y error and a phi MSE of 0.0072 (paper 0.006). Hermite is much worse in position (1142/1174 here, 291/111 in the paper). Hermite phi is 0.10 here, against 0 in the paper. Paper validation for ACD: [0.0097; 0; 0.0013]; here [1.4e-5; ~0; 0.0026]. The paper's x unit labels ("mm") do not match the m^2 values here, so x can only be compared in order of magnitude.
- **2R arm (Table III).** ACD-EDMD [0.0030; 0.0061] vs paper [0.0015; 0.0036], and validation [0.0006; 0.0030] vs [0.0003; 0.0009]. The Hermite th2 error is larger than ACD's, as in the paper (over one order of magnitude in the paper, ~35x here). Hermite th1 here (0.058) is much worse than in the paper (0.0016).
- **Fit times.** The paper reports Hermite 2.94 s vs ACD 1.97 s (robot) and 0.59 s vs 0.96 s (arm). Here: 15.7 vs 6.4 s and 22.1 vs 3.8 s. The arm Hermite dictionary used here (324 functions on the 4 original states) is evidently larger than the paper's.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/UCR-Robotics__ACD-EDMD.git
cd UCR-Robotics__ACD-EDMD
docker build --progress=plain -t osrr/ucr-robotics__acd-edmd:demo .
docker run --rm --name osrr_acdedmd --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/ucr-robotics__acd-edmd:demo
# optional CSV of the table:
mkdir -p out && docker run --rm -e ACD_OUT=/out -v "$PWD/out":/out osrr/ucr-robotics__acd-edmd:demo
```

## Limitations / notes

- **The evaluation protocol is inferred.** The repo has no evaluation script, and the README says so ("performance evaluation differs among cases"). The paper's numbers (diff-drive y = 0, phi ~0.006) match one-step-ahead prediction from the true state, which is how `koopEst(x,u,F)` is written. A recursive rollout through the dictionary diverges for every method and test except the ACD diff-drive validation (50 steps, MSE [0.0046; 0.0028; 0.24]). The arm's ACD dictionary has only {sin, cos} of the angles and no velocities, so it cannot be rolled out as a second-order system.
- **Baselines not run.** EDMD-DL trains a neural network, which is out of scope. SINDy needs an `arguments` block (Octave parse error) and Statistics Toolbox `lasso`; it could be ported to Octave with a lasso substitute, but this was not done.
- **Hermite baseline setup is a choice.** The README says to feed Hermite EDMD the original states, and the demo does. The shipped diffDrive `main.m` instead runs index_d = 2 on [x, y, sin phi] (the lifted states). The paper's exact Hermite setup is unknown, which may explain the Hermite th1/phi differences.
- **Model parameters differ from the paper.** The code uses r = 53 mm and L = 210 mm; the paper says 62 mm and 228 mm (ROSbot 2.0). The demo keeps the code's values.
- **Arm data quirk.** In `robotArm/initialization.m` the first column of `x_hat` is never set, so it is zeros. The first training sample is therefore [sin, cos] = [0, 0] instead of [0, 1], once per trajectory (1 in 200 samples). It was kept as is.
- **Trajectory lengths are assumed.** The paper does not give the lengths of the generalization tests. The demo uses 500 steps (50 s) for the circle and 100 steps (1 s) for the arm.
- **Hardware and soft-leg results are not replicable.** The ROSbot hardware cases and the soft-leg experiment (Tables IV-V) need experimental data that is not in the repository.
- **CPU-only conditions.** CPU only, `--cpus=3`, `-e NVIDIA_VISIBLE_DEVICES=void`. The build compiles nothing (COPY only).

## Reviewer note (2026-12-19)
Verified against the run log. diffDrive circle: ACD [3.837e-05; 5.9e-24; 0.007155] vs Hermite [1142; 1174; 0.1034]. robotArm tau=[-1 0]: ACD [0.003003; 0.006082] vs Hermite [0.05845; 0.2106]. Every rollout diverged. The run log ends with `[demo] RESULT: PASS`. Units caveat: our MSE is in m^2/rad^2, while the paper's Table II gives the diffDrive values with units "[mm; mm; rad]", so the x figures (3.8e-5 m^2 vs 0.035) are not directly comparable; only the y=0 and the phi (~0.007 vs 0.006 rad^2) pattern match. Partial stands: the evaluation protocol is inferred (one-step from the true state), the baselines other than Hermite were not run, and there is no hardware data.
