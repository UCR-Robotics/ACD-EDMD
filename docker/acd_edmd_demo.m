% ACD-EDMD replication demo (GNU Octave, headless, CPU only).
%
% For both simulated systems of the paper (differential drive robot, 2R arm)
% this script
%   1. runs the upstream pipeline unchanged: initialization.m (data from
%      INPUTS.mat + the nominal model, EDMD via predictionEDMD.m) and
%      doubleV.m (prediction matrix F), for ACD-EDMD (index_d = 1) and for
%      EDMD with Hermite polynomials up to 2nd order (index_d = 2, fed with the
%      original states as the README asks);
%   2. adds the evaluation the repository leaves out: multi-step open-loop
%      prediction z_{k+1} = phi(z_k, u_k) * F on (a) random validation inputs
%      and (b) the paper's generalization input, and the MSE of the
%      predicted states against the nominal model.
% Prints "[demo] RESULT: PASS" when ACD-EDMD beats the Hermite baseline on the
% generalization tests (the comparison of Tables II and III).
%
% Environment: ACD_REPO (repository root, default: parent of this file),
%              ACD_OUT  (optional directory for results.csv).

1;

function [K, t] = fit_hermite_dd(Ts, INPUTS)
  % Same data as diffDrive/initialization.m, original states [x y phi]
  M = 100; l_k = 500; index_d = 2;
  t0 = tic;
  K = zeros(numel(dictionary(zeros(4, 1), zeros(2, 1), index_d)));
  for i = 1:M
    x = zeros(3, l_k + 1); u = squeeze(INPUTS(:, i, 1:l_k + 1));
    for j = 1:l_k
      x(:, j + 1) = diffDriveDT(x(:, j), u(:, j), Ts);
    end
    K = K + predictionEDMD([x; zeros(1, l_k + 1)], u, l_k, index_d);
  end
  K = K / M;
  t = toc(t0);
end

function [K, t] = fit_hermite_arm(Ts, INPUTS)
  % Same data as robotArm/initialization.m, original states [th1 th2 dth1 dth2]
  M = 100; l_k = 200; index_j = 2; index_d = 2;
  t0 = tic;
  K = zeros(numel(dictionary(zeros(4, 1), zeros(2, 1), index_j, index_d)));
  for i = 1:M
    x = zeros(4, l_k + 1); u = squeeze(INPUTS(:, i, 1:l_k + 1));
    for j = 1:l_k
      x(:, j + 1) = rarmDT(x(:, j), u(:, j), Ts, index_j);
    end
    K = K + predictionEDMD(x, u, l_k, index_j, index_d);
  end
  K = K / M;
  t = toc(t0);
end

function z = lift_dd(x, index_d)
  if index_d == 1
    z = [x(1); x(2); sin(x(3)); cos(x(3))];   % ACD-EDMD states
  else
    z = [x(1); x(2); x(3); 0];                % original states
  end
end

function mse = eval_dd(F, index_d, U, Ts, onestep)
  % prediction from the origin; returns MSE of [x y phi].
  % onestep: predict x_{k+1} from the true x_k (koopEst usage);
  % otherwise feed the prediction back (open-loop rollout).
  L = size(U, 2);
  xt = zeros(3, L + 1);
  z = lift_dd(xt(:, 1), index_d);
  xp = zeros(3, L + 1);
  for k = 1:L
    xt(:, k + 1) = diffDriveDT(xt(:, k), U(:, k), Ts);
    if onestep
      z = lift_dd(xt(:, k), index_d);
    end
    p = real(dictionary(z, U(:, k), index_d) * F);
    if index_d == 1
      z = p(1:4).';
      xp(:, k + 1) = [z(1); z(2); atan2(z(3), z(4))];
    else
      z = [p(1:3).'; 0];
      xp(:, k + 1) = z(1:3);
    end
  end
  err = xp(:, 2:end) - xt(:, 2:end);
  err(3, :) = atan2(sin(err(3, :)), cos(err(3, :)));
  mse = mean(err .^ 2, 2).';
end

function z = lift_arm(x, index_d)
  if index_d == 1
    z = [sin(x(1)); cos(x(1)); sin(x(2)); cos(x(2))];   % ACD-EDMD states
  else
    z = x(1:4);                                         % [th1 th2 dth1 dth2]
  end
end

function mse = eval_arm(F, index_d, U, Ts, onestep)
  % prediction from rest at th = 0; returns MSE of [th1 th2] (see eval_dd)
  L = size(U, 2);
  xt = zeros(4, L + 1);
  z = lift_arm(xt(:, 1), index_d);
  xp = zeros(2, L + 1);
  for k = 1:L
    xt(:, k + 1) = rarmDT(xt(:, k), U(:, k), Ts, 2);
    if onestep
      z = lift_arm(xt(:, k), index_d);
    end
    p = real(dictionary(z, U(:, k), 2, index_d) * F);
    z = p(1:4).';
    if index_d == 1
      xp(:, k + 1) = [atan2(z(1), z(2)); atan2(z(3), z(4))];
    else
      xp(:, k + 1) = z(1:2);
    end
  end
  err = xp(:, 2:end) - xt(1:2, 2:end);
  err = atan2(sin(err), cos(err));
  mse = mean(err .^ 2, 2).';
end

function s = fmt(v)
  if ~all(isfinite(v))
    s = 'diverged (NaN/Inf)';
    return;
  end
  s = ['[' strjoin(arrayfun(@(a) sprintf('%.4g', a), v, 'UniformOutput', false), '; ') ']'];
end

repo = getenv('ACD_REPO');
if isempty(repo)
  repo = fileparts(fileparts(mfilename('fullpath')));
end
nval = 100;
res = {};   % system, method, n_lift, fit_s, test, onestep_mse, rollout_mse

%% ---------------- Differential drive robot (Section IV-A, Table II)
addpath(fullfile(repo, 'diffDrive'));
S = load(fullfile(repo, 'diffDrive', 'INPUTS.mat'));
Ts = 0.1; nx = 3; nu = 2;
fprintf('[demo] diffDrive: INPUTS %s, std %.2f (paper: N(0, 9^2)); Ts = %.2f s\n', mat2str(size(S.INPUTS)), std(S.INPUTS(:)), Ts);
t0 = tic; K{1} = initialization(1, Ts, nx, nu, S.INPUTS); tf(1) = toc(t0);
[K{2}, tf(2)] = fit_hermite_dd(Ts, S.INPUTS);
names = {'ACD-EDMD', 'Hermite'};
randn('state', 1);
Uval = 9 * randn(2, 50, nval);
Uc = repmat([12.1369; 6.7310], 1, 500);   % circular trajectory input, 50 s
for d = 1:2
  F = doubleV(K{d}, nx, nu, d);
  for os = [1 0]
    v = zeros(nval, 3);
    for n = 1:nval
      v(n, :) = eval_dd(F, d, Uval(:, :, n), Ts, os);
    end
    mv{os + 1} = mean(v);
    mc{os + 1} = eval_dd(F, d, Uc, Ts, os);
  end
  res(end + 1, :) = {'diffDrive', names{d}, size(K{d}, 1), tf(d), 'validation (100 x L=50)', mv{2}, mv{1}};
  res(end + 1, :) = {'diffDrive', names{d}, size(K{d}, 1), tf(d), 'circle u=[12.1369 6.7310] (500 steps)', mc{2}, mc{1}};
end
rmpath(fullfile(repo, 'diffDrive'));

%% ---------------- 2R robot arm (Section IV-C, Table III)
addpath(fullfile(repo, 'robotArm'));
S = load(fullfile(repo, 'robotArm', 'INPUTS.mat'));
Ts = 0.01; nx = 4; nu = 2; index_j = 2;
fprintf('[demo] robotArm: INPUTS %s, std %.2f (paper: N(0, 1)); Ts = %.2f s\n', mat2str(size(S.INPUTS)), std(S.INPUTS(:)), Ts);
t0 = tic; K{1} = initialization(1, Ts, index_j, nx, nu, S.INPUTS); tf(1) = toc(t0);
[K{2}, tf(2)] = fit_hermite_arm(Ts, S.INPUTS);
randn('state', 2);
Uval = randn(2, 100, nval);
Uq = repmat([-1; 0], 1, 100);              % quadrant trajectory input, 1 s
for d = 1:2
  F = doubleV(K{d}, nx, nu, d);
  for os = [1 0]
    v = zeros(nval, 2);
    for n = 1:nval
      v(n, :) = eval_arm(F, d, Uval(:, :, n), Ts, os);
    end
    mv{os + 1} = mean(v);
    mc{os + 1} = eval_arm(F, d, Uq, Ts, os);
  end
  res(end + 1, :) = {'robotArm', names{d}, size(K{d}, 1), tf(d), 'validation (100 x L=100)', mv{2}, mv{1}};
  res(end + 1, :) = {'robotArm', names{d}, size(K{d}, 1), tf(d), 'tau=[-1 0] (100 steps)', mc{2}, mc{1}};
end
rmpath(fullfile(repo, 'robotArm'));

%% ---------------- report
disp('[demo] MSE units: diffDrive [x m^2; y m^2; phi rad^2], robotArm [th1 rad^2; th2 rad^2]');
disp('[demo] one-step = x_{k+1} predicted from the true x_k (koopEst); rollout = prediction fed back');
fprintf('[demo] %-9s %-8s %5s %7s  %-38s  %-30s  %s\n', 'system', 'method', 'N', 'fit_s', 'test', 'one-step MSE', 'rollout MSE');
for r = 1:rows(res)
  fprintf('[demo] %-9s %-8s %5d %7.2f  %-38s  %-30s  %s\n', res{r, 1}, res{r, 2}, res{r, 3}, res{r, 4}, res{r, 5}, fmt(res{r, 6}), fmt(res{r, 7}));
end

out = getenv('ACD_OUT');
if ~isempty(out)
  fid = fopen(fullfile(out, 'results.csv'), 'w');
  fprintf(fid, 'system,method,n_lift,fit_s,test,onestep_mse,rollout_mse\n');
  for r = 1:rows(res)
    fprintf(fid, '%s,%s,%d,%.3f,%s,"%s","%s"\n', res{r, 1:5}, fmt(res{r, 6}), fmt(res{r, 7}));
  end
  fclose(fid);
  fprintf('[demo] wrote %s\n', fullfile(out, 'results.csv'));
end

disp('[demo] paper, ACD-EDMD generalization MSE: diffDrive circle [0.035; 0; 0.006] (Table II, [mm; mm; rad]),');
disp('[demo]   robotArm tau=[-1 0] [0.0015; 0.0036] (Table III); Hermite [291.063; 110.825; 0] and [0.0016; 0.0594]');

% Paper claim checked: on the generalization tests (circle, tau=[-1 0]) the
% ACD-EDMD one-step prediction error is smaller than that of the Hermite
% baseline (diffDrive: position MSE; robotArm: th2 MSE, Table III).
acd_c = res{2, 6}; her_c = res{4, 6}; acd_q = res{6, 6}; her_q = res{8, 6};
ok = all(isfinite([acd_c acd_q])) && sum(acd_c(1:2)) < sum(her_c(1:2)) && acd_q(2) < her_q(2);
if ok
  disp('[demo] RESULT: PASS (ACD-EDMD one-step prediction beats EDMD with Hermite polynomials on both generalization tests)');
else
  disp('[demo] RESULT: FAIL');
  exit(1);
end
