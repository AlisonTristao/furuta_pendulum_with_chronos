function mv_dados(file, id_runs, saida)
%MAKE_VALIDATION_FIGURE Identification and validation of the pendulum model.
%
%   MAKE_VALIDATION_FIGURE(file, id_runs)
%     file    - .mat of experiments/run_validation.py (default: the latest in experiments/data/validation)
%     id_runs - runs used to fit J2 and mu2 (default [1 2]); the others validate the model
%
%   In the test, the arm follows a multisine of velocity (firmware operation furuta -excita) with the pendulum
%   hanging free. The stepper motor imposes the arm motion, so the part of the model under test is the second row
%   of the model: delta*th2'' = -mu2*dth2 + beta/2*dth1^2*sin(2 th2) + eta*sin(th2) - gamma*cos(th2)*th1''.
%   It is simulated from the measured state at the start of each run, driven by the measured arm velocity
%   (th1'' piecewise constant between the 8 ms samples), and compared with the measured th2 (free run, no
%   correction along the run). L1, l2 and m2 are the measured values of furuta_config; J2 and mu2 are fitted by
%   output error on the id_runs, and the figure shows this identified model on a validation run. The summary also
%   gives the fit of the model of the controllers (furuta_config, more damped: mu2 3e-4). Fit = 100*(1 - ||y -
%   yhat|| / ||y - mean(y)||).
%
%   Writes img/model_validation.eps (and results/model_validation.png) and results/validation_summary.md.

root = setup_furuta();
if nargin < 1 || isempty(file)
    d = dir(fullfile(root, 'experiments', 'data', 'validation', 'excita_*.mat'));
    [~, i] = max([d.datenum]); file = fullfile(d(i).folder, d(i).name);
end
if nargin < 2, id_runs = [1 2]; end
D = load(file);
% firmware de 14/12: sensores.theta2 = θ2 com o pêndulo pendurado em -π (o de 08/12 publicava φ = θ2 - π, 0 = pendurado)
D.theta2 = D.theta2 - pi*round(median(D.theta2)/pi);
cfg = furuta_config();
ph = cfg.phys;

% runs: intervals of arm motion longer than 9 s (gaps shorter than 0.12 s are bridged)
mov = double(abs(D.dtheta1(:)) > 1e-3);
mov = 1 - movmax(1 - movmax(mov, 15), 15);   % closing (dilation, then erosion)
e = find(diff([0; mov; 0]));
seg = reshape(e, 2, [])';  seg(:, 2) = seg(:, 2) - 1;
seg = seg(D.t(seg(:, 2)) - D.t(seg(:, 1)) > 9, :);
nr = size(seg, 1);
val_runs = setdiff(1:nr, id_runs);

% output-error fit of J2 and mu2 (scaled), from the values of furuta_config
cost = @(p) sum(cell2mat(arrayfun(@(r) err(D, seg(r, :), ph, p(1)*1e-5, p(2)*1e-4), id_runs(:), ...
                                  'UniformOutput', false)).^2);
p = fminsearch(cost, [ph.I2*1e5, ph.mu2*1e4], optimset('TolX', 1e-4, 'TolFun', 1e-8, 'Display', 'off'));
J2 = p(1)*1e-5; mu2 = p(2)*1e-4;
fprintf('identified on runs %s: J2 = %.3e kg m^2, mu2 = %.3e N m s/rad (furuta_config: %.3e, %.3e)\n', ...
        mat2str(id_runs), J2, mu2, ph.I2, ph.mu2);

% fit of the identified model on every run, and of the model used by the controllers (furuta_config)
fit = zeros(nr, 1); rmse = fit; peak = fit; fit_c = fit;
for r = 1:nr
    [e_r, y] = err(D, seg(r, :), ph, J2, mu2);
    fit(r) = 100*(1 - norm(e_r)/norm(y - mean(y)));
    rmse(r) = sqrt(mean(e_r.^2)); peak(r) = max(abs(y));
    e_c = err(D, seg(r, :), ph, ph.I2, ph.mu2);
    fit_c(r) = 100*(1 - norm(e_c)/norm(y - mean(y)));
    fprintf('run %d (%s): fit %.1f%%, RMS error %.3f rad (peak |th2| %.2f rad); controller model: fit %.1f%%\n', ...
            r, ternary(ismember(r, id_runs), 'identification', 'validation'), fit(r), rmse(r), peak(r), fit_c(r));
end

% summary
rel = strrep(erase(file, [root filesep]), '\', '/');
lines = {sprintf('# Model validation (%s)', rel), '', ...
    sprintf('J2, mu2 identified on runs %s: %.3e kg m^2, %.3e N m s/rad', mat2str(id_runs), J2, mu2), ...
    sprintf('Model of furuta_config: J2 %.3e, mu2 %.3e', ph.I2, ph.mu2), '', ...
    '| run | used for | fit [%] | RMS error [rad] | peak abs(theta2) [rad] | fit of the controller model [%] |', ...
    '|---|---|---|---|---|---|'};
for r = 1:nr
    lines{end+1} = sprintf('| %d | %s | %.1f | %.3f | %.2f | %.1f |', r, ...
        ternary(ismember(r, id_runs), 'identification', 'validation'), fit(r), rmse(r), peak(r), fit_c(r)); %#ok<AGROW>
end
writelines(string(lines), strrep(saida, '.mat', '.md'));

% figure: one validation run, arm angle (input) and pendulum angle (measured x model)
r = val_runs(1);
k = seg(r, 1):seg(r, 2);
t = D.t(k) - D.t(k(1));
[~, y, yh] = err(D, seg(r, :), ph, J2, mu2);
[~, ~, yhc] = err(D, seg(r, :), ph, ph.I2, ph.mu2);
th1 = D.theta1(k); I2c = ph.I2; mu2c = ph.mu2;
save(saida, 't', 'y', 'yh', 'yhc', 'th1', 'J2', 'mu2', 'I2c', 'mu2c', 'fit', 'fit_c', 'rmse', 'r', 'id_runs', 'file');
end

function [e, y, yh] = err(D, s, ph, J2, mu2)
% free-run simulation of the pendulum row driven by the measured arm; phi = theta2 - pi (0 = hanging)
k = s(1):s(2);
y = D.theta2(k); y = y(:);
v = D.dtheta1(k); v = v(:);
h = 0.008; a = [diff(v)/h; 0];
beta = J2 + ph.m2*ph.l2^2; gam = ph.m2*ph.L1*ph.l2; dl = J2 + ph.m2*ph.l2^2; eta = ph.m2*ph.g*ph.l2;
f = @(z, d1, ai) [z(2); (-mu2*z(2) + 0.5*beta*d1^2*sin(2*z(1)) - eta*sin(z(1)) + gam*cos(z(1))*ai)/dl];
% phi = theta2 - pi: sin(theta2) = -sin(phi), cos(theta2) = -cos(phi), sin(2 theta2) = sin(2 phi)
z = [y(1); D.dtheta2(k(1))];
yh = zeros(numel(k), 1); yh(1) = z(1);
nsub = 8; dt = h/nsub;
for i = 1:numel(k) - 1
    for j = 0:nsub - 1
        d1 = v(i) + a(i)*j*dt;
        k1 = f(z, d1, a(i));
        k2 = f(z + dt/2*k1, d1 + a(i)*dt/2, a(i));
        k3 = f(z + dt/2*k2, d1 + a(i)*dt/2, a(i));
        k4 = f(z + dt*k3, d1 + a(i)*dt, a(i));
        z = z + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    end
    yh(i + 1) = z(1);
end
e = y - yh;
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
