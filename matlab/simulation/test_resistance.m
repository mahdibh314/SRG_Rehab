% test_resistance.m - Phase 6 (suite) : resistance utilisateur variable (test T3 du CdC)
clear; clc; close all;
p = finger_params();  a = actuator_params();  g = controller_params();  sc = scenario_params();
dt = 1e-3;  x0 = zeros(1,6);
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
tq   = (0:round(sc.T/dt))' * dt;
qref = reference_trajectory(tq, sc.ref);
rms_ref_deg = rad2deg(sqrt(mean(qref.^2, 1)));
run_free = @(tauh) simulate_system(sc.T, dt, x0, struct('tauh', tauh), p, a);
run_ctrl = @(tauh, ctrl) simulate_system(sc.T, dt, x0, struct('tauh', tauh, 'ctrl', ctrl), p, a);
new_pd = @() pd_controller(sc.ref, g, a);
new_ad = @() adaptive_controller(sc.ref, g, a);

%% T3.1 : balayage de la capacite utilisateur rho
rhos = [1 0.8 0.6 0.4 0.2 0];
R = zeros(numel(rhos), 6);          % [libre MCP PIP | PD MCP PIP | adaptatif MCP PIP]
for i = 1:numel(rhos)
    th = user_model(rhos(i), sc.ref, p);
    sf = run_free(th);
    sp = run_ctrl(th, new_pd());
    sa = run_ctrl(th, new_ad());
    R(i,:) = [compute_metrics(sf,qref).rmse_deg, compute_metrics(sp,qref).rmse_deg, compute_metrics(sa,qref).rmse_deg];
    assert(all(abs(R(i,1:2) - (1-rhos(i))*rms_ref_deg) < 0.05), 'T3.1 : RMSE libre incorrecte pour rho = %.1f', rhos(i));
    assert(all(sp.P(:) >= a.Pmin-1e-9) && all(sp.P(:) <= a.Pmax+1e-9), 'T3.1 : pression hors bornes (PD)');
    assert(all(sa.P(:) >= a.Pmin-1e-9) && all(sa.P(:) <= a.Pmax+1e-9), 'T3.1 : pression hors bornes (adaptatif)');
end
assert(all(diff(R(:,3:6)) > -1e-9, 'all'), 'T3.1 : l''erreur n''augmente pas quand rho diminue');
assert(all(R(1,3:6) < 0.5), 'T3.1 : rho = 1 : erreur = [%.3f %.3f %.3f %.3f] deg', R(1,3:6));
assert(all(R(2:end,3:4) < R(2:end,1:2), 'all'), 'T3.1 : le PD n''ameliore pas le cas libre');
assert(all(R(:,5:6) <= 1.05*R(:,3:4) + 1e-6, 'all'), 'T3.1 : adaptatif nettement pire que le PD');

%% T3.2 : fatigue (rho decroit lineairement de 0.8 a 0.2)
th_f = user_model(@(t) 0.8 - 0.075*t, sc.ref, p);
f_fre = run_free(th_f);  f_pd = run_ctrl(th_f, new_pd());  f_ad = run_ctrl(th_f, new_ad());
i1 = tq <= sc.ref.Tc;  i2 = tq > sc.ref.Tc;
cyc = @(s, idx) rad2deg(sqrt(mean((qref(idx,:) - s.q(idx,:)).^2, 1)));
c_fre = [cyc(f_fre,i1); cyc(f_fre,i2)];
c_pd  = [cyc(f_pd, i1); cyc(f_pd, i2)];
c_ad  = [cyc(f_ad, i1); cyc(f_ad, i2)];
assert(all(c_fre(2,:) > c_fre(1,:)), 'T3.2 : l''erreur libre devrait augmenter au cycle 2');
assert(all(c_ad(2,:) <= 1.05*c_pd(2,:)), 'T3.2 : adaptatif nettement pire que le PD au cycle 2');

%% T3.3 : perturbation (couple oppose a la flexion, impulsion cosinus de 1 s a t = 1 s)
tres  = @(t) -0.01 * (t >= 1 & t <= 2) * 0.5*(1 - cos(2*pi*(t-1)));
th0   = user_model(sc.rho_impaired, sc.ref, p);
th_p  = @(t) th0(t) + [tres(t) tres(t)];
win   = tq >= 1 & tq <= 3;
drop  = @(s0, s1) rad2deg(max(s0.q(win,:) - s1.q(win,:), [], 1));    % recul max du a la perturbation
d_fre = drop(run_free(th0), run_free(th_p));
d_pd  = drop(run_ctrl(th0, new_pd()), run_ctrl(th_p, new_pd()));
d_ad  = drop(run_ctrl(th0, new_ad()), run_ctrl(th_p, new_ad()));
assert(all(d_pd < d_fre), 'T3.3 : le PD ne reduit pas l''effet de la perturbation');

disp('Test T3 : tous les tests passent (T3.1-T3.3).');

%% Tableaux
fprintf('\nT3.1 : RMSE (deg) selon la capacite utilisateur rho\n');
fprintf('%5s | %-15s | %-15s | %-15s\n', 'rho', 'Libre (MCP,PIP)', 'PD (MCP,PIP)', 'Adapt. (MCP,PIP)');
for i = 1:numel(rhos)
    fprintf('%5.1f | %6.2f %7.2f | %6.2f %7.2f | %6.2f %7.2f\n', rhos(i), R(i,:));
end
fprintf('\nT3.2 : RMSE (deg) par cycle, fatigue (MCP, PIP)\n');
fprintf('%-10s | %-15s | %-15s\n', '', 'Cycle 1', 'Cycle 2');
fprintf('%-10s | %6.2f %7.2f | %6.2f %7.2f\n', 'Libre', c_fre(1,:), c_fre(2,:));
fprintf('%-10s | %6.2f %7.2f | %6.2f %7.2f\n', 'PD fixe', c_pd(1,:), c_pd(2,:));
fprintf('%-10s | %6.2f %7.2f | %6.2f %7.2f\n', 'Adaptatif', c_ad(1,:), c_ad(2,:));
fprintf('\nT3.3 : recul maximal du a la perturbation (deg) (MCP, PIP)\n');
fprintf('%-10s | %6.2f %7.2f\n', 'Libre', d_fre);
fprintf('%-10s | %6.2f %7.2f\n', 'PD fixe', d_pd);
fprintf('%-10s | %6.2f %7.2f\n', 'Adaptatif', d_ad);

%% Export CSV
datdir = fullfile(root,'results','data');
if ~exist(datdir,'dir'), mkdir(datdir); end
Ts = array2table([rhos' R], 'VariableNames', {'rho','free1','free2','pd1','pd2','ad1','ad2'});
writetable(Ts, fullfile(datdir,'phase6_T3_sweep.csv'));

%% Figure
c = lines(3);
figure('Color','w','Position',[40 40 1300 800]);
tiledlayout(2,2,'TileSpacing','compact');
names = {'MCP','PIP'};
for j = 1:2
    nexttile; hold on; grid on;
    plot(rhos, R(:,j),   '-o', 'Color', c(1,:), 'LineWidth', 1.5);
    plot(rhos, R(:,2+j), '-s', 'Color', c(2,:), 'LineWidth', 1.5);
    plot(rhos, R(:,4+j), '-^', 'Color', c(3,:), 'LineWidth', 1.5);
    set(gca, 'XDir', 'reverse');
    xlabel('\rho (capacite utilisateur)'); ylabel('RMSE (deg)');
    title(sprintf('T3.1 %s : RMSE vs capacite', names{j})); legend('libre','PD fixe','adaptatif','Location','northwest');
end
nexttile; hold on; grid on;
plot(tq, rad2deg(qref(:,1)), 'k--', 'LineWidth', 1.3);
plot(tq, rad2deg(f_pd.q(:,1)), 'Color', c(2,:), 'LineWidth', 1.4);
plot(tq, rad2deg(f_ad.q(:,1)), 'Color', c(3,:), 'LineWidth', 1.6);
xlabel('t (s)'); ylabel('angle (deg)'); title('T3.2 MCP : fatigue (\rho 0,8 \rightarrow 0,2)');
legend('consigne','PD fixe','adaptatif');

nexttile; hold on; grid on;
sp0 = run_ctrl(th0, new_pd());  sp1 = run_ctrl(th_p, new_pd());
sa0 = run_ctrl(th0, new_ad());  sa1 = run_ctrl(th_p, new_ad());
plot(tq, rad2deg(sp0.q(:,1) - sp1.q(:,1)), 'Color', c(2,:), 'LineWidth', 1.5);
plot(tq, rad2deg(sa0.q(:,1) - sa1.q(:,1)), 'Color', c(3,:), 'LineWidth', 1.6);
xlabel('t (s)'); ylabel('recul de q (deg)'); title('T3.3 MCP : effet de la perturbation'); legend('PD fixe','adaptatif');

figdir = fullfile(root,'results','figures');
if ~exist(figdir,'dir'), mkdir(figdir); end
exportgraphics(gcf, fullfile(figdir,'phase6_resistance.png'), 'Resolution', 200);