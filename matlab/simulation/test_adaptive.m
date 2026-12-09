% test_adaptive.m - Phase 6 : assistance adaptative vs PD fixe (test T4 du CdC)
clear; clc; close all;
p = finger_params();  a = actuator_params();  g = controller_params();  sc = scenario_params();
dt = 1e-3;  x0 = zeros(1,6);
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
tq   = (0:round(sc.T/dt))' * dt;
qref = reference_trajectory(tq, sc.ref);
tauh = user_model(sc.rho_impaired, sc.ref, p);
run_cos = @(ctrl) simulate_system(sc.T, dt, x0, struct('tauh', tauh, 'ctrl', ctrl), p, a);

%% T6.0 : stabilite a gain fige Kp = Kmax (boucle continue)
s = tf('s');
for j = 1:2
    G = 1/(p.J(j)*s^2 + p.B(j)*s + p.K(j));
    A = 1/(a.Tp*s + 1);
    L = (g.Kmax(j) + g.Kd(j)*s) * A * G;
    [~, Pm, ~, Wcp] = margin(L);
    assert(all(real(pole(feedback(L,1))) < 0), 'T6.0 : instable a Kmax (articulation %d)', j);
    assert(Pm > 35, 'T6.0 : marge de phase = %.1f deg a Kmax (articulation %d)', Pm, j);
    fprintf('Articulation %d, Kp = Kmax : marge de phase %.1f deg a %.1f rad/s\n', j, Pm, Wcp);
end

%% Simulations sur la trajectoire cosinus
s_free = simulate_system(sc.T, dt, x0, struct('tauh', tauh), p, a);
s_pd   = run_cos(pd_controller(sc.ref, g, a));
s_ad   = run_cos(adaptive_controller(sc.ref, g, a));
m_free = compute_metrics(s_free, qref);
m_pd   = compute_metrics(s_pd,   qref);
m_ad   = compute_metrics(s_ad,   qref);

%% T6.1 : alpha = 0 doit redonner exactement le PD fixe
g0 = g;  g0.alpha = [0 0];
s_a0 = run_cos(adaptive_controller(sc.ref, g0, a));
assert(max(abs(s_a0.q - s_pd.q), [], 'all') < 1e-12, 'T6.1 : alpha = 0 different du PD fixe');

%% T6.2 : Kp reste dans [Kmin, Kmax] et varie lentement
Kp = s_ad.Kp;
assert(all(Kp >= g.Kmin - 1e-12, 'all') && all(Kp <= g.Kmax + 1e-12, 'all'), 'T6.2 : Kp hors bornes');
assert(max(abs(diff(Kp)), [], 'all') <= g.dKp_max*g.Ts_ctrl + 1e-12, 'T6.2 : pente de Kp trop forte');
assert(max(Kp, [], 'all') > g.Kmin(1) + 0.01, 'T6.2 : Kp n''augmente jamais');

%% T6.3 : trajectoire cosinus : pas pire que le PD, pression et limites respectees
assert(all(m_ad.rmse_deg <= 1.05*m_pd.rmse_deg), 'T6.3 : RMSE adaptatif nettement pire que le PD');
assert(all(m_ad.jerk_rms < 3*m_pd.jerk_rms), 'T6.3 : mouvement beaucoup moins doux');
assert(all(s_ad.P(:) >= a.Pmin-1e-9) && all(s_ad.P(:) <= a.Pmax+1e-9), 'T6.3 : pression hors bornes');
assert(all(s_ad.q(:) >= -1e-12) && all(s_ad.q(:,1) <= p.qmax(1)+1e-12) && all(s_ad.q(:,2) <= p.qmax(2)+1e-12), 'T6.3 : limites');

%% T6.4 : echelon (30 deg MCP, 40 deg PIP), utilisateur affaibli
qstep  = deg2rad([30 40]);
rstep  = @(t) deal(qstep, [0 0]);
tauh_s = @(t) sc.rho_impaired .* p.K .* (qstep - p.q0);
run_step = @(ctrl) simulate_system(3, dt, x0, struct('tauh', tauh_s, 'ctrl', ctrl), p, a);
st_pd = run_step(pd_controller(rstep, g, a));
st_ad = run_step(adaptive_controller(rstep, g, a));
sm_pd = step_metrics(st_pd.t, st_pd.q);
sm_ad = step_metrics(st_ad.t, st_ad.q);
ess_pd = rad2deg(qstep) - sm_pd.qfinal_deg;
ess_ad = rad2deg(qstep) - sm_ad.qfinal_deg;
assert(all(abs(ess_pd - [5.14 4.80]) < 0.15), 'T6.4 : erreur statique PD = [%.2f %.2f] deg', ess_pd);
assert(all(abs(ess_ad - [3.56 3.29]) < 0.15), 'T6.4 : erreur statique adaptatif = [%.2f %.2f] deg', ess_ad);

disp('Phase 6 : tous les tests passent (T6.0-T6.4).');

%% Tableau 1 : trajectoire cosinus
names = {'RMSE (deg)','Depassement (deg)','Jerk RMS (rad/s^3)','Pression max (kPa)', ...
         'Part saturee (-)','Couple assist. max (N.m)','Saut max de couple (N.m)'};
fld = {'rmse_deg','overshoot_deg','jerk_rms','Pmax_kPa','sat_frac','taua_max','dtau_max'};
fprintf('\nTrajectoire cosinus (MCP, PIP)\n%-26s | %-15s | %-15s | %-15s\n', 'Indicateur','Libre','PD fixe','Adaptatif');
for k = 1:numel(fld)
    fprintf('%-26s | %6.3g %7.3g | %6.3g %7.3g | %6.3g %7.3g\n', names{k}, m_free.(fld{k}), m_pd.(fld{k}), m_ad.(fld{k}));
end
fprintf('Amelioration RMSE adaptatif vs PD : MCP %.0f %%, PIP %.0f %%\n', ...
    100*(1 - m_ad.rmse_deg./m_pd.rmse_deg));

%% Tableau 2 : echelon
fprintf('\nEchelon (MCP, PIP)\n%-26s | %-15s | %-15s\n', 'Indicateur','PD fixe','Adaptatif');
fprintf('%-26s | %6.2f %7.2f | %6.2f %7.2f\n', 'Valeur finale (deg)', sm_pd.qfinal_deg, sm_ad.qfinal_deg);
fprintf('%-26s | %6.2f %7.2f | %6.2f %7.2f\n', 'Erreur statique (deg)', ess_pd, ess_ad);
fprintf('%-26s | %6.3f %7.3f | %6.3f %7.3f\n', 'Temps de montee (s)', sm_pd.rise_time, sm_ad.rise_time);
fprintf('%-26s | %6.3f %7.3f | %6.3f %7.3f\n', 'Temps d''etablissement (s)', sm_pd.settle_time, sm_ad.settle_time);
fprintf('%-26s | %6.2f %7.2f | %6.2f %7.2f\n', 'Depassement (%)', sm_pd.overshoot_pct, sm_ad.overshoot_pct);

%% Tableau 3 : comparaison de plusieurs reglages de alpha (Kmax = 0.20)
alphas = [0 0.5 1 2];
sw = zeros(numel(alphas), 4);
for i = 1:numel(alphas)
    gi = g;  gi.alpha = [1 1]*alphas(i);
    mi = compute_metrics(run_cos(adaptive_controller(sc.ref, gi, a)), qref);
    sw(i,:) = [mi.rmse_deg, mi.jerk_rms];
end
fprintf('\nBalayage de alpha\n%8s | %9s %9s | %11s %11s\n', 'alpha','RMSE MCP','RMSE PIP','jerk MCP','jerk PIP');
fprintf('%8.2f | %9.3f %9.3f | %11.3g %11.3g\n', [alphas' sw]');

%% Export CSV (pour le futur dashboard Python)
datdir = fullfile(root,'results','data');
if ~exist(datdir,'dir'), mkdir(datdir); end
Tt = table(tq, qref(:,1), qref(:,2), s_pd.q(:,1), s_pd.q(:,2), s_ad.q(:,1), s_ad.q(:,2), ...
    s_ad.Kp(:,1), s_ad.Kp(:,2), s_pd.P(:,1)/1e3, s_ad.P(:,1)/1e3, ...
    'VariableNames', {'t','qref1','qref2','q_pd1','q_pd2','q_ad1','q_ad2','Kp1','Kp2','P1_pd_kPa','P1_ad_kPa'});
writetable(Tt, fullfile(datdir,'phase6_T4_adaptive.csv'));

%% Figure
c = lines(3);
figure('Color','w','Position',[40 40 1400 750]);
tiledlayout(2,3,'TileSpacing','compact');

nexttile; hold on; grid on;
plot(tq, rad2deg(qref(:,1)), 'k--', 'LineWidth', 1.3);
plot(tq, rad2deg(s_pd.q(:,1)), 'Color', c(1,:), 'LineWidth', 1.4);
plot(tq, rad2deg(s_ad.q(:,1)), 'Color', c(2,:), 'LineWidth', 1.6);
xlabel('t (s)'); ylabel('angle (deg)'); title('MCP : cosinus'); legend('consigne','PD fixe','adaptatif');

nexttile; hold on; grid on;
plot(tq, rad2deg(qref(:,1)-s_pd.q(:,1)), 'Color', c(1,:), 'LineWidth', 1.4);
plot(tq, rad2deg(qref(:,1)-s_ad.q(:,1)), 'Color', c(2,:), 'LineWidth', 1.6);
xlabel('t (s)'); ylabel('erreur (deg)'); title('MCP : erreur de suivi'); legend('PD fixe','adaptatif');

nexttile; hold on; grid on;
plot(tq, s_ad.Kp(:,1), 'LineWidth', 1.6); plot(tq, s_ad.Kp(:,2), 'LineWidth', 1.6);
yline(g.Kmax(1), 'k--'); yline(g.Kmin(1), 'k:');
xlabel('t (s)'); ylabel('K_p (N.m/rad)'); title('Gain adaptatif K_p(t)'); legend('MCP','PIP','K_{max}','K_{min}');

nexttile; hold on; grid on;
plot(tq, s_pd.P(:,1)/1e3, 'Color', c(1,:), 'LineWidth', 1.4);
plot(tq, s_ad.P(:,1)/1e3, 'Color', c(2,:), 'LineWidth', 1.6);
xlabel('t (s)'); ylabel('P (kPa)'); title('MCP : pression'); legend('PD fixe','adaptatif');

nexttile; hold on; grid on;
plot(st_pd.t, rad2deg(st_pd.q(:,1)), 'Color', c(1,:), 'LineWidth', 1.4);
plot(st_ad.t, rad2deg(st_ad.q(:,1)), 'Color', c(2,:), 'LineWidth', 1.6);
yline(rad2deg(qstep(1)), 'k--');
xlabel('t (s)'); ylabel('angle (deg)'); title('MCP : echelon 30 deg'); legend('PD fixe','adaptatif','consigne','Location','southeast');

nexttile;
bar(categorical(string(alphas)), sw(:,1:2)); grid on;
xlabel('\alpha (N.m/rad^2)'); ylabel('RMSE (deg)'); title('Reglage de \alpha'); legend('MCP','PIP');

figdir = fullfile(root,'results','figures');
if ~exist(figdir,'dir'), mkdir(figdir); end
exportgraphics(gcf, fullfile(figdir,'phase6_adaptive.png'), 'Resolution', 200);