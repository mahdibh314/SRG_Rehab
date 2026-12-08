% test_assistance.m - Phase 5 : commande PD (test T2 du CdC)
clear; clc; close all;
p = finger_params();  a = actuator_params();  g = controller_params();  sc = scenario_params();
dt = 1e-3;
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
x0   = zeros(1,6);
tq   = (0:round(sc.T/dt))' * dt;
qref = reference_trajectory(tq, sc.ref);

%% T5.0 : stabilite de la boucle continue (Control System Toolbox)
s = tf('s');
for j = 1:2
    G = 1/(p.J(j)*s^2 + p.B(j)*s + p.K(j));
    A = 1/(a.Tp*s + 1);
    L = (g.Kp(j) + g.Kd(j)*s) * A * G;
    [Gm, Pm, ~, Wcp] = margin(L);
    assert(all(real(pole(feedback(L,1))) < 0), 'T5.0 : boucle instable (articulation %d)', j);
    assert(Pm > 40, 'T5.0 : marge de phase = %.1f deg < 40 (articulation %d)', Pm, j);
    fprintf('Articulation %d : marge de phase %.1f deg a %.1f rad/s, marge de gain %.1f dB\n', ...
        j, Pm, Wcp, 20*log10(Gm));
end

%% T5.1 : utilisateur sain sans assistance -> suivi parfait
s1 = simulate_system(sc.T, dt, x0, struct('tauh', user_model(1, sc.ref, p)), p, a);
m1 = compute_metrics(s1, qref);
assert(all(m1.rmse_deg < 1e-3), 'T5.1 : RMSE = [%g %g] deg', m1.rmse_deg);

%% T5.2 : utilisateur affaibli sans assistance -> RMSE = (1-rho)*0.612*qpk (calcul exact a la main)
tauh = user_model(sc.rho_impaired, sc.ref, p);
s2 = simulate_system(sc.T, dt, x0, struct('tauh', tauh), p, a);
m2 = compute_metrics(s2, qref);
assert(all(abs(m2.rmse_deg - [16.53 22.05]) < 0.05), 'T5.2 : RMSE = [%.2f %.2f] deg', m2.rmse_deg);

%% T5.3 : meme utilisateur + assistance PD (T2)
ctrl = pd_controller(sc.ref, g, a);
s3 = simulate_system(sc.T, dt, x0, struct('tauh', tauh, 'ctrl', ctrl), p, a);
m3 = compute_metrics(s3, qref);
assert(all(m3.rmse_deg < 0.5*m2.rmse_deg), 'T5.3 : amelioration insuffisante (RMSE PD = [%.2f %.2f] deg)', m3.rmse_deg);

%% T5.4 : saturations et limites respectees
assert(all(s3.P(:) >= a.Pmin-1e-9) && all(s3.P(:) <= a.Pmax+1e-9), 'T5.4 : pression hors bornes');
assert(all(s3.q(:) >= -1e-12) && all(s3.q(:,1) <= p.qmax(1)+1e-12) && all(s3.q(:,2) <= p.qmax(2)+1e-12), 'T5.4 : limites articulaires');

%% T5.5 : la commande n'est mise a jour qu'a 50 Hz
nchg = sum(any(diff(s3.pref_raw) ~= 0, 2));
assert(nchg <= round(sc.T/g.Ts_ctrl) + 1, 'T5.5 : %d changements de commande', nchg);

disp('Phase 5 : tous les tests passent (T5.0-T5.5).');

%% Tableau d'indicateurs
names = {'RMSE (deg)','Depassement (deg)','Jerk RMS (rad/s^3)','Pression max (kPa)', ...
         'Part saturee (-)','Couple assist. max (N.m)','Saut max de couple (N.m)'};
fld   = {'rmse_deg','overshoot_deg','jerk_rms','Pmax_kPa','sat_frac','taua_max','dtau_max'};
fprintf('\n%-26s | %-17s | %-17s\n', 'Indicateur', 'Libre (MCP, PIP)', 'PD (MCP, PIP)');
for k = 1:numel(fld)
    fprintf('%-26s | %7.3g %9.3g | %7.3g %9.3g\n', names{k}, m2.(fld{k}), m3.(fld{k}));
end
fprintf('Gain en RMSE : MCP x%.1f, PIP x%.1f\n', m2.rmse_deg(1)/m3.rmse_deg(1), m2.rmse_deg(2)/m3.rmse_deg(2));

%% Export CSV (pour le futur dashboard Python)
datdir = fullfile(root,'results','data');
if ~exist(datdir,'dir'), mkdir(datdir); end
Tt = table(tq, qref(:,1), qref(:,2), s2.q(:,1), s2.q(:,2), s3.q(:,1), s3.q(:,2), ...
    s3.P(:,1)/1e3, s3.P(:,2)/1e3, s3.taua(:,1), s3.taua(:,2), s3.tauh(:,1), s3.tauh(:,2), ...
    'VariableNames', {'t','qref1','qref2','q_free1','q_free2','q_pd1','q_pd2', ...
                      'P1_kPa','P2_kPa','taua1','taua2','tauh1','tauh2'});
writetable(Tt, fullfile(datdir,'phase5_T2_pd.csv'));

%% Figure
c = lines(3);
figure('Color','w','Position',[40 40 1400 750]);
tiledlayout(2,3,'TileSpacing','compact');
for j = 1:2
    nexttile; hold on; grid on;
    plot(tq, rad2deg(qref(:,j)), 'k--', 'LineWidth', 1.4);
    plot(tq, rad2deg(s2.q(:,j)), 'Color', c(1,:), 'LineWidth', 1.4);
    plot(tq, rad2deg(s3.q(:,j)), 'Color', c(2,:), 'LineWidth', 1.6);
    xlabel('t (s)'); ylabel('angle (deg)');
    title(sprintf('%s : consigne, libre, PD', ternary(j==1,'MCP','PIP')));
    legend('consigne','libre (\rho = 0,4)','PD','Location','northeast');
end
nexttile; hold on; grid on;
plot(tq, rad2deg(qref(:,1)-s2.q(:,1)), 'Color', c(1,:), 'LineWidth', 1.4);
plot(tq, rad2deg(qref(:,1)-s3.q(:,1)), 'Color', c(2,:), 'LineWidth', 1.6);
xlabel('t (s)'); ylabel('erreur (deg)'); title('MCP : erreur de suivi'); legend('libre','PD');

nexttile; hold on; grid on;
plot(tq, s3.pref_raw(:,1)/1e3, ':', 'Color', c(3,:), 'LineWidth', 1.2);
plot(tq, s3.P(:,1)/1e3, 'Color', c(2,:), 'LineWidth', 1.6);
yline(a.Pmax/1e3, 'k--');
xlabel('t (s)'); ylabel('P (kPa)'); title('MCP : pression'); legend('commande brute','P reelle','P_{max}');

nexttile; hold on; grid on;
plot(tq, s3.tauh(:,1), 'Color', c(1,:), 'LineWidth', 1.4);
plot(tq, s3.taua(:,1), 'Color', c(2,:), 'LineWidth', 1.6);
xlabel('t (s)'); ylabel('couple (N.m)'); title('MCP : couples'); legend('\tau_h utilisateur','\tau_a assistance');

nexttile;
bar([m2.rmse_deg; m3.rmse_deg]'); grid on;
set(gca,'XTickLabel',{'MCP','PIP'}); ylabel('RMSE (deg)'); title('RMSE'); legend('libre','PD');

figdir = fullfile(root,'results','figures');
if ~exist(figdir,'dir'), mkdir(figdir); end
exportgraphics(gcf, fullfile(figdir,'phase5_pd.png'), 'Resolution', 200);

function out = ternary(cond, a, b)
    if cond, out = a; else, out = b; end
end