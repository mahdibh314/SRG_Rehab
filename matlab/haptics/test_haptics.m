% test_haptics.m - Phase 7a : retour haptique virtuel (test T5 du CdC)
clear; clc; close all;
p = finger_params();  a = actuator_params();  g = controller_params();
sc = scenario_params();  hp = haptic_params();
dt = 1e-3;  x0 = zeros(1,6);
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
tq   = (0:round(sc.T/dt))' * dt;
qref = reference_trajectory(tq, sc.ref);
N    = numel(tq);

%% T5.1 : formule sur un cas synthetique (valeurs calculees a la main)
syn.t  = (0:2)' * dt;
syn.q  = [0.5 0.5; 0.5 0.5; 0 0];
syn.qd = [0 0; 1 1; 0 0];
syn.P  = zeros(3,2);
qs     = [0.6 0.6; 0.5 0.5; 2 2];
hs     = haptic_model(syn, qs, hp, a);
assert(all(abs(hs.tau_raw(1,:) - hp.Kh*0.1) < 1e-12), 'T5.1 : terme de raideur');
assert(all(abs(hs.tau_raw(2,:) + hp.Bh) < 1e-12), 'T5.1 : terme d''amortissement');
assert(all(abs(hs.tau_hap(3,:) - hp.tau_hmax) < 1e-12) && all(abs(hs.intensity(3,:) - 1) < 1e-12), 'T5.1 : saturation');

%% Simulations (utilisateur affaibli sauf mention contraire)
tauh = user_model(sc.rho_impaired, sc.ref, p);
s_free = simulate_system(sc.T, dt, x0, struct('tauh', tauh), p, a);
s_pd   = simulate_system(sc.T, dt, x0, struct('tauh', tauh, 'ctrl', pd_controller(sc.ref, g, a)), p, a);
s_ad   = simulate_system(sc.T, dt, x0, struct('tauh', tauh, 'ctrl', adaptive_controller(sc.ref, g, a)), p, a);
h_free = haptic_model(s_free, qref, hp, a);
h_pd   = haptic_model(s_pd,   qref, hp, a);
h_ad   = haptic_model(s_ad,   qref, hp, a);

%% T5.2 : utilisateur sain sans assistance -> il ne reste que -Bh*qd (pic = Bh*max|qdref|)
s_h = simulate_system(sc.T, dt, x0, struct('tauh', user_model(1, sc.ref, p)), p, a);
h_h = haptic_model(s_h, qref, hp, a);
assert(all(abs(h_h.peak_hap - hp.Bh.*[0.61685 0.82247]) < 1e-5), 'T5.2 : pic = [%.5f %.5f]', h_h.peak_hap);

%% T5.3 : utilisateur affaibli sans assistance, a t = 2 s (qd = 0) : Kh*(1-rho)*qpk
k2 = round(2/dt) + 1;
assert(all(abs(h_free.tau_raw(k2,:) - hp.Kh.*(1-sc.rho_impaired).*sc.ref.qpk) < 1e-5), ...
    'T5.3 : valeur a t = 2 s = [%.5f %.5f]', h_free.tau_raw(k2,:));

%% T5.4 : coherence : meilleure assistance -> signal haptique plus faible
assert(all(h_pd.rms_hap < h_free.rms_hap), 'T5.4 : signal PD pas plus faible que libre');
assert(all(h_ad.rms_hap < h_free.rms_hap), 'T5.4 : signal adaptatif pas plus faible que libre');
assert(all(abs(h_free.tau_hap(:)) <= hp.tau_hmax + 1e-12), 'T5.4 : saturation non respectee');

%% T5.5 : saturation dans un cas reel (rho = 0 : aucune force utilisateur)
s_0 = simulate_system(sc.T, dt, x0, struct('tauh', user_model(0, sc.ref, p)), p, a);
h_0 = haptic_model(s_0, qref, hp, a);
assert(h_0.sat_frac(2) > 0, 'T5.5 : pas de saturation pour rho = 0 (PIP)');
assert(all(abs(h_0.intensity(:)) <= 1 + 1e-12), 'T5.5 : intensite hors [-1, 1]');

%% T5.6 : capteur d'effort virtuel : exact aux instants d'echantillonnage
step = round(hp.Ts_p/dt);
ia = 1:step:N;
assert(max(abs(h_pd.tau_int(ia,:) - s_pd.taua(ia,:)), [], 'all') < 1e-12, 'T5.6 : capteur d''effort inexact aux echantillons');
err_sens = max(abs(h_pd.tau_int - s_pd.taua), [], 1);

disp('Phase 7a : tous les tests passent (T5.1-T5.6).');

%% Tableau
fprintf('\nSignal haptique, utilisateur affaibli (MCP, PIP)\n');
fprintf('%-26s | %-15s | %-15s | %-15s\n', 'Indicateur', 'Libre', 'PD fixe', 'Adaptatif');
fprintf('%-26s | %6.4f %7.4f | %6.4f %7.4f | %6.4f %7.4f\n', 'RMS tau_hap (N.m)', h_free.rms_hap, h_pd.rms_hap, h_ad.rms_hap);
fprintf('%-26s | %6.4f %7.4f | %6.4f %7.4f | %6.4f %7.4f\n', 'Pic |tau_hap| (N.m)', h_free.peak_hap, h_pd.peak_hap, h_ad.peak_hap);
fprintf('%-26s | %6.3f %7.3f | %6.3f %7.3f | %6.3f %7.3f\n', 'Part saturee (-)', h_free.sat_frac, h_pd.sat_frac, h_ad.sat_frac);
fprintf('\nCapteur d''effort virtuel (PD) : erreur max entre echantillons = [%.4f %.4f] N.m\n', err_sens);
fprintf('Pic tau_a (PD) = [%.4f %.4f] N.m\n', max(s_pd.taua, [], 1));
fprintf('Utilisateur sain : pic |tau_hap| = [%.5f %.5f] N.m (= Bh x vitesse max)\n', h_h.peak_hap);

%% Export CSV (pour le dashboard Python) : scenario utilisateur affaibli, trois modes
datdir = fullfile(root,'results','data');
if ~exist(datdir,'dir'), mkdir(datdir); end
modes = {'free','pd','ad'};  S = {s_free, s_pd, s_ad};  H = {h_free, h_pd, h_ad};
T = table(tq, rad2deg(qref(:,1)), rad2deg(qref(:,2)), 'VariableNames', {'t','qref1_deg','qref2_deg'});
for m = 1:3
    for j = 1:2
        T.(sprintf('q_%s_%d_deg', modes{m}, j))   = rad2deg(S{m}.q(:,j));
        T.(sprintf('e_%s_%d_deg', modes{m}, j))   = rad2deg(H{m}.e(:,j));
        T.(sprintf('P_%s_%d_kPa', modes{m}, j))   = S{m}.P(:,j)/1e3;
        T.(sprintf('taua_%s_%d', modes{m}, j))    = S{m}.taua(:,j);
        T.(sprintf('tauh_%s_%d', modes{m}, j))    = S{m}.tauh(:,j);
        T.(sprintf('hap_%s_%d', modes{m}, j))     = H{m}.tau_hap(:,j);
        T.(sprintf('tauint_%s_%d', modes{m}, j))  = H{m}.tau_int(:,j);
    end
end
T.Kp_ad_1 = s_ad.Kp(:,1);  T.Kp_ad_2 = s_ad.Kp(:,2);
writetable(T, fullfile(datdir,'dashboard_data.csv'));

%% Figure
c = lines(3);
figure('Color','w','Position',[40 40 1400 750]);
tiledlayout(2,3,'TileSpacing','compact');

nexttile; hold on; grid on;
plot(tq, rad2deg(h_free.e(:,1)), 'Color', c(1,:), 'LineWidth', 1.4);
plot(tq, h_free.tau_hap(:,1)*1e3, 'Color', c(2,:), 'LineWidth', 1.6);
xlabel('t (s)'); title('MCP, libre : erreur (deg) et \tau_{hap} (mN.m)'); legend('erreur','\tau_{hap}');

nexttile; hold on; grid on;
plot(tq, h_free.tau_hap(:,1)*1e3, 'Color', c(1,:), 'LineWidth', 1.4);
plot(tq, h_pd.tau_hap(:,1)*1e3,   'Color', c(2,:), 'LineWidth', 1.4);
plot(tq, h_ad.tau_hap(:,1)*1e3,   'Color', c(3,:), 'LineWidth', 1.6);
yline(hp.tau_hmax*1e3, 'k:'); yline(-hp.tau_hmax*1e3, 'k:');
xlabel('t (s)'); ylabel('\tau_{hap} (mN.m)'); title('MCP : signal haptique'); legend('libre','PD fixe','adaptatif');

nexttile; hold on; grid on;
plot(tq, h_0.intensity(:,2), 'Color', c(1,:), 'LineWidth', 1.6);
yline(1, 'k:'); yline(-1, 'k:');
xlabel('t (s)'); ylabel('intensite'); title('PIP, \rho = 0 : saturation du signal');

nexttile; hold on; grid on;
plot(tq, s_pd.taua(:,1)*1e3, 'Color', c(2,:), 'LineWidth', 1.4);
plot(tq, h_pd.tau_int(:,1)*1e3, '--', 'Color', c(3,:), 'LineWidth', 1.4);
xlabel('t (s)'); ylabel('mN.m'); title('MCP : effort reel vs estime (50 Hz)'); legend('\tau_a reel','\tau_{int} estime');

nexttile;
bar([h_free.rms_hap; h_pd.rms_hap; h_ad.rms_hap]'*1e3); grid on;
set(gca,'XTickLabel',{'MCP','PIP'}); ylabel('RMS \tau_{hap} (mN.m)'); title('Signal haptique moyen'); legend('libre','PD','adaptatif');

nexttile; hold on; grid on;
plot(rad2deg(s_h.qd(:,1)), h_h.tau_hap(:,1)*1e3, 'LineWidth', 1.6);
xlabel('vitesse (deg/s)'); ylabel('\tau_{hap} (mN.m)'); title('Utilisateur sain : composante -B_h q-dot');

figdir = fullfile(root,'results','figures');
if ~exist(figdir,'dir'), mkdir(figdir); end
exportgraphics(gcf, fullfile(figdir,'phase7_haptics.png'), 'Resolution', 200);