% test_actuator.m - Phase 4 : actionneur pneumatique (FP5)
clear; clc; close all;
p = finger_params();  a = actuator_params();
dt = 1e-3;  kPa = 1e3;
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));

%% T4.1 : reponse en pression a un echelon (1er ordre)
Pc = 30*kPa;
s1 = simulate_system(1, dt, zeros(1,6), struct('pref', @(t,q,qd) [Pc Pc]), p, a);
Pana = Pc*(1 - exp(-s1.t/a.Tp));
err1 = max(abs(s1.P(:,1) - Pana));
assert(err1 < 1e-3, 'T4.1 : ecart analytique = %g Pa', err1);
i63 = round(a.Tp/dt) + 1;
assert(abs(s1.P(i63,1) - 0.632121*Pc) < 1, 'T4.1 : 63%% a t = Tp');

%% T4.2 : saturations de pression
s2 = simulate_system(2, dt, zeros(1,6), struct('pref', @(t,q,qd) [100 -10]*kPa), p, a);
assert(max(s2.P(:,1)) <= a.Pmax + 1e-9, 'T4.2 : P > Pmax');
assert(abs(s2.P(end,1) - a.Pmax) < 1, 'T4.2 : P ne converge pas vers Pmax');
assert(all(s2.P(:,2) >= a.Pmin - 1e-9) && max(abs(s2.P(:,2))) < 1e-9, 'T4.2 : P < Pmin');
assert(all(s2.pref_sat(:,1) == a.Pmax) && all(s2.pref_sat(:,2) == a.Pmin), 'T4.2 : commande non saturee');

%% T4.3 : conversion pression -> couple (valeurs calculees a la main)
assert(abs(pneumatic_actuator(60*kPa,0,0,a) - 0.09)  < 1e-12, 'T4.3 : couple max');
assert(abs(pneumatic_actuator(30*kPa,0,0,a) - 0.045) < 1e-12, 'T4.3 : couple a 30 kPa');
at = a;  at.Ka = 2;  at.Ba = 0.5;                       % valeurs de TEST uniquement
assert(abs(pneumatic_actuator(0,0.5,1,at) - (-3.375e-4)) < 1e-12, 'T4.3 : termes Ka, Ba');

%% T4.4 : boucle ouverte, equilibre sous pression constante
P0   = 20*kPa;
s4   = simulate_system(4, dt, zeros(1,6), struct('pref', @(t,q,qd) [P0 P0]), p, a);
qinf = p.q0 + a.reff*a.Aeff*P0 ./ p.K;                  % [0.75 1.20] rad
assert(all(abs(s4.q(end,:) - qinf) < 1e-3), 'T4.4 : equilibre statique');

%% T4.5 : pression maximale -> butees atteintes, jamais depassees
s5 = simulate_system(4, dt, zeros(1,6), struct('pref', @(t,q,qd) [1 1]*a.Pmax), p, a);
assert(all(abs(s5.q(end,:) - p.qmax) < 1e-9), 'T4.5 : butee non atteinte');
assert(all(s5.q(:,1) <= p.qmax(1)+1e-12) && all(s5.q(:,2) <= p.qmax(2)+1e-12), 'T4.5 : depassement');

%% T4.6 : coherence avec la Phase 3 (couple constant equivalent)
tau_c = a.reff*a.Aeff*P0*[1 1];
s6 = simulate_system(2, dt, [0 0 0 0 P0 P0], struct('pref', @(t,q,qd) [P0 P0]), p, a);
f6 = simulate_finger(2, dt, [0 0 0 0], struct('taua', @(t,q,qd) tau_c), p);
assert(max(abs(s6.q - f6.q), [], 'all') < 1e-9, 'T4.6 : incoherence avec simulate_finger');

disp('Phase 4 : tous les tests passent (T4.1-T4.6).');
fprintf('Couple max : %.4f N.m\n', pneumatic_actuator(a.Pmax,0,0,a));
Preq = p.K .* p.qmax / (a.reff*a.Aeff) / kPa;
fprintf('Pression pour flexion maximale (tau_h = 0) : MCP %.1f kPa, PIP %.1f kPa\n', Preq(1), Preq(2));
fprintf('Position d''equilibre a 20 kPa : MCP %.1f deg, PIP %.1f deg\n', rad2deg(s4.q(end,1)), rad2deg(s4.q(end,2)));

%% Figure
c = lines(2);
figure('Color','w','Position',[50 50 1200 800]);
tiledlayout(2,2,'TileSpacing','compact');

nexttile; hold on; grid on;
plot(s1.t, s1.P(:,1)/kPa, 'LineWidth', 1.6);
plot(s1.t, Pana/kPa, '--', 'LineWidth', 1.2);
plot(a.Tp, 0.632121*Pc/kPa, 'ko', 'MarkerFaceColor', 'k');
xlabel('t (s)'); ylabel('P (kPa)'); title('T4.1 : echelon 30 kPa (63 % a t = T_p)');
legend('simule','analytique','63 %','Location','southeast');

nexttile; hold on; grid on;
plot(s2.t, s2.P/kPa, 'LineWidth', 1.6);
plot(s2.t, s2.pref_raw/kPa, ':', 'LineWidth', 1.2);
yline(a.Pmax/kPa, 'k--');
xlabel('t (s)'); ylabel('P (kPa)'); title('T4.2 : saturations 0-60 kPa');
legend('P (cmd 100 kPa)','P (cmd -10 kPa)','cmd 100','cmd -10','P_{max}');

nexttile; hold on; grid on;
Pv = (0:1:60)';
plot(Pv, pneumatic_actuator(Pv*kPa,0,0,a), 'LineWidth', 1.6);
for j = 1:2
    yline(p.K(j)*p.qmax(j), ':', 'Color', c(j,:), 'LineWidth', 1.4);
end
xlabel('P (kPa)'); ylabel('\tau_a (N.m)'); title('Couple d''assistance et couple de rappel a la butee');
legend('\tau_a(P)','K_{MCP} q_{max}','K_{PIP} q_{max}','Location','northwest');

nexttile; hold on; grid on;
for j = 1:2
    plot(s4.t, rad2deg(s4.q(:,j)), 'Color', c(j,:), 'LineWidth', 1.6);
    yline(rad2deg(qinf(j)), ':', 'Color', c(j,:));
end
xlabel('t (s)'); ylabel('angle (deg)'); title('T4.4 : echelon de pression 20 kPa');
legend('MCP','','PIP','','Location','southeast');

figdir = fullfile(root,'results','figures');
if ~exist(figdir,'dir'), mkdir(figdir); end
exportgraphics(gcf, fullfile(figdir,'phase4_actuator.png'), 'Resolution', 200);