% test_free_motion.m - Phase 3 : dynamique libre (test T1 du CdC)
clear; clc; close all;
p  = finger_params();
dt = 1e-3;
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));

% Parametres sans butees, pour isoler la dynamique pure
pw = p;  pw.qmin = [-pi -pi];  pw.qmax = [pi pi];

%% T3.1 : relachement libre depuis [30 45] deg vs solution analytique
qi  = deg2rad([30 45]);
sA  = simulate_finger(2, dt, [qi 0 0], [], pw);
qa  = zeros(size(sA.q));
for j = 1:2
    s = roots([1, p.B(j)/p.J(j), p.K(j)/p.J(j)]);        % pôles
    qa(:,j) = p.q0(j) + real((qi(j)-p.q0(j)) * ...
        (s(2)*exp(s(1)*sA.t) - s(1)*exp(s(2)*sA.t)) / (s(2)-s(1)));
end
errA = max(abs(sA.q - qa), [], 'all');
assert(errA < 1e-6, 'T3.1 : ecart numerique/analytique = %g rad', errA);

%% T3.2 : echelon de couple -> equilibre statique q = q0 + tau/K
tau0 = [0.02 0.02];
sB   = simulate_finger(3, dt, [0 0 0 0], struct('tauh', @(t) tau0), p);
qinf = p.q0 + tau0 ./ p.K;
assert(all(abs(sB.q(end,:) - qinf) < 1e-3), 'T3.2 : equilibre statique');

%% T3.3 : couple trop fort -> saturation aux butees
sC = simulate_finger(3, dt, [0 0 0 0], struct('tauh', @(t) [0.08 0.08]), p);
assert(all(sC.q(:,1) <= p.qmax(1)+1e-12) && all(sC.q(:,2) <= p.qmax(2)+1e-12), 'T3.3 : depassement');
assert(all(abs(sC.q(end,:) - p.qmax) < 1e-9), 'T3.3 : pas de saturation');
assert(all(abs(sC.qd(end,:)) < 1e-9), 'T3.3 : vitesse non nulle a la butee');

%% T3.4 : cycle flexion/extension (couple en cosinus releve)
Tc = 4;  taumax = [0.04 0.03];
tauh = @(t) taumax * (t < Tc) * (0.5 - 0.5*cos(2*pi*t/Tc));
sD = simulate_finger(Tc+2, dt, [0 0 0 0], struct('tauh', tauh), p);
assert(all(sD.q(:) >= -1e-12), 'T3.4 : q < 0');
assert(all(sD.q(:,1) <= p.qmax(1)+1e-12) && all(sD.q(:,2) <= p.qmax(2)+1e-12), 'T3.4 : limites');
assert(max(sD.q(:,1)) > 0.5 && max(sD.q(:,2)) > 0.5, 'T3.4 : mouvement trop faible');
assert(all(abs(sD.q(end,:)) < 1e-3), 'T3.4 : pas de retour au repos');

%% T3.5 : convergence numerique (dt divise par 2)
s1 = simulate_finger(2, 1e-3, [qi 0 0], [], pw);
s2 = simulate_finger(2, 5e-4, [qi 0 0], [], pw);
assert(max(abs(s1.q - s2.q(1:2:end,:)), [], 'all') < 1e-7, 'T3.5 : non convergence');

disp('Phase 3 : tous les tests passent (T3.1-T3.5).');
fprintf('Ecart max analytique (T3.1) : %.2e rad\n', errA);
fprintf('Pic MCP / PIP (T3.4) : %.1f / %.1f deg\n', rad2deg(max(sD.q(:,1))), rad2deg(max(sD.q(:,2))));

%% Export CSV (pour le futur dashboard Python)
datdir = fullfile(root,'results','data');
if ~exist(datdir,'dir'), mkdir(datdir); end
Tt = table(sD.t, sD.q(:,1), sD.q(:,2), sD.qd(:,1), sD.qd(:,2), sD.tauh(:,1), sD.tauh(:,2), ...
    'VariableNames', {'t','q1','q2','qd1','qd2','tauh1','tauh2'});
writetable(Tt, fullfile(datdir,'phase3_T1_cycle.csv'));

%% Figure
c = lines(2);
figure('Color','w','Position',[50 50 1300 700]);
tiledlayout(2,3,'TileSpacing','compact');

nexttile; hold on; grid on;
for j = 1:2
    plot(sA.t, rad2deg(sA.q(:,j)), '-',  'Color', c(j,:), 'LineWidth', 1.6);
    plot(sA.t, rad2deg(qa(:,j)),   '--', 'Color', c(j,:), 'LineWidth', 1.2);
end
xlabel('t (s)'); ylabel('angle (deg)'); title('T3.1 : relachement, numerique vs analytique');
legend('MCP num','MCP ana','PIP num','PIP ana');

nexttile; hold on; grid on;
for j = 1:2
    plot(sB.t, rad2deg(sB.q(:,j)), 'Color', c(j,:), 'LineWidth', 1.6);
    yline(rad2deg(qinf(j)), ':', 'Color', c(j,:));
end
xlabel('t (s)'); ylabel('angle (deg)'); title('T3.2 : echelon de couple 0,02 N.m');
legend('MCP','','PIP','');

nexttile; hold on; grid on;
for j = 1:2
    plot(sC.t, rad2deg(sC.q(:,j)), 'Color', c(j,:), 'LineWidth', 1.6);
    yline(rad2deg(p.qmax(j)), ':', 'Color', c(j,:));
end
xlabel('t (s)'); ylabel('angle (deg)'); title('T3.3 : saturation aux butees');
legend('MCP','','PIP','');

nexttile; hold on; grid on;
for j = 1:2
    plot(sD.t, rad2deg(sD.q(:,j)), 'Color', c(j,:), 'LineWidth', 1.6);
    yline(rad2deg(p.qmax(j)), ':', 'Color', c(j,:));
end
xlabel('t (s)'); ylabel('angle (deg)'); title('T3.4 : cycle flexion/extension');
legend('MCP','','PIP','');

nexttile; hold on; grid on;
plot(sD.t, rad2deg(sD.qd), 'LineWidth', 1.4);
xlabel('t (s)'); ylabel('vitesse (deg/s)'); title('T3.4 : vitesses'); legend('MCP','PIP');

nexttile; hold on; grid on;
plot(sD.t, sD.tauh, 'LineWidth', 1.4);
xlabel('t (s)'); ylabel('\tau_h (N.m)'); title('T3.4 : couple utilisateur'); legend('MCP','PIP');

figdir = fullfile(root,'results','figures');
if ~exist(figdir,'dir'), mkdir(figdir); end
exportgraphics(gcf, fullfile(figdir,'phase3_free_motion.png'), 'Resolution', 200);