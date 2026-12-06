% test_kinematics.m - tests de la Phase 2 + figure
% Les valeurs attendues sont calculees A LA MAIN (pas avec la fonction testee).
clear; clc;
p = finger_params();
tol = 1e-6;

% T1 : doigt tendu
o = finger_kinematics([0 0], p);
assert(all(abs(o.P2 - [0.070 0]) < tol), 'T1 P2');
assert(all(abs(o.P3 - [0.090 0]) < tol), 'T1 P3');

% T2 : MCP a 90 deg, PIP tendu
o = finger_kinematics([pi/2 0], p);
assert(all(abs(o.P2 - [0 0.070]) < tol), 'T2 P2');

% T3 : MCP 90 deg + PIP 90 deg (modele a 2 segments)
o = finger_kinematics([pi/2 pi/2], p);
assert(all(abs(o.P2 - [-0.025 0.045]) < tol), 'T3 P2');
% avec phalange distale (q3 = 60.3 deg), valeur calculee a la main
assert(all(abs(o.P3 - [-0.034909 0.027627]) < 1e-5), 'T3 P3');

% T4 : 45 deg / 45 deg
o = finger_kinematics(deg2rad([45 45]), p);
assert(all(abs(o.P2 - [0.031820 0.056820]) < tol), 'T4 P2');

% T5 : les longueurs de segments sont conservees (angles aleatoires)
rng(1);
q = rand(200,2) .* p.qmax;
o = finger_kinematics(q, p);
assert(max(abs(vecnorm(o.P1 - o.P0, 2, 2) - p.l1)) < 1e-12, 'T5 l1');
assert(max(abs(vecnorm(o.P2 - o.P1, 2, 2) - p.l2)) < 1e-12, 'T5 l2');
assert(max(abs(vecnorm(o.P3 - o.P2, 2, 2) - p.l3)) < 1e-12, 'T5 l3');

% T6 : version vectorisee = version ligne par ligne
for k = 1:5
    ok = finger_kinematics(q(k,:), p);
    assert(all(abs(ok.P3 - o.P3(k,:)) < 1e-12), 'T6');
end

% T7 : saturation des limites
qs = enforce_limits([deg2rad(100) deg2rad(120); -0.1 -0.2], p);
assert(all(abs(qs(1,:) - p.qmax) < 1e-12) && all(qs(2,:) == [0 0]), 'T7');

% T8 : coherence DIP (0.67 * 90 deg vs 60 deg, tolerance 0.5 deg)
assert(abs(rad2deg(p.dip_ratio*p.qmax(2)) - 60) < 0.5, 'T8');

disp('Phase 2 : tous les tests passent (T1-T8).');

% ---- Figure ----
cfg = deg2rad([0 0; 30 30; 50 60; 70 90]);
o = finger_kinematics(cfg, p);
figure('Color','w','Position',[100 100 1000 420]);
tiledlayout(1,2);

nexttile; hold on; axis equal; grid on;
for k = 1:size(cfg,1)
    pts = [o.P0(k,:); o.P1(k,:); o.P2(k,:); o.P3(k,:)] * 1000;   % mm
    plot(pts(:,1), pts(:,2), '-o', 'LineWidth', 1.6, ...
        'DisplayName', sprintf('q = [%d  %d] deg', round(rad2deg(cfg(k,1))), round(rad2deg(cfg(k,2)))));
end
xlabel('x (mm)'); ylabel('y (mm), vers la paume');
title('Configurations de l''index'); legend('Location','best');

[Q1,Q2] = meshgrid(linspace(p.qmin(1),p.qmax(1),40), linspace(p.qmin(2),p.qmax(2),40));
w = finger_kinematics([Q1(:) Q2(:)], p);
nexttile;
plot(w.P3(:,1)*1000, w.P3(:,2)*1000, '.'); axis equal; grid on;
xlabel('x (mm)'); ylabel('y (mm)');
title('Espace atteignable du bout du doigt');

figdir = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'results', 'figures');
if ~exist(figdir,'dir'), mkdir(figdir); end
exportgraphics(gcf, fullfile(figdir,'phase2_kinematics.png'), 'Resolution', 200);