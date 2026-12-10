% test_sensitivity.m - Phase 8 : sensibilite aux parametres illustratifs (H05, H06, H07)
clear; clc; close all;
p0 = finger_params();  a0 = actuator_params();  g = controller_params();  sc = scenario_params();
dt = 5e-4;  x0 = zeros(1,6);
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
tq   = (0:round(sc.T/dt))' * dt;
qref = reference_trajectory(tq, sc.ref);
tauh = user_model(sc.rho_impaired, sc.ref, p0);      % couple utilisateur NOMINAL, fixe (H33)
s    = tf('s');

% {libelle, structure, champ, facteur}
V = { 'nominal',            'p', '',     1;
      'J x 0.01',           'p', 'J',    0.01;
      'J x 0.1',            'p', 'J',    0.1;
      'J x 2',              'p', 'J',    2;
      'B x 0.5',            'p', 'B',    0.5;
      'B x 2',              'p', 'B',    2;
      'K x 0.5',            'p', 'K',    0.5;
      'K x 2',              'p', 'K',    2;
      'Tp x 0.33',          'a', 'Tp',   1/3;
      'Tp x 2',             'a', 'Tp',   2;
      'gain actionn. x0.5', 'a', 'Aeff', 0.5;
      'gain actionn. x2',   'a', 'Aeff', 2 };

nV = size(V,1);
R  = zeros(nV, 8);    % [libre MCP PIP | PD MCP PIP | AD MCP PIP | PM min | stable]
for i = 1:nV
    p = p0;  a = a0;
    if ~isempty(V{i,3})
        if strcmp(V{i,2}, 'p'), p.(V{i,3}) = p0.(V{i,3}) * V{i,4};
        else,                   a.(V{i,3}) = a0.(V{i,3}) * V{i,4}; end
    end
    sf = simulate_system(sc.T, dt, x0, struct('tauh', tauh), p, a);
    sp = simulate_system(sc.T, dt, x0, struct('tauh', tauh, 'ctrl', pd_controller(sc.ref, g, a0)), p, a);   % controleur : modele nominal
    sa = simulate_system(sc.T, dt, x0, struct('tauh', tauh, 'ctrl', adaptive_controller(sc.ref, g, a0)), p, a);
    mf = compute_metrics(sf, qref);  mp = compute_metrics(sp, qref);  ma = compute_metrics(sa, qref);

    pm = zeros(1,2);  ok = true;                      % marge de phase a gain fige Kp = Kmax (continu)
    for j = 1:2
        G = 1/(p.J(j)*s^2 + p.B(j)*s + p.K(j));
        A = ((a.reff*a.Aeff)/(a0.reff*a0.Aeff)) / (a.Tp*s + 1);   % gain reel / gain suppose par le controleur
        L = (g.Kmax(j) + g.Kd(j)*s) * A * G;
        [~, pm(j)] = margin(L);
        ok = ok && all(real(pole(feedback(L,1))) < 0);
    end
    R(i,:) = [mf.rmse_deg, mp.rmse_deg, ma.rmse_deg, min(pm), ok];
end

%% Controle de non-regression : le cas nominal doit redonner les resultats deja obtenus
assert(all(abs(R(1,1:2) - [16.533 22.044]) < 0.01), 'nominal libre = [%.3f %.3f]', R(1,1:2));
assert(all(abs(R(1,3:4) - [4.698 4.466])   < 0.01), 'nominal PD = [%.3f %.3f]',    R(1,3:4));
assert(all(abs(R(1,5:6) - [3.150 2.953])   < 0.01), 'nominal adaptatif = [%.3f %.3f]', R(1,5:6));
disp('Sensibilite : cas nominal conforme aux resultats precedents.');

%% Tableau
gain = 100*(1 - R(:,5:6)./R(:,3:4));
fprintf('\n%-20s | %-13s | %-13s | %-13s | %-13s | %s\n', 'Variation', 'Libre M, P', 'PD M, P', 'Adapt. M, P', 'Gain ad/PD %', 'PM Kmax (deg)');
for i = 1:nV
    fprintf('%-20s | %6.2f %6.2f | %6.2f %6.2f | %6.2f %6.2f | %6.1f %6.1f | %7.1f %s\n', V{i,1}, ...
        R(i,1:6), gain(i,:), R(i,7), ternary(R(i,8) > 0, '', 'INSTABLE'));
end
better = sum(all(R(:,5:6) < R(:,3:4), 2));
fprintf('\nL''adaptatif bat le PD dans %d cas sur %d.\n', better, nV);

%% Export et figure
datdir = fullfile(root,'results','data');  if ~exist(datdir,'dir'), mkdir(datdir); end
Tt = array2table(R, 'VariableNames', {'free1','free2','pd1','pd2','ad1','ad2','pm_min','stable'});
Tt.variation = V(:,1);
writetable(Tt, fullfile(datdir,'sensitivity.csv'));

figure('Color','w','Position',[40 40 1300 520]);
tiledlayout(1,2,'TileSpacing','compact');
for j = 1:2
    nexttile; hold on; grid on;
    bar(categorical(V(:,1), V(:,1)), [R(:,j), R(:,2+j), R(:,4+j)]);
    ylabel('RMSE (deg)'); title(sprintf('%s : sensibilite', ternary(j==1,'MCP','PIP')));
    legend('libre','PD fixe','adaptatif','Location','northwest');
end
figdir = fullfile(root,'results','figures');  if ~exist(figdir,'dir'), mkdir(figdir); end
exportgraphics(gcf, fullfile(figdir,'phase8_sensitivity.png'), 'Resolution', 200);

function out = ternary(cond, a, b)
    if cond, out = a; else, out = b; end
end