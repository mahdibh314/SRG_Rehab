% scan_step_overshoot.m - balayage de alpha et Kd sur l'echelon (depassement / rapidite)
p = finger_params();  a = actuator_params();  g = controller_params();  sc = scenario_params();
dt = 1e-3;  qstep = deg2rad([30 40]);
rstep  = @(t) deal(qstep, [0 0]);
tauh_s = @(t) sc.rho_impaired .* p.K .* (qstep - p.q0);
fprintf('%6s %6s | %8s %8s | %8s %8s | %8s %8s\n', 'alpha','Kd','tr MCP','tr PIP','dep MCP','dep PIP','ts MCP','ts PIP');
for alpha = [0 0.5 1 2]
    for Kd = [0.03 0.06]
        gi = g;  gi.alpha = [1 1]*alpha;  gi.Kd = [1 1]*Kd;
        s = simulate_system(3, dt, zeros(1,6), struct('tauh', tauh_s, 'ctrl', adaptive_controller(rstep, gi, a)), p, a);
        m = step_metrics(s.t, s.q);
        fprintf('%6.1f %6.2f | %8.3f %8.3f | %8.1f %8.1f | %8.3f %8.3f\n', alpha, Kd, m.rise_time, m.overshoot_pct, m.settle_time);
    end
end