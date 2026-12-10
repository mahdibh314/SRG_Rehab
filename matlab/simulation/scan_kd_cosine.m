% scan_kd_cosine.m - effet de Kd (PD fixe vs adaptatif) sur la trajectoire cosinus et la marge de phase
p = finger_params();  a = actuator_params();  g = controller_params();  sc = scenario_params();
dt = 1e-3;  x0 = zeros(1,6);
tq   = (0:round(sc.T/dt))' * dt;
qref = reference_trajectory(tq, sc.ref);
tauh = user_model(sc.rho_impaired, sc.ref, p);
s    = tf('s');
fprintf('%5s %-9s | %6s %6s | %8s %8s | %6s %6s | %6s %6s\n', 'Kd','Mode','RMSE M','RMSE P','jerk M','jerk P','Pmax M','Pmax P','PM M','PM P');
for Kd = [0.03 0.06]
    gi = g;  gi.Kd = [1 1]*Kd;
    for mode = ["PD", "Adapt."]
        if mode == "PD"
            c = pd_controller(sc.ref, gi, a);        Kp_used = gi.Kmin;
        else
            c = adaptive_controller(sc.ref, gi, a);  Kp_used = gi.Kmax;
        end
        pm = zeros(1,2);
        for j = 1:2
            G = 1/(p.J(j)*s^2 + p.B(j)*s + p.K(j));
            A = 1/(a.Tp*s + 1);
            [~, pm(j)] = margin((Kp_used(j) + Kd*s) * A * G);
        end
        sim = simulate_system(sc.T, dt, x0, struct('tauh', tauh, 'ctrl', c), p, a);
        m   = compute_metrics(sim, qref);
        fprintf('%5.2f %-9s | %6.2f %6.2f | %8.2f %8.2f | %6.1f %6.1f | %6.1f %6.1f\n', ...
            Kd, mode, m.rmse_deg, m.jerk_rms, m.Pmax_kPa, pm);
    end
end