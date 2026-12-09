function out = simulate_system(T, dt, x0, opts, p, a)
% SIMULATE_SYSTEM  Doigt + actionneur pneumatique (RK4, pas fixe).
%   etat : [q1 q2 qd1 qd2 P1 P2]   (rad, rad/s, Pa) ; x0 peut avoir 4 elements (P = 0)
%   opts.tauh(t)         -> [1x2] couple utilisateur [N.m]    (defaut : 0)
%   opts.pref(t,q,qd)    -> [1x2] pression de commande [Pa]   (defaut : 0)
%   opts.ctrl            -> controleur a etat (pd_controller, adaptive_controller) ;
%                           prioritaire sur opts.pref
% La commande est evaluee a chaque pas, maintenue constante sur le pas (H20),
% puis saturee dans [Pmin, Pmax] (FC1).
    if nargin < 6 || isempty(a),    a    = actuator_params(); end
    if nargin < 5 || isempty(p),    p    = finger_params();   end
    if nargin < 4 || isempty(opts), opts = struct();          end
    if ~isfield(opts,'tauh'), opts.tauh = @(t) [0 0];         end
    if ~isfield(opts,'pref'), opts.pref = @(t,q,qd) [0 0];    end

    N = round(T/dt) + 1;
    t = (0:N-1)' * dt;
    q = zeros(N,2); qd = q; qdd = q; P = q; pref_raw = q; pref_sat = q; th = q; ta = q;
    Kp_log = nan(N,2);

    x0 = reshape(x0, 1, []);
    x  = apply_limits([x0, zeros(1, 6-numel(x0))], p, a);

    cstate = [];
    if isfield(opts,'ctrl'), cstate = opts.ctrl.init; end

    for k = 1:N
        qk = x(1:2);  qdk = x(3:4);  Pk = x(5:6);
        if isfield(opts,'ctrl')
            [pr, cstate] = opts.ctrl.step(cstate, t(k), qk, qdk);
        else
            pr = opts.pref(t(k), qk, qdk);
        end
        pr  = reshape(pr, 1, 2);                            % commande brute
        if isstruct(cstate) && isfield(cstate,'Kp'), Kp_log(k,:) = cstate.Kp; end
        prs = min(max(pr, a.Pmin), a.Pmax);                 % commande saturee
        q(k,:) = qk;  qd(k,:) = qdk;  P(k,:) = Pk;
        pref_raw(k,:) = pr;  pref_sat(k,:) = prs;
        th(k,:) = reshape(opts.tauh(t(k)), 1, 2);
        ta(k,:) = pneumatic_actuator(Pk, qk, qdk, a);
        k1 = deriv(t(k), x, prs, p, a, opts);
        qdd(k,:) = k1(3:4);
        if k == N, break; end
        k2 = deriv(t(k)+dt/2, x + dt/2*k1, prs, p, a, opts);
        k3 = deriv(t(k)+dt/2, x + dt/2*k2, prs, p, a, opts);
        k4 = deriv(t(k)+dt,   x + dt*k3,   prs, p, a, opts);
        x  = apply_limits(x + dt/6*(k1 + 2*k2 + 2*k3 + k4), p, a);
    end

    out.t = t;  out.q = q;  out.qd = qd;  out.qdd = qdd;  out.P = P;
    out.pref_raw = pref_raw;  out.pref_sat = pref_sat;
    out.tauh = th;  out.taua = ta;
    kin = finger_kinematics(q, p);
    out.tip = kin.P3;
    out.at_limit = (q <= p.qmin + 1e-9) | (q >= p.qmax - 1e-9);
    out.Kp = Kp_log;
end

function dx = deriv(t, x, prs, p, a, opts)
    q = x(1:2);  qd = x(3:4);  P = x(5:6);
    tau = reshape(opts.tauh(t), 1, 2) + pneumatic_actuator(P, q, qd, a);
    qdd = (tau - p.B.*qd - p.K.*(q - p.q0)) ./ p.J;
    Pd  = (prs - P) / a.Tp;
    dx  = [qd, qdd, Pd];
end

function x = apply_limits(x, p, a)
    for j = 1:2
        if x(j) < p.qmin(j)
            x(j) = p.qmin(j);  x(2+j) = max(x(2+j), 0);
        elseif x(j) > p.qmax(j)
            x(j) = p.qmax(j);  x(2+j) = min(x(2+j), 0);
        end
    end
    x(5:6) = min(max(x(5:6), a.Pmin), a.Pmax);
end