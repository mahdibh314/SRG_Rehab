function out = simulate_finger(T, dt, x0, opts, p)
% SIMULATE_FINGER  Simule  J*qdd + B*qd + K*(q-q0) = tau_h + tau_a  (RK4, pas fixe).
%   out = simulate_finger(T, dt, x0, opts, p)
%     T    duree [s]            dt   pas [s]
%     x0   [q1 q2 qd1 qd2]      etat initial [rad, rad/s]
%     opts.tauh(t)         -> [1x2] couple utilisateur [N.m]      (defaut : 0)
%     opts.taua(t,q,qd)    -> [1x2] couple d'assistance [N.m]     (defaut : 0)
%     p    structure de finger_params()
% Butees : q ramene dans [qmin,qmax] et vitesse sortante annulee (hypothese H15).

    if nargin < 5 || isempty(p),    p    = finger_params(); end
    if nargin < 4 || isempty(opts), opts = struct();        end
    if ~isfield(opts,'tauh'), opts.tauh = @(t) [0 0];           end
    if ~isfield(opts,'taua'), opts.taua = @(t,q,qd) [0 0];      end

    N  = round(T/dt) + 1;
    t  = (0:N-1)' * dt;
    q  = zeros(N,2);  qd = zeros(N,2);  qdd = zeros(N,2);
    th = zeros(N,2);  ta = zeros(N,2);

    x = apply_limits(reshape(x0,1,4), p);

    for k = 1:N
        q(k,:)  = x(1:2);
        qd(k,:) = x(3:4);
        th(k,:) = reshape(opts.tauh(t(k)), 1, 2);
        ta(k,:) = reshape(opts.taua(t(k), x(1:2), x(3:4)), 1, 2);
        k1 = deriv(t(k), x, p, opts);
        qdd(k,:) = k1(3:4);
        if k == N, break; end
        k2 = deriv(t(k)+dt/2, x + dt/2*k1, p, opts);
        k3 = deriv(t(k)+dt/2, x + dt/2*k2, p, opts);
        k4 = deriv(t(k)+dt,   x + dt*k3,   p, opts);
        x  = apply_limits(x + dt/6*(k1 + 2*k2 + 2*k3 + k4), p);
    end

    out.t = t;  out.q = q;  out.qd = qd;  out.qdd = qdd;
    out.tauh = th;  out.taua = ta;
    kin = finger_kinematics(q, p);
    out.tip = kin.P3;                                   % bout du doigt [m]
    out.at_limit = (q <= p.qmin + 1e-9) | (q >= p.qmax - 1e-9);
end

function dx = deriv(t, x, p, opts)
    q = x(1:2);  qd = x(3:4);
    tau = reshape(opts.tauh(t), 1, 2) + reshape(opts.taua(t, q, qd), 1, 2);
    qdd = (tau - p.B.*qd - p.K.*(q - p.q0)) ./ p.J;
    dx  = [qd, qdd];
end

function x = apply_limits(x, p)
    for j = 1:2
        if x(j) < p.qmin(j)
            x(j) = p.qmin(j);  x(2+j) = max(x(2+j), 0);
        elseif x(j) > p.qmax(j)
            x(j) = p.qmax(j);  x(2+j) = min(x(2+j), 0);
        end
    end
end