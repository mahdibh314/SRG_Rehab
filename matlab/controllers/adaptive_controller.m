function c = adaptive_controller(ref, g, a)
% ADAPTIVE_CONTROLLER  PD a gain proportionnel adaptatif (CdC 7.5, H25).
%   Kp(t) = sat( Kmin + alpha*|e| , Kmin, Kmax ), puis limitation de pente g.dKp_max
%   pour eviter les variations brusques. Kd fixe.
%   Meme capteur virtuel et memes frequences que pd_controller.
    if nargin < 3, a = actuator_params(); end
    if isa(ref, 'function_handle'), rfun = ref; else, rfun = @(t) ref_cos(t, ref); end
    af   = exp(-g.Ts_sensor/g.tau_f);
    dmax = g.dKp_max * g.Ts_ctrl;                        % variation max de Kp par mise a jour
    c.init = struct('t_s',0, 't_c',0, 'q_meas',[0 0], 'q_prev',[NaN NaN], ...
                    'v_hat',[0 0], 'Pref',[0 0], 'tau_cmd',[0 0], 'e',[0 0], 'Kp',g.Kmin);
    c.step = @step_fun;

    function [Pref, st] = step_fun(st, t, q, ~)
        tol = 1e-9;
        if t >= st.t_s - tol                             % echantillon capteur
            if any(isnan(st.q_prev)), st.q_prev = q; end
            v_raw     = (q - st.q_prev) / g.Ts_sensor;
            st.v_hat  = af*st.v_hat + (1-af)*v_raw;
            st.q_prev = q;
            st.q_meas = q;
            st.t_s    = st.t_s + g.Ts_sensor;
        end
        if t >= st.t_c - tol                             % mise a jour du controleur
            [qr, qdr]  = rfun(t);
            st.e       = qr - st.q_meas;
            Kt         = min(max(g.Kmin + g.alpha.*abs(st.e), g.Kmin), g.Kmax);
            st.Kp      = st.Kp + min(max(Kt - st.Kp, -dmax), dmax);
            st.tau_cmd = st.Kp.*st.e + g.Kd.*(qdr - st.v_hat);
            st.Pref    = pressure_from_torque(st.tau_cmd, st.q_meas, st.v_hat, a);
            st.t_c     = st.t_c + g.Ts_ctrl;
        end
        Pref = st.Pref;
    end
end

function [qr, qdr] = ref_cos(t, ref)
    [qr, qdr] = reference_trajectory(t, ref);
end