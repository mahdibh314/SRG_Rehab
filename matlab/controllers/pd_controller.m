function c = pd_controller(ref, g, a)
% PD_CONTROLLER  Commande PD echantillonnee (CdC 7.4) -> pression de commande.
%   ref : structure (consigne cosinus) OU fonction [qr,qdr] = ref(t)
%   c.init : etat initial ;  c.step(state,t,q,qd) -> [Pref, state]
%   Capteur virtuel : angle echantillonne a g.Ts_sensor, vitesse estimee par difference
%   arriere filtree (passe-bas 1er ordre, constante g.tau_f)   (H23).
%   Controleur : mise a jour a g.Ts_ctrl, sortie maintenue entre deux mises a jour.
%     e = qref - q_mesure ;  edot = qdref - v_estimee
%     tau_cmd = Kp*e + Kd*edot ;  Pref = pressure_from_torque(tau_cmd)
    if nargin < 3, a = actuator_params(); end
    if isa(ref, 'function_handle'), rfun = ref; else, rfun = @(t) ref_cos(t, ref); end
    af = exp(-g.Ts_sensor/g.tau_f);
    c.init = struct('t_s',0, 't_c',0, 'q_meas',[0 0], 'q_prev',[NaN NaN], ...
                    'v_hat',[0 0], 'Pref',[0 0], 'tau_cmd',[0 0], 'e',[0 0], 'Kp',g.Kp);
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
            st.tau_cmd = g.Kp.*st.e + g.Kd.*(qdr - st.v_hat);
            st.Pref    = pressure_from_torque(st.tau_cmd, st.q_meas, st.v_hat, a);
            st.t_c     = st.t_c + g.Ts_ctrl;
        end
        Pref = st.Pref;
    end
end

function [qr, qdr] = ref_cos(t, ref)
    [qr, qdr] = reference_trajectory(t, ref);
end