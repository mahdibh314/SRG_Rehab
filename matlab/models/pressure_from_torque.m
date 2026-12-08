function P = pressure_from_torque(taucmd, q, qd, a)
% PRESSURE_FROM_TORQUE  Inverse statique de pneumatic_actuator (sans saturation).
%   P tel que  reff*Aeff*P - reff^2*(Ka*q + Ba*qd) = taucmd   [Pa]
    if nargin < 4, a = actuator_params(); end
    P = (taucmd + a.reff^2*(a.Ka*q + a.Ba*qd)) / (a.reff*a.Aeff);
end