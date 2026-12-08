function [taua, Fa] = pneumatic_actuator(P, q, qd, a)
% PNEUMATIC_ACTUATOR  Pression -> force -> couple equivalents (CdC 7.3).
%   Fa   = Aeff*P - Ka*x - Ba*xdot     [N]    avec x = reff*q   (H10)
%   taua = reff * Fa                    [N.m]
% P [Pa], q [rad], qd [rad/s] : scalaires ou tableaux de meme taille.
    if nargin < 4, a = actuator_params(); end
    x    = a.reff * q;
    xd   = a.reff * qd;
    Fa   = a.Aeff*P - a.Ka*x - a.Ba*xd;
    taua = a.reff * Fa;
end