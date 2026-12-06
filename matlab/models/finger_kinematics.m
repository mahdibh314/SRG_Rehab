function out = finger_kinematics(q, p)
% FINGER_KINEMATICS  Cinematique directe plane de l'index.
%   out = finger_kinematics(q)      q = [q1 q2] [rad] (vecteur 1x2) ou matrice Nx2
%   out = finger_kinematics(q, p)   p = structure de finger_params()
%
% Sorties (positions [m], repere : MCP a l'origine, x le long du metacarpe,
% y vers la paume) :
%   out.P0 = MCP, out.P1 = PIP, out.P2 = DIP, out.P3 = bout du doigt   (Nx2)
%   out.q3 = angle DIP [rad] (Nx1)
% NB : out.P2 correspond a (x, y) du cahier des charges (modele a 2 segments).

    if nargin < 2, p = finger_params(); end
    q  = reshape(q, [], 2);              % force une forme N x 2
    q1 = q(:,1);
    q2 = q(:,2);
    q3 = p.dip_ratio * q2;               % couplage simplifie (H09)

    a1 = q1;                             % orientations absolues des segments
    a2 = q1 + q2;
    a3 = a2 + q3;

    out.P0 = zeros(size(q));
    out.P1 = [p.l1*cos(a1), p.l1*sin(a1)];
    out.P2 = out.P1 + [p.l2*cos(a2), p.l2*sin(a2)];
    out.P3 = out.P2 + [p.l3*cos(a3), p.l3*sin(a3)];
    out.q3 = q3;
end