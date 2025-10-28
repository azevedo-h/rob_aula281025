function tau = ct_ufun(t, x, ctc, r_fun, rd_fun, p)
% ct_ufun - wrapper para o torque computado.
% Entradas:
%   t     : tempo
%   x     : estado [theta1; theta2; dtheta1; dtheta2]
%   ctc   : objeto ComputedTorqueController
%   r_fun : @(t)->[2x1] referência de posição [r1; r2] (rad)
%   rd_fun: @(t)->[2x1] referência de velocidade [r1dot; r2dot] (rad/s) (pode ser [])
%   p     : parâmetros do sistema (masses, lengths, inertias, g)
%
% Saída:
%   tau   : [tau1; tau2]

q  = x(1:2);
qd = x(3:4);

if nargin < 5 || isempty(rd_fun)
    rd = [0;0];
else
    rd = rd_fun(t);
end
r = r_fun(t);

tau = ctc.step(t, q, qd, r, rd, p);
end
