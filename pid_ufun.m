function tau = pid_ufun(t, x, pid1, pid2, r1_fun, r2_fun, p, opts)
% pid_ufun - gera torques [tau1; tau2] a partir de 2 PIDs e setpoints.
% Entradas:
%   t      : tempo (scalar)
%   x      : estado [theta1; theta2; dtheta1; dtheta2]
%   pid1   : objeto PIDController para junta 1
%   pid2   : objeto PIDController para junta 2
%   r1_fun : @(t) referência para theta1 (rad)   (pode ser @(t) const)
%   r2_fun : @(t) referência para theta2 (rad)
%   p      : struct de parâmetros (usa l1, l2, m1, m2, I1, I2, g para grav-comp)
%   opts   : struct opcional:
%            .gravcomp (default=false) aplica compensação gravitacional
%
% Saída:
%   tau = [tau1; tau2]

if nargin < 8 || ~isfield(opts,'gravcomp'), opts.gravcomp = false; end

theta1  = x(1);
theta2  = x(2);
% dtheta1 = x(3); dtheta2 = x(4);  % (se quiser usar em feedforward adicional)

% Referências
r1 = r1_fun(t);
r2 = r2_fun(t);

% Controladores PID em posição
u1 = pid1.step(t, r1, theta1);
u2 = pid2.step(t, r2, theta2);

% Compensação gravitacional opcional (desacopla a gravidade)
if opts.gravcomp
    [G1, G2] = gravity_torque(theta1, theta2, p);
else
    G1 = 0; G2 = 0;
end

tau = [u1 + G1; u2 + G2];
end

% ---- torque gravitacional com c1=l1/2 e c2=l2/2 ----
function [G1, G2] = gravity_torque(theta1, theta2, p)
m1 = p.m1; m2 = p.m2; l1 = p.l1; l2 = p.l2; g = p.g;
G1 = (m1*g*l1/2)*sin(theta1) + m2*g*( l1*sin(theta1) + (l2/2)*sin(theta1 + theta2) );
G2 = (m2*g*l2/2)*sin(theta1 + theta2);
end
