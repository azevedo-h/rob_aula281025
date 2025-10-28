function [H, C, G] = dp_manipulator_matrices(theta1, theta2, dtheta1, dtheta2, p)
% Matrizes do pêndulo duplo (planar) com c1=l1/2 e c2=l2/2
m1 = p.m1; m2 = p.m2; l1 = p.l1; l2 = p.l2; I1 = p.I1; I2 = p.I2; g = p.g;

% ----- Inércia H(θ2)
H11 = (m1*l1^2)/4 + I1 + m2*(l1^2 + (l2^2)/4 + l1*l2*cos(theta2)) + I2;
H12 = m2*((l2^2)/4 + (l1*l2/2)*cos(theta2)) + I2;
H21 = H12;
H22 = (m2*l2^2)/4 + I2;
H = [H11 H12; H21 H22];

% ----- Coriolis/centrífuga C(θ2,θ̇)
h = (m2*l1*l2/2)*sin(theta2);
C = [ -h*(2*dtheta1*dtheta2 + dtheta2^2);
       h*(dtheta1^2) ];

% ----- Gravidade G(θ1,θ2)
G1 = (m1*g*l1/2)*sin(theta1) + m2*g*( l1*sin(theta1) + (l2/2)*sin(theta1 + theta2) );
G2 = (m2*g*l2/2)*sin(theta1 + theta2);
G = [G1; G2];
end
