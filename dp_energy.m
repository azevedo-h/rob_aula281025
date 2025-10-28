function E = dp_energy(X, p)
% Retorna energia total ao longo da trajetória X (linhas = tempo)
m1 = p.m1; m2 = p.m2; l1 = p.l1; l2 = p.l2; I1 = p.I1; I2 = p.I2; g = p.g;

theta1  = X(:,1);
theta2  = X(:,2);
dtheta1 = X(:,3);
dtheta2 = X(:,4);

% velocidades quadráticas dos CMs
% v1^2 = (c1^2)*dtheta1^2, com c1 = l1/2
v1sq = (l1^2/4) .* (dtheta1.^2);

% v2^2 conforme deduzido, com c2 = l2/2 e θ12 = θ1+θ2
v2sq = (l1^2).*(dtheta1.^2) + (l2^2/4).*(dtheta1 + dtheta2).^2 ...
     + (l1*l2).*cos(theta2).*(dtheta1).*(dtheta1 + dtheta2);

% T cinética (trans + rot)
T = 0.5*m1.*v1sq + 0.5*I1.*(dtheta1.^2) ...
  + 0.5*m2.*v2sq + 0.5*I2.*(dtheta1 + dtheta2).^2;

% Potencial: y para cima; y1 = -c1 cosθ1; yJ = -l1 cosθ1; y2 = yJ - c2 cos(θ1+θ2)
V = - m1*g*(l1/2).*cos(theta1) ...
    - m2*g*( l1.*cos(theta1) + (l2/2).*cos(theta1 + theta2) );

E = T + V;
end
