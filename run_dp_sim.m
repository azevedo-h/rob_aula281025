%% Simulação de pêndulo duplo

close all; clear all; clc;


% -------- Parâmetros (exemplo: barras homogêneas finas)
p.m1 = 1.0;         % kg
p.m2 = 1.0;         % kg
p.l1 = 1.0;         % m
p.l2 = 1.0;         % m
p.I1 = (1/12)*p.m1*p.l1^2;  % barra homogênea em torno do CM
p.I2 = (1/12)*p.m2*p.l2^2;
p.g  = 9.81;

PIDouCTC = 'PID'; % ou 'CTC'
PIDouCTC = 'CTC';

if PIDouCTC == 'PID'
    % -------- Controladores PID (um por junta)
    pid1 = PIDController('Kp', 80, 'Ki', 20, 'Kd', 5,  'N', 100, ...
                         'umin', -50, 'umax', 50, 'Kaw', 20, 'beta', 1);
    pid2 = PIDController('Kp', 60, 'Ki', 15, 'Kd', 3,  'N', 100, ...
                         'umin', -40, 'umax', 40, 'Kaw', 20, 'beta', 1);
    
    % (opcional) reset estados
    pid1.reset(0); 
    pid2.reset(0);
    
    % -------- Referências (exemplos)
    % posição fixa:
    r1_fun = @(t) deg2rad(60);         % 20°
    r2_fun = @(t) deg2rad(30);        % -10°
    % (exemplo alternativo: rampa/degrau/seno)
    % r1_fun = @(t) deg2rad(10)*(t>2);
    % r2_fun = @(t) deg2rad(5)*sin(0.5*t);
    
    % -------- Montar ufun com ou sem compensação gravitacional
    opts_ctrl.gravcomp = false;  % true = PID + G(theta); false = só PID
    ufun = @(tt,xx) pid_ufun(tt, xx, pid1, pid2, r1_fun, r2_fun, p, opts_ctrl);

elseif PIDouCTC == 'CTC'
    % -------- Controlador de Torque Computado (PID na aceleração)
    ctc = ComputedTorqueController( ...
        'Kp', [120; 90], ...   % ajuste fino aqui
        'Ki', [ 20; 15], ...
        'Kd', [ 25; 18], ...
        'N' , 120, ...
        'vmin', [-80; -80], ...
        'vmax', [ 80;  80] );
    ctc.reset([0;0]);
    
    % Referências (posição fixa)
    r_fun  = @(t) [deg2rad(60); deg2rad(30)];
    rd_fun = []; % ou @(t) [0;0];  % se tiver perfis com velocidade, use-os aqui
    
    % ufun para o ODE
    ufun = @(tt,xx) ct_ufun(tt, xx, ctc, r_fun, rd_fun, p);
end

% -------- Condições iniciais (rad e rad/s)
theta1_0  = deg2rad(10);
theta2_0  = deg2rad(10);
dtheta1_0 = 0;
dtheta2_0 = 0;
x0 = [theta1_0; theta2_0; dtheta1_0; dtheta2_0];

% -------- Integração
tspan = [0 20];
opts = odeset('RelTol',1e-9,'AbsTol',1e-9);
[t, X] = ode45(@(tt,xx) dp_planar_dynamics(tt, xx, p, ufun), tspan, x0, opts);

% -------- Plots
theta1 = X(:,1); theta2 = X(:,2);
dtheta1 = X(:,3); dtheta2 = X(:,4);

figure; 
plot(t, rad2deg(theta1), 'LineWidth',1.5); hold on;
plot(t, rad2deg(theta2), 'LineWidth',1.5);
xlabel('t (s)'); ylabel('\theta (graus)'); grid on;
legend('\theta_1','\theta_2','Location','best');
title(['Pêndulo duplo: ângulos. Controlador: ' PIDouCTC]);

figure;
plot(t, dtheta1, 'LineWidth',1.5); hold on;
plot(t, dtheta2, 'LineWidth',1.5);
xlabel('t (s)'); ylabel('\thetȧ (rad/s)'); grid on;
legend('\thetȧ_1','\thetȧ_2','Location','best');
title(['Pêndulo duplo: velocidades angulares. Controlador: ' PIDouCTC]);

% -------- (Opcional) cheque de energia mecânica
E = dp_energy(X, p);
figure; plot(t, E, 'LineWidth',1.5); grid on;
xlabel('t (s)'); ylabel('Energia mecânica (J)');
title(['Energia (sem torques → ~constante). Controlador: ' PIDouCTC]);


% ------- animação

% parâmetros (coerentes com a simulação)
p.l1 = 1.0; 
p.l2 = 1.0;

% opções da animação
opts = struct;
opts.speed     = 5.0;           % 1 = tempo real
opts.skip      = 1;             % desenha cada quadro
opts.trail     = true;          % rastro da ponta
opts.showCM    = true;          % mostra CMs (c=l/2)
opts.showGrid  = true;          
opts.VideoFile = '';            % ex.: 'pendulo_duplo.mp4' para salvar
opts.FrameRate = 30;

% anima!
animate_dp(t, X, p, opts, PIDouCTC);