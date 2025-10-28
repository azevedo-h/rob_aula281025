function animate_dp(t, X, p, opts, PIDouCTC)
% ANIMATE_DP - anima o pêndulo duplo planar
% Convenção: theta1 da vertical; theta2 relativo ao prolongamento do elo 1.
% Ângulo absoluto do elo 2 = theta1 + theta2.
%
% Entradas:
%   t   : [Nx1] tempo
%   X   : [Nx4] estados [theta1, theta2, dtheta1, dtheta2]
%   p   : struct com campos: l1, l2  (opcional: m1,m2 para desenhar CMs)
%   opts: struct opcional com campos:
%         .speed          (default = 1.0)  % fator de reprodução (1 = em tempo real)
%         .skip           (default = 1)    % desenhar a cada 'skip' quadros
%         .trail          (default = true) % rastro da ponta do elo 2
%         .showCM         (default = true) % mostrar CM de cada elo (c=l/2)
%         .showGrid       (default = true)
%         .VideoFile      (default = '')   % ex.: 'pendulo.mp4' para salvar vídeo
%         .FrameRate      (default = 30)   % fps do vídeo
% 
%   PIDouCTC: string simples para títulos da figura
% Exemplo básico:
%   animate_dp(t, X, struct('l1',1,'l2',1), struct('speed',1.0));

if nargin < 4, opts = struct; end
if ~isfield(opts,'speed'),     opts.speed   = 1.0; end
if ~isfield(opts,'skip'),      opts.skip    = 1;   end
if ~isfield(opts,'trail'),     opts.trail   = true; end
if ~isfield(opts,'showCM'),    opts.showCM  = true; end
if ~isfield(opts,'showGrid'),  opts.showGrid= true; end
if ~isfield(opts,'VideoFile'), opts.VideoFile = ''; end
if ~isfield(opts,'FrameRate'), opts.FrameRate = 30; end

l1 = p.l1; 
l2 = p.l2;

theta1 = X(:,1);
theta2 = X(:,2);
theta12 = theta1 + theta2;

% Cinemática (plano): origem no pivô da junta 1, y para cima.
x1 = l1 * sin(theta1);
y1 = -l1 * cos(theta1);

x2 = x1 + l2 * sin(theta12);
y2 = y1 - l2 * cos(theta12);

% Centros de massa (c_i = l_i/2)
c1 = l1/2; c2 = l2/2;
x1c = c1 * sin(theta1);
y1c = -c1 * cos(theta1);
x2c = x1 + c2 * sin(theta12);
y2c = y1 - c2 * cos(theta12);

% Limites de eixo
L = 1.05*(l1 + l2);
xmin = -L; xmax = L; ymin = -L; ymax = L;

% Figura
fig = figure('Color','w'); ax = axes('Parent',fig);
axis(ax,'equal'); axis(ax,[xmin xmax ymin ymax]); hold(ax,'on');
if opts.showGrid, grid(ax,'on'); else, grid(ax,'off'); end
xlabel(ax,'x (m)'); ylabel(ax,'y (m)');
title(ax,['Pêndulo duplo ( \theta_1 da vertical, \theta_2 relativo ). Controlador: ' PIDouCTC]);

% Elementos gráficos
% Juntas e elos
hPivot = plot(ax, 0, 0, 'ko','MarkerFaceColor','k','MarkerSize',6);
hLink1 = plot(ax, [0 x1(1)], [0 y1(1)], 'LineWidth',3);
hLink2 = plot(ax, [x1(1) x2(1)], [y1(1) y2(1)], 'LineWidth',3);

% Pontos das juntas e ponta
hJ1 = plot(ax, x1(1), y1(1), 'o', 'MarkerFaceColor',[.2 .2 .9],'MarkerEdgeColor','k','MarkerSize',6);
hTip= plot(ax, x2(1), y2(1), 'o', 'MarkerFaceColor',[.9 .2 .2],'MarkerEdgeColor','k','MarkerSize',6);

% Centros de massa
if opts.showCM
    hCM1 = plot(ax, x1c(1), y1c(1), 's','MarkerFaceColor',[.2 .7 .2],'MarkerEdgeColor','k','MarkerSize',6);
    hCM2 = plot(ax, x2c(1), y2c(1), 's','MarkerFaceColor',[.2 .7 .2],'MarkerEdgeColor','k','MarkerSize',6);
else
    hCM1 = []; hCM2 = [];
end

% Rastro da ponta
if opts.trail
    hTrail = animatedline('Parent',ax,'LineStyle','-','LineWidth',1.2);
    addpoints(hTrail, x2(1), y2(1));
else
    hTrail = [];
end

% Preparar vídeo (opcional)
useVideo = ~isempty(opts.VideoFile);
if useVideo
    [~,~,ext] = fileparts(opts.VideoFile);
    if isempty(ext), opts.VideoFile = [opts.VideoFile '.mp4']; end
    vw = VideoWriter(opts.VideoFile,'MPEG-4');
    vw.FrameRate = opts.FrameRate;
    open(vw);
end

% Loop de animação
N = numel(t);
tic;  % cronômetro para playback em tempo ~real
t0 = t(1);
for k = 1:opts.skip:N
    % atualizar elos
    set(hLink1, 'XData', [0 x1(k)], 'YData', [0 y1(k)]);
    set(hLink2, 'XData', [x1(k) x2(k)], 'YData', [y1(k) y2(k)]);
    % juntas/ponta
    set(hJ1, 'XData', x1(k), 'YData', y1(k));
    set(hTip,'XData', x2(k), 'YData', y2(k));
    % CMs
    if opts.showCM
        set(hCM1,'XData', x1c(k), 'YData', y1c(k));
        set(hCM2,'XData', x2c(k), 'YData', y2c(k));
    end
    % rastro
    if opts.trail
        addpoints(hTrail, x2(k), y2(k));
    end

    drawnow limitrate;

    % gravação do frame (se solicitada)
    if useVideo
        frame = getframe(fig);
        writeVideo(vw, frame);
    end

    % controle de velocidade de reprodução
    if k < N
        dt_sim = t(k+1) - t(k);
        dt_play = dt_sim / max(opts.speed, eps);
        pause(dt_play);
    end
end

if useVideo
    close(vw);
    disp(['Vídeo salvo em: ' opts.VideoFile]);
end
end
