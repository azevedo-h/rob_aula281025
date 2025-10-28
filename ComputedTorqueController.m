classdef ComputedTorqueController < handle
    % ComputedTorqueController
    % τ = H(q)*v + C(q,qd) + G(q), com v = PID_acc(e, e_dot, ∫e)
    % A saída do PID é a ACELERAÇÃO desejada por junta.
    %
    % Ganhos podem ser escalares (mesmo p/ ambas as juntas) ou [2x1].
    %
    % Ex.: 
    % ctc = ComputedTorqueController('Kp',[100;80],'Ki',[20;10],'Kd',[15;10], ...
    %                                'N',100,'vmin',[-50;-50],'vmax',[50;50]);
    % tau = ctc.step(t, q, qd, r, rd, p);

    properties
        % Ganhos (podem ser escalares ou 2x1)
        Kp double = 0
        Ki double = 0
        Kd double = 0
        % Filtro derivativo (rad/s) aplicado ao termo Kd*e_dot (α = exp(-N*dt))
        N  double = 80
        % Limites na aceleração desejada v (anti-windup por saturação na saída do PID)
        vmin double = [-inf; -inf]
        vmax double = [ inf;  inf]
    end

    properties (Access=private)
        t_last  double = NaN
        e_last  double = [0;0]
        I_state double = [0;0]   % integrador (∫e)
        D_state double = [0;0]   % estado do filtro derivativo (≈ Kd*e_dot filtrado)
    end

    methods
        function obj = ComputedTorqueController(varargin)
            for k = 1:2:numel(varargin)
                obj.(varargin{k}) = varargin{k+1};
            end
            % Expandir escalares p/ vetores 2x1
            obj.Kp   = obj.ensureVec(obj.Kp);
            obj.Ki   = obj.ensureVec(obj.Ki);
            obj.Kd   = obj.ensureVec(obj.Kd);
            obj.vmin = obj.ensureVec(obj.vmin);
            obj.vmax = obj.ensureVec(obj.vmax);
        end

        function reset(obj, I0)
            if nargin < 2, I0 = [0;0]; end
            obj.t_last  = NaN;
            obj.e_last  = [0;0];
            obj.I_state = I0(:);
            obj.D_state = [0;0];
        end

        function tau = step(obj, t, q, qd, r, rd, p)
            % Entradas:
            %  t  : tempo (scalar)
            %  q  : [2x1] = [theta1; theta2]
            %  qd : [2x1] = [dtheta1; dtheta2]
            %  r  : [2x1] referências de posição
            %  rd : [2x1] derivadas das referências (use [0;0] se não houver)
            %  p  : struct com m1,m2,l1,l2,I1,I2,g
            % Saída:
            %  tau: [2x1] torques

            if nargin < 6 || isempty(rd), rd = [0;0]; end

            % Erros e dt
            e = r(:) - q(:);
            if isnan(obj.t_last)
                dt = 0;
            else
                dt = max(t - obj.t_last, 0);
            end
            obj.t_last = t;

            % e_dot = r_dot - q_dot
            e_dot_meas = rd(:) - qd(:);

            % --- PID em aceleração (por junta) ---
            % Integrador
            obj.I_state = obj.I_state + obj.Ki .* e * dt;

            % Derivada filtrada do termo Kd*e_dot
            if dt > 0
                alpha = exp(-obj.N * dt);
                obj.D_state = alpha .* obj.D_state + (1 - alpha) .* (obj.Kd .* e_dot_meas);
            end

            v = obj.Kp .* e + obj.I_state + obj.D_state;  % aceleração desejada
            % Saturação em v (anti-windup por saturar o "comando interno")
            v = max(min(v, obj.vmax), obj.vmin);

            % --- Torque computado τ = H v + C + G ---
            [H, C, G] = dp_manipulator_matrices(q(1), q(2), qd(1), qd(2), p);
            tau = H * v + C + G;

            % Guardar último erro
            obj.e_last = e;
        end
    end

    methods (Access=private)
        function v = ensureVec(~, a)
            if isscalar(a), v = [a; a];
            else,           v = a(:);
            end
        end
    end
end
