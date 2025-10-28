classdef PIDController < handle
    % PIDController - PID contínuo com implementação discreta dependente de dt (ode45).
    % - Derivada filtrada: filtro exponencial com polo em N (rad/s).
    % - Anti-windup por back-calculation (ganho Kaw).
    % - Saturação [umin, umax].
    % Uso:
    %   pid = PIDController('Kp',50,'Ki',10,'Kd',2,'N',80,'umin',-50,'umax',50,'Kaw',10);
    %   u = pid.step(t, r, y);
    
    properties
        % Ganhos
        Kp double = 0
        Ki double = 0
        Kd double = 0
        % Filtro derivativo (polo em -N)
        N  double = 80
        % Saturação
        umin double = -inf
        umax double =  inf
        % Anti-windup (back-calculation)
        Kaw double = 10
        % Peso no setpoint do termo proporcional (se quiser, deixe 1)
        beta double = 1
    end
    
    properties (Access=private)
        t_last  double = NaN
        e_last  double = 0
        I_state double = 0   % estado do integrador
        D_state double = 0   % saída filtrada do termo derivativo (em N·m)
        u_last  double = 0   % saída anterior (p/anti-windup)
    end
    
    methods
        function obj = PIDController(varargin)
            % Construtor com pares 'param', valor
            for k = 1:2:numel(varargin)
                obj.(varargin{k}) = varargin{k+1};
            end
        end
        
        function reset(obj, x0)
            % Opcional: reset de estados (e_last, I_state, D_state, u_last)
            if nargin < 2, x0 = 0; end
            obj.t_last  = NaN;
            obj.e_last  = 0;
            obj.I_state = x0;
            obj.D_state = 0;
            obj.u_last  = 0;
        end
        
        function u_sat = step(obj, t, r, y)
            % step - computa u(t) dado r(t) e y(t)
            % Nota: dt vem da malha do integrador numérico (ode45 → variável).
            
            % Erro com peso beta no proporcional
            e = r - y;
            
            % dt
            if isnan(obj.t_last)
                dt = 0;
            else
                dt = max(t - obj.t_last, 0);
            end
            obj.t_last = t;
            
            % --- Termo Proporcional ---
            P = obj.Kp * (obj.beta * r - y);
            
            % --- Termo Derivativo (filtrado exponencialmente) ---
            if dt > 0
                de_dt = (e - obj.e_last) / dt;
                % filtro exponencial: alpha = exp(-N*dt)
                alpha = exp(-obj.N * dt);
                obj.D_state = alpha * obj.D_state + (1 - alpha) * (obj.Kd * de_dt);
            end
            D = obj.D_state;
            obj.e_last = e;
            
            % --- Integrador (Euler explícito + anti-windup back-calculation) ---
            I_pred = obj.I_state + obj.Ki * e * dt;   % preditor (sem correção)
            
            % --- Composição pré-saturação ---
            u = P + I_pred + D;
            
            % --- Saturação ---
            u_sat = min(max(u, obj.umin), obj.umax);
            
            % --- Correção anti-windup (back-calculation) ---
            obj.I_state = I_pred + obj.Kaw * (u_sat - u) * dt;
            
            % Guardar última saída
            obj.u_last = u_sat;
        end
    end
end
