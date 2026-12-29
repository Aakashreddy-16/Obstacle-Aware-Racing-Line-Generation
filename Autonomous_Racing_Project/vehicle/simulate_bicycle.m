function sim_state = simulate_bicycle(mode, x0, t_vec, u_input, veh, tire_model)
%SIMULATE_BICYCLE Simulate kinematic or dynamic bicycle model with RK4.
%   sim_state = simulate_bicycle(mode, x0, t_vec, u_input, veh, tire_model)
%
%   Inputs:
%     mode       - 'kinematic' or 'dynamic'
%     x0         - Initial 6-state vector [X; Y; psi; vx; vy; r] (or 4-state for kinematic)
%     t_vec      - Uniform time vector [N x 1] or [1 x N] [s]
%     u_input    - Either [N x 2] matrix [delta, ax_cmd] or function handle u = fn(t, x)
%     veh        - Vehicle parameter struct (cfg.veh)
%     tire_model - 'linear' or 'pacejka' (used in 'dynamic' mode)
%
%   Output:
%     sim_state  - Standardized struct with t, X, Y, psi, vx, vy, r, delta,
%                  ax, ay, alpha_f, alpha_r, Fyf, Fyr, beta, mode.

if nargin < 6 || isempty(tire_model)
    tire_model = 'pacejka';
end

t_vec = t_vec(:);
N = numel(t_vec);
is_fn = isa(u_input, 'function_handle');

% Preallocate standardized state logs
X       = zeros(N, 1);
Y       = zeros(N, 1);
psi     = zeros(N, 1);
vx      = zeros(N, 1);
vy      = zeros(N, 1);
r       = zeros(N, 1);
delta   = zeros(N, 1);
ax_log  = zeros(N, 1);
ay_log  = zeros(N, 1);
alpha_f = zeros(N, 1);
alpha_r = zeros(N, 1);
Fyf     = zeros(N, 1);
Fyr     = zeros(N, 1);
beta    = zeros(N, 1);

mode_lower = lower(mode);
if strcmp(mode_lower, 'kinematic')
    if numel(x0) >= 6
        v0 = hypot(x0(4), x0(5));
        xk = [x0(1); x0(2); x0(3); v0];
    else
        xk = x0(:);
    end
elseif strcmp(mode_lower, 'dynamic')
    if numel(x0) == 4
        xk = [x0(1); x0(2); x0(3); x0(4); 0.0; 0.0];
    else
        xk = x0(:);
    end
else
    error('simulate_bicycle:UnknownMode', 'Unknown mode "%s". Use ''kinematic'' or ''dynamic''.', mode);
end

for i = 1:N
    if is_fn
        if strcmp(mode_lower, 'kinematic')
            u_curr = u_input(t_vec(i), [xk(1); xk(2); xk(3); xk(4); 0; 0]);
        else
            u_curr = u_input(t_vec(i), xk);
        end
    else
        u_curr = u_input(i, :)';
    end

    if strcmp(mode_lower, 'kinematic')
        [~, info] = kinematic_bicycle_rhs(xk, u_curr, veh);
        X(i)       = xk(1);
        Y(i)       = xk(2);
        psi(i)     = xk(3);
        vx(i)      = info.vx;
        vy(i)      = info.vy;
        r(i)       = info.r;
    else
        [~, info] = dynamic_bicycle_rhs(xk, u_curr, veh, tire_model);
        X(i)       = xk(1);
        Y(i)       = xk(2);
        psi(i)     = xk(3);
        vx(i)      = xk(4);
        vy(i)      = xk(5);
        r(i)       = xk(6);
    end

    delta(i)   = info.delta;
    ax_log(i)  = info.ax;
    ay_log(i)  = info.ay;
    alpha_f(i) = info.alpha_f;
    alpha_r(i) = info.alpha_r;
    Fyf(i)     = info.Fyf;
    Fyr(i)     = info.Fyr;
    beta(i)    = info.beta;

    if i < N
        dt = t_vec(i + 1) - t_vec(i);
        if strcmp(mode_lower, 'kinematic')
            xk = rk4_step(@(s) kinematic_bicycle_rhs(s, u_curr, veh), xk, dt);
        else
            xk = rk4_step(@(s) dynamic_bicycle_rhs(s, u_curr, veh, tire_model), xk, dt);
        end
    end
end

sim_state = struct();
sim_state.mode       = mode_lower;
sim_state.tire_model = tire_model;
sim_state.t          = t_vec;
sim_state.X          = X;
sim_state.Y          = Y;
sim_state.psi        = psi;
sim_state.vx         = vx;
sim_state.vy         = vy;
sim_state.r          = r;
sim_state.speed      = hypot(vx, vy);
sim_state.delta      = delta;
sim_state.ax         = ax_log;
sim_state.ay         = ay_log;
sim_state.alpha_f    = alpha_f;
sim_state.alpha_r    = alpha_r;
sim_state.Fyf        = Fyf;
sim_state.Fyr        = Fyr;
sim_state.beta       = beta;
end
