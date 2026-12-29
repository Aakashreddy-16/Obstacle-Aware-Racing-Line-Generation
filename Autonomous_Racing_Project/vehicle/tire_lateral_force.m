function [Fyf, Fyr, alpha_f, alpha_r] = tire_lateral_force(vx, vy, r, delta, Fzf, Fzr, veh, tire_model)
%TIRE_LATERAL_FORCE Compute front and rear axle lateral forces and slip angles.
%   [Fyf, Fyr, alpha_f, alpha_r] = tire_lateral_force(vx, vy, r, delta, Fzf, Fzr, veh, tire_model)
%   supports 'linear' and 'pacejka' (Magic Formula) lateral tire models in
%   ISO Z-up coordinates (+X forward, +Y left, +psi CCW, +delta left).

if nargin < 8 || isempty(tire_model)
    tire_model = 'pacejka';
end

% Smooth low-speed regularization to prevent atan2 singularities near rest
vx_eff = max(abs(vx), 0.5);
if vx < 0
    vx_eff = -vx_eff;
end

alpha_f = delta - atan2(vy + veh.lf * r, vx_eff);
alpha_r = -atan2(vy - veh.lr * r, vx_eff);

switch lower(tire_model)
    case 'linear'
        Fyf = veh.Cf * alpha_f;
        Fyr = veh.Cr * alpha_r;

    case 'pacejka'
        % Calibrate stiffness factor B so B*C*D matches Cf/Cr at small slip angles
        C = veh.pacejka_C;
        E = veh.pacejka_E;

        Df = max(veh.mu * max(Fzf, 10.0), 1.0);
        Dr = max(veh.mu * max(Fzr, 10.0), 1.0);

        Bf = veh.Cf / (C * Df);
        Br = veh.Cr / (C * Dr);

        Fyf = Df * sin(C * atan(Bf * alpha_f - E * (Bf * alpha_f - atan(Bf * alpha_f))));
        Fyr = Dr * sin(C * atan(Br * alpha_r - E * (Br * alpha_r - atan(Br * alpha_r))));

    otherwise
        error('tire_lateral_force:UnknownModel', 'Unknown tire_model "%s". Use ''linear'' or ''pacejka''.', tire_model);
end
end
