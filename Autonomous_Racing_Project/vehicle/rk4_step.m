function x_next = rk4_step(rhs_fn, x, dt)
%RK4_STEP Advance ODE state by one step using classical 4th-order Runge-Kutta.
%   x_next = rk4_step(rhs_fn, x, dt) integrates dx/dt = rhs_fn(x) over step dt.

k1 = rhs_fn(x);
k2 = rhs_fn(x + 0.5 * dt * k1);
k3 = rhs_fn(x + 0.5 * dt * k2);
k4 = rhs_fn(x + dt * k3);

x_next = x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
end
