% Two-Wheeled Balancing Robot Simulation with Energy Verification
clear; clc; close all;

% Parameters
M = 1.0;    % Mass of the chassis (kg)
m = 0.5;    % Mass of each wheel (kg)
I_p = 0.1;  % Moment of inertia of chassis (kg.m^2)
I_w = 0.05; % Moment of inertia of wheels (kg.m^2)
R = 0.1;    % Radius of wheels (m)
L = 0.5;    % Distance from pivot to chassis COM (m)
g = 9.81;   % Acceleration due to gravity (m/s^2)

% Initial Conditions
theta0 = 0.1;         % Initial tilt angle (rad)
theta_dot0 = 0.0;     % Initial angular velocity (rad/s)
x0 = 0.0;             % Initial cart position (m)
x_dot0 = 0.0;         % Initial cart velocity (m/s)
initial_conditions = [theta0; theta_dot0; x0; x_dot0];

% Time Span for Simulation
t_span = [0 10];

% Solver options for high precision
options = odeset('RelTol', 1e-8, 'AbsTol', 1e-8);

% Solve ODEs
[t, y] = ode45(@(t, y) equations_of_motion(t, y, M, m, I_p, I_w, R, L, g), ...
               t_span, initial_conditions, options);

% Extract Results
theta = y(:, 1);    % Tilt angle
theta_dot = y(:, 2); % Angular velocity
x = y(:, 3);        % Cart position
x_dot = y(:, 4);    % Cart velocity

% Energy Calculations
kinetic_energy = 0.5 * (I_p * theta_dot.^2 + M * (x_dot + L * theta_dot .* cos(theta)).^2 + ...
                2 * m * x_dot.^2 + 2 * I_w / R^2 .* x_dot.^2);
potential_energy = M * g * L * (1 - cos(theta)); % Potential energy due to COM height
total_energy = kinetic_energy + potential_energy;

%% Plot Results

% Tilt angle, angular velocity, and cart position
figure;
subplot(3, 1, 1);
plot(t, theta, 'r', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('\theta (rad)');
title('Tilt Angle (\theta) vs Time');
grid on;

subplot(3, 1, 2);
plot(t, theta_dot, 'm', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('\theta_{dot} (rad/s)');
title('Angular Velocity (\theta_{dot}) vs Time');
grid on;

subplot(3, 1, 3);
plot(t, x, 'b', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('x (m)');
title('Cart Position (x) vs Time');
grid on;

% Energy Plot
figure;
plot(t, kinetic_energy, 'r', 'LineWidth', 1.5); hold on;
plot(t, potential_energy, 'b', 'LineWidth', 1.5);
plot(t, total_energy, 'k', 'LineWidth', 2);
xlabel('Time (s)'); ylabel('Energy (J)');
legend('Kinetic Energy', 'Potential Energy', 'Total Energy');
title('Energy of the System vs Time');
grid on;

% Animate the Robot Motion
animate_robot(t, theta, x, L, R);

%% Equations of Motion Function
function dydt = equations_of_motion(~, y, M, m, I_p, I_w, R, L, g)
    % States: y(1) = theta, y(2) = theta_dot, y(3) = x, y(4) = x_dot
    
    % Unpack States
    theta = y(1);
    theta_dot = y(2);
    x = y(3);
    x_dot = y(4);
    
    % Total Mass
    total_mass = M + 2 * m;
    
    % Simplify Some Terms
    alpha = (I_w / R^2) + m; % Effective mass due to wheel inertia
    beta = M * L * cos(theta);
    
    % Equations of Motion (Derived from Lagrange's Method)
    A = [I_p + M * L^2, beta;
         beta, total_mass + alpha];
    
    b = [-M * L * g * sin(theta);
         0];
    
    % Accelerations
    accel = A \ b; % Solving Ax = b
    
    theta_ddot = accel(1);
    x_ddot = accel(2);
    
    % Output State Derivatives
    dydt = [theta_dot;
            theta_ddot;
            x_dot;
            x_ddot];
end

%% Animation Function
function animate_robot(t, theta, x, L, R)
    figure;
    axis equal;
    hold on;
    grid on;
    xlabel('Position (m)');
    ylabel('Height (m)');
    title('Two-Wheeled Balancing Robot Animation');
    
    % Set Axis Limits
    xlim([-1, 1]);
    ylim([-0.5, L + R]);
    
    % Robot Components
    cart = rectangle('Position', [0, 0, R * 2, R], 'Curvature', 0.1, 'EdgeColor', 'b');
    chassis = plot([0, 0], [R, R + L], 'r', 'LineWidth', 2);
    wheel = plot(0, R, 'ko', 'MarkerSize', 10, 'MarkerFaceColor', 'k');
    
    % Animate
    for i = 1:length(t)
        % Update Positions
        cart_x = x(i) - R; % Cart center
        theta_i = theta(i);
        
        % Update Cart
        cart.Position = [cart_x, 0, R * 2, R];
        
        % Update Chassis
        chassis.XData = [cart_x + R, cart_x + R + L * sin(theta_i)];
        chassis.YData = [R, R + L * cos(theta_i)];
        
        % Update Wheel
        wheel.XData = cart_x + R;
        wheel.YData = R;
        
        % Pause for Animation
        pause(0.01);
    end
end