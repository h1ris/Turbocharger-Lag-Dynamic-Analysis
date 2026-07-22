% =========================================================================
% TRANSIENT TURBOCHARGER SPOOL-UP SIMULATION MODEL
% Benchmarking Active EAT vs. Passive Low-Inertia Axial Turbine
% Author: P Harishkumar & Team
% =========================================================================

clear; clc; close all;

%% 1. PHYSICAL & OPERATIONAL BOUNDARIES
I_base = 1.62e-5;            % Baseline radial rotor inertia (kg*m^2)
I_axial = I_base * (1 - 0.1264); % Passive axial rotor inertia (-12.64%)

target_rpm = 175000;         % Maximum operating speed (RPM)

tspan = [0 5.5];             % Simulation timeframe (seconds)
omega0 = 20000 * (pi / 30);  % Initial idle speed (20,000 RPM in rad/s)

%% 2. NUMERICAL SOLVER ITERATIONS (ODE45)
% Case A: Baseline Radial Turbocharger
[t_base, w_base] = ode45(@(t, w) rotor_dynamics(t, w, I_base, 0), tspan, omega0);

% Case B: Passive Axial Flow Turbine (Lower Inertia, No Electric Assist)
[t_axial, w_axial] = ode45(@(t, w) rotor_dynamics(t, w, I_axial, 0), tspan, omega0);

% Case C: Active 3 kW Electrically Assisted Turbocharger (EAT)
[t_eat3k, w_eat3k] = ode45(@(t, w) rotor_dynamics(t, w, I_base, 3000), tspan, omega0);

% Case D: Proposed Hybrid (Axial Turbine + Scaled 1.0 kW Assist)
[t_hybrid, w_hybrid] = ode45(@(t, w) rotor_dynamics(t, w, I_axial, 1000), tspan, omega0);

%% 3. HIGH-CONTRAST PUBLICATION PLOT
fig = figure('Color', [1 1 1], 'Position', [100, 100, 900, 550]);
ax = axes('Parent', fig);

% Force axes text & ticks to sharp black for white paper printing
set(ax, 'XColor', 'k', 'YColor', 'k', 'Color', [1 1 1], 'FontSize', 11, 'LineWidth', 1.2);

% Plot curves
h1 = plot(t_base, w_base * (30/pi) / 1e3, 'k--', 'LineWidth', 2.0); hold on;
h2 = plot(t_axial, w_axial * (30/pi) / 1e3, 'b-.', 'LineWidth', 2.0);
h3 = plot(t_eat3k, w_eat3k * (30/pi) / 1e3, 'r-', 'LineWidth', 2.0);
h4 = plot(t_hybrid, w_hybrid * (30/pi) / 1e3, 'g-', 'LineWidth', 2.5);

% Target ceiling line (magenta dotted)
yline(target_rpm/1e3, 'm:', 'LineWidth', 1.5);

% Positioned target text to avoid overlapping the red curve
text(2.2, 178, 'Target Operating Ceiling (175,000 RPM)', ...
     'Color', [0.5 0 0.5], 'FontSize', 10, 'FontWeight', 'bold');

% Clear black labels and title
xlabel('Transient Acceleration Time, t (seconds)', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'k');
ylabel('Turbocharger Shaft Speed, \omega (\times 10^3 RPM)', 'FontSize', 12, 'FontWeight', 'bold', 'Color', 'k');
title('Transient Spool-Up Acceleration Response Curve (d\omega/dt)', ...
      'FontSize', 13, 'FontWeight', 'bold', 'Color', 'k');

% White legend box with explicit black border
lgd = legend([h1, h2, h3, h4], ...
       {'Baseline Radial Turbine (Conventional Base)', ...
        'Passive Axial Turbine (Inertia Reduced by 12.64%)', ...
        'Active EAT Architecture (3.0 kW Motor Assist)', ...
        'Proposed Hybrid (Axial Turbine + 1.0 kW Motor Assist)'}, ...
       'Location', 'SouthEast', 'FontSize', 10, 'TextColor', 'k', 'Color', [1 1 1]);
title(lgd, 'Powertrain Configurations', 'Color', 'k');

grid on;
xlim([0 5.2]);
ylim([10 190]);

%% 4. AUTO-EXPORT HIGH-RES IMAGE (NO SCREENSHOT NEEDED!)
exportgraphics(fig, 'Figure_3_Transient_Spoolup.png', 'Resolution', 300);
fprintf('Image successfully saved to working folder as Figure_3_Transient_Spoolup.png\n');

%% 5. DIFFERENTIAL GOVERNING EQUATION
function dwdt = rotor_dynamics(~, omega, I_rotor, P_electric)
    tau_turbine = 0.85 + 0.12 * log(omega / 2000); 
    tau_compressor = 1.8e-8 * (omega^1.85);        
    
    if omega > 100
        tau_electric = P_electric / omega;
    else
        tau_electric = 0;
    end
    
    if omega >= (175000 * pi / 30)
        tau_electric = 0;
    end
    
    dwdt = (tau_turbine + tau_electric - tau_compressor) / I_rotor;
end