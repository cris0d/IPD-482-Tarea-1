% --- Función de la Dinámica del Robot ---
function dxdt = robot_dinamica(t, x, tau_r, tau_l, p)
    % Extraer los estados actuales
    psi = x(3);
    u   = x(4);
    w   = x(5);

    % Ecuaciones Dinámicas
    du = (1 / (p.Rt*p.m + 2*p.Ie/p.r)) * (tau_l + tau_r - (2*p.Be/p.r)*u);
    dw = (1 / (2*p.Rt*p.Iz/p.d + p.Ie*p.d/p.r)) * (tau_r - tau_l - p.Be*w*p.d/p.r);

    % Ecuaciones Cinemáticas (Velocidades globales)
    dx = u * cos(psi);
    dy = u * sin(psi);
    dpsi = w;

    % vector de derivadas transpuesto
    dxdt = [dx; dy; dpsi; du; dw];
end

% --- Script Principal de Simulación ---
clear; clc; close all;

% 1. Parámetros físicos del robot 
p.m = 10.0;     % Masa del robot (kg)
p.Iz = 0.5;     % Inercia en Z (kg*m^2)
p.r = 0.1;      % Radio de las ruedas (m)
p.d = 0.4;      % Distancia transversal entre ruedas (m)
p.Ie = 0.05;    % Inercia equivalente del motor
p.Be = 0.1;     % Coeficiente de fricción viscosa
p.Rt = p.r;     % Radio nominal del neumático

% 2. Entradas del sistema (Torques de los motores en Nm)
tau_r = 1.5; 
tau_l = 1.5; %

% 3. Condiciones iniciales [x0; y0; psi0; u0; w0]
x0 = [0; 0; 0; 0; 0];

% 4. Tiempo de simulación
dt = 0.05;         
tspan = 0:dt:100;  

% 5. Resolver el sistema de ecuaciones diferenciales
[t, X] = ode45(@(t, x) robot_dinamica(t, x, tau_r, tau_l, p), tspan, x0);

% 6. Animación de los resultados (Trayectoria Dinámica)
figure('Name', 'Simulación Dinámica del Robot', 'Position', [100, 100, 600, 600]);
hold on; grid on; axis equal;
margen = 0.5;
xlim([min(X(:,1))-margen, max(X(:,1))+margen]);
ylim([-20, 20]);

xlabel('Posición X [m]');
ylabel('Posición Y [m]');
title('Trayectoria del Robot Diferencial: \tau_l = \tau_r (Avance Rectilíneo)'); 


h_trayectoria = plot(X(1,1), X(1,2), 'b-', 'LineWidth', 1.5); % Línea del rastro
h_robot = plot(X(1,1), X(1,2), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r'); % El centro del robot

L_indicador = 0.15; % Largo de la línea indicadora
h_orientacion = plot([X(1,1), X(1,1) + L_indicador*cos(X(1,3))], ...
                     [X(1,2), X(1,2) + L_indicador*sin(X(1,3))], 'k-', 'LineWidth', 2);

% Bucle de animación
for i = 1:length(t)
    % 1. Actualizar el rastro de la trayectoria hasta el instante 'i'
    set(h_trayectoria, 'XData', X(1:i, 1), 'YData', X(1:i, 2));
    
    % 2. Actualizar la posición central del robot
    set(h_robot, 'XData', X(i, 1), 'YData', X(i, 2));
    
    % 3. Actualizar la línea de orientación usando el ángulo psi (X(:,3))
    x_actual = X(i, 1);
    y_actual = X(i, 2);
    psi_actual = X(i, 3);
    set(h_orientacion, 'XData', [x_actual, x_actual + L_indicador*cos(psi_actual)], ...
                       'YData', [y_actual, y_actual + L_indicador*sin(psi_actual)]);
    
    drawnow;
    pause(0.01); 
end


%%
% --- Script Principal de Simulación ---
clear; clc; close all;

% 1. Parámetros físicos del robot (Valores de ejemplo)
p.m = 10.0;     % Masa del robot (kg)
p.Iz = 0.5;     % Inercia en Z (kg*m^2)
p.r = 0.1;      % Radio de las ruedas (m)
p.d = 0.4;      % Distancia transversal entre ruedas (m)
p.Ie = 0.05;    % Inercia equivalente del motor
p.Be = 0.1;     % Coeficiente de fricción viscosa
p.Rt = p.r;     % Radio nominal del neumático

% 2. Entradas del sistema (Torques de los motores en Nm)
tau_r = 1.5; 
tau_l = 1.0; 

% 3. Condiciones iniciales [x0; y0; psi0; u0; w0]
x0 = [0; 0; 0; 0; 0];

% 4. Tiempo de simulación
dt = 0.05;         
tspan = 0:dt:100;  

% 5. Resolver el sistema de ecuaciones diferenciales
[t, X] = ode45(@(t, x) robot_dinamica(t, x, tau_r, tau_l, p), tspan, x0);

% 6. Animación de los resultados (Trayectoria Dinámica)
figure('Name', 'Simulación Dinámica del Robot', 'Position', [100, 100, 600, 600]);
hold on; grid on; axis equal;

margen = 0.5;
xlim([min(X(:,1))-margen, max(X(:,1))+margen]);
ylim([min(X(:,2))-margen, max(X(:,2))+margen]);

xlabel('Posición X [m]');
ylabel('Posición Y [m]');
title('Trayectoria del Robot Diferencial: \tau_l < \tau_r');

h_trayectoria = plot(X(1,1), X(1,2), 'b-', 'LineWidth', 1.5); 
h_robot = plot(X(1,1), X(1,2), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r'); 

L_indicador = 0.15; % Largo de la línea indicadora
h_orientacion = plot([X(1,1), X(1,1) + L_indicador*cos(X(1,3))], ...
                     [X(1,2), X(1,2) + L_indicador*sin(X(1,3))], 'k-', 'LineWidth', 2);

% Bucle de animación
for i = 1:length(t)
    % 1. Actualizar el rastro de la trayectoria hasta el instante 'i'
    set(h_trayectoria, 'XData', X(1:i, 1), 'YData', X(1:i, 2));
    
    % 2. Actualizar la posición central del robot
    set(h_robot, 'XData', X(i, 1), 'YData', X(i, 2));
    
    % 3. Actualizar la línea de orientación usando el ángulo psi (X(:,3))
    x_actual = X(i, 1);
    y_actual = X(i, 2);
    psi_actual = X(i, 3);
    set(h_orientacion, 'XData', [x_actual, x_actual + L_indicador*cos(psi_actual)], ...
                       'YData', [y_actual, y_actual + L_indicador*sin(psi_actual)]);
    

    drawnow;
    pause(0.1); 
end