% --- Práctica 6: Animación de Trayectoria Básica (Puntos 6.15-6.17) ---
clear; clc; close all;

% 1. Definir parámetros geométricos 
b = 0.25; % Altura de la base (NUEVO)
l1 = 0.8; % Longitud eslabón 1 (m) 
l2 = 0.5; % Longitud eslabón 2 (m) 

% 2. Definir la trayectoria de ángulos [cite: 160]
n_puntos = 100; % Número de pasos

theta1_grados = linspace(0, 60, n_puntos);
theta2_grados = linspace(0, -90, n_puntos);

% Convertir a radianes
theta1_rad = deg2rad(theta1_grados);
theta2_rad = deg2rad(theta2_grados);

% 3. Calcular la trayectoria del efector final (Punto 6.16)
% Ecuaciones de Cinemática Directa ACTUALIZADAS
x_vec = l1 * cos(theta1_rad) + l2 * cos(theta1_rad + theta2_rad);
z_vec = b + l1 * sin(theta1_rad) + l2 * sin(theta1_rad + theta2_rad); % <-- SE AÑADE 'b'

% --- Animación de la Trayectoria Básica (Punto 6.17) ---
figure;
hold on; 
grid on;
axis equal;
% Límites del gráfico
axis([-1.3 1.3 0 1.6]); 
xlabel('Posición X (m)');
ylabel('Posición Z (m)');
title('Animación Robot 2GDL con Base (Punto 6.17)');

% Dibujar la base del robot
plot([0 0], [0 b], 'k', 'LineWidth', 5);

% Bucle para animar
for i = 1:n_puntos
    % 1. Obtener los ángulos para este paso
    t1 = theta1_rad(i);
    t2 = theta2_rad(i);
    
    % 2. Calcular posición del codo (P1) 
    P1_x = l1 * cos(t1);
    P1_z = b + l1 * sin(t1); % <-- SE AÑADE 'b'
    
    % 3. Calcular posición del efector final (P_final)
    P_final_x = P1_x + l2 * cos(t1 + t2);
    P_final_z = P1_z + l2 * sin(t1 + t2);
    
    
    if exist('h_robot', 'var')
        delete(h_robot);
    end
    
    % 5. Dibujar el robot en la nueva posición
    % El robot se dibuja desde el "hombro" (0, b), no desde el origen (0, 0)
    h_robot = plot([0, P1_x, P_final_x], [b, P1_z, P_final_z], ... 
                   'o-', 'LineWidth', 3, 'MarkerSize', 8, ...
                   'MarkerFaceColor', 'r');
    
    pause(0.01); 
end