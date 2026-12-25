clear; clc; close all;

% 1. Definir parámetros geométricos
l1 = 0.8; % Longitud eslabón 1 (m) 
l2 = 0.5; % Longitud eslabón 2 (m) 

% 2. Definir la trayectoria de ángulos
n_puntos = 100; % Número de pasos para la interpolación

% Interpolación lineal de ángulos de 0 a 60 para theta1
theta1_grados = linspace(0, 60, n_puntos);
% Interpolación lineal de ángulos de 0 a -90 para theta2
theta2_grados = linspace(0, -90, n_puntos);

% Convertir a radianes para los cálculos
theta1_rad = deg2rad(theta1_grados);
theta2_rad = deg2rad(theta2_grados);

% 3. Calcular la trayectoria del efector final
x_vec = l1 * cos(theta1_rad) + l2 * cos(theta1_rad + theta2_rad);
z_vec = l1 * sin(theta1_rad) + l2 * sin(theta1_rad + theta2_rad);



% --- Animación de la Trayectoria Básica ---
figure;
hold on; 
grid on;
axis equal;
% Límites del gráfico
axis([-1.3 1.3 -1.3 1.3]); 
xlabel('Posición X (m)');
ylabel('Posición Z (m)');
title('Animación Robot 2GDL (Fase 3)');

% Bucle para animar
for i = 1:n_puntos
    % 1. Obtener los ángulos para este paso
    t1 = theta1_rad(i);
    t2 = theta2_rad(i);
    
    % 2. Calcular posición del codo 
    P1_x = l1 * cos(t1);
    P1_z = l1 * sin(t1);
    
    % 3. Calcular posición del efector final
    P_final_x = P1_x + l2 * cos(t1 + t2);
    P_final_z = P1_z + l2 * sin(t1 + t2);
    
    
    if exist('h_robot', 'var')
        delete(h_robot);
    end
    
    % 5. Dibujar el robot en la nueva posición
    h_robot = plot([0, P1_x, P_final_x], [0, P1_z, P_final_z], ...
                   'o-', 'LineWidth', 3, 'MarkerSize', 8, ...
                   'MarkerFaceColor', 'r');
    
    pause(0.01); 
end