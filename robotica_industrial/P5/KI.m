% --- Fase 3: Animación de la Trayectoria Lineal ---
clear; clc; close all;

% --- 1. Configuración Inicial ---
l1 = 0.8; % Longitud eslabón 1 (m)
l2 = 0.5; % Longitud eslabón 2 (m)
n_puntos = 100; % Número de pasos

% --- 2. Definir la Trayectoria Lineal ---
x_lineal = linspace(1.3, 0.3, n_puntos);
z_lineal = zeros(1, n_puntos);

% --- 3. Calcular Cinemática Inversa ---
theta1_ik_rad = zeros(1, n_puntos);
theta2_ik_rad = zeros(1, n_puntos);

for i = 1:n_puntos
    x = x_lineal(i);
    z = z_lineal(i);
    
    % Fórmula de IK para theta2
    D = (x^2 + z^2 - l1^2 - l2^2) / (2 * l1 * l2);
    
    % Asegurarse que D esté en el rango [-1, 1]
    if D > 1; D = 1; elseif D < -1; D = -1; end
    
    % Elegimos la solución "codo arriba" (ángulo negativo para theta2)
    theta2_ik_rad(i) = atan2(-sqrt(1 - D^2), D);
    
    % Fórmulas de IK para theta1
    k1 = l1 + l2 * cos(theta2_ik_rad(i));
    k2 = l2 * sin(theta2_ik_rad(i));
    theta1_ik_rad(i) = atan2(z, x) - atan2(k2, k1);
end

% --- 4. Crear la Animación con los Ángulos de IK ---
figure;
hold on;
grid on;
axis equal;
% El alcance máximo es l1 + l2 = 1.3
axis([-1.3 1.3 -1.3 1.3]); 
xlabel('Posición X (m)');
ylabel('Posición Z (m)');
title('Animación de Trayectoria Lineal (Cinemática Inversa)');

% Dibujar la línea que debe seguir el efector
plot(x_lineal, z_lineal, 'r--', 'LineWidth', 2);

% Bucle de animación
for i = 1:n_puntos
    % 1. Obtener los ángulos IK para este paso
    t1 = theta1_ik_rad(i);
    t2 = theta2_ik_rad(i);
    
    % 2. Calcular posición del codo (P1)
    P1_x = l1 * cos(t1);
    P1_z = l1 * sin(t1);
    
    % 3. Calcular posición del efector final (P_final)
    P_final_x = P1_x + l2 * cos(t1 + t2);
    P_final_z = P1_z + l2 * sin(t1 + t2);
    
    % 4. Limpiar el dibujo anterior del robot
    if exist('h_robot', 'var')
        delete(h_robot);
    end
    
    % 5. Dibujar el robot en la nueva posición
    h_robot = plot([0, P1_x, P_final_x], [0, P1_z, P_final_z], ...
                   'o-', 'LineWidth', 3, 'MarkerSize', 8, ...
                   'MarkerFaceColor', 'b');
    
    pause(0.05); 
end