%% Robot_CD.m
% Demo de CINEMÁTICA DIRECTA con animación

clear; clc; close all;

% ---- Parámetros del robot (cámbialos luego por los reales) ----
L1 = 0.30;
L2 = 0.25;
L3 = 0.20;

% Postura inicial (home)
q0_deg = [0 0 0];      % grados
q0     = deg2rad(q0_deg);

% ---- Figura y dibujo inicial ----
max_reach = L1 + L2 + L3;

figure(1);
set(gcf,'Name','Robot 3R - Cinemática Directa','NumberTitle','off');

joints0   = FK(q0, L1, L2, L3);
h_robot   = plot3(joints0(:,1), joints0(:,2), joints0(:,3), ...
                  'o-', 'LineWidth', 2, 'MarkerSize', 8);
hold on;
plot3(0,0,0,'ks','MarkerSize',8,'MarkerFaceColor','k'); % base

xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
grid on; axis equal;
axis([-max_reach max_reach -max_reach max_reach 0 max_reach]);
view(35,25);
title('Cin. Directa: postura inicial');

% ---- Pedir ángulos destino ----
disp('Introduce los ángulos destino (en GRADOS):');
qf1_deg = input('q1 (base)  [deg]: ');
qf2_deg = input('q2 (hombro)[deg]: ');
qf3_deg = input('q3 (codo)  [deg]: ');

qf_deg = [qf1_deg qf2_deg qf3_deg];
qf     = deg2rad(qf_deg);

% ---- Animación en espacio articular ----
N_steps = 100;
for k = 1:N_steps
    s  = k / N_steps;
    qk = q0 + s*(qf - q0);  % interpolación lineal

    joints = FK(qk, L1, L2, L3);

    set(h_robot,'XData',joints(:,1), ...
                'YData',joints(:,2), ...
                'ZData',joints(:,3));

    title(sprintf('Cin. Directa: paso %d/%d',k,N_steps));
    drawnow;
    pause(0.02);
end

disp('Animación de cinemática directa finalizada.');
