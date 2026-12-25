%% Robot_CI.m
% Demo de CINEMÁTICA INVERSA con animación

clear; clc; close all;

% ---- Parámetros del robot ----
L1 = 0.30;
L2 = 0.25;
L3 = 0.20;

max_reach = L1 + L2 + L3;

% Postura inicial (home)
q0 = deg2rad([0 0 0]);

% ---- Punto objetivo por defecto ----
px = 0.20;
py = 0.20;
pz = 0.30;

fprintf('Punto objetivo por defecto: (%.2f, %.2f, %.2f)\n', px, py, pz);
resp = input('¿Quieres cambiarlo? (s/n): ','s');

if lower(resp) == 's'
    px = input('X objetivo [m]: ');
    py = input('Y objetivo [m]: ');
    pz = input('Z objetivo [m]: ');
end

% ---- Calcular IK ----
try
    [q_up, q_down] = IK(px, py, pz, L1, L2, L3);

    fprintf('\nSolución codo ARRIBA (deg):\n');
    disp(rad2deg(q_up).');

    fprintf('Solución codo ABAJO (deg):\n');
    disp(rad2deg(q_down).');

    modo = input('Elige solución (1 = codo arriba, 2 = codo abajo): ');

    if modo == 1
        q_target = q_up;
    else
        q_target = q_down;
    end

catch ME
    fprintf(2,'ERROR en IK: %s\n', ME.message);
    return;
end

% ---- Figura y dibujo inicial ----
figure(1);
set(gcf,'Name','Robot 3R - Cinemática Inversa','NumberTitle','off');

joints0 = FK(q0, L1, L2, L3);
h_robot = plot3(joints0(:,1), joints0(:,2), joints0(:,3), ...
                'o-','LineWidth',2,'MarkerSize',8);
hold on;
plot3(0,0,0,'ks','MarkerSize',8,'MarkerFaceColor','k'); % base
plot3(px,py,pz,'rx','MarkerSize',12,'LineWidth',2);      % punto objetivo

xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
grid on; axis equal;
axis([-max_reach max_reach -max_reach max_reach 0 max_reach]);
view(35,25);
title('Cin. Inversa: desde home al punto objetivo');

% ---- Animación home -> q_target ----
N_steps = 100;
for k = 1:N_steps
    s  = k / N_steps;
    qk = q0 + s*(q_target - q0);

    joints = FK(qk, L1, L2, L3);

    set(h_robot,'XData',joints(:,1), ...
                'YData',joints(:,2), ...
                'ZData',joints(:,3));

    drawnow;
    pause(0.02);
end

disp('Animación de cinemática inversa finalizada.');
