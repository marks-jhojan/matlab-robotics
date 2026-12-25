clear;
clc;
close all;

%% ========================================================================
%  DEFINICIÓN DE PARÁMETROS DEL ROBOT
% =========================================================================

% Longitudes de los eslabones
L1 = 0.3; 
L2 = 0.25; 
L3 = 0.20; 


fprintf('Robot 3-RRR configurado con:\n');
fprintf('L1: %.2f m, L2: %.2f m, L3: %.2f m\n\n', L1, L2, L3);

% Alcance máximo (para validación visual)
max_reach = L1 + L2 + L3;


% Definir puntos inicial y final para la trayectoria lineal
P1 = [0, 0.2, 0];  % Punto inicial [x, y, z]
P2 = [0.2, 0.3, 0.5]; % Punto final [x, y, z]

N_steps = 100;           % Número de muestras

%% ========================================================================
%  TAREA 1: 
%  1.1 CÁLCULO DE IK Y PLOT ESTÁTICO
% =========================================================================

fprintf('--- Tarea 1: Cálculo de IK para un punto ---\n');

disp('Ingrese las coordenadas cartesianas deseadas:');
px_deseado = input('  Coordenada X: ');
py_deseado = input('  Coordenada Y: ');
pz_deseado = input('  Coordenada Z: ');

try
    % Calcular la cinemática inversa
    [q_up, q_down] = inverseKinematics(px_deseado, py_deseado, pz_deseado, L1, L2, L3);
    
    choice = input('¿Qué solución desea graficar? (1=Arriba, 2=Abajo): ');

    % Elegir la solución
    if choice == 2
        q_elegido = q_up;
        titulo_solucion = 'Resultados de Cinemática Inversa (Codo Abajo)';
        titulo_plot = 'Plot Estático del Robot (Tarea 1 - Codo Abajo)';
    else
        q_elegido = q_down;
        titulo_solucion = 'Resultados de Cinemática Inversa (Codo Arriba)';
        titulo_plot = 'Plot Estático del Robot (Tarea 1 - Codo Arriba)';
    end

    % Mostrar resultados
    fprintf('\n%s:\n', titulo_solucion);
    fprintf('  q1: %.4f rad  (%.2f deg)\n', q_elegido(1), rad2deg(q_elegido(1)));
    fprintf('  q2: %.4f rad  (%.2f deg)\n', q_elegido(2), rad2deg(q_elegido(2)));
    fprintf('  q3: %.4f rad  (%.2f deg)\n', q_elegido(3), rad2deg(q_elegido(3)));

    % Calcular la cinemática directa (FK) para dibujar
    Joints_static = forwardKinematics(q_elegido, L1, L2, L3);

    % Dibujar la figura 3D estática
    figure(1);
    set(figure(1), 'Name', 'Plot Estático', 'NumberTitle', 'off');
    
    % Dibujar el robot
    plot3(Joints_static(:,1), Joints_static(:,2), Joints_static(:,3), ...
          'o-', 'LineWidth', 2.5, 'MarkerSize', 10, 'MarkerFaceColor', 'b');
    hold on;
    
    % Dibujar el punto objetivo
    plot3(px_deseado, py_deseado, pz_deseado, ...
          'rx', 'MarkerSize', 16, 'LineWidth', 3);
    
    % Configuración del gráfico
    title('Plot Estático del Robot');
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    axis equal; 
    grid on;
    view(30, 20); % Vista 3D
    hold off;

catch ME
    fprintf(2, 'ERROR: %s\n', ME.message);
    fprintf(2, 'No se puede continuar con la Tarea 1.\n');
end

%% ========================================================================
%  TAREA 2: 
%  2.1 GENERACIÓN DE TRAYECTORIA CARTESIANA
% =========================================================================

fprintf('\n--- Tarea 2: Generación de Trayectoria Cartesiana ---\n');

fprintf('Generando trayectoria lineal de P1=[%.2f, %.2f, %.2f] a P2=[%.2f, %.2f, %.2f] en %d pasos.\n', ...
        P1(1), P1(2), P1(3), P2(1), P2(2), P2(3), N_steps);

% Generar los puntos intermedios en línea recta (Interpolación Lineal)
x_path = linspace(P1(1), P2(1), N_steps);
y_path = linspace(P1(2), P2(2), N_steps);
z_path = linspace(P1(3), P2(3), N_steps);

% Inicializar la matriz Q para guardar los ángulos
Q_path = zeros(N_steps, 3); % [q1, q2, q3] por cada fila
trayectoria_valida = true;

% Calcular la IK para CADA punto de la trayectoria
for k = 1:N_steps
    px_k = x_path(k);
    py_k = y_path(k);
    pz_k = z_path(k);
    
    try
        % Usamos la solución "codo arriba" por consistencia
        [q_up, q_down] = inverseKinematics(px_k, py_k, pz_k, L1, L2, L3);
        
        % Guardar los ángulos en la matriz Q
        Q_path(k, :) = q_down;
        
    catch ME
        fprintf(2, 'ERROR en el paso %d de la trayectoria: %s\n', k, ME.message);
        fprintf(2, 'La trayectoria es inalcanzable. Abortando.\n');
        trayectoria_valida = false;
        break; % Salir del bucle
    end
end

if ~trayectoria_valida
    return; % Detener el script si la trayectoria falló
end

fprintf('Cálculo de trayectoria completado.\n');


%% ========================================================================
%  2.2: GUARDADO DE DATOS Y GRÁFICOS DE TRAYECTORIA
% =========================================================================

fprintf('\n--- Tarea 3: Análisis y Simulación de Trayectoria ---\n');

% --- TAREA 3: Guardar la matriz Q para su envío al Arduino ---
try
    save('trayectoria_Q_arduino.txt', 'Q_path', '-ascii', '-tabs');
    fprintf('Matriz Q de %dx3 guardada exitosamente en "trayectoria_Q_arduino.txt"\n', N_steps);
catch ME
    fprintf(2, 'No se pudo guardar el archivo: %s\n', ME.message);
end

% --- 4.2. Graficar las trayectorias articulares (q vs t) ---
figure(2);
set(figure(2), 'Name', 'Trayectorias Articulares', 'NumberTitle', 'off');
steps_vector = 1:N_steps;
Q_path_deg = rad2deg(Q_path); % Convertir a grados para graficar

plot(steps_vector, Q_path_deg(:,1), 'r-', 'LineWidth', 2);
hold on;
plot(steps_vector, Q_path_deg(:,2), 'g-', 'LineWidth', 2);
plot(steps_vector, Q_path_deg(:,3), 'b-', 'LineWidth', 2);
hold off;

title('Trayectorias Articulares (q vs. t)');
xlabel('Paso de la trayectoria (t)');
ylabel('Ángulo (grados)');
legend('q1 (Base)', 'q2 (Hombro)', 'q3 (Codo)');
grid on;


% --- 4.3. Simular el movimiento en 3D del brazo ---
figure(3);
set(figure(3), 'Name', 'Simulación de Trayectoria', 'NumberTitle', 'off');

% Dibujar la línea recta que el efector debe seguir
plot3(x_path, y_path, z_path, 'k:', 'LineWidth', 2); % 'k:' es línea punteada negra
hold on;

% Marcar P1 y P2
plot3(P1(1), P1(2), P1(3), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g'); % P1 en verde
plot3(P2(1), P2(2), P2(3), 'rs', 'MarkerSize', 10, 'MarkerFaceColor', 'r'); % P2 en rojo

% Inicializar el plot del robot
h_robot_plot = plot3(0,0,0, 'o-', 'LineWidth', 2.5, 'MarkerSize', 10, 'MarkerFaceColor', 'b');

% Configuración del gráfico de animación
title('Simulación de Trayectoria Cartesiana');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
axis equal;
grid on;
view(30, 20);
axis([-max_reach, max_reach, -max_reach, max_reach, 0, max_reach]); % Límites fijos

fprintf('Iniciando simulación 3D... (Presiona Enter)\n');
pause;

% Bucle de animación
for k = 1:N_steps
    % Obtener los ángulos para este paso
    q_current = Q_path(k, :);
    
    % Calcular la FK para dibujar
    Joints_anim = forwardKinematics(q_current, L1, L2, L3);
    
    % Actualizar los datos del plot del robot
    set(h_robot_plot, 'XData', Joints_anim(:,1), ...
                      'YData', Joints_anim(:,2), ...
                      'ZData', Joints_anim(:,3));
                  
    drawnow; % Refrescar la figura
    pause(0.03);
end

fprintf('Simulación completada.\n');

%% ========================================================================
%  FUNCIONES LOCALES PARA LOS CÁLCULOS
% =========================================================================

function [q_up, q_down] = inverseKinematics(px, py, pz, L1, L2, L3)
    % Calcula la cinemática inversa para un robot 3-RRR.

    % --- Paso 1: Calcular q1 ---
    q1 = atan2(py, px);

    % --- Paso 2: Reducción 2D ---
    r = sqrt(px^2 + py^2); % Proyección horizontal
    D_sq = r^2 + (pz - L1)^2;
    D = sqrt(D_sq);

    % --- Paso 3: Calcular q3 ---
    cos_q3 = (D_sq - L2^2 - L3^2) / (2 * L2 * L3);

    % Verificar si el punto es alcanzable
    if abs(cos_q3) > 1
        % El punto está fuera del espacio de trabajo
        error('Punto (%.2f, %.2f, %.2f) fuera del alcance.', px, py, pz);
    end

    % Solución Codo Arriba
    q3_up = acos(cos_q3);
    % Solución Codo Abajo
    q3_down = -q3_up;

    % --- Paso 4: Calcular q2 (Hombro) ---
    beta = atan2(pz - L1, r);
    alpha = acos((L2^2 + D_sq - L3^2) / (2 * L2 * D));

    % Solución Codo Arriba
    q2_up = beta - alpha;
    % Solución Codo Abajo
    q2_down = beta + alpha;

    % --- Ensamblar vectores de salida ---
    q_up = [q1; q2_up; q3_up];
    q_down = [q1; q2_down; q3_down];
end

% -------------------------------------------------------------------------

function [JointPositions] = forwardKinematics(q, L1, L2, L3)
    % Calcula la cinemática directa (FK) para el robot 3-RRR.
    
    % q debe ser un vector fila [q1, q2, q3] o columna [q1; q2; q3]
    q = q(:); % Asegurarse de que sea un vector columna
    q1 = q(1);
    q2 = q(2);
    q3 = q(3);
    
    % --- P0: Base (0,0,0) ---
    P0 = [0, 0, 0];

    % --- P1: Hombro (fin de L1) ---
    P1 = [0, 0, L1];

    % --- P2: Codo (fin de L2) ---
    % Proyección horizontal de L2
    r_L2 = L2 * cos(q2);
    P2_x = r_L2 * cos(q1);
    P2_y = r_L2 * sin(q1);
    P2_z = L1 + L2 * sin(q2);
    P2 = [P2_x, P2_y, P2_z];

    % --- P3: Efector Final (fin de L3) ---
    % El ángulo de L3 es q2 + q3
    r_L3 = L3 * cos(q2 + q3);
    h_L3 = L3 * sin(q2 + q3);
    
    P3_x = (r_L2 + r_L3) * cos(q1);
    P3_y = (r_L2 + r_L3) * sin(q1);
    P3_z = (L1 + L2 * sin(q2)) + h_L3;
    P3 = [P3_x, P3_y, P3_z];

    % --- Ensamblar matriz de salida ---
    JointPositions = [ P0; P1; P2; P3 ];
end