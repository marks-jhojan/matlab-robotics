%% Cinemática diferencial - Emulación Simulink
clc; clear;

%--- Función local (permitida en scripts desde R2016b)
function [v, w] = robot_kinematics(wL, wR, r, L)
    v = r*(wR + wL)/2;     % velocidad lineal [m/s]
    w = r*(wR - wL)/L;     % velocidad angular [rad/s]
end

disp('=== Cinemática de un Robot Diferencial ===');
wL = input('Velocidad angular izquierda wL (rad/s): ');
wR = input('Velocidad angular derecha wR (rad/s): ');
r  = input('Radio de rueda r (m): ');
L  = input('Distancia entre ruedas L (m): ');
T  = input('Tiempo de simulación T (s) [ej. 10]: ');
dt = input('Paso de integración dt (s) [ej. 0.01]: ');
x0 = input('x0 (m) [ej. 0]: ');
y0 = input('y0 (m) [ej. 0]: ');
th0= input('theta0 (rad) [ej. 0]: ');

%--- Cinemática instantánea
[v, w] = robot_kinematics(wL, wR, r, L);

%--- Vectores de tiempo y prealocación
t  = 0:dt:T;
N  = numel(t);
x  = zeros(1,N); y = zeros(1,N); th = zeros(1,N);
x(1) = x0; y(1) = y0; th(1) = th0;

%--- Integración de Euler (lo mismo que integradores 1/s en Simulink)
for k = 1:N-1
    th(k+1) = th(k) + w*dt;                 % θ = ∫ w dt
    vx = v * cos(th(k));                    % v_x = v cosθ
    vy = v * sin(th(k));                    % v_y = v sinθ
    x(k+1) = x(k) + vx*dt;                  % x = ∫ v_x dt
    y(k+1) = y(k) + vy*dt;                  % y = ∫ v_y dt
end

%--- Resultados
fprintf('\nResultados:\n');
fprintf('v = %.6f m/s, w = %.6f rad/s\n', v, w);
fprintf('Pose final: x = %.4f m, y = %.4f m, theta = %.4f rad\n', x(end), y(end), th(end));

%--- Gráfica XY (equivalente al XY Graph)
figure; plot(x, y, 'LineWidth', 1.8); axis equal; grid on;
xlabel('X [m]'); ylabel('Y [m]'); title('Trayectoria XY');

%--- (Opcional) gráficas de estados
figure; 
subplot(3,1,1); plot(t, th, 'LineWidth', 1.2); grid on; ylabel('\theta [rad]');
subplot(3,1,2); plot(t, v*ones(size(t)), 'LineWidth', 1.2); grid on; ylabel('v [m/s]');
subplot(3,1,3); plot(t, w*ones(size(t)), 'LineWidth', 1.2); grid on; ylabel('w [rad/s]'); xlabel('t [s]');
