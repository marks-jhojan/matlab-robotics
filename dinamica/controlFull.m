% =========================================================================
% SINTONIZACIÓN DE CONTROLADORES PARA ARTICULACIÓN PUMA 560 (1 GDL)
% Autor: Jhojan Vicente Jiménez Armijos
% Teoría: Fundamentos de Robótica - Capítulo 7 (Solo Control PD)
% =========================================================================

clear; clc; close all;

%% 1. Parámetros del Sistema (PUMA 560 - Articulación 2)
J = 200e-6;   % Jm: Inercia del motor (kg*m^2)
B = 817e-6;   % Bm: Fricción viscosa (N*m*s/rad)
K = 0.228;    % Km: Constante de par del motor (N*m/A)

% Sintonización PD (Sistema de 2do Orden, Amortiguamiento Crítico zeta = 1)
wn = 300; 
Kp = (J * wn^2) / K;       
Kd = (2 * J * wn - B) / K;     

% --- IMPRESIÓN EN COMMAND WINDOW ---
fprintf('\n=== PARÁMETROS DEL SISTEMA (PUMA 560) ===\n');
fprintf('J = %e kg*m^2 | B = %e N*m*s/rad | K = %.3f\n', J, B, K);
fprintf('\n=== CONTROLADOR PD (wn = %d rad/s) ===\n', wn);
fprintf('P = %.4f \nD = %.4f\n', Kp, Kd);
fprintf('=========================================\n\n');

%% 2. Funciones de Transferencia
s = tf('s');
Planta = 1 / (s * (J*s + B));          
R_PD = Kp + Kd*s; % Regulador EXCLUSIVAMENTE Proporcional-Derivativo                      

% Lazos cerrados (Todos usan PD ahora)
H_qd_FB = (K * R_PD * Planta) / (1 + K * R_PD * Planta);
H_tau_FB = -Planta / (1 + K * R_PD * Planta);
H_tau_PD = -Planta / (1 + K * R_PD * Planta);

%% 3. Simulación con Incertidumbre Paramétrica
dt = 0.0001;                     
t = 0:dt:0.5;                    
qd = ones(length(t), 1);         
tau_p = zeros(length(t), 1);            
tau_p(t >= 0.2) = 0.5; % Impacto real de 0.5 Nm en t=0.2s                 

% El controlador tiene un margen de error del 5% en su estimación matemática
tau_estimado = 0.95 * tau_p; 

% Respuestas
q_FF = qd + lsim(-Planta, tau_p, t); 
q_FB = lsim(H_qd_FB, qd, t) + lsim(H_tau_FB, tau_p, t);
q_PD_FF = qd + lsim(H_tau_FB, tau_p, t);

% La planta recibe la perturbación real, pero el controlador solo resta su estimación
q_Grav = qd + lsim(H_tau_PD, tau_p - tau_estimado, t);
%% 4. Gráficas

% --- FIGURA 1: COMPARACIÓN INDIVIDUAL ---
figure('Name', 'Análisis Individual (Solo PD)', 'Position', [50, 100, 1000, 600]);

subplot(2,2,1); hold on;
plot(t, qd, 'k--', 'LineWidth', 1.5);
plot(t, q_FF, 'r', 'LineWidth', 1.5);
title('1. Prealimentado (FF)'); ylabel('Posición q (rad)'); grid on;
ylim([-0.2 1.5]); xline(0.2, 'k:', 'LineWidth', 1); hold off;

subplot(2,2,2); hold on;
plot(t, qd, 'k--', 'LineWidth', 1.5);
plot(t, q_FB, 'b', 'LineWidth', 1.5);
title('2. Realimentado (PD)'); grid on;
ylim([0.95 1.05]); xline(0.2, 'k:', 'LineWidth', 1); hold off;

subplot(2,2,3); hold on;
plot(t, qd, 'k--', 'LineWidth', 1.5);
plot(t, q_PD_FF, 'g', 'LineWidth', 1.5);
title('3. PD + FF'); xlabel('Tiempo (s)'); ylabel('Posición q (rad)'); grid on;
ylim([0.95 1.05]); xline(0.2, 'k:', 'LineWidth', 1); hold off;

subplot(2,2,4); hold on;
plot(t, qd, 'k--', 'LineWidth', 1.5);
plot(t, q_Grav, 'm', 'LineWidth', 1.5);
title('4. PD + FF + Gravedad'); xlabel('Tiempo (s)'); grid on;
ylim([0.95 1.05]); xline(0.2, 'k:', 'LineWidth', 1); hold off;


% --- FIGURA 2: CONTROL FINAL ÓPTIMO ---
figure('Name', 'Control Final', 'Position', [300, 250, 800, 500]);
hold on;
plot(t, qd, 'k--', 'LineWidth', 2, 'DisplayName', 'Referencia q_d');
plot(t, q_PD_FF, 'g', 'LineWidth', 2, 'DisplayName', 'Esquema 3: PD + FF (Con Error en R.P.)');
plot(t, q_Grav, 'm-.', 'LineWidth', 2.5, 'DisplayName', 'Esquema 4: PD + FF + Gravedad');

xline(0.2, 'k:', 'Entrada perturbación \tau_p (0.5 Nm)', 'LabelVerticalAlignment', 'bottom', ...
    'HandleVisibility', 'off', 'LineWidth', 1.5);

title('Efecto de la Perturbación usando solo Control PD (PUMA 560)', 'FontSize', 14);
xlabel('Tiempo (s)', 'FontSize', 12);
ylabel('Posición q (rad)', 'FontSize', 12);
legend('Location', 'best', 'FontSize', 11);
grid on;
ylim([0.95 1.05]); 
hold off;

%% 4. Cálculo de Tiempos de Estabilización (Adaptado para Error en R.P.)
% Como el PD puro tiene error de estado estacionario, calculamos el tiempo 
% que tarda en estabilizarse alrededor de su valor final real.

tol = 0.00005; % Tolerancia absoluta de 0.001 rad respecto al valor final

% Función que busca cuándo la señal entra y se queda en su valor final
ts_calc = @(q) t( max([1, find(abs(q - q(end)) > tol, 1, 'last')]) );

ts_FF = ts_calc(q_FF);
ts_FB = ts_calc(q_FB);
ts_PD_FF = ts_calc(q_PD_FF);
ts_Grav = ts_calc(q_Grav);

% --- IMPRESIÓN EN COMMAND WINDOW ---
fprintf('=== ANÁLISIS DE ESTABILIZACIÓN FRENTE A PERTURBACIÓN ===\n');
fprintf('Nota: Calculado respecto al valor final que alcanza cada señal.\n\n');

if ts_FF == t(end)
    fprintf('1. FF Puro             : Diverge\n');
else
    fprintf('1. FF Puro             : %.4f s\n', ts_FF);
end

% --- IMPRESIÓN EN COMMAND WINDOW ---
fprintf('=== TIEMPO REAL DE RECUPERACIÓN (Tras el impacto) ===\n');

% Restamos 0.2s que es el instante exacto donde entra la perturbación
t_impacto = 0.2; 

fprintf('2. Realimentado (PD)   : T_recuperacion = %.4f s \n', ts_FB - t_impacto);
fprintf('3. PD + FF             : T_recuperacion = %.4f s \n', ts_PD_FF - t_impacto);
fprintf('4. PD + FF + Gravedad  : T_recuperacion = %.4f s \n', ts_Grav - t_impacto);
fprintf('========================================================\n\n');