% =========================================================================
% Simulación Dinámica de un Motor de Corriente Continua (DC)
% =========================================================================

clear all; close all; clc;

%Parámetros Físicos
R = 2.0;    % Resistencia de armadura (Ohmios)
L = 0.5;    % Inductancia de armadura (Henrios)
J = 0.02;   % Momento de inercia (kg*m^2)
B = 0.1;    % Fricción viscosa (N*m*s/rad)
K = 0.1;    % Constante de torque y fuerza contraelectromotriz (Kt = Ke)


% 2. Definición de la variable de Laplace 's'
s = tf('s');

% 3. Funciones de Transferencia Individuales
% Subsistema Eléctrico: Corriente / (Voltaje Entrada - Voltaje Inducido)
G_electrica = 1 / (L*s + R);

% Subsistema Mecánico: Velocidad / Torque
G_mecanica = 1 / (J*s + B);

% Función de Transferencia en Lazo Cerrado Velocidad Angular
% G_total = (Lazo Directo) / (1 + Lazo Directo * Lazo de Retroalimentación)
Lazo_Directo = G_electrica * K * G_mecanica;
Lazo_Retroalimentacion = K; % La fuerza contraelectromotriz

G_velocidad = Lazo_Directo / (1 + Lazo_Directo * Lazo_Retroalimentacion);
G_velocidad = minreal(G_velocidad); % Simplifica matemáticamente la función

% Función de Transferencia de Posición Angular
G_posicion = G_velocidad * (1/s);

t = 0:0.01:10; % Vector de tiempo: de 0 a 10 segundos con saltos de 0.01s

[velocidad, t_v] = step(G_velocidad, t);
[posicion, t_p]  = step(G_posicion, t);

% Visualización Gráfica
figure('Name', 'Respuesta del Motor DC', 'NumberTitle', 'off');

% Subgráfica 1: Velocidad Angular
subplot(2,1,1);
plot(t_v, velocidad, 'LineWidth', 2, 'Color', [0.9290 0.6940 0.1250]); 
title('Respuesta de la Velocidad Angular (\omega)');
xlabel('Tiempo (s)');
ylabel('Velocidad (rad/s)');
grid on;

% Subgráfica 2: Posición Angular
subplot(2,1,2);
plot(t_p, posicion, 'LineWidth', 2, 'Color', [0.4940 0.1840 0.5560]);
title('Respuesta de la Posición Angular (\theta)');
xlabel('Tiempo (s)');
ylabel('Posición (rad)');
grid on;

% Mostrar las funciones de transferencia calculadas en la ventana de comandos
disp('--- Función de Transferencia: Velocidad Angular ---');
G_velocidad;
disp('--- Función de Transferencia: Posición Angular ---');
G_posicion;