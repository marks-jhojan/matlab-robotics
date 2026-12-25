%% PROYECTO 7 - RETARDO TEMPORAL
clc;
clear;
close all;

%% --- Parámetros Generales ---
Fs = 1000;          % Frecuencia de muestreo
t_max = 3;          % Tiempo máximo de simulación
t = 0:(1/Fs):t_max; % Vector de tiempo

%% --- Simulación 1: Señal Senoidal ---
f0 = 1;             % Frecuencia de la señal
tau1 = 0.5;         % Retardo a simular

% Llamada a la función de ploteo
plot_senoidal(t, f0, tau1);
saveas(gcf, 'senoidal_delay.png');

%% --- Simulación 2: Pulso Rectangular ---
D_pulso = 1;        % Duración del pulso
tau2 = 1.5;         % Retardo a simular

% Llamada a la función de ploteo
plot_pulso(t, D_pulso, tau2);
saveas(gcf, 'pulso_delay.png');