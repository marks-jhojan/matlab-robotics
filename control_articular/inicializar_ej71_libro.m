%% INICIALIZAR_EJ71_LIBRO
% Parametros nominales del modelo compacto del Ejercicio 7.1.

clearvars;

% Parametros nominales conocidos por el controlador
J = 1;
B = 10;
K = 1;

% Incertidumbre relativa de la planta
% Use 1e-15 para representar un modelo practicamente exacto.
nR = 1e-15;
TsRuido = 0.01;

% Regulador PID
Kp = 1;
Ki = 0;
Kd = 0.2;

% Activaciones binarias
actF1  = 1;
actPID = 0;
actF2  = 0;

% Perturbacion
Tp = 0;

% Trayectoria parabolica: escalon en aceleracion
tStep = 1;
Aacc  = 1;

% Trayectoria senoidal alternativa
A_sin = 1;
w_sin = 1;

disp('Variables del modelo compacto cargadas.');
